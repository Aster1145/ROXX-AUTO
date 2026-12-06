"""The scored mission: every node, in the order the architecture requires.

    ros2 launch roxx_bringup full_mission.launch.py [use_sim_time:=true] [gcs:=true]

ORDERING IS PART OF THE DESIGN
------------------------------
1. **Watchdog first.** Before anything can command the drone there must be something
   watching it. If every other node in this file fails to start, the watchdog is still
   armed, still reading telemetry, and still able to put the aircraft down.
2. **Sensors before estimators.** A VIO that starts before the camera is publishing
   spends its first seconds in a "lost" state and logs a scary warning that means
   nothing; a two-second delay removes a distraction from the operator's log.
3. **Mapping before exploration.** The frontier planner refuses to publish a goal until
   it has a costmap, so starting it early is harmless -- but starting *Nav2* early is
   not: a costmap that initialises against an empty /map produces a first plan that is a
   straight line into a wall.
4. **Mission manager last.** It is the only node allowed to change mission state, and it
   must not do so before there is a graph to change state in.

WHAT IS *NOT* IN THIS FILE
--------------------------
`roxx_gtsam_align` publishes `map -> odom` and is started here, but it does nothing until
the ArUco is seen five times (see anchor_estimator.hpp). Until then `map` is undefined and
every node that publishes in `map` is publishing into a frame that does not yet exist --
which is fine, because nothing consumes it yet, and it is the honest state of the world.

THE GCS IS A VIEWER
-------------------
Brief 4 forbids waypoint adjustment and localisation correction during a scored run. The
GCS bridge is therefore given a fixed, read-only topic allowlist (see config/gcs.yaml) and
no service that changes anything. It is not that the operator is trusted not to; it is
that the topics are not remapped into its namespace.
"""

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    TimerAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def _launch_setup(context, *args, **kwargs):
    """Build the description at launch time, skipping packages that are not built.

    The `pkgs` gate exists so this file can be used on a partial workspace (for example
    a laptop with only the L1 stack built) without every missing package turning into a
    launch failure. It is *not* a way to ship a mission with a node silently absent: the
    operator-facing checklist in docs/ requires `ros2 pkg list | grep roxx_` to show every
    package before a scored run.
    """
    try:
        from ament_index_python.packages import get_packages_with_prefixes
        pkgs = set(get_packages_with_prefixes().keys())
    except Exception:                                       # pragma: no cover
        pkgs = set()

    use_sim = LaunchConfiguration("use_sim_time")
    bringup = FindPackageShare("roxx_bringup")
    actions = []
    missing = []

    def add(package, executable, name, config=None, owner=None, prefix=None,
            params=None, output="screen"):
        """Add a node, or record it as missing.

        `config` is a (package, filename) pair, resolved through that *package's* share
        directory. Every node's parameters live next to the node that reads them, not in
        roxx_bringup: a config in the bringup package is a config that drifts the first
        time somebody edits the node.
        """
        if pkgs and package not in pkgs:
            missing.append(package)
            return
        plist = []
        if config is not None:
            cfg_pkg, cfg_file = config
            plist.append(PathJoinSubstitution([FindPackageShare(cfg_pkg), "config", cfg_file]))
        if params:
            plist.append(params)
        plist.append({"use_sim_time": use_sim})
        kw = dict(
            package=package, executable=executable, name=name,
            parameters=plist, output=output)
        if prefix:
            kw["prefix"] = prefix
        actions.append(Node(**kw))

    # ------------------------------------------------------------ 0. safety
    # SCHED_FIFO 88 on core 0. Higher priority than anything that flies the drone: if the
    # system is overloaded, the thing that gets scheduled is the thing that can stop it.
    add("roxx_watchdog_rs", "roxx_watchdog", "roxx_watchdog",
        config=("roxx_watchdog_rs", "watchdog.conf"),
        prefix="taskset -c 0 chrt -f 88")

    # ----------------------------------------------------------- 1. sensors
    add("roxx_rplidar_driver", "roxx_rplidar_node", "roxx_rplidar",
        config=("roxx_rplidar_driver", "rplidar_c1.yaml"))
    add("roxx_oakd_bridge", "roxx_oakd_bridge_node", "roxx_oakd_bridge",
        config=("roxx_oakd_bridge", "oakd_lite.yaml"))
    add("roxx_optflow_tof", "roxx_optflow_tof_node", "roxx_optflow_tof",
        config=("roxx_optflow_tof", "optflow_tof.yaml"))

    # Static frames: map is NOT published here. Only the fixed mount transforms.
    actions.append(Node(
        package="roxx_bringup", executable="static_frames_publisher.py",
        name="static_frames", output="screen",
        parameters=[PathJoinSubstitution([bringup, "config", "global_frames.yaml"])]))

    # ---------------------------------------------- 2. state estimation (L1)
    # 3 s: let the camera and the IMU settle before the VIO tries to initialise.
    actions.append(TimerAction(period=3.0, actions=[
        Node(package="roxx_vio", executable="stereo_vio_node", name="stereo_vio_node",
             parameters=[PathJoinSubstitution(
                 [FindPackageShare("roxx_vio"), "config", "vio_oakd.yaml"]),
                 {"use_sim_time": use_sim}],
             output="screen", prefix="taskset -c 2"),
        Node(package="roxx_lidar_odom", executable="roxx_lidar_odom_node",
             name="roxx_lidar_odom",
             parameters=[PathJoinSubstitution(
                 [FindPackageShare("roxx_lidar_odom"), "config", "lidar_odom.yaml"]),
                 {"use_sim_time": use_sim}],
             output="screen"),
        Node(package="roxx_state_fusion", executable="state_fusion_node",
             name="state_fusion_node",
             parameters=[PathJoinSubstitution(
                 [FindPackageShare("roxx_state_fusion"), "config",
                  "robot_localization_ekf.yaml"]),
                 {"use_sim_time": use_sim}],
             output="screen", prefix="taskset -c 2"),
        Node(package="roxx_gtsam_align", executable="roxx_gtsam_align_node",
             name="roxx_gtsam_align",
             parameters=[PathJoinSubstitution(
                 [FindPackageShare("roxx_gtsam_align"), "config", "gtsam_align.yaml"]),
                 {"use_sim_time": use_sim}],
             output="screen", prefix="taskset -c 2"),
    ]))

    # ------------------------------------------------------ 3. mapping (L2)
    # No cartographer_node here: roxx_cartographer ships the *configuration* for the
    # upstream cartographer_ros node, plus our two post-processing nodes. Launching the
    # upstream node from this file is what mapping_teleop.launch.py is for; the scored
    # mission runs our two nodes, which consume its output.
    add("roxx_cartographer", "grid_extractor_node", "grid_extractor",
        config=("roxx_cartographer", "grid_extractor.yaml"))
    add("roxx_cartographer", "corridor_map_filter", "corridor_map_filter",
        params={"min_obstacle_cells": 8, "arena_limit_m": 7.5})

    # ------------------------------------------------- 4. survivor search (L3)
    add("roxx_survivor_detector", "survivor_detector_node", "survivor_detector",
        config=("roxx_survivor_detector", "survivor_detector.yaml"),
        prefix="taskset -c 1")
    add("roxx_survivor_detector", "survivor_map_reporter", "survivor_map_reporter",
        config=("roxx_survivor_detector", "survivor_detector.yaml"))

    # --------------------------------------------------- 5. exploration (L4)
    add("roxx_frontier_planner", "roxx_frontier_planner_node", "roxx_frontier_planner",
        config=("roxx_frontier_planner", "frontier_planner.yaml"),
        prefix="taskset -c 3")
    add("roxx_nbv_3d", "roxx_nbv_node", "roxx_nbv",
        config=("roxx_nbv_3d", "nbv_3d.yaml"), prefix="taskset -c 3")

    # -------------------------------------- 6. origin anchor + landing (L5)
    add("roxx_marker_detector", "roxx_marker_detector_node", "roxx_marker_detector",
        config=("roxx_marker_detector", "marker_detector.yaml"))
    add("roxx_marker_detector", "aruco_origin_anchor", "aruco_origin_anchor",
        config=("roxx_marker_detector", "marker_detector.yaml"),
        params={"max_anchor_range_m": 3.0, "min_anchor_confidence": 0.75,
                "max_anchor_speed_mps": 0.15})
    add("roxx_landing_ctrl", "roxx_landing_ctrl_node", "roxx_landing_ctrl",
        config=("roxx_landing_ctrl", "landing_ctrl.yaml"),
        prefix="taskset -c 3 chrt -f 50")

    # ------------------------------------------------ 7. Nav2 + mission (L6)
    # Nav2 delayed 8 s: its costmaps must not initialise against an empty /map, or the
    # first plan is a straight line into a wall and the operator sees a "planner failed"
    # log that has nothing to do with the planner.
    if not pkgs or "nav2_bringup" in pkgs:
        actions.append(TimerAction(period=8.0, actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution([bringup, "launch", "nav2_indoor.launch.py"])),
                launch_arguments={"use_sim_time": use_sim}.items()),
        ]))
    else:
        missing.append("nav2_bringup")

    # The mission manager goes after Nav2's own servers are up: it is the only node that
    # changes mission state, and it should not find an empty action server on its first
    # goal.
    actions.append(TimerAction(period=12.0, actions=[
        Node(package="roxx_mission_manager", executable="mission_manager",
             name="roxx_mission_manager",
             parameters=[PathJoinSubstitution(
                 [FindPackageShare("roxx_mission_manager"), "config",
                  "mission_manager.yaml"]),
                 {"use_sim_time": use_sim}],
             output="screen", prefix="taskset -c 3"),
    ]))

    # ---------------------------------------------------- 8. ground control
    # Started last and always: the operator should be looking at the map before the
    # drone takes off, and the 50-point GCS criterion is all-or-nothing, so "we forgot
    # to start it" is not a recoverable mistake. Read-only -- see config/gcs.yaml.
    if not pkgs or "roxx_bringup" in pkgs:
        actions.append(TimerAction(period=4.0, actions=[
            Node(package="roxx_bringup", executable="gcs_bridge.py",
                 name="gcs_bridge",
                 parameters=[PathJoinSubstitution([bringup, "config", "gcs.yaml"])],
                 output="screen", prefix="taskset -c 0"),
        ]))

    if missing:
        import sys
        print(
            "\n[bringup] WARNING: these packages/nodes are not built and were skipped:\n"
            "            " + ", ".join(sorted(set(missing))) + "\n"
            "          The mission will NOT be complete without them. Run\n"
            "            ros2 pkg list | grep roxx_\n"
            "          before a scored run; docs/flight_checklists/ has the full list.\n",
            file=sys.stderr)

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "use_sim_time", default_value="false",
            description="true only when running against simulation/worlds"),
        DeclareLaunchArgument(
            "arena", default_value="standard_15x15",
            description="which world/arena size the run expects (15x15 m, 2.44 m ceiling)"),
        OpaqueFunction(function=_launch_setup),
    ])
