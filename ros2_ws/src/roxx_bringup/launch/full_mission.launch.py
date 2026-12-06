"""The scored mission.  Everything, in the order the blueprint specifies.

Sequence (L1 -> L6, exactly as in the architecture diagram):

    sensors -> state estimation (VIO + lidar + EKF + GTSAM)
            -> mapping (Cartographer + RTAB-Map vertical clearance)
            -> survivor detection (OAK-D + YOLOv6n + depth projection)
            -> exploration (frontier + NBV)
            -> origin anchor + precision landing (nested ArUco at 0,0,0)
            -> Nav2 + behaviour tree + mission manager
            -> watchdog (Rust) as an independent process

The ordering is not cosmetic: the watchdog is started FIRST so that if anything
else in this file fails to come up, something is already watching the drone.

Operator-visible contract (Brief 4 / Rule 8.28):
    * the only topics this launch lets a human touch are
        /roxx/mission/start   (SetMissionMode IDLE->RUN)
        /roxx/mission/abort   (SetMissionMode ->ABORT)
    * the GCS is a *viewer*; it has no velocity, goal, map-edit or tag topic
      available to it, by construction, because those topics are not remapped
      into the GCS namespace.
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
    try:
        from ament_index_python.packages import get_packages_with_prefixes
        pkgs = set(get_packages_with_prefixes().keys())
    except Exception:                                     # pragma: no cover
        pkgs = set()

    pkg = FindPackageShare("roxx_bringup")
    use_sim = LaunchConfiguration("use_sim_time")
    actions = []

    def add(package, node, **kw):
        if package in pkgs or not pkgs:
            actions.append(Node(package=package, **kw))

    # ------------------------------------------------------------------ 0. safety
    # The Rust watchdog is an independent process with its own supervisor. It must
    # be alive before anything can command the drone; it subscribes to /roxx/health
    # and to MAVROS HEARTBEAT, and it owns the only path to a hardware stop.
    add("roxx_watchdog_rs", "watchdog",
        name="watchdog",
        parameters=[PathJoinSubstitution([pkg, "config", "watchdog.yaml"]),
                    {"use_sim_time": use_sim}],
        output="screen",
        # SCHED_FIFO 80, core 0 (see pis_cpu_affinity.yaml)
        prefix="taskset -c 0 chrt -f 80")

    # ------------------------------------------------------------------- 1. sensors
    actions.append(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([pkg, "launch", "sensors_only.launch.py"])
            ),
            launch_arguments={"use_sim_time": use_sim}.items(),
        )
    )

    # ------------------------------------------------- 2. state estimation (L1)
    add("roxx_vio", "stereo_vio_node", name="vio",
        parameters=[PathJoinSubstitution([pkg, "config", "vio_oakd_params.yaml"]),
                    {"use_sim_time": use_sim}],
        output="screen", prefix="taskset -c 2")
    add("roxx_lidar_odom", "lidar_odom_node", name="lidar_odom",
        parameters=[{"scan_topic": "/scan", "map_frame": "map",
                     "use_sim_time": use_sim}],
        output="screen")
    add("roxx_state_fusion", "state_fusion_node", name="state_fusion",
        parameters=[PathJoinSubstitution([pkg, "config", "robot_localization_ekf.yaml"]),
                    {"use_sim_time": use_sim}],
        output="screen", prefix="taskset -c 2")
    add("roxx_gtsam_align", "gtsam_pose_graph_node", name="gtsam_align",
        parameters=[PathJoinSubstitution([pkg, "config", "gtsam_params.yaml"]),
                    {"use_sim_time": use_sim}],
        output="screen", prefix="taskset -c 2")

    # ------------------------------------------------------------- 3. mapping (L2)
    add("roxx_cartographer", "corridor_map_filter", name="cartographer_2d",
        parameters=[PathJoinSubstitution([pkg, "config", "roxx_rplidar_2d.lua"]),
                    {"use_sim_time": use_sim}],
        output="screen", prefix="taskset -c 2")
    add("roxx_cartographer", "grid_extractor_node", name="grid_extractor",
        parameters=[PathJoinSubstitution([pkg, "config", "grid_extractor.yaml"]),
                    {"use_sim_time": use_sim}],
        output="screen")
    add("roxx_rtabmap", "vertical_clearance_node", name="vertical_clearance",
        parameters=[PathJoinSubstitution([pkg, "config", "rtabmap_indoor.yaml"]),
                    {"use_sim_time": use_sim}],
        output="screen", prefix="taskset -c 3")

    # ------------------------------------------- 4. survivor detection (L3)
    add("roxx_survivor_detector", "survivor_detector_node", name="survivor_detector",
        parameters=[PathJoinSubstitution([pkg, "config", "survivor_detector.yaml"]),
                    {"use_sim_time": use_sim}],
        output="screen", prefix="taskset -c 1")
    add("roxx_survivor_detector", "survivor_map_reporter", name="survivor_map_reporter",
        parameters=[PathJoinSubstitution([pkg, "config", "survivor_detector.yaml"]),
                    {"use_sim_time": use_sim}],
        output="screen")

    # ------------------------------------------------ 5. exploration (L4)
    add("roxx_frontier_planner", "exploration_node", name="exploration",
        parameters=[PathJoinSubstitution([pkg, "config", "frontier_params.yaml"]),
                    {"use_sim_time": use_sim}],
        output="screen", prefix="taskset -c 3")
    add("roxx_nbv_3d", "nbv_planner_node", name="nbv_planner",
        parameters=[{"rtabmap_topic": "/rtabmap/map",
                     "use_sim_time": use_sim}],
        output="screen", prefix="taskset -c 3")

    # ------------------------------------- 6. origin anchor + landing (L5)
    # The ArUco anchor is started EARLY (it is cheap) but it only *acts* once the
    # marker is seen with enough confidence; until then the map origin is the VIO
    # boot pose and everything is in the odom frame.
    add("roxx_marker_detector", "marker_detector_node", name="marker_detector",
        parameters=[PathJoinSubstitution([pkg, "config", "aruco_origin_params.yaml"]),
                    {"use_sim_time": use_sim}],
        output="screen")
    add("roxx_marker_detector", "aruco_origin_anchor", name="aruco_origin_anchor",
        parameters=[PathJoinSubstitution([pkg, "config", "aruco_origin_params.yaml"]),
                    {"use_sim_time": use_sim}],
        output="screen")
    add("roxx_landing_ctrl", "landing_sm_node", name="landing_ctrl",
        parameters=[PathJoinSubstitution([pkg, "config", "landing_ctrl.yaml"]),
                    {"use_sim_time": use_sim}],
        output="screen", prefix="taskset -c 3 chrt -f 50")

    # ------------------------------------------- 7. Nav2 + mission (L6)
    # Nav2 is brought up last and delayed 5 s: its costmap must not start against
    # an empty /map, or the first plan is a straight line into a wall.
    nav2_launch = PathJoinSubstitution([pkg, "launch", "nav2_indoor.launch.py"])
    if "nav2_bringup" in pkgs or not pkgs:
        actions.append(
            TimerAction(
                period=5.0,
                actions=[
                    IncludeLaunchDescription(
                        PythonLaunchDescriptionSource(nav2_launch),
                        launch_arguments={"use_sim_time": use_sim}.items(),
                    )
                ],
            )
        )

    # mission manager owns the behaviour tree and is the only node allowed to
    # transition mission state on its own.
    add("roxx_mission_manager", "mission_bt_client", name="mission_manager",
        parameters=[PathJoinSubstitution([pkg, "config", "mission_params.yaml"]),
                    {"use_sim_time": use_sim}],
        output="screen", prefix="taskset -c 3")
    add("roxx_mission_manager", "battery_endurance_guard", name="battery_guard",
        parameters=[PathJoinSubstitution([pkg, "config", "mission_params.yaml"]),
                    {"use_sim_time": use_sim}],
        output="screen")

    # ------------------------------------------------------- 8. GCS bridge
    # The GCS is a pure viewer. It is given map, pose, tags and health, and nothing
    # else -- see the module docstring.
    add("roxx_mission_manager", "gcs_bridge", name="gcs_bridge",
        parameters=[{"http_port": 8000,
                     "bind_address": "0.0.0.0",
                     "allowed_topics": [
                         "/roxx/map/grid", "/roxx/map/grid_updates",
                         "/roxx/survivor/tagged", "/roxx/health",
                         "/roxx/mission/state", "/roxx/pose/display",
                         "/oakd/rgb/image_raw/compressed",
                     ],
                     "use_sim_time": use_sim}],
        output="screen")
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("arena", default_value="standard_15x15"),
        OpaqueFunction(function=_launch_setup),
    ])
