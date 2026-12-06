"""Sensors + state estimation + mapping, with manual teleop.

This is the "map the arena by hand" mode: fly the maze with the safety pilot,
watch Cartographer and the 1 m reference grid build up live, then save the grid.
It exists so that:

1. the mapping quality can be validated against a known-good manual flight before
   autonomy is trusted (docs/validation_plans.md V-04);
2. the grid extractor can be tuned on real scans without burning a mission slot;
3. the design-review demo can show the 1 m grid appearing in real time.

Mapping and state estimation only -- no exploration, no Nav2, no mission manager,
so nothing can command the drone except the pilot.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def _launch_setup(context, *args, **kwargs):
    try:
        from ament_index_python.packages import get_packages_with_prefixes
        pkgs = set(get_packages_with_prefixes().keys())
    except Exception:                                # pragma: no cover
        pkgs = set()

    pkg = FindPackageShare("roxx_bringup")
    use_sim = LaunchConfiguration("use_sim_time")
    actions = []

    # 1. sensors first -----------------------------------------------------
    actions.append(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([pkg, "launch", "sensors_only.launch.py"])
            ),
            launch_arguments={"use_sim_time": use_sim}.items(),
        )
    )

    def add(package, node, **kw):
        if package in pkgs or not pkgs:
            actions.append(Node(package=package, **kw))

    # 2. state estimation --------------------------------------------------
    add("roxx_vio", "stereo_vio_node", name="vio",
        parameters=[PathJoinSubstitution([pkg, "config", "vio_oakd_params.yaml"]),
                    {"use_sim_time": use_sim}], output="screen")
    add("roxx_lidar_odom", "lidar_odom_node", name="lidar_odom",
        parameters=[{"scan_topic": "/scan", "map_frame": "map"},
                    {"use_sim_time": use_sim}], output="screen")
    add("roxx_state_fusion", "state_fusion_node", name="state_fusion",
        parameters=[PathJoinSubstitution([pkg, "config", "robot_localization_ekf.yaml"]),
                    {"use_sim_time": use_sim}], output="screen")
    add("roxx_gtsam_align", "gtsam_pose_graph_node", name="gtsam_align",
        parameters=[PathJoinSubstitution([pkg, "config", "gtsam_params.yaml"]),
                    {"use_sim_time": use_sim}], output="screen")

    # 3. mapping -----------------------------------------------------------
    add("roxx_cartographer", "corridor_map_filter", name="cartographer_2d",
        parameters=[PathJoinSubstitution([pkg, "config", "roxx_rplidar_2d.lua"]),
                    {"use_sim_time": use_sim}], output="screen")
    # 1 m reference grid extractor: publishes /roxx/map/grid for the GCS and for
    # the scoring pipeline.  This is the node that earns the 220-point criterion.
    add("roxx_cartographer", "grid_extractor_node", name="grid_extractor",
        parameters=[PathJoinSubstitution([pkg, "config", "grid_extractor.yaml"]),
                    {"use_sim_time": use_sim}], output="screen")

    # 4. optional teleop for the safety pilot -----------------------------
    add("roxx_bringup", "teleop_guard_node", name="teleop_guard",
        parameters=[{"require_mode": "TELEOP",
                     "max_speed_mps": 0.5,
                     "geofence_radius_m": 11.0,
                     "use_sim_time": use_sim}], output="screen")
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        OpaqueFunction(function=_launch_setup),
    ])
