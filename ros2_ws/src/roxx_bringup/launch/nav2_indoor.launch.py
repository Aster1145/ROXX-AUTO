"""Nav2 for the 1 m corridor maze, with the ROXX costmap and trees.

    ros2 launch roxx_bringup nav2_indoor.launch.py [use_sim_time:=true]

This is a thin, explicit composition rather than an `IncludeLaunchDescription` of
`nav2_bringup/bringup_launch.py`. The stock bringup starts AMCL, a map server, and a
planner/controller pair configured for a ground robot; AMCL is actively harmful here
(it publishes a competing map->odom against roxx_gtsam_align) and the map server would
race our grid extractor for the same topic.

Every server is listed by hand, with the plugins that nav2_params.yaml declares. If a
plugin is added to the params and not to this file, or vice versa, Nav2 fails at load
time with "plugin not found" -- which is loud and immediate, unlike the alternative of
a server quietly running with half its plugins.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    use_sim = LaunchConfiguration("use_sim_time")
    params = os.path.join(
        get_package_share_directory("roxx_nav2_config"), "config", "nav2_params.yaml")
    trees = os.path.join(
        get_package_share_directory("roxx_nav2_config"), "behavior_trees")

    common = [params, {"use_sim_time": use_sim}]

    def node(pkg, exe, name, extra=None):
        return Node(
            package=pkg, executable=exe, name=name,
            parameters=common + ([extra] if extra else []),
            output="screen")

    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        LogInfo(msg=["[nav2_indoor] params: ", params]),

        # The behaviour-tree navigator, pointed at our mission tree rather than Nav2's
        # default. `navigate_to_pose.xml` is the tree every frontier goal runs through.
        Node(
            package="nav2_bt_navigator", executable="bt_navigator",
            name="bt_navigator",
            parameters=common + [{
                "default_nav_to_pose_bt_xml":
                    os.path.join(trees, "navigate_to_pose.xml"),
                "default_nav_through_poses_bt_xml":
                    os.path.join(trees, "navigate_to_pose.xml"),
            }],
            output="screen"),

        node("nav2_controller", "controller_server", "controller_server"),
        node("nav2_planner", "planner_server", "planner_server"),
        node("nav2_smoother", "smoother_server", "smoother_server"),
        node("nav2_behaviors", "behavior_server", "behavior_server"),
        node("nav2_velocity_smoother", "velocity_smoother", "velocity_smoother"),
        node("nav2_waypoint_follower", "waypoint_follower", "waypoint_follower"),

        # Lifecycle manager, one for all of them. Without it none of the above leaves
        # the "unconfigured" state and every action server refuses goals.
        Node(
            package="nav2_lifecycle_manager", executable="lifecycle_manager",
            name="lifecycle_manager_navigation",
            parameters=[{
                "use_sim_time": use_sim,
                "autostart": True,
                "node_names": [
                    "controller_server", "planner_server", "smoother_server",
                    "behavior_server", "velocity_smoother", "waypoint_follower",
                    "bt_navigator",
                ],
                "bond_timeout": 10.0,
            }],
            output="screen"),
    ])
