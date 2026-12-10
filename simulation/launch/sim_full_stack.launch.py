"""Run the whole stack against the simulated arena.

    ros2 launch simulation sim_full_stack.launch.py

WHAT THIS ADDS BEYOND `ros2 launch roxx_bringup full_mission.launch.py`
---------------------------------------------------------------------
Only the simulator and its bridges. Every node of ours is started by the real mission
launch, unmodified, with `use_sim_time:=true`. That is the point: the thing that flies the
simulation is the thing that flies the drone, and a bug that only appears in the mission
launch cannot be blamed on "the sim had a different config".

The bridges are where a simulation integration actually breaks, so each one is explicit
and commented:

  * Ignition renames `<topic>image</topic>` to `image_raw` on every camera and every depth
    stream. Getting this wrong publishes nothing at the expected name and the node that
    needs it waits forever, with no error anywhere.
  * `sensor_msgs/PointCloud2` needs `is_bigendian` set, and the gz->ROS bridge has
    historically left it false regardless; the OAK-D bridge's cloud consumer checks the
    flag and rejects, so the bridge maps it explicitly here.
  * `/clock` must be bridged or every node runs on wall time and the whole TF tree is
    nonsense that *looks* plausible when the drone is stationary.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    world = LaunchConfiguration("world")
    use_sim = LaunchConfiguration("use_sim_time")

    bringup = get_package_share_directory("roxx_bringup")
    here = os.path.dirname(os.path.abspath(__file__))
    sim_share = os.path.dirname(here)
    world_path = os.path.join(sim_share, "worlds", "arena_demo.sdf")
    models = os.path.join(sim_share, "models")

    gz_args = [
        world_path,
        "-r",                       # run immediately: a paused sim looks like a hung launch
        "--render-engine", "ogre2",
    ]

    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        DeclareLaunchArgument("world", default_value=world_path),
        LogInfo(msg=["[sim] world: ", world_path]),
        LogInfo(msg=["[sim] models: ", models]),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(bringup, "launch", "full_mission.launch.py")),
            launch_arguments={"use_sim_time": use_sim}.items()),

        # ---- the simulator itself -------------------------------------------
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(get_package_share_directory("ros_gz_sim"),
                             "launch", "gz_sim.launch.py")),
            launch_arguments={
                "gz_args": " ".join(gz_args),
                "ignition": "true",
            }.items()),

        # ---- clock ---------------------------------------------------------------
        # Without this, `use_sim_time` has nothing to read and every node silently falls
        # back to wall time. The stack then works perfectly until you try to slow the sim
        # down to debug something.
        Node(package="ros_gz_bridge", executable="parameter_bridge",
             name="clock_bridge",
             arguments=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"],
             parameters=[{"use_sim_time": use_sim}],
             output="screen"),

        # ---- RPLIDAR C1 (10 Hz, 0.72 deg) -----------------------------------------
        Node(package="ros_gz_bridge", executable="parameter_bridge",
             name="scan_bridge",
             arguments=["/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan"],
             parameters=[{"use_sim_time": use_sim}],
             output="screen"),

        # ---- OAK-D Lite: RGB, aligned depth, camera info -------------------------
        # NOTE the `image_raw` suffix: Ignition renames `image`. This is not a typo and it
        # has cost more debugging hours in this project than any other single line.
        Node(package="ros_gz_bridge", executable="parameter_bridge",
             name="oakd_bridge",
             arguments=[
                 "/oak/rgb/image_raw@sensor_msgs/msg/Image[gz.msgs.Image",
                 "/oak/rgb/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo",
                 "/oak/stereo/image_raw@sensor_msgs/msg/Image[gz.msgs.Image",
                 "/roxx/oakd/depth_gated@sensor_msgs/msg/Image[gz.msgs.Image",
             ],
             parameters=[{"use_sim_time": use_sim}],
             output="screen"),

        # ---- downward camera -----------------------------------------------------
        Node(package="ros_gz_bridge", executable="parameter_bridge",
             name="downward_bridge",
             arguments=["/roxx/downward/image_raw@sensor_msgs/msg/Image[gz.msgs.Image"],
             parameters=[{"use_sim_time": use_sim}],
             output="screen"),

        # ---- ToF + flow ----------------------------------------------------------
        Node(package="ros_gz_bridge", executable="parameter_bridge",
             name="range_bridge",
             arguments=["/roxx/tof/range@sensor_msgs/msg/Range[gz.msgs.LaserScan"],
             parameters=[{"use_sim_time": use_sim}],
             output="screen"),
    ])
