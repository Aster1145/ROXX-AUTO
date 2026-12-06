"""Sensor bring-up only — no autonomy.

Use this for: bench calibration, corridor clearance checks, bag recording, and as
the first stage of the flight checklist (tools/flight_checklists/preflight_checklist.md
step 4).  If `ros2 topic hz` is not steady here, do not proceed to a mission launch.

Launch order matters: the OAK-D driver must be up before the VIO node, and the
RPLIDAR must be spinning before Cartographer starts, or the first submaps are
built against a stale scan and the map is silently skewed.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def _packages_available():
    """Return the set of installed ROXX packages so a partial build still runs.

    During incremental development (and in CI where only roxx_core is installed)
    the sensor launch must not die because, say, roxx_optflow_tof is missing. Every
    node is therefore gated on its package being present, and the skipped nodes are
    printed loudly.
    """
    try:
        from ament_index_python.packages import get_packages_with_prefixes
        return set(get_packages_with_prefixes().keys())
    except Exception:                       # pragma: no cover - no ROS installed
        return set()


def _launch_setup(context, *args, **kwargs):
    pkgs = _packages_available()
    pkg = FindPackageShare("roxx_bringup")
    use_sim = LaunchConfiguration("use_sim_time")
    camera_device = LaunchConfiguration("camera_device")
    lidar_device = LaunchConfiguration("lidar_device")
    imu_device = LaunchConfiguration("imu_device")

    actions = []
    skipped = []

    def add(package, node, **kw):
        if package in pkgs or not pkgs:
            actions.append(Node(package=package, **kw))
        else:
            skipped.append(f"{package}/{node}")

    # --- OAK-D Lite: RGB + stereo + aligned depth -------------------------
    add(
        "depthai_ros_driver", "camera",
        name="oakd",
        namespace="oakd",
        parameters=[
            PathJoinSubstitution([pkg, "config", "oakd_lite.yaml"]),
            {"use_sim_time": use_sim},
        ],
        output="screen",
    )

    # --- RPLIDAR A1: 360-degree 2D scan -----------------------------------
    add(
        "roxx_rplidar_driver", "rplidar_node",
        name="rplidar",
        parameters=[
            PathJoinSubstitution([pkg, "config", "rplidar_a1.yaml"]),
            {"serial_port": lidar_device, "use_sim_time": use_sim},
        ],
        output="screen",
    )

    # --- OptFlow + ToF: I2C/UART companion link ---------------------------
    add(
        "roxx_optflow_tof", "optflow_tof_node",
        name="optflow_tof",
        parameters=[PathJoinSubstitution([pkg, "config", "optflow_tof.yaml"]),
                    {"use_sim_time": use_sim}],
        output="screen",
    )

    # --- Downward Pi camera (precision landing primary) -------------------
    add(
        "roxx_downward_cam", "picam2_node",
        name="downward_cam",
        parameters=[{"camera_device": camera_device,
                     "width": 640, "height": 480, "fps": 30,
                     "use_sim_time": use_sim}],
        output="screen",
    )

    # --- IMU bridge: ArduCopter EKF3 -> /imu/data -------------------------
    add(
        "roxx_state_fusion", "imu_bridge_node",
        name="imu_bridge",
        parameters=[{"mavros_imu_topic": "/mavros/imu/data_raw",
                     "serial_device": imu_device,
                     "publish_rate_hz": 200.0,
                     "use_sim_time": use_sim}],
        output="screen",
    )

    # --- Static transforms from global_frames.yaml (single source of truth) --
    add(
        "roxx_bringup", "static_frames_publisher",
        name="static_frames",
        parameters=[PathJoinSubstitution([pkg, "config", "global_frames.yaml"])],
        output="screen",
    )

    if skipped:
        from launch.actions import LogInfo
        actions.append(LogInfo(msg=(
            "[roxx_bringup] sensors_only: skipped nodes whose packages are not "
            f"built: {', '.join(skipped)}"
        )))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("camera_device", default_value="/dev/video0"),
        DeclareLaunchArgument("lidar_device", default_value="/dev/ttyUSB0"),
        DeclareLaunchArgument("imu_device", default_value="/dev/ttyAMA0"),
        OpaqueFunction(function=_launch_setup),
    ])
