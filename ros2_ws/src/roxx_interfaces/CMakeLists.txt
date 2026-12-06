cmake_minimum_required(VERSION 3.16)
project(roxx_interfaces)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  # --- messages -------------------------------------------------------------
  "msg/SurvivorDetection.msg"
  "msg/SurvivorWorldXY.msg"
  "msg/FrontierTarget.msg"
  "msg/LandingTargetPose.msg"
  "msg/HealthTelemetry.msg"
  # --- services -------------------------------------------------------------
  "srv/SetMissionMode.srv"
  "srv/SetOriginAnchor.srv"
  "srv/TriggerReturnHome.srv"
  # --- actions --------------------------------------------------------------
  "action/ExploreArea.action"
  "action/PrecisionLand.action"
  DEPENDENCIES std_msgs geometry_msgs builtin_interfaces
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
