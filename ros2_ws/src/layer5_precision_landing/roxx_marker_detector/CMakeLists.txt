cmake_minimum_required(VERSION 3.16)
project(roxx_marker_detector CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -O2)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(roxx_interfaces REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc calib3d aruco)

add_library(marker_pose INTERFACE)
target_include_directories(marker_pose INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)

add_executable(roxx_marker_detector_node src/marker_detector_node.cpp)
target_link_libraries(roxx_marker_detector_node marker_pose ${OpenCV_LIBS})
ament_target_dependencies(roxx_marker_detector_node
  rclcpp sensor_msgs geometry_msgs std_msgs tf2_ros roxx_interfaces)

# The origin anchor lives beside the detector because it consumes the same observations.
# It is a separate executable so a crash in the anchor cannot take the detector with it
# during the run that matters.
add_executable(aruco_origin_anchor src/aruco_origin_anchor.cpp)
target_link_libraries(aruco_origin_anchor marker_pose)
ament_target_dependencies(aruco_origin_anchor
  rclcpp geometry_msgs std_msgs tf2_ros roxx_interfaces)

install(TARGETS roxx_marker_detector_node aruco_origin_anchor
  RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config markers DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  add_executable(test_marker_pose test/test_marker_pose.cpp)
  target_link_libraries(test_marker_pose marker_pose)
  add_test(NAME marker_pose COMMAND test_marker_pose)
endif()

ament_package()
