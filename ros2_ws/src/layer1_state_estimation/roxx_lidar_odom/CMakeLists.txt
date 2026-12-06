cmake_minimum_required(VERSION 3.16)
project(roxx_lidar_odom CXX)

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

# --- the ROS-free core, as a plain library ---------------------------------
# Keeping the matcher out of the node means it can be tested with a bare g++ on a
# laptop (see test/test_scan_matcher.cpp) instead of requiring a full ROS install to
# answer "is the scan matcher correct". A test that needs a 4 GB ROS image is a test
# that does not get run the night before the mission.
add_library(scan_matcher_core STATIC src/scan_matcher.cpp)
target_include_directories(scan_matcher_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

# Shared twin for anything that wants to link it dynamically (the GTSAM node does).
add_library(scan_matcher SHARED src/scan_matcher.cpp)
target_include_directories(scan_matcher PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

add_executable(roxx_lidar_odom_node src/lidar_odom_node.cpp)
target_link_libraries(roxx_lidar_odom_node scan_matcher_core)
ament_target_dependencies(roxx_lidar_odom_node
  rclcpp sensor_msgs geometry_msgs std_msgs tf2_ros)

install(TARGETS roxx_lidar_odom_node scan_matcher
  RUNTIME DESTINATION lib/${PROJECT_NAME}
  LIBRARY DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  # The standalone matcher test, wired into colcon as well so CI catches a regression
  # even if nobody runs the g++ one-liner.
  add_executable(test_scan_matcher test/test_scan_matcher.cpp)
  target_link_libraries(test_scan_matcher scan_matcher_core)
  add_test(NAME scan_matcher COMMAND test_scan_matcher)
endif()

ament_export_include_directories(include)
ament_export_libraries(scan_matcher)
ament_package()
