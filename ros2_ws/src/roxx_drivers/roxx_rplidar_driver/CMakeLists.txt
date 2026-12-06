cmake_minimum_required(VERSION 3.16)
project(roxx_rplidar_driver CXX)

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
find_package(diagnostic_msgs REQUIRED)
find_package(std_msgs REQUIRED)

add_executable(roxx_rplidar_node src/rplidar_node.cpp)
ament_target_dependencies(roxx_rplidar_node
  rclcpp sensor_msgs diagnostic_msgs std_msgs)
target_link_libraries(roxx_rplidar_node pthread)

install(TARGETS roxx_rplidar_node
  RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  add_executable(test_scan_filter test/test_scan_filter.cpp)
  add_test(NAME scan_filter COMMAND test_scan_filter)

  add_executable(test_normalize_scan test/test_normalize_scan.cpp)
  add_test(NAME normalize_scan COMMAND test_normalize_scan)
endif()

ament_package()
