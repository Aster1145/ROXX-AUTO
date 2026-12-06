cmake_minimum_required(VERSION 3.16)
project(roxx_optflow_tof CXX)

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

add_executable(roxx_optflow_tof_node src/optflow_tof_node.cpp)
ament_target_dependencies(roxx_optflow_tof_node
  rclcpp sensor_msgs geometry_msgs std_msgs)

install(TARGETS roxx_optflow_tof_node
  RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  add_executable(test_altitude_estimator test/test_altitude_estimator.cpp)
  add_test(NAME altitude_estimator COMMAND test_altitude_estimator)
endif()

ament_package()
