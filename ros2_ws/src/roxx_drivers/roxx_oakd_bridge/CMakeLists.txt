cmake_minimum_required(VERSION 3.16)
project(roxx_oakd_bridge CXX)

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
find_package(std_msgs REQUIRED)

add_executable(roxx_oakd_bridge_node src/oakd_bridge_node.cpp)
target_include_directories(roxx_oakd_bridge_node PRIVATE include)
ament_target_dependencies(roxx_oakd_bridge_node
  rclcpp sensor_msgs std_msgs)

install(TARGETS roxx_oakd_bridge_node
  RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  add_executable(test_stereo_depth test/test_stereo_depth.cpp)
  target_include_directories(test_stereo_depth PRIVATE include)
  add_test(NAME stereo_depth COMMAND test_stereo_depth)
endif()

ament_package()
