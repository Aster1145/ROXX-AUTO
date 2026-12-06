cmake_minimum_required(VERSION 3.16)
project(roxx_nbv_3d CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -O2)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(roxx_interfaces REQUIRED)

add_executable(roxx_nbv_node src/nbv_node.cpp)
target_include_directories(roxx_nbv_node PRIVATE include)
ament_target_dependencies(roxx_nbv_node
  rclcpp geometry_msgs std_msgs roxx_interfaces)

install(TARGETS roxx_nbv_node
  RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  add_executable(test_observation_value test/test_observation_value.cpp)
  target_include_directories(test_observation_value PRIVATE include)
  add_test(NAME observation_value COMMAND test_observation_value)
endif()

ament_package()
