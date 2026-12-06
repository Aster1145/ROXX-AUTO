cmake_minimum_required(VERSION 3.16)
project(roxx_landing_ctrl CXX)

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
find_package(std_srvs REQUIRED)
find_package(roxx_interfaces REQUIRED)

# Header-only profile, exposed as an interface library so the test and the node share
# exactly one copy of the numbers.
add_library(landing_profile INTERFACE)
target_include_directories(landing_profile INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)

add_executable(roxx_landing_ctrl_node src/landing_controller_node.cpp)
target_link_libraries(roxx_landing_ctrl_node landing_profile)
ament_target_dependencies(roxx_landing_ctrl_node
  rclcpp geometry_msgs std_msgs std_srvs roxx_interfaces)

install(TARGETS roxx_landing_ctrl_node
  RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  add_executable(test_landing_profile test/test_landing_profile.cpp)
  target_link_libraries(test_landing_profile landing_profile)
  add_test(NAME landing_profile COMMAND test_landing_profile)
endif()

ament_package()
