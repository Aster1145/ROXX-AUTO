cmake_minimum_required(VERSION 3.16)
project(roxx_gtsam_align CXX)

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
find_package(tf2_ros REQUIRED)
find_package(roxx_interfaces REQUIRED)

add_executable(roxx_gtsam_align_node src/gtsam_align_node.cpp)
target_include_directories(roxx_gtsam_align_node PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
ament_target_dependencies(roxx_gtsam_align_node
  rclcpp geometry_msgs std_msgs tf2_ros roxx_interfaces)

install(TARGETS roxx_gtsam_align_node
  RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  add_executable(test_anchor_estimator test/test_anchor_estimator.cpp)
  target_include_directories(test_anchor_estimator PRIVATE
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
  add_test(NAME anchor_estimator COMMAND test_anchor_estimator)
endif()

ament_package()
