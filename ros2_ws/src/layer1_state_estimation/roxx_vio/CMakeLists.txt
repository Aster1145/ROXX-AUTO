cmake_minimum_required(VERSION 3.16)
project(roxx_vio CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
  add_compile_options(-O3)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

# ---- the header-only prediction library ------------------------------------
add_library(imu_feature_prediction INTERFACE)
target_include_directories(imu_feature_prediction INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

# ---- the node --------------------------------------------------------------
add_executable(stereo_vio_node src/stereo_vio_node.cpp)
target_link_libraries(stereo_vio_node imu_feature_prediction)
ament_target_dependencies(stereo_vio_node
  rclcpp geometry_msgs nav_msgs sensor_msgs std_msgs tf2_ros tf2_geometry_msgs)

install(TARGETS stereo_vio_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

# ---- unit tests (no ROS needed) -------------------------------------------
find_package(ament_cmake_gtest QUIET)
if(ament_cmake_gtest_FOUND)
  ament_add_gtest(test_imu_prediction test/test_imu_prediction.cpp)
  target_link_libraries(test_imu_prediction imu_feature_prediction)
endif()

ament_package()
