cmake_minimum_required(VERSION 3.16)
project(roxx_downward_cam)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)

# The quality gate is a plain C++ library with no ROS in it. That is what makes the
# interesting cases testable: a blurred checkerboard, a clipped white pad and a covered
# lens are all easier to synthesise than to photograph, and none of them need a graph.
add_library(image_quality src/quality.cpp)
target_include_directories(image_quality PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

add_executable(roxx_downward_cam_node src/downward_cam_node.cpp)
target_link_libraries(roxx_downward_cam_node image_quality)
ament_target_dependencies(roxx_downward_cam_node rclcpp sensor_msgs std_msgs)

install(TARGETS roxx_downward_cam_node image_quality
        EXPORT export_${PROJECT_NAME}
        RUNTIME DESTINATION lib/${PROJECT_NAME}
        ARCHIVE DESTINATION lib
        LIBRARY DESTINATION lib
        INCLUDES DESTINATION include)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/v4l2_capture.py DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  # Plain g++, no gtest: the suite is a self-contained main() so that
  # tools/run_all_tests.sh can build the same file on a machine with no ROS and no gtest.
  # One test binary, two build systems, zero drift between them.
  add_executable(test_image_quality test/test_image_quality.cpp src/quality.cpp)
  target_include_directories(test_image_quality PRIVATE include)
  add_test(NAME test_image_quality COMMAND test_image_quality)

  # The YUYV converter: a camera is not required, and the interesting failure (U and V
  # swapped) produces an image that looks fine.
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_v4l2_capture test/test_v4l2_capture.py)
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_package()
