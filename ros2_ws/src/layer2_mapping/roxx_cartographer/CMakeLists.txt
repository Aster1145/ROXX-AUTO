cmake_minimum_required(VERSION 3.16)
project(roxx_cartographer CXX)
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -O3)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)

# The scoring grid maths comes from roxx_core (header-only for C++ use).
set(ROXX_CORE_INCLUDE "${CMAKE_CURRENT_SOURCE_DIR}/../../../../roxx_core")

add_executable(corridor_map_filter src/corridor_map_filter.cpp)
ament_target_dependencies(corridor_map_filter rclcpp nav_msgs)

add_executable(grid_extractor_node src/grid_extractor_node.cpp)
target_include_directories(grid_extractor_node PRIVATE ${ROXX_CORE_INCLUDE})
ament_target_dependencies(grid_extractor_node
  rclcpp nav_msgs sensor_msgs geometry_msgs std_msgs visualization_msgs)

install(TARGETS corridor_map_filter grid_extractor_node
        DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

ament_package()
