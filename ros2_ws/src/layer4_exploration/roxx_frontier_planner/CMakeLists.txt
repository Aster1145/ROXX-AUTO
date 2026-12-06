cmake_minimum_required(VERSION 3.16)
project(roxx_frontier_planner CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -O2)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)

add_library(fuel_tour STATIC src/fuel_tsp_tour.cpp)
target_include_directories(fuel_tour PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)

add_executable(roxx_frontier_planner_node src/frontier_planner_node.cpp)
target_link_libraries(roxx_frontier_planner_node fuel_tour)
ament_target_dependencies(roxx_frontier_planner_node
  rclcpp nav_msgs geometry_msgs std_msgs)

install(TARGETS roxx_frontier_planner_node
  RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  add_executable(test_fuel_tsp_tour test/test_fuel_tsp_tour.cpp)
  target_link_libraries(test_fuel_tsp_tour fuel_tour)
  add_test(NAME fuel_tsp_tour COMMAND test_fuel_tsp_tour)
endif()

ament_package()
