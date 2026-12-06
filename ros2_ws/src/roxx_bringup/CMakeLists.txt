cmake_minimum_required(VERSION 3.16)
project(roxx_bringup)

find_package(ament_cmake REQUIRED)

# Launch files, config, and the two Python tools that ship in this package.
install(DIRECTORY launch config
        DESTINATION share/${PROJECT_NAME})

# gcs_bridge is inside the *scored* loop: Phase 4D awards 50 all-or-nothing marks for the
# grid and the survivor tags appearing on the GCS. It is a script rather than a library
# because it must run with no build step on the flight image, and because the pytest suite
# imports it by path to prove it works with no ROS at all.
install(PROGRAMS scripts/gcs_bridge.py
        DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS launch/static_frames_publisher.py
        DESTINATION lib/${PROJECT_NAME})

# so that `ros2 run roxx_bringup gcs_bridge` resolves with no wrapper
install(DIRECTORY scripts/
        DESTINATION lib/${PROJECT_NAME}
        USE_SOURCE_PERMISSIONS
        FILES_MATCHING PATTERN "gcs_*")

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  # 1. the GCS page + JSON + grid-reference agreement with roxx_core
  ament_add_pytest_test(test_gcs_bridge test/test_gcs_bridge.py
                        APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR})
  # 2. the launch files must at least import (a syntax error in a launch file is a
  #    mission that never starts, and it is invisible until launch time)
  ament_add_pytest_test(test_launch_imports test/test_launch_imports.py
                        APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR})
endif()

ament_package()
