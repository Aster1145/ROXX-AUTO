cmake_minimum_required(VERSION 3.16)
project(roxx_nav2_config)

find_package(ament_cmake REQUIRED)

# Configuration-only package: no libraries, no executables. It exists as a package so
# that (a) nav2_indoor.launch.py can resolve the params and trees through
# get_package_share_directory instead of a path relative to the source tree, and (b)
# the parameter file ends up in the install space, where Nav2 and tools/check_wiring.py
# both look for it.
install(DIRECTORY config behavior_trees
        DESTINATION share/${PROJECT_NAME})

ament_package()
