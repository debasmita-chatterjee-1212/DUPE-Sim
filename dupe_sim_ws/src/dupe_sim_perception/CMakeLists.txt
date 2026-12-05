cmake_minimum_required(VERSION 3.8)
project(dupe_sim_perception)

find_package(ament_cmake REQUIRED)

install(PROGRAMS
  scripts/elevation_mapper.py
  scripts/object_tracker.py
  scripts/conformal.py
  DESTINATION lib/${PROJECT_NAME})

ament_package()
