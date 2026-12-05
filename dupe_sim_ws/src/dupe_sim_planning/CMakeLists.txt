cmake_minimum_required(VERSION 3.8)
project(dupe_sim_planning)

find_package(ament_cmake REQUIRED)

install(PROGRAMS
  scripts/mppi_planner.py
  DESTINATION lib/${PROJECT_NAME})

ament_package()
