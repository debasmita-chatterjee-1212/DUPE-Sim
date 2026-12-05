cmake_minimum_required(VERSION 3.8)
project(dupe_sim_platform)

find_package(ament_cmake REQUIRED)

install(PROGRAMS
  scripts/dupe_sim.py
  scripts/mission.py
  scripts/report.py
  scripts/replay.py
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY missions rviz config DESTINATION share/${PROJECT_NAME})

ament_package()
