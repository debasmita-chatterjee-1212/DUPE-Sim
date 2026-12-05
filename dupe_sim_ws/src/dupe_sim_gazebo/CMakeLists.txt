cmake_minimum_required(VERSION 3.8)
project(dupe_sim_gazebo)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch config scenarios DESTINATION share/${PROJECT_NAME})
install(PROGRAMS
  scripts/scenario_driver.py
  scripts/make_terrain_world.py
  scripts/make_ramp_world.py
  scripts/gen_heightmap.py
  scripts/terrain_model.py
  scripts/lidar_weather.py
  DESTINATION lib/${PROJECT_NAME})

ament_package()
