cmake_minimum_required(VERSION 3.16)
project(dupe_sim_terrain)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)

# Gazebo Harmonic as shipped with ROS 2 Jazzy (vendor packages), with a fallback for a
# system-wide Gazebo install.
find_package(gz_sim_vendor QUIET)
find_package(gz_plugin_vendor QUIET)
find_package(gz-sim QUIET)
if(NOT gz-sim_FOUND)
  find_package(gz-sim8 REQUIRED)
endif()
find_package(gz-plugin QUIET)
if(NOT gz-plugin_FOUND)
  find_package(gz-plugin2 REQUIRED COMPONENTS register)
endif()

if(TARGET gz-sim::core)
  set(GZ_SIM_TARGET gz-sim::core)
elseif(TARGET gz-sim8::core)
  set(GZ_SIM_TARGET gz-sim8::core)
else()
  set(GZ_SIM_TARGET gz-sim8::gz-sim8)
endif()
if(TARGET gz-plugin::register)
  set(GZ_PLUGIN_TARGET gz-plugin::register)
else()
  set(GZ_PLUGIN_TARGET gz-plugin2::register)
endif()
# gz-transport / gz-msgs (overlay markers) normally come with gz-sim; link them explicitly
# when their targets are visible.
find_package(gz_transport_vendor QUIET)
find_package(gz-transport QUIET)
if(NOT gz-transport_FOUND)
  find_package(gz-transport13 QUIET)
endif()
set(GZ_EXTRA_TARGETS "")
foreach(t gz-transport::core gz-transport13::core gz-transport13::gz-transport13)
  if(TARGET ${t})
    list(APPEND GZ_EXTRA_TARGETS ${t})
    break()
  endif()
endforeach()
message(STATUS "dupe_sim_terrain: linking ${GZ_SIM_TARGET} ${GZ_PLUGIN_TARGET} ${GZ_EXTRA_TARGETS}")

add_library(dupe_sim_terrain_dynamics SHARED src/TerrainDynamics.cc)
target_link_libraries(dupe_sim_terrain_dynamics ${GZ_SIM_TARGET} ${GZ_PLUGIN_TARGET} ${GZ_EXTRA_TARGETS})

install(TARGETS dupe_sim_terrain_dynamics
  LIBRARY DESTINATION lib/${PROJECT_NAME})

ament_package()
