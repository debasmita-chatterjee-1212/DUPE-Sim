cmake_minimum_required(VERSION 3.8)
project(dupe_sim_evaluation)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

add_executable(gt_logger src/gt_logger.cpp)
ament_target_dependencies(gt_logger rclcpp nav_msgs geometry_msgs)

add_executable(topic_rate src/topic_rate.cpp)
ament_target_dependencies(topic_rate rclcpp)

install(TARGETS gt_logger topic_rate DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS
  scripts/summarize_run.py
  scripts/compare_runs.py
  scripts/calibrate_slip.py
  scripts/calibrate_lateral.py
  scripts/check_height_mapping.py
  scripts/agents_check.py
  scripts/terrain_timeline.py
  scripts/lidar_ground_check.py
  scripts/lidar_weather_summary.py
  scripts/emap_eval.py
  scripts/wio_check.py
  scripts/wio_diag.py
  scripts/track_eval.py
  scripts/nav_eval.py
  scripts/bench_run.py
  scripts/bench_summary.py
  scripts/contact_check.py
  scripts/footprint.py
  scripts/pred_eval.py
  scripts/calib_tracker.py
  scripts/bench_analysis.py
  scripts/disruption.py
  scripts/path_eval.py
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY benchmarks DESTINATION share/${PROJECT_NAME})

ament_package()
