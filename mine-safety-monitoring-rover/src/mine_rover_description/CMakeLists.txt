cmake_minimum_required(VERSION 3.8)
project(mine_rover_description)

find_package(ament_cmake REQUIRED)

install(DIRECTORY urdf launch config worlds maps
  DESTINATION share/${PROJECT_NAME})

install(PROGRAMS
  scripts/mine_env_sim.py
  scripts/safety_filter.py
  scripts/auto_explore.py
  scripts/target_detector.py
  scripts/target_follower.py
  DESTINATION lib/${PROJECT_NAME})

ament_package()
