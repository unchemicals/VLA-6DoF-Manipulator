cmake_minimum_required(VERSION 3.8)
project(manipulator_gazebo)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY worlds config launch
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS scripts/scene_reset_node.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
