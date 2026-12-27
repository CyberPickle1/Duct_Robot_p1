cmake_minimum_required(VERSION 3.8)
project(duct_robot_description)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY meshes models rviz urdf worlds
  DESTINATION share/${PROJECT_NAME}
  PATTERN ".gitkeep" EXCLUDE
)

ament_package()
