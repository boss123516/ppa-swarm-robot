cmake_minimum_required(VERSION 3.8)
project(robot_grid_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "action/Reach.action"
  "action/Pick.action"
  "action/Place.action"
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
