cmake_minimum_required(VERSION 3.16)
project(robot_task_msg)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)

find_package(builtin_interfaces REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(shape_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "action/ExecuteTask.action"
  "msg/TeleopInputTarget.msg"
  "msg/TeleopInput.msg"
  "msg/CartesianTarget.msg"
  "msg/CartesianCommand.msg"
  "msg/CartesianChunkPoint.msg"
  "msg/CartesianChunk.msg"
  "srv/AddCollisionObject.srv"
  DEPENDENCIES builtin_interfaces std_msgs geometry_msgs shape_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
