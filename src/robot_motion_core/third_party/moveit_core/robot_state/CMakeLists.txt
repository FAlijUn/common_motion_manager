add_library(moveit_robot_state SHARED
  src/attached_body.cpp
  src/cartesian_interpolator.cpp
  src/conversions.cpp
  src/robot_state.cpp)
target_link_libraries(moveit_robot_state PUBLIC moveit_robot_model moveit_transforms)
ament_target_dependencies(moveit_robot_state PUBLIC
  tf2_eigen tf2_geometry_msgs sensor_msgs std_msgs trajectory_msgs visualization_msgs)
