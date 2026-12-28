add_library(moveit_utils SHARED
  src/lexical_casts.cpp
  src/message_checks.cpp
  src/rclcpp_utils.cpp)
target_link_libraries(moveit_utils PUBLIC moveit_macros)
ament_target_dependencies(moveit_utils PUBLIC rclcpp moveit_msgs)
