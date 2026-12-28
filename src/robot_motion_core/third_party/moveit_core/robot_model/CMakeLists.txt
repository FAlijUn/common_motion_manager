add_library(moveit_robot_model SHARED
  src/aabb.cpp
  src/fixed_joint_model.cpp
  src/floating_joint_model.cpp
  src/joint_model.cpp
  src/joint_model_group.cpp
  src/link_model.cpp
  src/planar_joint_model.cpp
  src/prismatic_joint_model.cpp
  src/revolute_joint_model.cpp
  src/robot_model.cpp)
target_link_libraries(moveit_robot_model PUBLIC moveit_exceptions moveit_kinematics_base Eigen3::Eigen)
ament_target_dependencies(moveit_robot_model PUBLIC ${model_dependencies})
