add_library(moveit_kinematics_base SHARED src/kinematics_base.cpp)
include(GenerateExportHeader)
generate_export_header(moveit_kinematics_base)
target_include_directories(moveit_kinematics_base
  PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_BINARY_DIR}>
  # supportsGroup() reads JointModelGroup::isChain() from the model header.
  PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../robot_model/include)
target_link_libraries(moveit_kinematics_base PUBLIC moveit_macros PRIVATE Eigen3::Eigen)
ament_target_dependencies(moveit_kinematics_base PUBLIC
  geometry_msgs moveit_msgs rclcpp eigen_stl_containers geometric_shapes random_numbers srdfdom)
install(FILES ${CMAKE_CURRENT_BINARY_DIR}/moveit_kinematics_base_export.h DESTINATION include/${PROJECT_NAME})
