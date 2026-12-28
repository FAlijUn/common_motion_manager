add_library(moveit_transforms SHARED src/transforms.cpp)
target_link_libraries(moveit_transforms PUBLIC moveit_macros Eigen3::Eigen PRIVATE Boost::headers)
ament_target_dependencies(moveit_transforms PUBLIC geometry_msgs geometric_shapes rclcpp tf2_eigen)
