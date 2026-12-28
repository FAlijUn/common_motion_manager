cmake_minimum_required(VERSION 3.22)
project(robot_motion_rviz LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(robot_state_publisher REQUIRED)
find_package(robot_task_manager REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

add_executable(model_preview src/model_preview.cpp)
target_compile_features(model_preview PRIVATE cxx_std_20)
target_link_libraries(model_preview PRIVATE
  robot_task_manager::robot_task_manager robot_state_publisher::robot_state_publisher_node
  rclcpp::rclcpp sensor_msgs::sensor_msgs__rosidl_typesupport_cpp
  geometry_msgs::geometry_msgs__rosidl_typesupport_cpp tf2_ros::tf2_ros)
install(TARGETS model_preview DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch rviz DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(launch_testing_ament_cmake REQUIRED)
  add_launch_test(test/test_preview.py TARGET test_preview TIMEOUT 60)
  add_launch_test(test/test_preview.py TARGET test_preview_hands TIMEOUT 60)
  set_tests_properties(test_preview_hands PROPERTIES ENVIRONMENT "ROS_LOCALHOST_ONLY=1;ROS_DOMAIN_ID=93;PREVIEW_HANDS=1")
  set_tests_properties(test_preview PROPERTIES ENVIRONMENT "ROS_LOCALHOST_ONLY=1;ROS_DOMAIN_ID=92")
endif()
ament_package()
