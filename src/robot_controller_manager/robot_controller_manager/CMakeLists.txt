cmake_minimum_required(VERSION 3.22)
project(robot_controller_manager LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(controller_interface REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(realtime_tools REQUIRED)
find_package(robot_common REQUIRED)
find_package(robot_config REQUIRED)
find_package(robot_model_interface REQUIRED)
find_package(robot_motion_hardware REQUIRED)
find_package(Threads REQUIRED)

add_library(${PROJECT_NAME} SHARED
  src/robot_controller_manager.cpp
  src/motion_target_buffer.cpp
  src/robot_state_buffer.cpp)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_20)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(${PROJECT_NAME}
  PUBLIC controller_interface::controller_interface hardware_interface::hardware_interface pluginlib::pluginlib
    rclcpp::rclcpp robot_common::robot_common robot_config::robot_config
    robot_model_interface::robot_model_interface
  PRIVATE ${lifecycle_msgs_TARGETS} realtime_tools::realtime_tools robot_motion_hardware::robot_motion_hardware
    Threads::Threads)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(robot_meta_task REQUIRED)
  find_package(robot_mujoco_interfaces REQUIRED)
  find_package(std_srvs REQUIRED)
  ament_add_gtest(test_robot_controller_manager test/test_robot_controller_manager.cpp test/test_control_loop.cpp)
  set_tests_properties(test_robot_controller_manager PROPERTIES ENVIRONMENT "ROS_LOCALHOST_ONLY=1;ROS_DOMAIN_ID=96")
  ament_add_gtest(test_home_simulation test/test_home.cpp)
  set_tests_properties(test_home_simulation PROPERTIES ENVIRONMENT "ROS_LOCALHOST_ONLY=1;ROS_DOMAIN_ID=95")
  target_link_libraries(test_home_simulation ${PROJECT_NAME} robot_meta_task::robot_meta_task
    robot_mujoco_interfaces::robot_mujoco_interfaces__rosidl_typesupport_cpp std_srvs::std_srvs__rosidl_typesupport_cpp)
  target_link_libraries(test_robot_controller_manager ${PROJECT_NAME}
    robot_meta_task::robot_meta_task robot_motion_hardware::joint_command std_srvs::std_srvs__rosidl_typesupport_cpp)
endif()

install(DIRECTORY include/ DESTINATION include)
install(TARGETS ${PROJECT_NAME} EXPORT export_${PROJECT_NAME} LIBRARY DESTINATION lib)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(controller_interface hardware_interface pluginlib rclcpp robot_common robot_config robot_model_interface)
ament_package()
