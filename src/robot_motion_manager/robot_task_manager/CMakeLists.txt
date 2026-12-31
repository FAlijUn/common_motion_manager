cmake_minimum_required(VERSION 3.22)
project(robot_task_manager LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(robot_task_msg REQUIRED)
find_package(robot_config REQUIRED)
find_package(robot_controller_manager REQUIRED)
find_package(robot_meta_task REQUIRED)
find_package(robot_model_interface REQUIRED)
find_package(Threads REQUIRED)

add_library(${PROJECT_NAME} SHARED
  src/robot_task_manager.cpp
  src/task_scheduler.cpp
  src/task_action_server.cpp)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_20)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(${PROJECT_NAME}
  PUBLIC robot_config::robot_config robot_meta_task::robot_meta_task robot_model_interface::robot_model_interface
    robot_task_msg::robot_task_msg__rosidl_typesupport_cpp rclcpp::rclcpp rclcpp_action::rclcpp_action
  PRIVATE robot_controller_manager::robot_controller_manager Threads::Threads)

add_executable(robot_task_manager_node src/main.cpp)
target_link_libraries(robot_task_manager_node PRIVATE ${PROJECT_NAME})
install(TARGETS robot_task_manager_node DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_task_action test/test_task_action.cpp TIMEOUT 60)
  target_link_libraries(test_task_action ${PROJECT_NAME})
  set_tests_properties(test_task_action PROPERTIES ENVIRONMENT "ROS_LOCALHOST_ONLY=1;ROS_DOMAIN_ID=95")
  ament_add_gtest(test_initialization test/test_initialization.cpp)
  target_link_libraries(test_initialization ${PROJECT_NAME})
  ament_add_gtest(test_control_initialization test/test_control_initialization.cpp)
  target_link_libraries(test_control_initialization ${PROJECT_NAME} rclcpp::rclcpp
    robot_controller_manager::robot_controller_manager)
endif()

install(DIRECTORY include/ DESTINATION include)
install(TARGETS ${PROJECT_NAME} EXPORT export_${PROJECT_NAME} LIBRARY DESTINATION lib)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(robot_config robot_meta_task robot_model_interface robot_task_msg rclcpp rclcpp_action)
ament_package()
