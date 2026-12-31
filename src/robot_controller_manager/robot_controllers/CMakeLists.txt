cmake_minimum_required(VERSION 3.22)
project(robot_controllers LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(controller_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(robot_common REQUIRED)
find_package(robot_config REQUIRED)
find_package(robot_motion_hardware REQUIRED)
find_package(ruckig REQUIRED)

add_library(joint_command_controller SHARED
  src/joint_controller/joint_command_controller.cpp
  src/joint_controller/trajectory/trajectory_generator.cpp
  src/joint_controller/trajectory/ruckig_generator.cpp
  src/joint_controller/trajectory/jtc_generator.cpp)
target_compile_features(joint_command_controller PUBLIC cxx_std_20)
target_include_directories(joint_command_controller PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(joint_command_controller
  PUBLIC controller_interface::controller_interface robot_config::robot_config
    robot_motion_hardware::joint_command
  PRIVATE pluginlib::pluginlib ruckig::ruckig)

add_library(pass_through_command_controller SHARED
  src/pass_through_controller/pass_through_command_controller.cpp)
target_compile_features(pass_through_command_controller PUBLIC cxx_std_20)
target_include_directories(pass_through_command_controller PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(pass_through_command_controller
  PUBLIC controller_interface::controller_interface robot_common::robot_common
  PRIVATE pluginlib::pluginlib robot_motion_hardware::joint_command)
pluginlib_export_plugin_description_file(controller_interface robot_controllers.xml)

install(DIRECTORY include/ DESTINATION include)
install(TARGETS joint_command_controller pass_through_command_controller EXPORT export_${PROJECT_NAME} LIBRARY DESTINATION lib)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(controller_interface robot_common robot_config robot_motion_hardware)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_joint_command_controller test/test_joint_command_controller.cpp)
  target_compile_features(test_joint_command_controller PRIVATE cxx_std_20)
  target_link_libraries(test_joint_command_controller controller_interface::controller_interface
    robot_motion_hardware::robot_motion_hardware pluginlib::pluginlib)

  # Exercise on_init() with test-only modes without editing the installed robot configuration.
  set(test_prefix "${CMAKE_CURRENT_BINARY_DIR}/test_prefix")
  file(WRITE "${test_prefix}/share/ament_index/resource_index/packages/robot_config" "")
  file(WRITE "${test_prefix}/share/robot_config/config/robot_config.yaml"
    "robot: {motion_backend: moveit, robot_body: unitree_g1}\n")
  configure_file(test/joint_command_controller_config.yaml
    "${test_prefix}/share/robot_config/config/unitree_g1/joint_command_controller_config.yaml" COPYONLY)
  ament_add_gtest(test_trajectory_generator test/test_trajectory_generator.cpp
    ENV "AMENT_PREFIX_PATH=${test_prefix}:$ENV{AMENT_PREFIX_PATH}")
  target_link_libraries(test_trajectory_generator joint_command_controller)
endif()
ament_package()
