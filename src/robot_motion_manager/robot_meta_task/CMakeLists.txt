cmake_minimum_required(VERSION 3.22)
project(robot_meta_task LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(behaviortree_cpp REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(robot_config REQUIRED)
find_package(urdf REQUIRED)
find_package(yaml_cpp_vendor REQUIRED)
find_package(yaml-cpp REQUIRED)

add_library(${PROJECT_NAME} SHARED
  src/task_runner.cpp
  src/joint_motion.cpp
  plugin/src/home.cpp)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_20)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/plugin/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(${PROJECT_NAME} PUBLIC behaviortree_cpp)
target_link_libraries(${PROJECT_NAME}
  PUBLIC hardware_interface::hardware_interface urdf::urdf
  PRIVATE robot_config::robot_config yaml-cpp ament_index_cpp::ament_index_cpp)

install(DIRECTORY config xml DESTINATION share/${PROJECT_NAME})
install(DIRECTORY include/ plugin/include/ DESTINATION include)
install(TARGETS ${PROJECT_NAME} EXPORT export_${PROJECT_NAME} LIBRARY DESTINATION lib)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(behaviortree_cpp hardware_interface urdf)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(robot_controllers REQUIRED)
  find_package(robot_motion_hardware REQUIRED)
  find_package(robot_motion_mujoco REQUIRED)
  ament_add_gtest(test_home test/test_home.cpp)
  target_link_libraries(test_home ${PROJECT_NAME} yaml-cpp robot_controllers::joint_command_controller
    robot_motion_hardware::robot_motion_hardware robot_motion_mujoco::mujoco_model)
endif()
ament_package()
