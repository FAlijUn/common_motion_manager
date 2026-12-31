cmake_minimum_required(VERSION 3.22)
project(robot_meta_task LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(behaviortree_cpp REQUIRED)
find_package(robot_common REQUIRED)
find_package(robot_config REQUIRED)
find_package(urdf REQUIRED)
find_package(yaml_cpp_vendor REQUIRED)
find_package(yaml-cpp REQUIRED)

add_library(${PROJECT_NAME} SHARED
  src/task_factory.cpp
  src/task_runner.cpp
  src/task_resources.cpp
  src/joint_motion.cpp
  plugin/src/common/switch_controllers.cpp
  plugin/src/home/home.cpp)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_20)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/plugin/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(${PROJECT_NAME} PUBLIC behaviortree_cpp)
target_link_libraries(${PROJECT_NAME}
  PUBLIC robot_common::robot_common urdf::urdf
  PRIVATE robot_config::robot_config yaml-cpp ament_index_cpp::ament_index_cpp)

install(DIRECTORY config xml DESTINATION share/${PROJECT_NAME})
install(DIRECTORY include/ plugin/include/ DESTINATION include)
install(TARGETS ${PROJECT_NAME} EXPORT export_${PROJECT_NAME} LIBRARY DESTINATION lib)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(behaviortree_cpp robot_common urdf)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(robot_model_interface REQUIRED)
  find_package(robot_mujoco_model REQUIRED)
  ament_add_gtest(test_task_factory test/test_task_factory.cpp)
  target_link_libraries(test_task_factory ${PROJECT_NAME})
  ament_add_gtest(test_joint_motion test/test_joint_motion.cpp)
  target_link_libraries(test_joint_motion ${PROJECT_NAME})
  ament_add_gtest(test_switch_controllers test/test_switch_controllers.cpp)
  target_link_libraries(test_switch_controllers ${PROJECT_NAME})
  ament_add_gtest(test_home test/test_home.cpp)
  target_link_libraries(test_home ${PROJECT_NAME} yaml-cpp robot_model_interface::robot_model_interface
    robot_mujoco_model::robot_mujoco_model)
endif()
ament_package()
