cmake_minimum_required(VERSION 3.16)
project(robot_motion_backend_factory LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(robot_collision_interface REQUIRED)
find_package(rclcpp REQUIRED)
find_package(robot_common REQUIRED)
find_package(robot_model_interface REQUIRED)
find_package(robot_scene_manager_interface REQUIRED)
find_package(robot_kinematics_interface REQUIRED)
find_package(urdf REQUIRED)

add_library(${PROJECT_NAME} SHARED src/robot_motion_backend_factory.cpp)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_20)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(${PROJECT_NAME} robot_collision_interface robot_common robot_kinematics_interface robot_model_interface robot_scene_manager_interface urdf)

add_executable(load_robot_model tests/main.cpp)
target_link_libraries(load_robot_model ${PROJECT_NAME} rclcpp::rclcpp)
install(TARGETS load_robot_model DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(model_loading_test tests/model_loading_test.cpp tests/kinematics_test.cpp tests/collision_guard_test.cpp)
  target_link_libraries(model_loading_test ${PROJECT_NAME})
endif()

install(DIRECTORY include/ DESTINATION include)
install(TARGETS ${PROJECT_NAME} EXPORT export_${PROJECT_NAME})
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(robot_collision_interface robot_common robot_kinematics_interface robot_model_interface robot_scene_manager_interface urdf)
ament_package()
