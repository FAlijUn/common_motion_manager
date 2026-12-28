cmake_minimum_required(VERSION 3.22)
project(robot_scene_manager_interface LANGUAGES CXX)
find_package(ament_cmake REQUIRED)
find_package(robot_collision_interface REQUIRED)
find_package(robot_model_interface REQUIRED)
find_package(moveit_planning REQUIRED)
find_package(robot_kinematics_interface REQUIRED)
find_package(curobo_cpp_runtime REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(ccd CONFIG REQUIRED)
find_package(fcl REQUIRED)
find_package(geometric_shapes REQUIRED)
find_package(srdfdom REQUIRED)
find_package(urdf REQUIRED)

add_library(${PROJECT_NAME} INTERFACE)
target_link_libraries(${PROJECT_NAME} INTERFACE Eigen3::Eigen robot_collision_interface::robot_collision_interface)
target_compile_features(${PROJECT_NAME} INTERFACE cxx_std_20)
target_include_directories(${PROJECT_NAME} INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

add_library(robot_scene_moveit SHARED src/moveit/scene_manager.cpp)
target_link_libraries(robot_scene_moveit PUBLIC ${PROJECT_NAME}
  robot_model_interface::robot_model_moveit moveit_planning::moveit_planning_scene_monitor)

add_library(robot_scene_curobo SHARED src/curobo/scene_manager.cpp src/curobo/robot_geometry.cpp)
target_link_libraries(robot_scene_curobo PUBLIC ${PROJECT_NAME} robot_model_interface::robot_model_curobo
  curobo_cpp_runtime::curobo_robot_runtime PRIVATE robot_kinematics_interface::kinematics_curobo urdf::urdf ccd fcl)
ament_target_dependencies(robot_scene_curobo PUBLIC geometric_shapes srdfdom)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_scene_manager tests/scene_manager.cpp)
  target_link_libraries(test_scene_manager robot_scene_moveit robot_scene_curobo)
endif()

install(DIRECTORY include/ DESTINATION include)
install(TARGETS ${PROJECT_NAME} robot_scene_moveit robot_scene_curobo EXPORT export_${PROJECT_NAME} LIBRARY DESTINATION lib)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(robot_collision_interface Eigen3 robot_model_interface moveit_planning curobo_cpp_runtime geometric_shapes srdfdom)
ament_package()
