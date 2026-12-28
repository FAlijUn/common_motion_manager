cmake_minimum_required(VERSION 3.22)
project(moveit_planning VERSION 2.5.10 LANGUAGES CXX)
find_package(ament_cmake REQUIRED)
find_package(moveit_robot_model REQUIRED)
find_package(moveit_occupancy_map_monitor REQUIRED)
set(dependencies ament_index_cpp urdf message_filters tf2_msgs tf2_ros pluginlib)
foreach(dependency IN LISTS dependencies)
  find_package(${dependency} REQUIRED)
endforeach()

add_library(moveit_planning_scene_monitor SHARED
  rdf_loader/src/rdf_loader.cpp
  rdf_loader/src/synchronized_string_parameter.cpp
  kinematics_plugin_loader/src/kinematics_plugin_loader.cpp
  robot_model_loader/src/robot_model_loader.cpp
  collision_plugin_loader/src/collision_plugin_loader.cpp
  planning_scene_monitor/src/current_state_monitor.cpp
  planning_scene_monitor/src/current_state_monitor_middleware_handle.cpp
  planning_scene_monitor/src/planning_scene_monitor.cpp)
set_target_properties(moveit_planning_scene_monitor PROPERTIES OUTPUT_NAME control_framework_moveit_planning_scene_monitor)
target_link_libraries(moveit_planning_scene_monitor PUBLIC moveit_robot_model::moveit_planning_scene
  moveit_occupancy_map_monitor::moveit_occupancy_map_monitor)
ament_target_dependencies(moveit_planning_scene_monitor PUBLIC ${dependencies})
include(GenerateExportHeader)
generate_export_header(moveit_planning_scene_monitor)
foreach(module IN ITEMS rdf_loader kinematics_plugin_loader robot_model_loader collision_plugin_loader planning_scene_monitor)
  target_include_directories(moveit_planning_scene_monitor PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/${module}/include>)
  install(DIRECTORY ${module}/include/ DESTINATION include/${PROJECT_NAME})
endforeach()
target_include_directories(moveit_planning_scene_monitor PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_BINARY_DIR}>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
install(FILES ${CMAKE_CURRENT_BINARY_DIR}/moveit_planning_scene_monitor_export.h DESTINATION include/${PROJECT_NAME})
install(TARGETS moveit_planning_scene_monitor EXPORT export_${PROJECT_NAME} LIBRARY DESTINATION lib)
install(FILES LICENSE.txt DESTINATION share/${PROJECT_NAME})
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(moveit_robot_model moveit_occupancy_map_monitor ${dependencies})
ament_package()
