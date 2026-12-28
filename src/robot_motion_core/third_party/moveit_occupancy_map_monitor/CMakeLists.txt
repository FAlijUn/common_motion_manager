cmake_minimum_required(VERSION 3.22)
project(moveit_occupancy_map_monitor VERSION 2.5.10 LANGUAGES CXX)
find_package(ament_cmake REQUIRED)
find_package(moveit_robot_model REQUIRED)
find_package(pluginlib REQUIRED)
find_package(tf2_ros REQUIRED)

add_library(${PROJECT_NAME} SHARED
  src/occupancy_map_monitor.cpp
  src/occupancy_map_monitor_middleware_handle.cpp
  src/occupancy_map_updater.cpp)
target_link_libraries(${PROJECT_NAME} PUBLIC moveit_robot_model::moveit_collision_detection)
ament_target_dependencies(${PROJECT_NAME} PUBLIC pluginlib tf2_ros)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)

install(TARGETS ${PROJECT_NAME} EXPORT export_${PROJECT_NAME} LIBRARY DESTINATION lib)
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(FILES LICENSE.txt DESTINATION share/${PROJECT_NAME})
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(moveit_robot_model pluginlib tf2_ros)
ament_package()
