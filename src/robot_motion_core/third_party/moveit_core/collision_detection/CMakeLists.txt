add_library(moveit_collision_detection SHARED
  src/allvalid/collision_env_allvalid.cpp
  src/collision_common.cpp
  src/collision_env.cpp
  src/collision_matrix.cpp
  src/collision_plugin_cache.cpp
  src/collision_octomap_filter.cpp
  src/collision_tools.cpp
  src/world.cpp
  src/world_diff.cpp)
target_link_libraries(moveit_collision_detection PUBLIC moveit_robot_state octomap)
target_link_libraries(moveit_collision_detection PRIVATE pluginlib::pluginlib)
include(GenerateExportHeader)
generate_export_header(moveit_collision_detection)
target_include_directories(moveit_collision_detection PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_BINARY_DIR}>)
install(FILES ${CMAKE_CURRENT_BINARY_DIR}/moveit_collision_detection_export.h DESTINATION include/${PROJECT_NAME})
