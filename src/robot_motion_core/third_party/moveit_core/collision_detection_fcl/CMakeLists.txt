add_library(moveit_collision_detection_fcl SHARED
  src/collision_common.cpp
  src/collision_env_fcl.cpp)
target_link_libraries(moveit_collision_detection_fcl PUBLIC moveit_collision_detection fcl)
include(GenerateExportHeader)
generate_export_header(moveit_collision_detection_fcl)
target_include_directories(moveit_collision_detection_fcl PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_BINARY_DIR}>)
install(FILES ${CMAKE_CURRENT_BINARY_DIR}/moveit_collision_detection_fcl_export.h DESTINATION include/${PROJECT_NAME})
