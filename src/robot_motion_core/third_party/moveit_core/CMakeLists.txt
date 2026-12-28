cmake_minimum_required(VERSION 3.22)
project(moveit_robot_model VERSION 2.5.10 LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(Boost REQUIRED)
set(model_dependencies
  angles eigen_stl_containers geometric_shapes geometry_msgs moveit_msgs
  random_numbers rclcpp srdfdom urdfdom_headers)
set(state_dependencies tf2_eigen tf2_geometry_msgs sensor_msgs std_msgs trajectory_msgs visualization_msgs)
set(scene_dependencies fcl octomap octomap_msgs pluginlib)
foreach(dependency IN LISTS model_dependencies state_dependencies scene_dependencies)
  find_package(${dependency} REQUIRED)
endforeach()

add_subdirectory(macros)
add_subdirectory(exceptions)
add_subdirectory(kinematics_base)
add_subdirectory(robot_model)
add_subdirectory(transforms)
add_subdirectory(robot_state)

set(scene_modules collision_detection collision_detection_fcl utils kinematic_constraints
  robot_trajectory trajectory_processing planning_scene)
foreach(module IN LISTS scene_modules)
  add_subdirectory(${module})
endforeach()

set(compiled_modules exceptions kinematics_base robot_model transforms robot_state ${scene_modules})
foreach(module IN LISTS compiled_modules)
  set(target moveit_${module})
  list(APPEND compiled_targets ${target})
  install(DIRECTORY ${module}/include/ DESTINATION include/${PROJECT_NAME})
  target_compile_features(${target} PUBLIC cxx_std_20)
  set_target_properties(${target} PROPERTIES OUTPUT_NAME control_framework_${target})
  target_include_directories(${target} BEFORE PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/${module}/include>
    $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
endforeach()

add_library(control_framework_collision_detector_fcl_plugin SHARED
  collision_detection_fcl/src/collision_detector_fcl_plugin_loader.cpp)
target_link_libraries(control_framework_collision_detector_fcl_plugin PRIVATE moveit_planning_scene)
target_link_libraries(control_framework_collision_detector_fcl_plugin PRIVATE pluginlib::pluginlib)
pluginlib_export_plugin_description_file(${PROJECT_NAME} collision_detector_fcl_description.xml)
install(TARGETS control_framework_collision_detector_fcl_plugin LIBRARY DESTINATION lib)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(urdf REQUIRED)
  ament_add_gtest(test_model_loading test/test_model_loading.cpp)
  target_link_libraries(test_model_loading ${PROJECT_NAME})
  ament_target_dependencies(test_model_loading urdf)
endif()

install(TARGETS ${compiled_targets} moveit_macros
  EXPORT export_${PROJECT_NAME} LIBRARY DESTINATION lib)
install(DIRECTORY macros/include/
  DESTINATION include/${PROJECT_NAME})
install(FILES LICENSE.txt DESTINATION share/${PROJECT_NAME})
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(Eigen3 Boost ${model_dependencies} ${state_dependencies} ${scene_dependencies})
ament_package()
