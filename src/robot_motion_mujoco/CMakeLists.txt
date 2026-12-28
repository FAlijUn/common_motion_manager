cmake_minimum_required(VERSION 3.22)
project(robot_motion_mujoco LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(robot_task_manager REQUIRED)
find_package(robot_model_interface REQUIRED)
find_package(tinyxml2_vendor REQUIRED)
find_package(TinyXML2 REQUIRED)
include(cmake/mujoco_sdk.cmake)

add_library(mujoco_model SHARED src/mujoco_model.cpp)
target_compile_features(mujoco_model PUBLIC cxx_std_20)
target_include_directories(mujoco_model PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(mujoco_model
  PUBLIC mujoco::mujoco robot_model_interface::robot_model_interface
  PRIVATE ament_index_cpp::ament_index_cpp tinyxml2::tinyxml2)

add_executable(model_preview src/model_preview.cpp)
target_link_libraries(model_preview PRIVATE mujoco_model robot_task_manager::robot_task_manager rclcpp::rclcpp)
# Use the same SDK for compilation and for the interactive viewer.
set_target_properties(mujoco_model model_preview PROPERTIES INSTALL_RPATH "$<TARGET_FILE_DIR:mujoco::mujoco>")
get_filename_component(MUJOCO_BIN "${mujoco_DIR}/../../../bin" ABSOLUTE)
configure_file(launch/display.launch.py.in display.launch.py @ONLY)
install(TARGETS model_preview DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(TARGETS mujoco_model EXPORT export_mujoco_model LIBRARY DESTINATION lib)
ament_export_targets(export_mujoco_model HAS_LIBRARY_TARGET)
ament_export_dependencies(robot_model_interface)
install(FILES ${CMAKE_CURRENT_BINARY_DIR}/display.launch.py DESTINATION share/${PROJECT_NAME}/launch)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_mujoco_model test/test_mujoco_model.cpp)
  target_link_libraries(test_mujoco_model mujoco_model)
endif()
ament_package(CONFIG_EXTRAS cmake/mujoco_sdk.cmake)
