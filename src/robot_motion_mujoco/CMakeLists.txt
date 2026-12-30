cmake_minimum_required(VERSION 3.22)
project(robot_motion_mujoco LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(robot_mujoco_model REQUIRED)
find_package(robot_task_manager REQUIRED)

add_executable(model_preview src/model_preview.cpp)
target_link_libraries(model_preview PRIVATE
  robot_mujoco_model::robot_mujoco_model robot_task_manager::robot_task_manager rclcpp::rclcpp)
# Use the same SDK for compilation and for the interactive viewer.
set_target_properties(model_preview PROPERTIES INSTALL_RPATH "$<TARGET_FILE_DIR:mujoco::mujoco>")
get_filename_component(MUJOCO_BIN "${mujoco_DIR}/../../../bin" ABSOLUTE)
configure_file(launch/display.launch.py.in display.launch.py @ONLY)
install(TARGETS model_preview DESTINATION lib/${PROJECT_NAME})
install(FILES ${CMAKE_CURRENT_BINARY_DIR}/display.launch.py DESTINATION share/${PROJECT_NAME}/launch)

if(BUILD_TESTING)
  add_test(NAME test_model_preview COMMAND model_preview)
endif()
ament_package()
