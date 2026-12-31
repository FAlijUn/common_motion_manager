cmake_minimum_required(VERSION 3.22)
project(robot_motion_mujoco LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(mujoco 4.2.0 EXACT CONFIG REQUIRED HINTS "$ENV{MUJOCO_HOME}" /opt/mujoco)
find_package(robot_common REQUIRED)
find_package(rclcpp REQUIRED)
find_package(robot_mujoco_interfaces REQUIRED)
find_package(robot_mujoco_model REQUIRED)
find_package(robot_task_manager REQUIRED)

add_executable(model_preview src/model_preview.cpp)
target_link_libraries(model_preview PRIVATE
  robot_mujoco_model::robot_mujoco_model robot_task_manager::robot_task_manager rclcpp::rclcpp)

get_filename_component(MUJOCO_ROOT "${mujoco_DIR}/../../.." ABSOLUTE)
find_library(STUDIO_LIBRARY mujoco_studio PATHS "${MUJOCO_ROOT}/lib" NO_DEFAULT_PATH)
if(NOT STUDIO_LIBRARY)
  message(FATAL_ERROR "Missing Studio C++ library. Build docker/studio as described in robot_motion_mujoco/README.md.")
endif()
add_executable(mujoco_viewer src/main.cpp src/mujoco_viewer.cpp)
target_include_directories(mujoco_viewer PRIVATE include)
target_include_directories(mujoco_viewer SYSTEM PRIVATE "${MUJOCO_ROOT}/include/mujoco" "${MUJOCO_ROOT}/include/SDL2")
target_link_libraries(mujoco_viewer PRIVATE
  ${STUDIO_LIBRARY} robot_common::robot_common robot_mujoco_model::robot_mujoco_model robot_task_manager::robot_task_manager
  robot_mujoco_interfaces::robot_mujoco_interfaces__rosidl_typesupport_cpp rclcpp::rclcpp)

# Use the same SDK for compilation and for the interactive viewer.
set_target_properties(model_preview mujoco_viewer PROPERTIES INSTALL_RPATH "$<TARGET_FILE_DIR:mujoco::mujoco>")
set(MUJOCO_BIN "${MUJOCO_ROOT}/bin")
configure_file(launch/display.launch.py.in display.launch.py @ONLY)
install(TARGETS model_preview mujoco_viewer DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/setup_support DESTINATION lib/${PROJECT_NAME})
install(FILES ${CMAKE_CURRENT_BINARY_DIR}/display.launch.py launch/suspended.launch.py DESTINATION share/${PROJECT_NAME}/launch)

if(BUILD_TESTING)
  add_test(NAME test_model_preview COMMAND model_preview)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_viewer_state test/test_viewer_state.cpp)
  target_include_directories(test_viewer_state PRIVATE src)
  target_link_libraries(test_viewer_state robot_mujoco_model::robot_mujoco_model
    robot_mujoco_interfaces::robot_mujoco_interfaces__rosidl_generator_cpp)
endif()
ament_package()
