cmake_minimum_required(VERSION 3.22)
project(robot_motion_hardware LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(robot_common REQUIRED)
find_package(robot_config REQUIRED)
find_package(robot_model_interface REQUIRED)
find_package(robot_mujoco_interfaces REQUIRED)
find_package(robot_mujoco_model REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tinyxml2_vendor REQUIRED)
find_package(TinyXML2 REQUIRED)
find_package(Threads REQUIRED)
find_package(urdf REQUIRED)

# Share the five command fields without linking a controller against the simulator.
add_library(joint_command INTERFACE)
target_compile_features(joint_command INTERFACE cxx_std_17)
target_include_directories(joint_command INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

add_library(hardware_frames INTERFACE)
target_link_libraries(hardware_frames INTERFACE joint_command robot_common::robot_common)

# The host only links the description builder. ResourceManager loads the driver via pluginlib.
add_library(${PROJECT_NAME} SHARED src/hardware_description.cpp)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_20)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(${PROJECT_NAME} PUBLIC robot_config::robot_config robot_model_interface::robot_model_interface rclcpp::rclcpp
  PRIVATE tinyxml2::tinyxml2)

add_library(mujoco_hardware SHARED
  src/mujoco_hardware.cpp src/mujoco_state_publisher.cpp src/mujoco_simulation_interface.cpp src/virtual_support.cpp)
target_compile_features(mujoco_hardware PUBLIC cxx_std_20)
target_include_directories(mujoco_hardware PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(mujoco_hardware
  PUBLIC hardware_interface::hardware_interface rclcpp::rclcpp robot_common::robot_common hardware_frames
    robot_mujoco_interfaces::robot_mujoco_interfaces__rosidl_typesupport_cpp
  PRIVATE pluginlib::pluginlib robot_mujoco_model::robot_mujoco_model std_srvs::std_srvs__rosidl_typesupport_cpp
    urdf::urdf Threads::Threads)
set_target_properties(mujoco_hardware PROPERTIES INSTALL_RPATH "$<TARGET_FILE_DIR:mujoco::mujoco>")
pluginlib_export_plugin_description_file(hardware_interface mujoco_hardware.xml)

install(DIRECTORY include/ DESTINATION include)
install(TARGETS ${PROJECT_NAME} mujoco_hardware joint_command hardware_frames
  EXPORT export_${PROJECT_NAME} LIBRARY DESTINATION lib)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(robot_common robot_config robot_model_interface robot_mujoco_interfaces hardware_interface rclcpp)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_hardware_frames test/test_hardware_frames.cpp)
  target_link_libraries(test_hardware_frames hardware_frames robot_common::robot_common)

  ament_add_gtest(test_virtual_support test/test_virtual_support.cpp)
  target_link_libraries(test_virtual_support mujoco_hardware robot_mujoco_model::robot_mujoco_model)

  ament_add_gtest(test_mujoco_hardware test/test_mujoco_hardware.cpp)
  set_tests_properties(test_mujoco_hardware PROPERTIES ENVIRONMENT "ROS_LOCALHOST_ONLY=1;ROS_DOMAIN_ID=94")
  target_link_libraries(test_mujoco_hardware ${PROJECT_NAME} mujoco_hardware hardware_interface::hardware_interface
    robot_mujoco_model::robot_mujoco_model rclcpp::rclcpp std_srvs::std_srvs__rosidl_typesupport_cpp)
endif()
ament_package()
