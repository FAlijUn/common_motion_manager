cmake_minimum_required(VERSION 3.22)
project(robot_task_manager LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(robot_config REQUIRED)
find_package(robot_model_interface REQUIRED)

add_library(${PROJECT_NAME} SHARED src/robot_task_manager.cpp)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_20)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(${PROJECT_NAME} PUBLIC robot_config::robot_config robot_model_interface::robot_model_interface)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_initialization test/test_initialization.cpp)
  target_link_libraries(test_initialization ${PROJECT_NAME})
endif()

install(DIRECTORY include/ DESTINATION include)
install(TARGETS ${PROJECT_NAME} EXPORT export_${PROJECT_NAME} LIBRARY DESTINATION lib)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(robot_config robot_model_interface)
ament_package()
