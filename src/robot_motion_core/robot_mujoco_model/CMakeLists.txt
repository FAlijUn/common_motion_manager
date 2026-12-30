cmake_minimum_required(VERSION 3.22)
project(robot_mujoco_model LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(robot_model_interface REQUIRED)
find_package(tinyxml2_vendor REQUIRED)
find_package(TinyXML2 REQUIRED)
include(cmake/mujoco_sdk.cmake)

add_library(${PROJECT_NAME} SHARED src/mujoco_model.cpp)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_20)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(${PROJECT_NAME}
  PUBLIC mujoco::mujoco robot_model_interface::robot_model_interface
  PRIVATE ament_index_cpp::ament_index_cpp tinyxml2::tinyxml2)
set_target_properties(${PROJECT_NAME} PROPERTIES INSTALL_RPATH "$<TARGET_FILE_DIR:mujoco::mujoco>")

install(DIRECTORY include/ DESTINATION include)
install(TARGETS ${PROJECT_NAME} EXPORT export_${PROJECT_NAME} LIBRARY DESTINATION lib)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(robot_model_interface)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_mujoco_model test/test_mujoco_model.cpp)
  target_link_libraries(test_mujoco_model ${PROJECT_NAME})
endif()
ament_package(CONFIG_EXTRAS cmake/mujoco_sdk.cmake)
