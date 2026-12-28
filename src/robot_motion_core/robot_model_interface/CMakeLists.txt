cmake_minimum_required(VERSION 3.22)
project(robot_model_interface LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(robot_config REQUIRED)
find_package(urdf REQUIRED)
find_package(tinyxml2_vendor REQUIRED)
find_package(TinyXML2 REQUIRED)
find_package(curobo_cpp_runtime REQUIRED)
find_package(moveit_robot_model REQUIRED)

add_library(${PROJECT_NAME} SHARED
  src/robot_model.cpp
  src/robot_model_factory.cpp
  src/moveit/robot_model.cpp
  src/curobo/robot_model.cpp)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_20)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(${PROJECT_NAME}
  PUBLIC robot_config::robot_config urdf::urdf moveit_robot_model::moveit_robot_model
         curobo_cpp_runtime::curobo_robot_model
  PRIVATE ament_index_cpp::ament_index_cpp Eigen3::Eigen tinyxml2::tinyxml2)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_model_loading tests/model_loading.cpp)
  target_link_libraries(test_model_loading ${PROJECT_NAME})
endif()

install(DIRECTORY include/ DESTINATION include)
install(TARGETS ${PROJECT_NAME} EXPORT export_${PROJECT_NAME} LIBRARY DESTINATION lib)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(robot_config urdf moveit_robot_model curobo_cpp_runtime)
ament_package()
