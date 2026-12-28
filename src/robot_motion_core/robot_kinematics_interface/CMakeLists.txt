cmake_minimum_required(VERSION 3.22)
project(robot_kinematics_interface LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(robot_model_interface REQUIRED)
find_package(moveit_robot_model REQUIRED)

add_library(${PROJECT_NAME} SHARED src/kinematics.cpp)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_20)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include>)
target_link_libraries(${PROJECT_NAME} PUBLIC Eigen3::Eigen)

foreach(backend IN ITEMS moveit curobo)
  add_library(kinematics_${backend} SHARED src/${backend}/kinematics.cpp)
  target_link_libraries(kinematics_${backend} PUBLIC ${PROJECT_NAME}
    PRIVATE robot_model_interface::robot_model_${backend})
endforeach()
target_link_libraries(kinematics_moveit PRIVATE moveit_robot_model::moveit_robot_state)

install(DIRECTORY include/ DESTINATION include)
install(TARGETS ${PROJECT_NAME} kinematics_moveit kinematics_curobo EXPORT export_${PROJECT_NAME}
  LIBRARY DESTINATION lib)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(Eigen3)
ament_package()
