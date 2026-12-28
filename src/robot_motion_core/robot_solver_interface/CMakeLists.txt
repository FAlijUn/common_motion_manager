cmake_minimum_required(VERSION 3.22)
project(robot_solver_interface LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(proxsuite CONFIG REQUIRED)
# Ubuntu 22.04's cereal export can resolve /usr/share/cmake/cereal to /include.
if(TARGET cereal::cereal)
  get_target_property(cereal_includes cereal::cereal INTERFACE_INCLUDE_DIRECTORIES)
  if(cereal_includes STREQUAL "/include" AND NOT EXISTS "/include/cereal/cereal.hpp")
    find_path(CEREAL_INCLUDE_DIR cereal/cereal.hpp REQUIRED)
    set_target_properties(cereal::cereal PROPERTIES INTERFACE_INCLUDE_DIRECTORIES "${CEREAL_INCLUDE_DIR}")
  endif()
endif()
find_package(curobo_cpp_runtime REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(urdf REQUIRED)
find_package(yaml_cpp_vendor REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(robot_kinematics_interface REQUIRED)
add_library(${PROJECT_NAME} SHARED
  src/differential_ik_solver/differential_ik_solver.cpp
  src/differential_ik_solver/curobo/curobo_differential_ik.cpp
  src/differential_ik_solver/moveit/bounded_least_squares.cpp
  src/differential_ik_solver/moveit/moveit_differential_ik.cpp
  src/mobile_manipulator_wbc_ik_solver/mobile_manipulator_wbc_ik_solver.cpp
  src/mobile_manipulator_wbc_ik_solver/mobile_manipulator_wbc_model.cpp
  src/mobile_manipulator_wbc_ik_solver/centroidal_dynamics.cpp
  src/mobile_manipulator_wbc_ik_solver/mobile_manipulator_wbc_constraint.cpp
  src/mobile_manipulator_wbc_ik_solver/mobile_manipulator_wbc_task.cpp
  src/mobile_manipulator_wbc_ik_solver/curobo/curobo_wbc_ik_solver.cpp
  src/mobile_manipulator_wbc_ik_solver/moveit/mobile_manipulator_wbc_hqp_ik_solver.cpp
  src/mobile_manipulator_wbc_ik_solver/moveit/mobile_manipulator_wbc_hybrid_ik_solver.cpp
  src/mobile_manipulator_wbc_ik_solver/moveit/mobile_manipulator_wbc_wqp_ik_solver.cpp
  src/mobile_manipulator_wbc_ik_solver/moveit/task/linearize_tasks.cpp
  src/mobile_manipulator_wbc_ik_solver/moveit/constraint/linearize_constraints.cpp
  src/mobile_manipulator_wbc_ik_solver/moveit/qp/qp_problem_builder.cpp
  src/mobile_manipulator_wbc_ik_solver/moveit/qp/qp_solver.cpp
  src/mobile_manipulator_wbc_ik_solver/moveit/qp/proxqp_solver.cpp
  src/mobile_manipulator_wbc_ik_solver/moveit/moveit_wbc_ik_solver.cpp)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_20)
target_link_libraries(${PROJECT_NAME} PRIVATE ament_index_cpp::ament_index_cpp yaml-cpp urdf::urdf proxsuite::proxsuite
  robot_kinematics_interface::kinematics_curobo curobo_cpp_runtime::curobo_robot_runtime)
target_link_libraries(${PROJECT_NAME} PUBLIC Eigen3::Eigen robot_kinematics_interface::robot_kinematics_interface)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include>)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(robot_motion_backend_factory REQUIRED)
  ament_add_gtest(test_bounded_least_squares tests/test_bounded_least_squares.cpp)
  target_link_libraries(test_bounded_least_squares ${PROJECT_NAME})
  ament_add_gtest(test_qp_problem_builder tests/test_qp_problem_builder.cpp)
  target_link_libraries(test_qp_problem_builder ${PROJECT_NAME})
  ament_add_gtest(test_qp_solver tests/test_qp_solver.cpp)
  target_link_libraries(test_qp_solver ${PROJECT_NAME})
  ament_add_gtest(test_mobile_manipulator_wbc tests/test_mobile_manipulator_wbc.cpp)
  target_link_libraries(test_mobile_manipulator_wbc ${PROJECT_NAME} robot_motion_backend_factory::robot_motion_backend_factory
    ament_index_cpp::ament_index_cpp yaml-cpp)
  ament_add_gtest(test_differential_ik tests/test_differential_ik.cpp)
  target_link_libraries(test_differential_ik ${PROJECT_NAME} robot_motion_backend_factory::robot_motion_backend_factory
    robot_kinematics_interface::kinematics_curobo curobo_cpp_runtime::curobo_robot_runtime)
endif()

install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(TARGETS ${PROJECT_NAME} EXPORT export_${PROJECT_NAME} LIBRARY DESTINATION lib)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(Eigen3 robot_kinematics_interface)
ament_package()
