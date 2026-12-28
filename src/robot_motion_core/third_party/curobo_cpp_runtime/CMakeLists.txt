cmake_minimum_required(VERSION 3.22)

# Default deployment GPU in control_framework is the RTX 5060 Laptop (sm_120).
if(NOT DEFINED CMAKE_CUDA_ARCHITECTURES AND NOT DEFINED ENV{CUDAARCHS})
  set(CMAKE_CUDA_ARCHITECTURES 120 CACHE STRING "Target CUDA architectures")
endif()
project(curobo_cpp_runtime LANGUAGES CXX CUDA)

find_package(ament_cmake REQUIRED)
find_package(CUDAToolkit 12.3 REQUIRED)

find_path(WARP_NATIVE_INCLUDE_DIR NAMES builtin.h HINTS /opt/curobo-warp/warp/native REQUIRED)
include(CTest)
set(CUROBO_BUILD_DIFFERENTIAL_IK ON)
add_subdirectory(robot)
add_subdirectory(mapper)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_kinematics_params robot/tests/kinematics_params_test.cpp)
  target_link_libraries(test_kinematics_params curobo_robot_model)
endif()

install(TARGETS curobo_robot_model curobo_robot_runtime curobo_calibration_runtime curobo_mapper_runtime
  EXPORT export_${PROJECT_NAME}
  LIBRARY DESTINATION lib)
install(DIRECTORY robot/include/ DESTINATION include)
install(DIRECTORY mapper/include/ DESTINATION include)
# Source inputs for specializing the FK kernel for a newly received URDF.
install(DIRECTORY robot/kernels/kinematics robot/kernels/third_party
  DESTINATION share/${PROJECT_NAME}/kernels)
install(FILES robot/kernels/common/math.cuh robot/kernels/common/pose_util.cuh
  robot/kernels/common/quaternion_util.cuh DESTINATION share/${PROJECT_NAME}/kernels/common)
install(FILES LICENSE DESTINATION share/${PROJECT_NAME})
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(CUDAToolkit)
ament_package()
