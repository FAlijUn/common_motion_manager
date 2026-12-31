cmake_minimum_required(VERSION 3.16)
project(robot_common LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(sensor_msgs REQUIRED)

add_library(${PROJECT_NAME} INTERFACE)
target_link_libraries(${PROJECT_NAME} INTERFACE sensor_msgs::sensor_msgs__rosidl_generator_cpp)
target_compile_features(${PROJECT_NAME} INTERFACE cxx_std_17)
target_include_directories(${PROJECT_NAME} INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(Threads REQUIRED)
  ament_add_gtest(test_triple_buffer test/test_triple_buffer.cpp)
  target_link_libraries(test_triple_buffer ${PROJECT_NAME} Threads::Threads)
  ament_add_gtest(test_robot_state test/test_robot_state.cpp)
  target_link_libraries(test_robot_state ${PROJECT_NAME})
endif()

install(DIRECTORY include/ DESTINATION include)
install(TARGETS ${PROJECT_NAME} EXPORT export_${PROJECT_NAME})
ament_export_targets(export_${PROJECT_NAME})
ament_export_dependencies(sensor_msgs)
ament_package()
