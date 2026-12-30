cmake_minimum_required(VERSION 3.16)
project(hardware_interface LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_gen_version_h REQUIRED)

set(THIS_PACKAGE_INCLUDE_DEPENDS
    control_msgs
    lifecycle_msgs
    pluginlib
    rclcpp
    rclcpp_lifecycle
    rcpputils
    rcutils
    tinyxml2_vendor
    TinyXML2)
foreach(Dependency IN ITEMS ${THIS_PACKAGE_INCLUDE_DEPENDS})
  find_package(${Dependency} REQUIRED)
endforeach()

add_library(hardware_interface SHARED src/actuator.cpp src/component_parser.cpp src/resource_manager.cpp src/sensor.cpp
                                      src/system.cpp src/lexical_casts.cpp src/hardware_description.cpp)
target_compile_features(hardware_interface PUBLIC cxx_std_17)
target_include_directories(hardware_interface PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
                                                     $<INSTALL_INTERFACE:include/hardware_interface>)
target_link_libraries(
  hardware_interface
  PUBLIC
    rclcpp::rclcpp
    rclcpp_lifecycle::rclcpp_lifecycle
    pluginlib::pluginlib
    rcutils::rcutils
    rcpputils::rcpputils
    ${TinyXML2_LIBRARIES}
    ${control_msgs_TARGETS}
    ${lifecycle_msgs_TARGETS})
target_compile_definitions(hardware_interface PRIVATE HARDWARE_INTERFACE_BUILDING_DLL)
if(CMAKE_CXX_COMPILER_ID MATCHES "(GNU|Clang)")
  target_compile_options(hardware_interface PRIVATE -Wall -Wextra -Werror=conversion -Werror=unused-but-set-variable
                                                    -Werror=return-type -Werror=shadow)
endif()

install(DIRECTORY include/ DESTINATION include/hardware_interface)
install(
  TARGETS hardware_interface
  EXPORT export_hardware_interface
  RUNTIME DESTINATION bin
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib)

ament_export_targets(export_hardware_interface HAS_LIBRARY_TARGET)
ament_export_dependencies(${THIS_PACKAGE_INCLUDE_DEPENDS})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(Threads REQUIRED)
  ament_add_gtest(test_resource_manager_locking test/test_resource_manager_locking.cpp TIMEOUT 30)
  target_link_libraries(test_resource_manager_locking hardware_interface Threads::Threads)
endif()

ament_package()
ament_generate_version_header(${PROJECT_NAME})
