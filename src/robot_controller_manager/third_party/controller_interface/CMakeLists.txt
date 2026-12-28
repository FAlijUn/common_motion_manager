cmake_minimum_required(VERSION 3.16)
project(controller_interface LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_gen_version_h REQUIRED)

set(THIS_PACKAGE_INCLUDE_DEPENDS hardware_interface lifecycle_msgs rclcpp rclcpp_lifecycle)
foreach(Dependency IN ITEMS ${THIS_PACKAGE_INCLUDE_DEPENDS})
  find_package(${Dependency} REQUIRED)
endforeach()

add_library(controller_interface SHARED src/controller_interface_base.cpp src/controller_interface.cpp
                                        src/chainable_controller_interface.cpp)
target_compile_features(controller_interface PUBLIC cxx_std_17)
target_include_directories(controller_interface PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
                                                       $<INSTALL_INTERFACE:include/controller_interface>)
target_link_libraries(controller_interface PUBLIC hardware_interface::hardware_interface rclcpp::rclcpp
                                                  rclcpp_lifecycle::rclcpp_lifecycle ${lifecycle_msgs_TARGETS})
target_compile_definitions(controller_interface PRIVATE CONTROLLER_INTERFACE_BUILDING_DLL)
if(CMAKE_CXX_COMPILER_ID MATCHES "(GNU|Clang)")
  target_compile_options(controller_interface PRIVATE -Wall -Wextra -Werror=conversion -Werror=unused-but-set-variable
                                                      -Werror=return-type -Werror=shadow)
endif()

install(DIRECTORY include/ DESTINATION include/controller_interface)
install(
  TARGETS controller_interface
  EXPORT export_controller_interface
  RUNTIME DESTINATION bin
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib)

ament_export_targets(export_controller_interface HAS_LIBRARY_TARGET)
ament_export_dependencies(${THIS_PACKAGE_INCLUDE_DEPENDS})
ament_package()
ament_generate_version_header(${PROJECT_NAME})
