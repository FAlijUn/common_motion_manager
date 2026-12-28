cmake_minimum_required(VERSION 3.16)
project(behaviortree_cpp)
find_package(ament_cmake REQUIRED)

if(CMAKE_SYSTEM_PROCESSOR MATCHES "^(x86_64|amd64|AMD64)$")
  set(bt_arch x86)
elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "^(aarch64|arm64)$")
  set(bt_arch arm)
else()
  message(FATAL_ERROR "Unsupported BehaviorTree.CPP architecture: ${CMAKE_SYSTEM_PROCESSOR}")
endif()
set(bt_root "${CMAKE_CURRENT_SOURCE_DIR}/${bt_arch}")
if(NOT EXISTS "${bt_root}/lib/libbehaviortree_cpp.so" OR NOT EXISTS "${bt_root}/include/behaviortree_cpp/bt_factory.h")
  message(
    FATAL_ERROR
      "Missing BehaviorTree.CPP headers/library for ${bt_arch}: ${bt_root}. Supply matching Humble binaries for the target architecture."
  )
endif()
install(DIRECTORY "${bt_root}/include/" DESTINATION include)
install(FILES "${bt_root}/lib/libbehaviortree_cpp.so" DESTINATION lib)
ament_export_include_directories(include)
ament_export_libraries(behaviortree_cpp)
ament_package()
