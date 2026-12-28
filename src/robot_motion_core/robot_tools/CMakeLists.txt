cmake_minimum_required(VERSION 3.16)
project(robot_tools LANGUAGES NONE)

find_package(ament_cmake REQUIRED)
install(DIRECTORY model DESTINATION share/${PROJECT_NAME})
ament_package()
