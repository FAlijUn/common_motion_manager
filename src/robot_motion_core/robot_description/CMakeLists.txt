cmake_minimum_required(VERSION 3.16)
project(robot_description LANGUAGES NONE)

find_package(ament_cmake REQUIRED)
install(DIRECTORY unitree_g1 DESTINATION share/${PROJECT_NAME}/urdf)
install(DIRECTORY H01_E1.2_withshell DESTINATION share/${PROJECT_NAME}/urdf OPTIONAL)
ament_package()
