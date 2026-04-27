cmake_minimum_required(VERSION 3.14)
project(j2n6s300_moveit_config)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

ament_package()
