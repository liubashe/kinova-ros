cmake_minimum_required(VERSION 3.14)
project(kinova_description)

find_package(ament_cmake REQUIRED)

install(DIRECTORY urdf DESTINATION share/${PROJECT_NAME})
install(DIRECTORY meshes DESTINATION share/${PROJECT_NAME} FILES_MATCHING PATTERN "*.dae")

ament_package()
