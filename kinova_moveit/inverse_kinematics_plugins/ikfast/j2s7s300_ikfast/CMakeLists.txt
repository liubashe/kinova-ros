cmake_minimum_required(VERSION 3.14)
project(j2s7s300_ikfast)

find_package(ament_cmake REQUIRED)

message(STATUS "j2s7s300_ikfast: plugin library not built; MoveIt 2 IKFast migration pending")

install(
  FILES j2s7s300_robot_arm_moveit_ikfast_plugin_description.xml
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
