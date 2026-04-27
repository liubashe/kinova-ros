cmake_minimum_required(VERSION 3.14)
project(m1n6s300_ikfast)

find_package(ament_cmake REQUIRED)

message(STATUS "m1n6s300_ikfast: plugin library not built; MoveIt 2 IKFast migration pending")

install(
  FILES m1n6s300_mico_arm_moveit_ikfast_plugin_description.xml
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
