cmake_minimum_required(VERSION 3.14)
project(kinova_driver)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(angles REQUIRED)
find_package(control_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(interactive_markers REQUIRED)
find_package(kinova_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(Boost REQUIRED COMPONENTS thread)

link_directories(${PROJECT_SOURCE_DIR}/lib/${CMAKE_LIBRARY_ARCHITECTURE})

include_directories(include)

set(KINOVA_DRIVER_SOURCES
  src/kinova_api.cpp
  src/kinova_arm.cpp
  src/kinova_comm.cpp
  src/kinova_tool_pose_action.cpp
  src/kinova_joint_angles_action.cpp
  src/kinova_fingers_action.cpp
  src/kinova_ros_types.cpp
  src/kinova_joint_trajectory_controller.cpp
)

add_library(${PROJECT_NAME} SHARED ${KINOVA_DRIVER_SOURCES})
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

ament_target_dependencies(${PROJECT_NAME}
  angles
  control_msgs
  geometry_msgs
  interactive_markers
  kinova_msgs
  rclcpp
  rclcpp_action
  sensor_msgs
  std_msgs
  tf2
  tf2_geometry_msgs
  tf2_ros
  trajectory_msgs
  visualization_msgs
)
target_link_libraries(${PROJECT_NAME} ${Boost_LIBRARIES} dl)

add_executable(kinova_arm_driver src/nodes/kinova_arm_driver.cpp)
ament_target_dependencies(kinova_arm_driver rclcpp kinova_msgs)
target_link_libraries(kinova_arm_driver ${PROJECT_NAME})

add_executable(kinova_tf_updater
  src/nodes/kinova_tf_updater.cpp
  src/kinova_arm_kinematics.cpp)
ament_target_dependencies(kinova_tf_updater rclcpp tf2_ros tf2_geometry_msgs geometry_msgs kinova_msgs tf2)
target_link_libraries(kinova_tf_updater ${PROJECT_NAME})

add_executable(kinova_interactive_control src/nodes/kinova_interactive_control.cpp)
ament_target_dependencies(kinova_interactive_control
  rclcpp rclcpp_action interactive_markers visualization_msgs geometry_msgs tf2 tf2_geometry_msgs kinova_msgs)
target_link_libraries(kinova_interactive_control ${PROJECT_NAME})

add_executable(joint_trajectory_action_server
  src/joint_trajectory_action/joint_trajectory_action_server.cpp)
ament_target_dependencies(joint_trajectory_action_server
  rclcpp rclcpp_action control_msgs trajectory_msgs)

add_executable(gripper_command_action_server
  src/joint_trajectory_action/gripper_command_action_server.cpp)
ament_target_dependencies(gripper_command_action_server
  rclcpp rclcpp_action control_msgs kinova_msgs)

install(TARGETS ${PROJECT_NAME} kinova_arm_driver kinova_tf_updater kinova_interactive_control
  joint_trajectory_action_server gripper_command_action_server
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME})

install(FILES
  lib/${CMAKE_LIBRARY_ARCHITECTURE}/USBCommLayerUbuntu.so
  lib/${CMAKE_LIBRARY_ARCHITECTURE}/USBCommandLayerUbuntu.so
  lib/${CMAKE_LIBRARY_ARCHITECTURE}/EthCommLayerUbuntu.so
  lib/${CMAKE_LIBRARY_ARCHITECTURE}/EthCommandLayerUbuntu.so
  DESTINATION lib)

install(DIRECTORY include/
  DESTINATION include)

ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME})
ament_export_dependencies(
  angles
  control_msgs
  geometry_msgs
  interactive_markers
  kinova_msgs
  rclcpp
  rclcpp_action
  sensor_msgs
  tf2
  tf2_geometry_msgs
  tf2_ros
  trajectory_msgs
  visualization_msgs
)

ament_package()
