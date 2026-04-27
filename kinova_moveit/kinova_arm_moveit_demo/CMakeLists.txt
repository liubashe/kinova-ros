cmake_minimum_required(VERSION 3.14)
project(kinova_arm_moveit_demo)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)

add_executable(motion_plan src/motion_plan.cpp)
ament_target_dependencies(motion_plan rclcpp moveit_ros_planning_interface)

install(TARGETS motion_plan DESTINATION lib/${PROJECT_NAME})

ament_package()
