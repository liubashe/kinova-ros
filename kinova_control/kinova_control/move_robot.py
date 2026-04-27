#!/usr/bin/env python3
"""Publish joint trajectories (Gazebo / ros2_control). ROS 2 port of move_robot.py."""

import argparse
import time

import rclpy
from rclpy.node import Node
from rclpy.utilities import remove_ros_args
from builtin_interfaces.msg import Duration as DurationMsg
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from std_srvs.srv import Empty


def parse_args():
    parser = argparse.ArgumentParser(description='Drive robot joints via trajectory_msgs/JointTrajectory')
    parser.add_argument(
        'kinova_robotType',
        nargs='?',
        default='j2n6s300',
        help='Robot type string, e.g. j2n6s300',
    )
    argv = remove_ros_args()
    return parser.parse_args(argv[1:])


def _dur(sec: float) -> DurationMsg:
    d = DurationMsg()
    d.sec = int(sec)
    d.nanosec = int((sec - d.sec) * 1e9)
    return d


def move_joint(node: Node, jointcmds, prefix: str, nb_joints: int):
    topic_name = f'/{prefix}/effort_joint_trajectory_controller/command'
    pub = node.create_publisher(JointTrajectory, topic_name, 1)
    joint_cmd = JointTrajectory()
    point = JointTrajectoryPoint()
    joint_cmd.header.stamp = node.get_clock().now().to_msg()
    point.time_from_start = _dur(5.0)
    for i in range(0, nb_joints):
        joint_cmd.joint_names.append(prefix + '_joint_' + str(i + 1))
        point.positions.append(float(jointcmds[i]))
        point.velocities.append(0.0)
        point.accelerations.append(0.0)
        point.effort.append(0.0)
    joint_cmd.points.append(point)
    rate = node.create_rate(100.0)
    count = 0
    while count < 50 and rclpy.ok():
        pub.publish(joint_cmd)
        count += 1
        rate.sleep()


def move_fingers(node: Node, jointcmds, prefix: str, nb_joints: int):
    topic_name = f'/{prefix}/effort_finger_trajectory_controller/command'
    pub = node.create_publisher(JointTrajectory, topic_name, 1)
    joint_cmd = JointTrajectory()
    point = JointTrajectoryPoint()
    joint_cmd.header.stamp = node.get_clock().now().to_msg()
    point.time_from_start = _dur(5.0)
    for i in range(0, nb_joints):
        joint_cmd.joint_names.append(prefix + '_joint_finger_' + str(i + 1))
        point.positions.append(float(jointcmds[i]))
        point.velocities.append(0.0)
        point.accelerations.append(0.0)
        point.effort.append(0.0)
    joint_cmd.points.append(point)
    rate = node.create_rate(100.0)
    count = 0
    while count < 500 and rclpy.ok():
        pub.publish(joint_cmd)
        count += 1
        rate.sleep()


def main():
    args = parse_args()
    rclpy.init()
    node = Node('move_robot_using_trajectory_msg')
    prefix = args.kinova_robotType
    nb_joints = int(args.kinova_robotType[3])
    nbfingers = int(args.kinova_robotType[5])

    time.sleep(5.0)

    cli = node.create_client(Empty, '/unpause_physics')
    if cli.wait_for_service(timeout_sec=5.0):
        cli.call_async(Empty.Request())

    if nb_joints == 6:
        move_joint(node, [0.0, 2.9, 1.3, 4.2, 1.4, 0.0], prefix, nb_joints)
        move_fingers(node, [0.0] * nbfingers, prefix, nbfingers)

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
