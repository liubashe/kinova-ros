#!/usr/bin/env python3
"""Send a sample Cartesian goal (ArmPose action) — ROS 2."""

import argparse
import sys

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node

from geometry_msgs.msg import Point, PoseStamped, Quaternion
from kinova_msgs.action import ArmPose


def main(argv=None):
    parser = argparse.ArgumentParser()
    parser.add_argument('prefix', nargs='?', default='j2n6s300', help='Robot name prefix, e.g. j2n6s300')
    args = parser.parse_args(argv)

    rclpy.init(args=argv)
    node = Node('pose_action_client')
    action_name = f'/{args.prefix}_driver/pose_action/tool_pose'
    client = ActionClient(node, ArmPose, action_name)

    if not client.wait_for_server(timeout_sec=10.0):
        node.get_logger().error('Action server not available: %s' % action_name)
        return 1

    goal = ArmPose.Goal()
    goal.pose = PoseStamped()
    goal.pose.header.frame_id = args.prefix + '_link_base'
    goal.pose.pose.position = Point(x=0.4, y=-0.25, z=0.45)
    goal.pose.pose.orientation = Quaternion(x=0.0, y=0.0, z=0.0, w=1.0)

    future = client.send_goal_async(goal)
    rclpy.spin_until_future_complete(node, future)
    gh = future.result()
    if not gh.accepted:
        node.get_logger().error('Goal rejected')
        return 1
    rclpy.spin_until_future_complete(node, gh.get_result_async())
    node.get_logger().info('Done')
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
