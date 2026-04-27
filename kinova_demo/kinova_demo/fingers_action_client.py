#!/usr/bin/env python3
"""Send a sample finger goal (SetFingersPosition action) — ROS 2."""

import argparse
import sys

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node

from kinova_msgs.action import SetFingersPosition


def main(argv=None):
    parser = argparse.ArgumentParser()
    parser.add_argument('prefix', nargs='?', default='j2n6s300')
    args = parser.parse_args(argv)

    rclpy.init(args=argv)
    node = Node('fingers_action_client')
    action_name = f'/{args.prefix}_driver/fingers_action/finger_positions'
    client = ActionClient(node, SetFingersPosition, action_name)

    if not client.wait_for_server(timeout_sec=10.0):
        node.get_logger().error('Action server not available: %s' % action_name)
        return 1

    goal = SetFingersPosition.Goal()
    goal.fingers.finger1 = 1000.0
    goal.fingers.finger2 = 1000.0
    goal.fingers.finger3 = 1000.0

    future = client.send_goal_async(goal)
    rclpy.spin_until_future_complete(node, future)
    gh = future.result()
    if not gh.accepted:
        node.get_logger().error('Goal rejected')
        return 1
    rclpy.spin_until_future_complete(node, gh.get_result_async())
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
