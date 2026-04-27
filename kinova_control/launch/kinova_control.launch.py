"""Load controller YAML and optional nodes (ros2_control wiring is simulation-specific)."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    def setup(context, *args, **kwargs):
        rn = LaunchConfiguration('kinova_robotName').perform(context)
        pkg = get_package_share_directory('kinova_control')
        yaml_file = os.path.join(pkg, 'config', f'{rn}_control.yaml')
        # Parameters are typically loaded by ros2_control / gazebo launch; this file keeps parity with ROS1 layout.
        from launch_ros.actions import Node
        return [
            Node(
                package='robot_state_publisher',
                executable='robot_state_publisher',
                name=f'{rn}_robot_state_publisher',
                output='screen',
                remappings=[
                    ('joint_states', f'/{rn}/joint_states'),
                ],
            ),
        ]

    return LaunchDescription([
        DeclareLaunchArgument('kinova_robotType', default_value='j2n6s300'),
        DeclareLaunchArgument('kinova_robotName', default_value=LaunchConfiguration('kinova_robotType')),
        OpaqueFunction(function=setup),
    ])
