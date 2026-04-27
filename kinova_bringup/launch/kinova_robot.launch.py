"""Bring up Kinova driver + robot_state_publisher (optional URDF)."""

import os
import subprocess

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, OpaqueFunction
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_bringup = get_package_share_directory('kinova_bringup')
    robot_params = os.path.join(pkg_bringup, 'launch', 'config', 'robot_parameters.yaml')

    use_urdf = LaunchConfiguration('use_urdf')
    kinova_robot_type = LaunchConfiguration('kinova_robotType')
    kinova_robot_name = LaunchConfiguration('kinova_robotName')
    kinova_serial = LaunchConfiguration('kinova_robotSerial')
    use_jaco_v1_fingers = LaunchConfiguration('use_jaco_v1_fingers')
    feedback_rate = LaunchConfiguration('feedback_publish_rate')
    respawn_driver = LaunchConfiguration('respawn_driver')

    def launch_setup(context, *args, **kwargs):
        rt = kinova_robot_type.perform(context)
        rn = kinova_robot_name.perform(context)
        pkg_desc = get_package_share_directory('kinova_description')
        xacro_path = os.path.join(pkg_desc, 'urdf', f'{rt}_standalone.xacro')
        try:
            robot_description = subprocess.check_output(
                ['xacro', xacro_path], text=True, stderr=subprocess.PIPE)
        except (subprocess.CalledProcessError, FileNotFoundError) as e:
            raise RuntimeError(f'Failed to process {xacro_path}: {e}') from e

        driver = Node(
            package='kinova_driver',
            executable='kinova_arm_driver',
            name=f'{rn}_driver',
            output='screen',
            arguments=[rt],
            parameters=[
                robot_params,
                {
                    'serial_number': kinova_serial.perform(context),
                    'robot_name': rn,
                    'robot_type': rt,
                    'use_jaco_v1_fingers': use_jaco_v1_fingers.perform(context).lower() == 'true',
                    'status_interval_seconds': float(feedback_rate.perform(context)),
                },
            ],
            respawn=respawn_driver.perform(context).lower() == 'true',
        )

        tf_updater = Node(
            package='kinova_driver',
            executable='kinova_tf_updater',
            name=f'{rn}_tf_updater',
            output='screen',
            arguments=[rt],
            parameters=[{'base_frame': 'root'}],
            remappings=[
                ('in/joint_angles', f'/{rn}_driver/out/joint_angles'),
            ],
        )

        rsp = Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name=f'{rn}_state_publisher',
            parameters=[{'robot_description': robot_description}],
            remappings=[
                ('joint_states', f'/{rn}_driver/out/joint_state'),
            ],
        )

        return [driver, GroupAction([tf_updater], condition=UnlessCondition(use_urdf)),
                GroupAction([rsp], condition=IfCondition(use_urdf))]

    return LaunchDescription([
        DeclareLaunchArgument('use_urdf', default_value='true'),
        DeclareLaunchArgument('kinova_robotType', default_value='j2n6s300'),
        DeclareLaunchArgument('kinova_robotName', default_value=LaunchConfiguration('kinova_robotType')),
        DeclareLaunchArgument('kinova_robotSerial', default_value='not_set'),
        DeclareLaunchArgument('use_jaco_v1_fingers', default_value='false'),
        DeclareLaunchArgument('feedback_publish_rate', default_value='0.1'),
        DeclareLaunchArgument('respawn_driver', default_value='false'),
        OpaqueFunction(function=launch_setup),
    ])
