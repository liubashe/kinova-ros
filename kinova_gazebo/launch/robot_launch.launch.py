"""Gazebo Classic + spawn Kinova URDF. Install: sudo apt install ros-humble-gazebo-ros ros-humble-gazebo-plugins"""

import os
import subprocess
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    def launch_setup(context, *args, **kwargs):
        rt = LaunchConfiguration('kinova_robotType').perform(context)
        rn = LaunchConfiguration('kinova_robotName').perform(context)
        pkg_desc = get_package_share_directory('kinova_description')
        pkg_gz = get_package_share_directory('kinova_gazebo')
        xacro_path = os.path.join(pkg_desc, 'urdf', f'{rt}_standalone.xacro')
        world = os.path.join(pkg_gz, 'worlds', 'jaco.world')

        robot_description = subprocess.check_output(['xacro', xacro_path], text=True)

        fd, urdf_path = tempfile.mkstemp(suffix='.urdf', prefix='kinova_gazebo_')
        with os.fdopen(fd, 'w') as f:
            f.write(robot_description)

        try:
            gazebo_share = get_package_share_directory('gazebo_ros')
        except LookupError as e:
            raise RuntimeError(
                'Package gazebo_ros not found. Install: sudo apt install ros-humble-gazebo-ros'
            ) from e

        gazebo_launch = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(gazebo_share, 'launch', 'gazebo.launch.py')),
            launch_arguments={
                'world': world,
                'verbose': 'false',
            }.items(),
        )

        from launch_ros.actions import Node

        spawn = Node(
            package='gazebo_ros',
            executable='spawn_entity.py',
            arguments=['-entity', rn, '-file', urdf_path],
            output='screen',
        )

        rsp = Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name=f'{rn}_robot_state_publisher',
            parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
        )

        return [gazebo_launch, rsp, spawn]

    return LaunchDescription([
        DeclareLaunchArgument('kinova_robotType', default_value='j2n6s300'),
        DeclareLaunchArgument('kinova_robotName', default_value=LaunchConfiguration('kinova_robotType')),
        OpaqueFunction(function=launch_setup),
    ])
