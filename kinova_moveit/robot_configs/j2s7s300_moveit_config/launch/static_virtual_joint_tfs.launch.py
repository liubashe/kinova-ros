import os

from ament_index_python.packages import get_package_share_directory
from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launches import generate_static_virtual_joint_tfs_launch


def generate_launch_description():
    description_pkg = get_package_share_directory("kinova_description")
    moveit_config = (
        MoveItConfigsBuilder("j2s7s300", package_name="j2s7s300_moveit_config")
        .robot_description(
            file_path=os.path.join(description_pkg, "urdf", "j2s7s300_standalone.xacro")
        )
        .robot_description_semantic(file_path="config/j2s7s300.srdf")
        .trajectory_execution(file_path="config/moveit_controllers.yaml")
        .planning_pipelines(pipelines=["ompl"])
        .to_moveit_configs()
    )
    return generate_static_virtual_joint_tfs_launch(moveit_config)
