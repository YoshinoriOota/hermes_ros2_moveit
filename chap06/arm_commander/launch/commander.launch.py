"""07/commander.launch.py — moveit_py スクリプトに MoveIt 設定一式を渡して起動"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder

def generate_launch_description():
    moveit_config = (
        MoveItConfigsBuilder("my_arm", package_name="arm_moveit_config")
        .moveit_cpp(file_path=os.path.join(
            get_package_share_directory("arm_commander"),
            "config", "moveit_py.yaml"))
        .to_moveit_configs()
    )
    return LaunchDescription([
        DeclareLaunchArgument("script", default_value="step1_joints"),
        Node(
            package="arm_commander",
            executable=LaunchConfiguration("script"),
            parameters=[moveit_config.to_dict()],
            output="screen",
        ),
    ])
