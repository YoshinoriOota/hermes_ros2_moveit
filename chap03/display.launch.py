from launch import LaunchDescription
from launch.substitutions import Command, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    urdf_path = PathJoinSubstitution(
        [FindPackageShare('arm_description'), 'urdf', 'arm.urdf.xacro'])
    robot_description = ParameterValue(
        Command(['xacro ', urdf_path]), value_type=str)
    # 追加
    rviz_config = PathJoinSubstitution(
        [FindPackageShare('arm_description'), 'rviz', 'display.rviz'])

    return LaunchDescription([
        Node(package='robot_state_publisher',
             executable='robot_state_publisher',
             parameters=[{'robot_description': robot_description}]),
        Node(package='joint_state_publisher_gui',
             executable='joint_state_publisher_gui'),
        # 変更
        Node(package='rviz2', 
             executable='rviz2', 
             arguments=['-d', rviz_config]),
    ])
