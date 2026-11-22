from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction,
                            IncludeLaunchDescription, OpaqueFunction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter
from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launches import (      # generate_demo_launch の中身
    generate_static_virtual_joint_tfs_launch,
    generate_rsp_launch,
    generate_move_group_launch,
    generate_moveit_rviz_launch,
    generate_spawn_controllers_launch,
)


def launch_setup(context, *args, **kwargs):
    use_mock   = LaunchConfiguration("use_mock").perform(context)
    use_gazebo = LaunchConfiguration("use_gazebo").perform(context)
    gazebo = use_gazebo.lower() in ("true", "1")

    moveit_config = (
        MoveItConfigsBuilder("my_arm", package_name="arm_moveit_config")
        .robot_description(mappings={"use_mock":   use_mock,
                                     "use_gazebo": use_gazebo})  # xacro へ渡す
        .to_moveit_configs()
    )

    entities = []
    if gazebo:
        # 時計を Gazebo に合わせる。以降に起動するノード全部に効く
        entities.append(SetParameter(name="use_sim_time", value=True))

    entities += [
        generate_static_virtual_joint_tfs_launch(moveit_config),
        generate_rsp_launch(moveit_config),
        generate_move_group_launch(moveit_config),
        GroupAction([generate_moveit_rviz_launch(moveit_config)],
                    condition=IfCondition(LaunchConfiguration("use_rviz"))),
    ]

    if gazebo:
        # Gazebo 本体を起動し、robot_description を読み込む
        gz_launch = Path(get_package_share_directory("ros_gz_sim")) \
                    / "launch" / "gz_sim.launch.py"
        entities += [
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(gz_launch)),
                launch_arguments={"gz_args": LaunchConfiguration("gz_args")}.items(),
            ),
            Node(package="ros_gz_sim", executable="create",
                 arguments=["-topic", "robot_description", "-name", "my_arm"],
                 output="screen"),
            Node(package="ros_gz_bridge", executable="parameter_bridge",
                 arguments=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"],
                 output="screen"),
        ]
    else:
        # Gazebo 以外のときは ros2_control_node を起動する(generate_demo_launch と同じ)
        entities.append(Node(
            package="controller_manager",
            executable="ros2_control_node",
            parameters=[str(moveit_config.package_path / "config/ros2_controllers.yaml")],
            remappings=[("/controller_manager/robot_description", "/robot_description")],
        ))

    # spawner は Gazebo でも起動する。Gazebo 内の controller_manager に
    # コントローラを読み込ませるのも spawner の役目だから
    entities.append(generate_spawn_controllers_launch(moveit_config))
    return entities


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("use_mock",   default_value="true"),
        DeclareLaunchArgument("use_gazebo", default_value="false"),  # 追加
        DeclareLaunchArgument("use_rviz",   default_value="true"),
        DeclareLaunchArgument("gz_args",    default_value="-r empty.sdf"),
        OpaqueFunction(function=launch_setup),
    ])
