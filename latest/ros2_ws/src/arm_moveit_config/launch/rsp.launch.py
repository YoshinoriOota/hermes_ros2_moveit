from launch import LaunchDescription                              # 追加
from launch.actions import DeclareLaunchArgument, OpaqueFunction  # 追加
from launch.substitutions import LaunchConfiguration              # 追加
from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launches import generate_rsp_launch

# 関数追加（OpaqueFunctionに設定する関数）
def launch_setup(context, *args, **kwargs):
    # use_mock を xacro の $(arg use_mock) へ渡す。ここで作られた URDF が
    # /robot_description として配信され、controller_manager もこれを読む。
    use_mock = LaunchConfiguration("use_mock").perform(context)
    moveit_config = (
        MoveItConfigsBuilder("my_arm", package_name="arm_moveit_config")
        .robot_description(mappings={"use_mock": use_mock})
        .to_moveit_configs()
    )
    return generate_rsp_launch(moveit_config).entities

# 変更
def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "use_mock", default_value="true",
            description="Selector GenericSystem / PicoSystem"),
        OpaqueFunction(function=launch_setup),
    ])

# def generate_launch_description():
#     moveit_config = MoveItConfigsBuilder("my_arm", package_name="arm_moveit_config").to_moveit_configs()
#     return generate_rsp_launch(moveit_config)
