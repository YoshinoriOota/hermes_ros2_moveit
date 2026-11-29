from launch.actions import DeclareLaunchArgument                # 追加
from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launches import generate_demo_launch

# 変更
def generate_launch_description():
    moveit_config = MoveItConfigsBuilder(
        "my_arm", package_name="arm_moveit_config").to_moveit_configs()
    ld = generate_demo_launch(moveit_config)
    # use_mock はここで宣言し、値は rsp.launch.py に引き継がれる
    ld.add_action(DeclareLaunchArgument(
        "use_mock", default_value="true",
        description="Selector GenericSystem / PicoSystem"))
    return ld

# def generate_launch_description():
#     moveit_config = MoveItConfigsBuilder("my_arm", package_name="arm_moveit_config").to_moveit_configs()
#     return generate_demo_launch(moveit_config)
