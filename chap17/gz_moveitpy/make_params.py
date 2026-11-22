import os
import yaml
from ament_index_python.packages import get_package_share_directory
from moveit_configs_utils import MoveItConfigsBuilder

cfg = (
    MoveItConfigsBuilder("my_arm", package_name="arm_moveit_config")
    .robot_description(mappings={"use_gazebo": "true"})   # Gazebo 用の URDF
    .moveit_cpp(file_path=os.path.join(
        get_package_share_directory("arm_commander"), "config", "moveit_py.yaml"))
    .to_moveit_configs()
    .to_dict()
)
cfg["use_sim_time"] = True                               # シミュレーション時刻で動かす
with open(os.path.expanduser("~/gz_moveitpy/moveitpy_params.yaml"), "w") as f:
    yaml.safe_dump({"/**": {"ros__parameters": cfg}}, f, allow_unicode=True)
