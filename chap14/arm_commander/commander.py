#!/usr/bin/env python3
"""07/commander.py — 全てのアーム操作を束ねるクラス"""
import math
import time
import rclpy
from rclpy.logging import get_logger
from moveit.core.robot_state import RobotState
from moveit.core.kinematic_constraints import construct_link_constraint
from moveit.planning import MoveItPy, PlanRequestParameters

from arm_commander.step1_joints import drop_stalled_points   

GRIP_OPEN = 1.04        # 全開の角度 (rad)
GRIP_CLOSE = 0.13       # 全閉の角度 (rad)。爪が接触する角度

# 第14章 14.6.3: 到達誤差（XY）と沈み込み（Z）の補正。係数の導出は付録G（14.4節の21点から同定）
# 有効範囲: r = 0.15〜0.27 m、z = 0.03〜0.15 m
REACH_SCALE = -0.0344     # 伸ばした距離に比例する不足分 [-]
REACH_OFFSET = -0.00012   # 一定の不足分 [m]
REACH_LATERAL = 0.01685   # 左右非対称項の振幅 [m]。0.0 で無効化できる
YAW_SCALE = 0.9650        # 指令方位角に対する実機方位角の比 [-]
SAG_A = 0.1399            # 沈み込み: 距離 r に対する係数 [-]
SAG_Z = 0.1041            # 沈み込み: 高さ z に対する係数 [-]
SAG_B = -0.0192           # 沈み込み: 切片 [m]
SAG_MAX = 0.040           # 沈み込み補正量の上限 [m]

# 第14章 14.7.2: グリッパーの間隔と角度の対応
GRIP_MM_AMP    = 68.46  # 正弦の振幅 (mm)
GRIP_MM_SCALE  = 0.8425 # 指定角度(rad) を正弦の位相へ換算する係数
GRIP_MM_OFFSET = -7.32  # 間隔の式の定数項 (mm)

GRIP_OPEN_MARGIN = 22.0 # 開く時のマージン (mm)
GRIP_CLOSE_MARGIN =  6.0 # 閉じる時のマージン (mm)


class ArmCommander:
    def __init__(self, config_dict: dict | None = None):  # 引数を追加
        self.logger = get_logger("arm_commander")
        self.speed = 0.2   # 軌道計画時の速度倍率(実行中に変えられる)
        self.robot = MoveItPy(node_name="arm_commander", 
                              config_dict=config_dict)    # パラメータを直接渡す
        self.arm = self.robot.get_planning_component("arm")
        self.gripper = self.robot.get_planning_component("gripper")
        time.sleep(3.0)   # コントローラへの接続待ち
        self.logger.info("ArmCommander 準備完了")

    # ---- 内部API ----
    def _go(self, group) -> bool:
        params = PlanRequestParameters(self.robot, "")   # 第2引数は空文字
        params.max_velocity_scaling_factor = self.speed  # set_speed を有効にする
        plan_result = group.plan(single_plan_parameters=params)
        if not plan_result:
            self.logger.error("計画失敗")
            return False
        trajectory = plan_result.trajectory
        drop_stalled_points(trajectory, group.get_start_state())

        result = self.robot.execute(trajectory, controllers=[])
        status = str(getattr(result, "status", "")).upper()   # status の抽出
        if status != "SUCCEEDED":                             # 成否の判定
            self.logger.error(f"軌道実行失敗: status={status!r}")
            return False
        return True

    def _joint_goal(self, positions: dict) -> RobotState:
        goal = RobotState(self.robot.get_robot_model())
        goal.set_to_default_values()
        goal.joint_positions = positions
        goal.update()
        return goal

    def _compensate_pose(
        self, x: float, y: float, z: float
    ) -> tuple[float, float, float]:
        """物理目標をIK用目標へ補正する。単位はm。"""
        reach = math.hypot(x, y)
        if reach < 1e-6:
            ik_x, ik_y = x, y
        else:
            th_ik = math.atan2(y, x) / YAW_SCALE
            r_ik = (reach - REACH_OFFSET - REACH_LATERAL * math.sin(th_ik)) / (1.0 + REACH_SCALE)
            ik_x = r_ik * math.cos(th_ik)
            ik_y = r_ik * math.sin(th_ik)
        z_correction = SAG_A * reach + SAG_Z * z + SAG_B
        z_correction = max(0.0, min(z_correction, SAG_MAX))
        return ik_x, ik_y, z + z_correction

    @staticmethod
    def _rad_for_gripperstroke(mm: float) -> float:
        """欲しい間隔[mm]から開き角[rad]を返す。範囲外は GRIP_CLOSE〜GRIP_OPEN に収める"""
        ratio = (mm - GRIP_MM_OFFSET) / GRIP_MM_AMP
        rad = math.asin(max(0.0, min(ratio, 1.0))) / GRIP_MM_SCALE
        return max(GRIP_CLOSE, min(rad, GRIP_OPEN))

    # ---- 公開API ----
    def move_joints(self, positions: dict) -> bool:
        """関節角度を直接指定して動かす"""
        self.arm.set_start_state_to_current_state()
        self.arm.set_goal_state(robot_state=self._joint_goal(positions))
        return self._go(self.arm)

    def move_to_pose(self, x: float, y: float, z: float) -> bool:
        """先端を指定位置の半径5 mm以内へ。向きは指定しない。
        (x, y, z) は物理目標。IK には補正後の座標を渡す"""
        ik_x, ik_y, ik_z = self._compensate_pose(x, y, z)
        self.logger.info(f"目標座標: ({x:.3f}, {y:.3f}, {z:.3f}) m / "
                         f"IK座標: ({ik_x:.3f}, {ik_y:.3f}, {ik_z:.3f}) m")
        self.arm.set_start_state_to_current_state()
        constraint = construct_link_constraint(
            link_name="tool_tip", source_frame="base_link",
            cartesian_position=[ik_x, ik_y, ik_z],
            cartesian_position_tolerance=0.005)
        self.arm.set_goal_state(motion_plan_constraints=[constraint])
        return self._go(self.arm)

    def move_named(self, name: str) -> bool:
        """名前付きポーズへ home / ready / carry"""
        self.arm.set_start_state_to_current_state()
        self.arm.set_goal_state(configuration_name=name)
        return self._go(self.arm)

    def grip(self, close: bool, stroke_mm: float | None = None) -> bool:
        """グリッパーを閉じる/開く"""
        if close:
            if stroke_mm is not None:
                value = self._rad_for_gripperstroke(stroke_mm - GRIP_CLOSE_MARGIN)
            else:
                value = GRIP_CLOSE
        elif stroke_mm is not None:
            value = self._rad_for_gripperstroke(stroke_mm + GRIP_OPEN_MARGIN)
        else:
            value = GRIP_OPEN

        self.gripper.set_start_state_to_current_state()
        self.gripper.set_goal_state(
            robot_state=self._joint_goal({"gripper_joint": value}))
        return self._go(self.gripper)

    def get_state(self) -> dict:
        """現在の姿勢を報告する(第8章の get_state ツール)"""
        self.arm.set_start_state_to_current_state()
        state = self.arm.get_start_state()
        tip = state.get_pose("tool_tip")
        return {
            "joints": {name: round(float(v), 3)
                       for name, v in state.joint_positions.items()},
            "tip": {"x": round(tip.position.x, 3),
                    "y": round(tip.position.y, 3),
                    "z": round(tip.position.z, 3)},
        }


def main():
    """デモ:掴んで運ぶ一連の動作"""
    rclpy.init()
    c = ArmCommander()

    c.move_named("ready")
    print("state:", c.get_state())
    c.grip(close=False)                 # 開く
    tip = c.get_state()["tip"]
    c.move_to_pose(tip["x"], tip["y"], tip["z"]-0.020)  # 現在位置の20mm下が目標
    c.grip(close=True)                  # 掴む
    c.move_named("carry")               # 抱えて
    c.move_named("ready")               # 構えに戻す
    c.grip(close=False)                 # 離す
    c.move_named("home")                # 直立姿勢
    c.grip(close=True)                  # 閉じる
    
    rclpy.shutdown()


if __name__ == "__main__":
    main()
