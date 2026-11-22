#!/usr/bin/env python3
"""07/commander.py — 全てのアーム操作を束ねるクラス"""
import time
import rclpy
from rclpy.logging import get_logger
from moveit.core.robot_state import RobotState
from moveit.core.kinematic_constraints import construct_link_constraint
from moveit.planning import MoveItPy, PlanRequestParameters

from arm_commander.step1_joints import drop_stalled_points   

GRIP_OPEN = 0.5      # 0.0〜1.31の範囲内の暫定値。実測値に置き換える
GRIP_CLOSE = 0.0


class ArmCommander:
    def __init__(self):
        self.logger = get_logger("arm_commander")
        self.speed = 0.2   # 軌道計画時の速度倍率(実行中に変えられる)
        self.robot = MoveItPy(node_name="arm_commander")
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

    # ---- 公開API ----
    def move_joints(self, positions: dict) -> bool:
        """関節角度を直接指定して動かす"""
        self.arm.set_start_state_to_current_state()
        self.arm.set_goal_state(robot_state=self._joint_goal(positions))
        return self._go(self.arm)

    def move_to_pose(self, x: float, y: float, z: float) -> bool:
        """先端を指定位置の半径5 mm以内へ。向きは指定しない"""
        self.arm.set_start_state_to_current_state()
        constraint = construct_link_constraint(
            link_name="tool_tip", source_frame="base_link",
            cartesian_position=[x, y, z],
            cartesian_position_tolerance=0.005)
        self.arm.set_goal_state(motion_plan_constraints=[constraint])
        return self._go(self.arm)

    def move_named(self, name: str) -> bool:
        """名前付きポーズへ home / ready / carry"""
        self.arm.set_start_state_to_current_state()
        self.arm.set_goal_state(configuration_name=name)
        return self._go(self.arm)

    def grip(self, close: bool) -> bool:
        """グリッパーを閉じる/開く"""
        value = GRIP_CLOSE if close else GRIP_OPEN
        return self.grip_to(value)

    def grip_to(self, value: float) -> bool:
        """検証済みの角度[rad]をグリッパーへ指令する"""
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
