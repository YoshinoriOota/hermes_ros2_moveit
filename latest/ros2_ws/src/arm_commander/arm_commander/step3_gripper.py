#!/usr/bin/env python3
"""step3_gripper.py — グリッパーの開閉制御"""
import time
import rclpy
from rclpy.logging import get_logger
from moveit.core.robot_state import RobotState
from moveit.planning import MoveItPy

from arm_commander.step1_joints import plan_and_execute

GRIP_OPEN = 0.5    # [rad] 0.0〜1.31の範囲内の暫定値。0=爪が閉じた状態
GRIP_CLOSE = 0.0   # [rad] 同上

def grip(robot, gripper, value: float, logger) -> bool:
    """gripper_joint を指定角度へ動かす"""
    goal = RobotState(robot.get_robot_model())
    goal.set_to_default_values()
    goal.joint_positions = {"gripper_joint": value}
    goal.update()
    gripper.set_start_state_to_current_state()
    gripper.set_goal_state(robot_state=goal)
    return plan_and_execute(robot, gripper, logger)

def main():
    rclpy.init()
    logger = get_logger("arm_commander")
    robot = MoveItPy(node_name="arm_commander")
    gripper = robot.get_planning_component("gripper")
    time.sleep(3.0)   # コントローラへの接続待ち(6.1節①)

    grip(robot, gripper, GRIP_OPEN, logger)   # 開く
    grip(robot, gripper, GRIP_CLOSE, logger)  # 閉じる

    rclpy.shutdown()

if __name__ == "__main__":
    main()
