#!/usr/bin/env python3
"""step2_pose.py — 現在位置の20 mm下を目標に先端を動かす"""
import time

import rclpy
from rclpy.logging import get_logger
from moveit.core.robot_state import RobotState
from moveit.core.kinematic_constraints import construct_link_constraint
from moveit.planning import MoveItPy

from arm_commander.step1_joints import plan_and_execute   # 手順再利用


def main():
    rclpy.init()
    logger = get_logger("arm_commander")
    robot = MoveItPy(node_name="arm_commander")
    arm = robot.get_planning_component("arm")
    time.sleep(3.0)   # コントローラへの接続待ち

    # --- 準備姿勢へ ---
    goal = RobotState(robot.get_robot_model())
    goal.set_to_default_values()
    goal.joint_positions = {
        "joint_1": 0.0, "joint_2": 0.5, "joint_3": 1.3,
        "joint_4": 0.4, "joint_5": 0.0,
    }
    goal.update()
    arm.set_start_state_to_current_state()
    arm.set_goal_state(robot_state=goal)
    if not plan_and_execute(robot, arm, logger):
        logger.error("構えの姿勢へ移動できませんでした")
        rclpy.shutdown()
        return

    time.sleep(3.0)   # 準備姿勢で一旦停止する

    # --- いまの先端位置を読む ---
    arm.set_start_state_to_current_state()
    start = arm.get_start_state()
    tip = start.get_pose("tool_tip")
    logger.info(f"現在の先端: x={tip.position.x:.3f} "
                f"y={tip.position.y:.3f} z={tip.position.z:.3f} [m]")

    # --- 現在位置の20 mm下を中心とする、半径5 mmの位置制約 ---
    constraint = construct_link_constraint(
        link_name="tool_tip",
        source_frame="base_link",
        cartesian_position=[
            tip.position.x,
            tip.position.y,
            tip.position.z - 0.020,
        ],
        cartesian_position_tolerance=0.005,
    )
    arm.set_goal_state(motion_plan_constraints=[constraint])
    if not plan_and_execute(robot, arm, logger):
        logger.error("目標位置への計画または実行に失敗しました")

    rclpy.shutdown()


if __name__ == "__main__":
    main()
