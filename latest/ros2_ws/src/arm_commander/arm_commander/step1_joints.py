#!/usr/bin/env python3
"""07/step1_joints.py — 関節角度を指定してアームを動かす"""
import time
import rclpy
from rclpy.logging import get_logger
from moveit.core.robot_state import RobotState
from moveit.planning import MoveItPy

def drop_stalled_points(trajectory, reference_state) -> int:
    """時刻が進んでいない点を軌道から取り除き、落とした個数を返す(⑤)"""
    msg = trajectory.get_robot_trajectory_msg()
    points = msg.joint_trajectory.points
    kept = points[:1]
    for point in points[1:]:
        prev, now = kept[-1].time_from_start, point.time_from_start
        if (now.sec, now.nanosec) > (prev.sec, prev.nanosec):
            kept.append(point)
    dropped = len(points) - len(kept)
    if dropped:
        msg.joint_trajectory.points = kept
        trajectory.set_robot_trajectory_msg(reference_state, msg)
    return dropped

def plan_and_execute(robot, group, logger) -> bool:
    """計画し、成功したら実行する"""
    plan_result = group.plan()
    if not plan_result:
        logger.error("計画失敗:そのゴールへ到達する軌道が見つかりません")
        return False
    trajectory = plan_result.trajectory
    dropped = drop_stalled_points(trajectory, group.get_start_state())
    if dropped:
        logger.warn(f"時刻が重複した点を {dropped} 個落としました(⑤)")
    robot.execute(trajectory, controllers=[])
    return True

def main():
    rclpy.init()
    logger = get_logger("arm_commander")

    # MoveIt2 一式を、このプロセスの中に取り込む
    robot = MoveItPy(node_name="arm_commander")
    arm = robot.get_planning_component("arm")
    logger.info("MoveItPy 起動完了")
    time.sleep(3.0)   # コントローラへの接続待ち(①の解説を参照)

    # ゴール姿勢を RobotState として組み立てる
    goal = RobotState(robot.get_robot_model())
    goal.set_to_default_values()
    goal.joint_positions = {
        "joint_1": 0.0, "joint_2": 0.5, "joint_3": 1.3,
        "joint_4": 0.4, "joint_5": 0.0,
    }
    goal.update()

    arm.set_start_state_to_current_state()
    arm.set_goal_state(robot_state=goal)
    plan_and_execute(robot, arm, logger)

    # 直立姿勢にして終わる
    arm.set_start_state_to_current_state()
    goal.joint_positions = {f"joint_{i}": 0.0 for i in range(1, 6)}
    goal.update()
    arm.set_goal_state(robot_state=goal)
    plan_and_execute(robot, arm, logger)

    rclpy.shutdown()


if __name__ == "__main__":
    main()
