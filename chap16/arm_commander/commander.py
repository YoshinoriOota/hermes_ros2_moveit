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
GRIP_CLOSE_MARGIN =  10.0 # 閉じる時のマージン (mm)

ARM_JOINTS = ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5"]
IK_TIMEOUT = 0.5        # IK を解くのに使う時間の上限 [秒]

# 爪を物の辺に合わせるときに使う
WRIST_STEP_DEG = 1.0     # J5 を探す刻み [度]
WRIST_LIMIT_DEG = 88.0   # J5 を回してよい範囲 [度]。可動域 ±90° の手前で止める


def jaw_direction(robot_model, q: dict) -> tuple[float, float]:
    """関節角 q のとき、爪が閉じる向きを机の上の単位ベクトルで返す"""
    state = RobotState(robot_model)
    state.set_to_default_values()
    state.set_joint_group_positions("arm", [q[n] for n in ARM_JOINTS])
    state.update()
    left = state.get_pose("gripper_left_link").position
    right = state.get_pose("gripper_right_link").position
    dx, dy = left.x - right.x, left.y - right.y
    n = math.hypot(dx, dy)
    return dx / n, dy / n


def wrist_for_axes(robot_model, q: dict,
                   axes: list[tuple[float, float]]) -> float | None:
    """爪が axes のどれかの向きに閉じる J5[rad] を、小さい回転から探して返す"""
    best = None
    steps = int(WRIST_LIMIT_DEG / WRIST_STEP_DEG)
    for i in sorted(range(-steps, steps + 1), key=abs):   # 0, ±1, ±2 ... の順
        wrist = math.radians(i * WRIST_STEP_DEG)
        jx, jy = jaw_direction(robot_model, {**q, "joint_5": wrist})
        # 向きの差を 0〜90° で測る(|cos| が 1 に近いほど合っている)
        err = min(math.degrees(math.acos(min(1.0, abs(jx * ax + jy * ay))))
                  for ax, ay in axes)
        if best is None or err < best[1] - 1e-6:
            best = (wrist, err)
        if err <= WRIST_STEP_DEG / 2:
            return wrist
    return best[0] if best and best[1] <= 2 * WRIST_STEP_DEG else None


class ArmCommander:
    def __init__(self, config_dict: dict | None = None):  # 引数を追加
        self.logger = get_logger("arm_commander")
        self.speed = 0.2   # 軌道計画時の速度倍率(実行中に変えられる)
        self.confirm_cb = None       # 実行前確認の関数(api_server.py が設定する, 16.2)
        self.last_status = "ok"      # 直近の結果(呼び出し側が失敗理由を区別する用)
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
            self.last_status = "planning_failed"
            return False
        # ---- 確認ポイント:計画は済んだ。実行してよいか? (16.2) ----
        if self.confirm_cb is not None and not self.confirm_cb(plan_result):
            self.last_status = "denied"
            return False
        trajectory = plan_result.trajectory
        drop_stalled_points(trajectory, group.get_start_state())

        result = self.robot.execute(trajectory, controllers=[])
        status = str(getattr(result, "status", "")).upper()   # status の抽出
        if status != "SUCCEEDED":                             # 成否の判定
            self.logger.error(f"軌道実行失敗: status={status!r}")
            self.last_status = "execution_failed"
            return False
        self.last_status = "ok"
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
            # ik_x と ik_y を現物あわせで調整する
            ik_x = ik_x - 0.015           # ik_x を調整
            if ik_y > 0.05:               # ik_y を調整（プラス側）
                ik_y = ik_y + 0.005
            elif ik_y < -0.05:            # ik_y を調整（マイナス側）
                ik_y = ik_y - 0.005

        z_correction = SAG_A * reach + SAG_Z * z + SAG_B
        z_correction = max(0.0, min(z_correction, SAG_MAX))
        return ik_x, ik_y, z + z_correction

    @staticmethod
    def _rad_for_gripperstroke(mm: float) -> float:
        """欲しい間隔[mm]から開き角[rad]を返す。範囲外は GRIP_CLOSE〜GRIP_OPEN に収める"""
        ratio = (mm - GRIP_MM_OFFSET) / GRIP_MM_AMP
        rad = math.asin(max(0.0, min(ratio, 1.0))) / GRIP_MM_SCALE
        return max(GRIP_CLOSE, min(rad, GRIP_OPEN))

    def _ik_joints(self, x: float, y: float, z: float) -> dict | None:
        """目標位置の関節角を求め、J5 は 0 にして返す。解が無ければ None。

        位置だけを指定して計画させると、爪の向き(J5)が毎回変わり、
        2 cm の面と 3.5 cm の面のどちらを挟むかが定まらない。
        tool_tip は J5 の回転軸の上にあるので、0 にしても爪先の位置は動かない。
        """
        self.arm.set_start_state_to_current_state()
        start = self.arm.get_start_state()
        pose = start.get_pose("tool_tip")
        pose.position.x, pose.position.y, pose.position.z = \
            self._compensate_pose(x, y, z)

        state = RobotState(self.robot.get_robot_model())
        state.set_to_default_values()
        state.set_joint_group_positions("arm",
                                        start.get_joint_group_positions("arm"))
        state.update()
        if not state.set_from_ik("arm", pose, "tool_tip", IK_TIMEOUT):
            self.logger.error(f"IK 解が見つかりません: ({x:.3f}, {y:.3f}, {z:.3f})")
            return None
        q = list(state.get_joint_group_positions("arm"))
        q[4] = 0.0                      # 爪の向きは毎回同じにする
        return dict(zip(ARM_JOINTS, q))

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

    def move_to_pose_fixed_wrist(self, x: float, y: float, z: float,
                                 wrist: float = 0.0) -> bool:
        """爪の向きを J5=wrist[rad] に固定したまま、指定位置へ動かす"""
        q = self._ik_joints(x, y, z)
        if q is None:
            return False
        q["joint_5"] = wrist
        return self.move_joints(q)

    def wrist_for_axes(self, x: float, y: float, z: float,
                       axes: list[tuple[float, float]]) -> float | None:
        """(x, y, z) で掴むとき、爪が axes のどれかの向きに閉じる J5[rad] を返す。

        axes は机の上の単位ベクトル。いちばん小さい回転で合うものを選ぶ。
        J5 の回し方と爪の向きの関係は、ロボットモデルの順運動学で確かめる。
        """
        q = self._ik_joints(x, y, z)
        if q is None:
            return None
        return wrist_for_axes(self.robot.get_robot_model(), q, axes)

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
