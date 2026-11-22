#!/usr/bin/env python3
"""ロボット操作ツール API サーバー (MCP)"""
import functools
import math
import os
import threading
import traceback
from typing import Literal

import rclpy
from ament_index_python.packages import get_package_share_directory
from mcp.server.fastmcp import FastMCP
from moveit_configs_utils import MoveItConfigsBuilder

from arm_commander.commander import ArmCommander, GRIP_CLOSE, GRIP_OPEN

mcp = FastMCP("robot_arm", host="127.0.0.1", port=8000)
arm: ArmCommander = None  # main() で実体化する
_lock = threading.Lock()
_done: list[str] = []
DONE_KEEP = 5

# 第3章のURDFに合わせた関節の受付範囲 [rad]
# グリッパーは joint_6 ではなく gripper_joint（URDFでは 0.0〜1.31 rad）。
JOINT_LIMITS = {f"joint_{i}": (-1.57, 1.57) for i in range(1, 6)}
JOINT_LIMITS["gripper_joint"] = (0.0, 1.31)
# move_joints は腕の5関節だけを受け取り、グリッパーは開閉ツールで操作する。
# 爪先の受付範囲 [m]。実機では測定して合わせ込む
WORKSPACE = {"x": (0.15, 0.25), "y": (-0.20, 0.20), "z": (0.02, 0.25)}
SPEED_MIN, SPEED_MAX = 0.1, 0.5
APPROACH_OFFSET = 0.05  # 対象の上方へ移動する距離 [m]

def build_config() -> dict:
    """第6章のlaunchが行っていたMoveIt 2設定の読み込み"""
    return (
        MoveItConfigsBuilder("my_arm", package_name="arm_moveit_config")
        .moveit_cpp(file_path=os.path.join(
            get_package_share_directory("arm_commander"),
            "config", "moveit_py.yaml"))
        .to_moveit_configs()
        .to_dict()
    )


def _bad_number(*values) -> bool:
    """数値以外・NaN・無限大を弾く"""
    return any(not isinstance(v, (int, float)) or not math.isfinite(v)
               for v in values)


def _err(code: str, message: str) -> dict:
    return {"ok": False, "error": code, "message": message}


def _ok(message: str) -> dict:
    _done.append(message)
    return {"ok": True, "message": message,
            "done": _done[-DONE_KEEP:], "tip": arm.get_state()["tip"]}


def _print_done() -> None:
    print("\n===== 実行した操作 =====")
    for i, message in enumerate(_done, 1):
        print(f"  {i:2d}. {message}")
    print("=" * 24, flush=True)


def guarded(fn):
    """呼び出しを端末へ記録し、例外の詳細は端末へ、LLMには再試行しないための要約を返す"""
    @functools.wraps(fn)
    def wrapper(*args, **kwargs):
        try:
            result = fn(*args, **kwargs)
            print(f"[tool] {fn.__name__}{args}{kwargs} -> "
                  f"ok={result.get('ok')} {result.get('error', '')}", flush=True)
            return result
        except Exception:
            traceback.print_exc()
            return _err("INTERNAL", "サーバー内部でエラーが発生しました。"
                        "再試行せず、ユーザーに報告してください")
    return wrapper


@mcp.tool()
@guarded
def get_state() -> dict:
    """現在の関節角度[rad]と爪先の位置[base_link基準、m]を返す。"""
    return {"ok": True, "state": arm.get_state()}


# 8.5節の基本ツールはここへ追加する

@mcp.tool()
@guarded
def move_named(name: Literal["home", "ready", "carry"]) -> dict:
    """名前付き姿勢へ移動する。home=保管、ready=作業開始、carry=運搬。"""
    if not _lock.acquire(blocking=False):
        return _err("BUSY", "アームは動作中です。完了を待ってください")
    try:
        if not arm.move_named(name):
            return _err("PLANNING_FAILED", f"{name} への軌道の計画または実行に失敗しました")
        result = _ok(f"{name} へ移動しました")
        if name == "home":
            _print_done()
            _done.clear() # home に返ったら作業終了とし、_done はクリアする
        return result
    finally:
        _lock.release()


@mcp.tool()
@guarded
def move_to_pose(x: float, y: float, z: float) -> dict:
    """爪先をbase_link基準の座標[m]へ動かす。x=前、y=左、z=上。
    受付範囲: x 0.15〜0.25、y -0.20〜0.20、z 0.02〜0.25。
    到達位置の許容半径は5 mm。向きや直線移動は保証しない。"""
    if _bad_number(x, y, z):
        return _err("VALIDATION_ERROR", "引数は有限の数値で指定してください")
    for axis, value in zip("xyz", (x, y, z)):
        lo, hi = WORKSPACE[axis]
        if not lo <= value <= hi:
            return _err("VALIDATION_ERROR",
                        f"{axis}={value:.3f} は作業範囲外です。許容は {lo}〜{hi} m")
    if not _lock.acquire(blocking=False):
        return _err("BUSY", "アームは動作中です。完了を待ってください")
    try:
        if not arm.move_to_pose(x, y, z):
            return _err("PLANNING_FAILED", "軌道の計画または実行に失敗しました")
        return _ok(f"({x}, {y}, {z}) へ移動しました")
    finally:
        _lock.release()


@mcp.tool()
@guarded
def move_joints(j1: float, j2: float, j3: float,
                j4: float, j5: float) -> dict:
    """5関節の角度[rad]を直接指定する。各関節の受付範囲は-1.57〜1.57。
    通常はmove_namedかmove_to_poseを優先し、これは微調整に使う。"""
    values = (j1, j2, j3, j4, j5)
    if _bad_number(*values):
        return _err("VALIDATION_ERROR", "引数は有限の数値で指定してください")
    positions = {f"joint_{i}": v for i, v in enumerate(values, 1)}
    for name, value in positions.items():
        lo, hi = JOINT_LIMITS[name]
        if not lo <= value <= hi:
            return _err("VALIDATION_ERROR",
                        f"{name}={value:.3f} は可動域外です。許容は {lo}〜{hi} rad")
    if not _lock.acquire(blocking=False):
        return _err("BUSY", "アームは動作中です。完了を待ってください")
    try:
        if not arm.move_joints(positions):
            return _err("PLANNING_FAILED", "軌道の計画または実行に失敗しました")
        return _ok("関節角度を更新しました")
    finally:
        _lock.release()


def _validate_grip_value(value: float) -> dict | None:
    """開閉目標が gripper_joint の受付範囲内か確認する。"""
    if _bad_number(value):
        return _err("VALIDATION_ERROR", "グリッパー角度は有限の数値で指定してください")
    lo, hi = JOINT_LIMITS["gripper_joint"]
    if not lo <= value <= hi:
        return _err("VALIDATION_ERROR",
                    f"gripper_joint={value:.3f} は可動域外です。許容は {lo}〜{hi} rad")
    return None


def _grip(close: bool) -> dict:
    """開閉の共通処理。MCPツールとしては公開しない。"""
    value = GRIP_CLOSE if close else GRIP_OPEN
    error = _validate_grip_value(value)
    if error is not None:
        return error
    if not _lock.acquire(blocking=False):
        return _err("BUSY", "アームは動作中です。完了を待ってください")
    try:
        if not arm.grip_to(value):
            return _err("PLANNING_FAILED", "グリッパーを動かせませんでした")
        return _ok("グリッパーを閉じました" if close else "グリッパーを開きました")
    finally:
        _lock.release()


@mcp.tool()
@guarded
def open_grip() -> dict:
    """物を掴む前や離すときにグリッパーを開く。"""
    return _grip(close=False)


@mcp.tool()
@guarded
def close_grip() -> dict:
    """物を掴むときにグリッパーを閉じる。"""
    return _grip(close=True)


@mcp.tool()
@guarded
def set_speed(factor: float) -> dict:
    """動作速度の倍率を0.1〜0.5で設定する。初めての作業では0.2以下。"""
    if _bad_number(factor) or not SPEED_MIN <= factor <= SPEED_MAX:
        return _err("VALIDATION_ERROR",
                    f"速度倍率は {SPEED_MIN}〜{SPEED_MAX} で指定してください")
    if not _lock.acquire(blocking=False):
        return _err("BUSY", "アームは動作中です。完了を待ってください")
    try:
        arm.speed = factor
        return _ok(f"速度倍率を {factor} に設定しました")
    finally:
        _lock.release()

# 8.7節の複合ツールはここへ追加する

def _run_object_steps(x, y, z, steps, message, grip_values) -> dict:
    """目標位置と開閉角を検証し、ロックを保持して一連の操作を実行する。"""
    if _bad_number(x, y, z):
        return _err("VALIDATION_ERROR", "引数は有限の数値で指定してください")

    for value in grip_values:
        error = _validate_grip_value(value)
        if error is not None:
            return error

    for label, height in (("対象位置", z), ("接近位置", z + APPROACH_OFFSET)):
        for axis, value in zip("xyz", (x, y, height)):
            lo, hi = WORKSPACE[axis]
            if not (lo <= value <= hi):
                return _err(
                    "VALIDATION_ERROR",
                    f"{label}の {axis}={value:.3f} は作業範囲外です。"
                    f"許容は {lo}〜{hi} m",
                )

    if not _lock.acquire(blocking=False):
        return _err("BUSY", "アームは動作中です。完了を待ってください")

    completed = []
    try:
        for index, (description, action) in enumerate(steps, 1):
            try:
                succeeded = action()
            except Exception:
                traceback.print_exc()
                result = _err(
                    "INTERNAL",
                    f"手順 {index}（{description}）で例外が発生しました。"
                    "再試行せず、ユーザーに報告してください",
                )
            else:
                if succeeded:
                    _done.append(description)
                    completed.append(description)
                    continue
                result = _err(
                    "PLANNING_FAILED",
                    f"手順 {index}（{description}）に失敗しました。"
                    "後続の操作は実行していません",
                )
            result["failed_step"] = index
            result["completed"] = completed.copy()
            return result

        return {
            "ok": True,
            "message": message,
            "done": _done[-DONE_KEEP:],
            "tip": arm.get_state()["tip"],
        }
    finally:
        _lock.release()


@mcp.tool()
@guarded
def catch_object(x: float, y: float, z: float) -> dict:
    """指定位置の物を掴む手順を実行する。
    座標は base_link 基準、メートル単位。z は掴む高さ。
    対象の5 cm上へ移動→開く→対象へ移動→閉じる→5 cm上へ移動。
    受付範囲: x 0.15〜0.25 / y -0.20〜0.20 / z 0.02〜0.20。
    対象位置と5 cm上の位置の両方が作業範囲内であること。
    到達位置の許容半径は5 mm。向きや実際の把持成功は保証しない。
    途中で失敗したら停止する。"""
    open_value, close_value = GRIP_OPEN, GRIP_CLOSE
    steps = [
        ("対象の5 cm上へ移動しました",
         lambda: arm.move_to_pose(x, y, z + APPROACH_OFFSET)),
        ("グリッパーを開きました", lambda: arm.grip_to(open_value)),
        ("対象位置へ移動しました", lambda: arm.move_to_pose(x, y, z)),
        ("グリッパーを閉じました", lambda: arm.grip_to(close_value)),
        ("対象の5 cm上へ移動しました",
         lambda: arm.move_to_pose(x, y, z + APPROACH_OFFSET)),
    ]
    return _run_object_steps(
        x, y, z, steps, "物を掴むための5手順を完了しました",
        (open_value, close_value),
    )


@mcp.tool()
@guarded
def release_object(x: float, y: float, z: float) -> dict:
    """掴んでいる物を指定位置で離す手順を実行する。
    座標は base_link 基準、メートル単位。z は物を離す高さ。
    対象の5 cm上へ移動→対象へ移動→開く→5 cm上へ移動→閉じる。
    受付範囲: x 0.15〜0.25 / y -0.20〜0.20 / z 0.02〜0.20。
    対象位置と5 cm上の位置の両方が作業範囲内であること。
    到達位置の許容半径は5 mm。向きや実際の開放成功は保証しない。
    途中で失敗したら停止する。"""
    open_value, close_value = GRIP_OPEN, GRIP_CLOSE
    steps = [
        ("対象の5 cm上へ移動しました",
         lambda: arm.move_to_pose(x, y, z + APPROACH_OFFSET)),
        ("対象位置へ移動しました", lambda: arm.move_to_pose(x, y, z)),
        ("グリッパーを開きました", lambda: arm.grip_to(open_value)),
        ("対象の5 cm上へ移動しました",
         lambda: arm.move_to_pose(x, y, z + APPROACH_OFFSET)),
        ("グリッパーを閉じました", lambda: arm.grip_to(close_value)),
    ]
    return _run_object_steps(
        x, y, z, steps, "物を離すための5手順を完了しました",
        (open_value, close_value),
    )

def main():
    global arm
    rclpy.init()
    arm = ArmCommander(config_dict=build_config())
    print("ロボット操作ツール API: http://127.0.0.1:8000/mcp で受付中")
    mcp.run(transport="streamable-http")


if __name__ == "__main__":
    main()
