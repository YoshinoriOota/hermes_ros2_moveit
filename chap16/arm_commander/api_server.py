#!/usr/bin/env python3
"""ロボット操作ツール API サーバー (MCP)"""
import functools
import math
import os
import threading
import traceback
import select, sys, termios   # 16.2：実行前確認
import xml.etree.ElementTree as ET
from typing import Literal

import rclpy
from ament_index_python.packages import get_package_share_directory
from mcp.server.fastmcp import FastMCP
from moveit_configs_utils import MoveItConfigsBuilder

from arm_commander.commander import (
    ArmCommander, GRIP_MM_AMP, GRIP_MM_OFFSET, GRIP_MM_SCALE, GRIP_OPEN)
from arm_commander.camera import Camera
from arm_commander import vision

mcp = FastMCP("robot_arm", host="127.0.0.1", port=8000)
arm: ArmCommander = None  # main() で実体化する
_lock = threading.Lock()

# 16.2：実行前確認
CONFIRM_MODE = os.environ.get("ARM_CONFIRM", "1") == "1"
_pending = ""     # いま承認待ちの操作の説明(実行前確認の対象外のツールでは空のまま)


# ---- 16.5：モード判定 ----
import time
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

_mode = "不明"                     # 起動中の構成: "MOCK" / "実機" / "不明"
_mode_received = threading.Event()  # /robot_description を一度でも受け取ったか


def current_mode(urdf: str | None) -> str:
    """MOCK と確認できなかった場合は MOCK と誤認させず「不明」を返す。"""
    if not urdf:
        return "不明"
    if "mock_components/GenericSystem" in urdf:
        return "MOCK"
    if "arm_pico_hardware/PicoSystem" in urdf:
        return "実機"
    return "不明"


def watch_robot_description(timeout_sec: float = 10.0) -> None:
    """controller_manager が読む URDF を /robot_description から取り続け、_mode を更新する。
    最初の1回を timeout_sec まで待つ。"""
    node = rclpy.create_node("arm_commander_mode_check")

    def on_description(msg: String) -> None:
        global _mode
        new_mode = current_mode(msg.data)
        if _mode_received.is_set() and new_mode != _mode:
            print(f"\n!! モードが {_mode} から {new_mode} に変わりました")
            _done.clear()   # 前のモードでの操作を、LLM に「完了した操作」として見せない
        _mode = new_mode
        _mode_received.set()

    qos = QoSProfile(
        depth=1,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,   # 遅れて来ても取りこぼさない
    )
    node.create_subscription(String, "robot_description", on_description, qos)

    # 専用の executor で別スレッドから回す。rclpy.spin() を使うと、
    # カメラ(15.2.6)が spin_once で使う既定の executor と取り合いになる
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()

    deadline = time.monotonic() + timeout_sec
    while not _mode_received.is_set() and time.monotonic() < deadline:
        time.sleep(0.2)


def _confirm_cb(plan_result) -> bool:
    global _pending
    if not _pending:                  # 実行前確認の対象外(16.2.3)
        return True
    if not CONFIRM_MODE and _mode == "MOCK":   # 16.5：確認を省けるのは MOCK のときだけ
        return True
    termios.tcflush(sys.stdin, termios.TCIFLUSH)   # 以前に打たれて残っている入力を捨てる
    print(f"\n[確認][{_mode}] これから実行: {_pending}")   # 16.5：モードを表示
    print("実行しますか? [y/N](30秒で自動拒否): ", end="", flush=True)
    ready, _, _ = select.select([sys.stdin], [], [], 30)
    if not ready:
        print("\n→ 応答なし。拒否します")
        return False
    if sys.stdin.readline().strip().lower() != "y":
        return False
    _pending = ""                     # 承認は1操作につき1回。複合操作の残りの手順では聞かない
    return True
_done: list[str] = []
DONE_KEEP = 5

# 関節の受付範囲 [rad]。第14章のファームウェアの rad_min / rad_max に合わせる
# グリッパーは joint_6 ではなく gripper_joint（URDFでは 0.0〜1.2012 rad）。
JOINT_LIMITS = {
    "joint_1": (-1.569, 1.463),
    "joint_2": (-1.569, 1.569),
    "joint_3": (-1.569, 1.569),
    "joint_4": (-1.569, 1.569),
    "joint_5": (-1.569, 1.562),
    "gripper_joint": (0.0, 1.201),
}
# move_joints は腕の5関節だけを受け取り、グリッパーは開閉ツールで操作する。
# 爪先の受付範囲 [m]。実機では測定して合わせ込む
WORKSPACE = {"x": (0.15, 0.23), "y": (-0.13, 0.13), "z": (0.02, 0.25)}
SPEED_MIN, SPEED_MAX = 0.1, 0.5
APPROACH_OFFSET = 0.05  # 対象の上方へ移動する距離 [m]
# グリッパーが作れる爪の間隔 [mm]（全閉〜全開）
STROKE_MIN, STROKE_MAX = 0.0, round(
    GRIP_MM_AMP * math.sin(GRIP_MM_SCALE * GRIP_OPEN) + GRIP_MM_OFFSET, 1)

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


def _ok(message: str, *, target: dict | None = None) -> dict:
    _done.append(message)
    result = {"ok": True, "message": message,
              "done": _done[-DONE_KEEP:], "tip": arm.get_state()["tip"]}
    if target is not None:
        result["target"] = target
    return result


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
    """アームを名前付きポーズへ動かす。
    ready=作業開始と作業終了の構え(作業の後はここへ戻す)。
    home=保管姿勢。ユーザーが「初期位置」と指示したときだけ使う。
    carry=物を掴んだまま安定して運ぶ姿勢。"""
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
    受付範囲: x 0.15〜0.23、y -0.13〜0.13、z 0.02〜0.25。
    到達位置の許容半径は5 mm。向きや直線移動は保証しない。
    target はユーザーが指定した物理的な目標位置。tip は補正後のMoveItモデルに
    おける現在の先端位置であり、実機のたわみを直接測定した値ではない。"""
    global _pending
    if _bad_number(x, y, z):
        return _err("VALIDATION_ERROR", "引数は有限の数値で指定してください")
    for axis, value in zip("xyz", (x, y, z)):
        lo, hi = WORKSPACE[axis]
        if not lo <= value <= hi:
            return _err("VALIDATION_ERROR",
                        f"{axis}={value:.3f} は作業範囲外です。許容は {lo}〜{hi} m")
    if not _lock.acquire(blocking=False):
        return _err("BUSY", "アームは動作中です。完了を待ってください")
    _pending = f"move_to_pose(x={x}, y={y}, z={z})"      # 16.2：確認で表示する内容
    try:
        if not arm.move_to_pose(x, y, z):
            if arm.last_status == "denied":                # 16.2：拒否を区別する
                return _err("CONFIRMATION_DENIED",
                            "操作者が実行を承認しませんでした。再試行せず、"
                            "ユーザーに指示の確認を求めてください")
            return _err("PLANNING_FAILED", "軌道の計画または実行に失敗しました")
        return _ok(f"({x}, {y}, {z}) へ移動しました",
                   target={"x": round(x, 3), "y": round(y, 3), "z": round(z, 3)})
    finally:
        _pending = ""                                      # 16.2：次の操作に持ち越さない
        _lock.release()


@mcp.tool()
@guarded
def move_joints(j1: float, j2: float, j3: float,
                j4: float, j5: float) -> dict:
    """5関節の角度[rad]を直接指定する。各関節の受付範囲は-1.57〜1.57。
    通常はmove_namedかmove_to_poseを優先し、これは微調整に使う。"""
    global _pending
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
    _pending = f"move_joints(j1={j1}, j2={j2}, j3={j3}, j4={j4}, j5={j5})"  # 16.2
    try:
        if not arm.move_joints(positions):
            if arm.last_status == "denied":                # 16.2：拒否を区別する
                return _err("CONFIRMATION_DENIED",
                            "操作者が実行を承認しませんでした。再試行せず、"
                            "ユーザーに指示の確認を求めてください")
            return _err("PLANNING_FAILED", "軌道の計画または実行に失敗しました")
        return _ok("関節角度を更新しました")
    finally:
        _pending = ""                                      # 16.2
        _lock.release()


def _stroke_error(stroke_mm: float | None) -> dict | None:
    """stroke_mm を検証する。省略(None)は可。問題があればエラーを返す"""
    if stroke_mm is None:
        return None
    if _bad_number(stroke_mm):
        return _err("VALIDATION_ERROR", "stroke_mm は有限の数値で指定してください")
    if not (STROKE_MIN <= stroke_mm <= STROKE_MAX):
        return _err("VALIDATION_ERROR",
                    f"stroke_mm={stroke_mm} は範囲外です。"
                    f"許容は {STROKE_MIN}〜{STROKE_MAX} mm")
    return None


def _grip(close: bool, stroke_mm: float | None = None) -> dict:
    """グリッパー開閉の共通処理。MCP ツールとしては公開しない。"""
    if (error := _stroke_error(stroke_mm)) is not None:
        return error
    if not _lock.acquire(blocking=False):
        return _err("BUSY", "アームは動作中です。完了を待ってください")
    try:
        if not arm.grip(close, stroke_mm):
            return _err("PLANNING_FAILED", "グリッパーを動かせませんでした")
        message = "グリッパーを閉じました" if close else "グリッパーを開きました"
        if stroke_mm is not None:
            message += f"（対象の幅 {stroke_mm} mm）"
        return _ok(message)
    finally:
        _lock.release()


@mcp.tool()
@guarded
def open_grip(stroke_mm: float | None = None) -> dict:
    """グリッパーを開く。物を掴む前の準備や、掴んでいる物を離すときに使う。
    stroke_mm は対象の幅[mm]で、省略可。指定すると幅より22 mm広く開く。
    省略すると全開。受付範囲: 0〜45.3 mm。"""
    global _held_grip_z
    result = _grip(close=False, stroke_mm=stroke_mm)
    if result["ok"]:
        _held_grip_z = None        # 物を離したので、もう何も掴んでいない
    return result


@mcp.tool()
@guarded
def close_grip(stroke_mm: float | None = None) -> dict:
    """グリッパーを閉じる。物を掴むときや、グリッパーを閉じておくときに使う。
    stroke_mm は対象の幅[mm]で、省略可。指定すると幅より6 mm狭く閉じる。
    省略すると全閉。受付範囲: 0〜45.3 mm。"""
    return _grip(close=True, stroke_mm=stroke_mm)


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

def _run_object_steps(x, y, z, steps, message, stroke_mm=None,
                      confirm: str = "") -> dict:         # 16.2：confirm を追加
    """両方の目標位置を検証し、ロックを保持して一連の操作を実行する。"""
    global _pending
    if _bad_number(x, y, z):
        return _err("VALIDATION_ERROR", "引数は有限の数値で指定してください")
    if (error := _stroke_error(stroke_mm)) is not None:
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

    _pending = confirm          # 16.2：最初の _go で1回だけ確認する。空なら確認しない
    completed = []
    try:
        for index, (description, action) in enumerate(steps, 1):
            arm.last_status = "ok"     # 16.2：前の手順の結果を持ち越さない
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
                if arm.last_status == "denied":            # 16.2：拒否を区別する
                    result = _err(
                        "CONFIRMATION_DENIED",
                        "操作者が実行を承認しませんでした。再試行せず、"
                        "ユーザーに指示の確認を求めてください",
                    )
                else:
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
        _pending = ""               # 16.2：次の操作に持ち越さない
        _lock.release()


@mcp.tool()
@guarded
def catch_object(x: float, y: float, z: float,
                 stroke_mm: float | None = None) -> dict:
    """ユーザーが座標(x, y, z)を数値で指示したときだけ使う。
    色・形・種類で指示された物や、get_objects で見つけた物には使わず、
    pick を使う(座標は pick が ID から求めるので、ユーザーに聞かない)。
    指定位置の物を掴む手順を実行する。
    座標は base_link 基準、メートル単位。z は掴む高さ。
    対象の5 cm上へ移動→開く→対象へ移動→閉じる→5 cm上へ移動。
    受付範囲: x 0.15〜0.23 / y -0.13〜0.13 / z 0.02〜0.20。
    対象位置と5 cm上の位置の両方が作業範囲内であること。
    stroke_mm は対象の幅[mm]で、省略可(受付範囲 0〜45.3 mm)。指定すると
    幅より22 mm広く開き、幅より6 mm狭く閉じる。省略すると全開・全閉。
    到達位置の許容半径は5 mm。向きや実際の把持成功は保証しない。
    途中で失敗したら停止する。"""
    return _catch(x, y, z, stroke_mm, stroke_mm,       # 16.2：confirm を渡す
                  confirm=f"catch_object(x={x}, y={y}, z={z}, stroke_mm={stroke_mm})")


def _catch(x: float, y: float, z: float,
           open_mm: float | None, close_mm: float | None,
           wrist: float = 0.0, confirm: str = "") -> dict:   # 16.2：confirm を追加
    """掴む手順の本体。開く幅と閉じる幅を別々に受け取る(pick が使う)。
    どちらも「対象の幅」で、grip() が開くときは +22 mm、閉じるときは -6 mm する。
    wrist は爪の向き J5[rad]。pick が物の辺に合わせた値を渡す"""
    if (error := _stroke_error(open_mm)) is not None:
        return error
    # 掴む一連の動作では、爪の向き(J5)を wrist に固定する。向きが途中で
    # 変わると、どの面を挟むかが定まらない
    steps = [
        ("対象の5 cm上へ移動しました",
         lambda: arm.move_to_pose_fixed_wrist(x, y, z + APPROACH_OFFSET, wrist)),
        ("グリッパーを開きました", lambda: arm.grip(False, open_mm)),
        ("対象位置へ移動しました",
         lambda: arm.move_to_pose_fixed_wrist(x, y, z, wrist)),
        ("グリッパーを閉じました", lambda: arm.grip(True, close_mm)),
        ("対象の5 cm上へ移動しました",
         lambda: arm.move_to_pose_fixed_wrist(x, y, z + APPROACH_OFFSET, wrist)),
    ]
    return _run_object_steps(
        x, y, z, steps, "物を掴むための5手順を完了しました", close_mm,
        confirm=confirm,                                 # 16.2
    )


@mcp.tool()
@guarded
def release_object(x: float, y: float, z: float,
                   stroke_mm: float | None = None) -> dict:
    """ユーザーが座標(x, y, z)を数値で指示したときだけ使う。
    get_objects で見つけた入れ物に入れるときは使わず、place を使う。
    掴んでいる物を指定位置で離す手順を実行する。
    座標は base_link 基準、メートル単位。z は物を離す高さ。
    対象の5 cm上へ移動→対象へ移動→開く→5 cm上へ移動→閉じる。
    受付範囲: x 0.15〜0.23 / y -0.13〜0.13 / z 0.02〜0.20。
    対象位置と5 cm上の位置の両方が作業範囲内であること。
    stroke_mm は掴んでいる物の幅[mm]で、省略可(受付範囲 0〜45.3 mm)。
    指定すると幅より22 mm広く開いて離す。省略すると全開。
    最後の「閉じる」は物を持っていないので、常に全閉にする。
    到達位置の許容半径は5 mm。向きや実際の開放成功は保証しない。
    途中で失敗したら停止する。"""
    return _release(x, y, z, stroke_mm,                # 16.2：本体は _release へ
                    confirm=f"release_object(x={x}, y={y}, z={z}, stroke_mm={stroke_mm})")


def _release(x: float, y: float, z: float,
             stroke_mm: float | None = None, confirm: str = "") -> dict:
    """離す手順の本体(place が使う)。16.2 で release_object の本体を移したもの"""
    global _held_grip_z
    steps = [
        ("対象の5 cm上へ移動しました",
         lambda: arm.move_to_pose(x, y, z + APPROACH_OFFSET)),
        ("対象位置へ移動しました", lambda: arm.move_to_pose(x, y, z)),
        ("グリッパーを開きました", lambda: arm.grip(False, stroke_mm)),
        ("対象の5 cm上へ移動しました",
         lambda: arm.move_to_pose(x, y, z + APPROACH_OFFSET)),
        ("グリッパーを閉じました", lambda: arm.grip(True)),
    ]
    result = _run_object_steps(
        x, y, z, steps, "物を離すための5手順を完了しました", stroke_mm,
        confirm=confirm,                                 # 16.2
    )
    # グリッパーを開いた時点で、物は手を離れている。その後の手順で失敗しても記録を消す
    if result["ok"] or "グリッパーを開きました" in result.get("completed", []):
        _held_grip_z = None        # 物を離したので、もう何も掴んでいない
    return result

camera: Camera | None = None                  # main() で用意する
_calib: vision.Calibration | None = None      # カメラ較正データ
_TABLE: dict[int, dict] = {}   # get_objects が作る対応表。pick はここから座標を取る
# 撮影の通し番号（scan_id）。ID（object_id）は撮影のたびに振り直すので、pick / place には
# どの scan_id かも渡し、古い画像で動くのを防ぐ
_scan_id = 0
# 過去の撮影の対応表 {scan_id: 対応表}。pick_and_place が、古い scan_id の ID を
# 撮り直した結果に対応させるのに使う。新しい方から SCAN_KEEP 回分だけ残す
_SCANS: dict[int, dict[int, dict]] = {}
SCAN_KEEP = 5

# 高さが指示に無いときに使う値[mm]。画像からは高さを測れないので、
# get_objects の結果に載せ、LLM が承認のときにユーザーへ示す
DEFAULT_OBJECT_HEIGHT_MM = 30.0   # 掴む物(graspable が true)
DEFAULT_TARGET_HEIGHT_MM = 55.0   # 入れ物(graspable が false)

# 撮影してよい姿勢。これ以外ではアームがカメラの視野に入り、
# グリッパーが物として検出されたり、物を隠したりする
CAMERA_POSES = ("ready", "home")
POSE_TOL = 0.1           # 名前付き姿勢とみなす関節角の差の上限 [rad]
_POSES: dict[str, dict[str, float]] = {}    # SRDF の名前付き姿勢(main() で読む)


@mcp.tool()
@guarded
def get_objects() -> dict:
    """机の上をカメラで観察し、見つけた物に ID を振って返す。
    objects の各要素は ID (object_id)、色の名前(color)、
    グリッパーで挟める大きさか(graspable：false なら箱などの入れ物)、
    inside(オブジェクトが入っている箱のID。入っていなければ無い)、
    default_height_mm(高さが指示に無いときに pick / place が使う高さ[mm])。
    ユーザーが高さを言わなければ、承認のときに default_height_mm を
    「既定値」として示し、pick / place では高さを省略する。
    アームが ready / home 以外の姿勢のときは、ready に戻してから撮影する。
    カメラもしくは板が較正したときから動いていたら CAMERA_MOVED を返す。
    そのときは作業を中止し、較正のやり直しをユーザーに依頼する。
    色で指示された物は color で選ぶ。形や種類で指示されたときだけ、
    image_path の画像を vision_analyze で見て判断。
    ID は撮影のたびに振り直す。前の撮影と同じ ID でも同じ物とは限らない。
    pick / place / pick_and_place には、この結果の scan_id と ID を渡す。座標は返さない。"""
    if camera is None:
        return _err("CAMERA_UNAVAILABLE",
                    "カメラが使えません。v4l2_camera_node を起動してから"
                    "API サーバーを再起動してください")
    if not _arm_out_of_view():
        # アームがカメラの視野に入る姿勢なら、撮影の前に ready へ戻す。
        # LLM に戻させると、「戻します」と答えただけで止まることがある
        moved = move_named("ready")
        if not moved["ok"]:
            return moved
    try:
        frame = camera.grab()
    except RuntimeError as e:
        return _err("CAMERA_UNAVAILABLE", str(e))

    # 較正が今の映像に合っているかを、四隅のマーカーで確かめる。
    # 合っていないまま ID を返すと、pick が数 cm ずれた位置で掴みに行く
    drift = vision.marker_drift(frame, _calib)
    print(f"マーカーのずれ: {drift}", flush=True)
    if drift["max_mm"] is not None and drift["max_mm"] > vision.MARKER_TOL_MM:
        _TABLE.clear()             # 前の撮影の ID でも動かせないようにする
        return _err("CAMERA_MOVED",
                    f"カメラもしくは板の位置が較正したときから変わっています"
                    f"(マーカーのずれ 最大 {drift['max_mm']:.0f} mm)。"
                    "このままでは掴む位置がずれるため、作業を中止し、"
                    "カメラの較正をやり直すようユーザーに伝えてください")

    global _scan_id
    table, path = vision.scan(frame, _calib)
    _TABLE.clear()
    _TABLE.update(table)
    _scan_id += 1
    _SCANS[_scan_id] = dict(table)
    for old in [k for k in _SCANS if k <= _scan_id - SCAN_KEEP]:
        del _SCANS[old]
    if not _TABLE:
        return {"ok": True, "scan_id": _scan_id, "image_path": path,
                "objects": [],
                "message": "物が見つかりませんでした。作業範囲の中に置いてください"}
    result = {"ok": True, "scan_id": _scan_id, "image_path": path,
              "objects": [_describe(i) for i in sorted(_TABLE)]}
    if drift["max_mm"] is None:     # 止めはしないが、確かめていないことを伝える
        result["warning"] = ("四隅のマーカーが見えず、カメラの位置が較正したときと"
                             "同じかを確かめられませんでした。ユーザーに伝えてください")
    return result


def _describe(object_id: int) -> dict:
    """get_objects が返す1つの物の説明に、高さの既定値を加える"""
    d = {"id": object_id, **vision.describe(_TABLE[object_id], STROKE_MAX)}
    d["default_height_mm"] = (DEFAULT_OBJECT_HEIGHT_MM if d["graspable"]
                              else DEFAULT_TARGET_HEIGHT_MM)
    return d


def _load_poses() -> None:
    """SRDF の group_state から、名前付き姿勢の関節角を読む"""
    path = os.path.join(get_package_share_directory("arm_moveit_config"),
                        "config", "my_arm.srdf")
    root = ET.parse(path).getroot()
    _POSES.update({g.get("name"): {j.get("name"): float(j.get("value"))
                                   for j in g.findall("joint")}
                   for g in root.findall("group_state")})


def _arm_out_of_view() -> bool:
    """アームが撮影してよい姿勢(CAMERA_POSES のどれか)にあるかを返す"""
    joints = arm.get_state()["joints"]
    return any(all(abs(joints[name] - value) <= POSE_TOL
                   for name, value in _POSES[pose].items())
               for pose in CAMERA_POSES if pose in _POSES)


def _lookup(scan_id: int, object_id: int) -> tuple[dict | None, dict | None]:
    """scan_id と object_id (ID) から検出結果を引く。(検出結果, エラー) を返す"""
    if scan_id != _scan_id or not _TABLE:
        return None, _err("STALE_SCAN",
                          f"scan_id={scan_id} は最新の撮影ではありません。"
                          "get_objects を呼び直し、新しい結果の色で ID を選び直すこと")
    if object_id not in _TABLE:
        return None, _err("UNKNOWN_OBJECT_ID",
                          f"ID {object_id} は scan_id={scan_id} の結果にありません。"
                          f"使えるID: {sorted(_TABLE)}")
    return _TABLE[object_id], None


def setup_camera() -> None:
    """カメラと較正データを用意する。どちらか欠けても API 自体は起動し、
    get_objects だけが理由を返す"""
    global camera, _calib
    try:
        _calib = vision.Calibration()
    except RuntimeError as e:
        print(f"!! カメラ機能は無効です: {e}")
        return
    camera = Camera()
    try:
        camera.grab(timeout_sec=5.0)          # 実際に画像が届くかを確かめる
        print("カメラ: /image_raw から受信を確認しました")
    except RuntimeError as e:
        print(f"!! カメラ機能は無効です: {e}")
        camera = None


# pick で掴んだときの爪先の高さ[m]。物は板の上から掴むので、物の底は爪先の
# この距離だけ下にある。place が離す高さを求めるのに使う
_held_grip_z: float | None = None
# pick で掴んだ位置 (x, y)[m]。place が真上に持ち上げるのに使う
_held_grip_xy: tuple[float, float] | None = None
# pick で掴んだときの爪の向き J5[rad]。place が持ち上げるときも同じ向きを保つ
_held_wrist = 0.0


def _height_mm(value: float | None, default: float,
               name: str) -> tuple[dict | None, dict | None]:
    """高さの引数を検証し、({"mm": 値, "source": 出どころ}, エラー) を返す。
    省略(None)なら default を使い、source を "default" にする"""
    if value is None:
        return {"mm": default, "source": "default"}, None
    if _bad_number(value) or value <= 0:
        return None, _err("VALIDATION_ERROR",
                          f"{name} は 0 より大きい数値で指定してください")
    return {"mm": float(value), "source": "specified"}, None


@mcp.tool()
@guarded
def pick(scan_id: int, object_id: int, object_height_mm: float | None = None,
         stroke_mm: float | None = None) -> dict:
    """色・形・種類で指示された物を掴むときはこれを使う。座標は要らない。
    get_objects で見つけた物を、ID を指定して掴む。座標は ID から MCP が求める。
    scan_id と ID は、直前の get_objects が返したものが使える。
    object_height_mm は対象の高さ[mm]。その半分の高さを掴む。
    ユーザーが高さを言ったときだけ渡す。省略すると get_objects の
    default_height_mm を使う。
    stroke_mm は対象の幅[mm]。ユーザーが幅を言ったときだけ渡す。
    省略すると、画像から測った幅で開閉する。
    ただし入れ物の中の物や、ほかの物に接している物は一部が隠れて幅を
    測れないので、stroke_mm をユーザーに確認する。
    対象の5 cm上へ移動→開く→対象へ移動→閉じる→5 cm上へ移動。
    結果の grip に、実際に使った開く幅・閉じる幅[mm]を、height に
    使った高さ[mm]と出どころ(specified / default)を返す。"""
    global _held_grip_z, _held_grip_xy, _held_wrist
    obj, error = _lookup(scan_id, object_id)
    if error:
        return error
    height, error = _height_mm(object_height_mm,
                               _describe(object_id)["default_height_mm"],
                               "object_height_mm")
    if error:
        return error

    h = height["mm"] / 1000.0
    width_mm = vision.outline_width(obj["outline"]) * 1000
    if width_mm > STROKE_MAX:
        return _err("TOO_LARGE",
                    f"ID {object_id} は幅 {width_mm:.0f} mm あり、グリッパー"
                    f"(最大 {STROKE_MAX} mm)では掴めません。"
                    f"入れ物なら place を使ってください")
    if stroke_mm is not None:                 # 人が伝えた幅を優先する
        open_mm = close_mm = stroke_mm
        source = "stroke_mm"
    elif obj.get("inside") or obj["touching"]:
        return _err("WIDTH_REQUIRED",
                    f"ID {object_id} は幅を画像から決められません"
                    "(入れ物の中や、ほかの物に接している物は一部が隠れている)。"
                    "ユーザーに幅を確認し、stroke_mm を指定してください")
    else:
        # 開く幅は、爪を閉じる向きで測った、写り込みを含む幅を使う。広く開く側に
        # 外れるだけなので安全（上限はグリッパーの全開）。閉じる幅は、上面の
        # 写り込みを戻した推定値を使う）
        axes = vision.grip_axes(obj["outline"], h)
        open_mm = round(min(STROKE_MAX,
                            vision.open_width(obj["outline"], axes) * 1000), 1)
        close_mm = round(vision.grip_width(obj["outline"], h) * 1000, 1)
        source = "camera"
    # 高さのある物は外側に写るので、底面の中心に戻す
    x, y = vision.base_center(obj["outline"], h)
    z = max(WORKSPACE["z"][0], h / 2)
    # 爪を物の短辺の向きに合わせる。J5=0 のままだと爪は土台から見た方向と
    # 直角に閉じ、正面から見て斜めに置かれた物では対角線の幅が要り、
    # 爪が角に乗り上げる。一部が隠れた物は輪郭の向きが当てにならないので、
    # J5=0 のまま掴む
    wrist = 0.0
    if not (obj.get("inside") or obj["touching"]):
        wrist = arm.wrist_for_axes(x, y, z, vision.grip_axes(obj["outline"], h))
        if wrist is None:
            return _err("PLANNING_FAILED",
                        f"ID {object_id} の辺に爪を合わせる手首の角度が見つかりません")
    result = _catch(x, y, z, open_mm, close_mm, wrist)
    if result["ok"]:
        del _TABLE[object_id]      # 掴んだ物はもう机の上の同じ場所に無い
        _held_grip_z = z           # place が物の底の高さを求めるのに使う
        _held_grip_xy = (x, y)     # place が真上に持ち上げるのに使う
        _held_wrist = wrist        # place が持ち上げるときも同じ向きを保つ
    result["height"] = height
    result["grip"] = {"open_mm": open_mm, "close_mm": close_mm, "source": source,
                      "wrist_deg": round(math.degrees(wrist))}
    return result


@mcp.tool()
@guarded
def measure_object(scan_id: int, object_id: int,
                   object_height_mm: float | None = None) -> dict:
    """物の幅や大きさを聞かれたときに使う。アームは動かさない。承認は要らない。
    get_objects で見つけた物の大きさを、画像から推定して返す。
    seen_width_mm / seen_length_mm はカメラに写った短辺と長辺[mm]。
    width_mm / length_mm は上面の写り込みを戻した短辺と長辺[mm]。
    height は計算に使った高さ[mm]と出どころ(specified / default)。
    object_height_mm は対象の高さ[mm]。ユーザーが高さを言ったときだけ渡す。
    結果は推定値。pick / pick_and_place の stroke_mm には渡さない。
    入れ物の中の物や、ほかの物に接している物は NOT_MEASURABLE を返す。"""
    obj, error = _lookup(scan_id, object_id)
    if error:
        return error
    height, error = _height_mm(object_height_mm,
                               _describe(object_id)["default_height_mm"],
                               "object_height_mm")
    if error:
        return error
    if obj.get("inside") or obj["touching"]:
        return _err("NOT_MEASURABLE",
                    f"ID {object_id} は一部が隠れているため、幅を測れません"
                    "(入れ物の中や、ほかの物に接している物)。"
                    "離して置いてから get_objects で撮り直してください")
    return {"ok": True, "object_id": object_id, "color": obj["color"],
            **vision.measure_size(obj["outline"], height["mm"] / 1000.0),
            "height": height}


RELEASE_MARGIN = 0.01   # 離すとき、物の底と入れ物の縁の間にとる余裕[m]
LIFT_TOL = 0.005        # 爪先がこれ以上高ければ、持ち上げ済みとみなす[m]


def _release_point(target: dict, target_h_mm: float, grip_z: float) -> tuple:
    """入れ物(target)に物を離す位置 (x, y, z)[m] を返す。grip_z は掴んだときの爪先の高さ"""
    # 入れ物も高さがあるので、上の縁は外側にずれて写る。底面の中心に戻す
    x, y = vision.base_center(target["outline"], target_h_mm / 1000.0)
    # 物の底は、爪先より掴んだときの高さ(grip_z)だけ下にある。
    # その底が入れ物の縁より RELEASE_MARGIN だけ上に来る高さで離す
    z = target_h_mm / 1000.0 + grip_z + RELEASE_MARGIN
    return x, y, z


@mcp.tool()
@guarded
def place(scan_id: int, target_id: int,
          target_height_mm: float | None = None) -> dict:
    """pick で掴んでいる物を、get_objects で見つけた入れ物(箱など)に入れる。
    座標は要らない。入れ物の ID から API が求める。
    target_id は入れ物の ID、target_height_mm は入れ物の高さ[mm]。
    高さはユーザーが言ったときだけ渡す。省略すると get_objects の
    default_height_mm を使う。掴んでいる物の高さは渡さない(pick で掴んだ
    位置から API が求める)。
    scan_id は pick に渡したものと同じ値。置いた後は机の上が変わるので、
    次の物を扱う前に get_objects を呼び直す。
    その場で持ち上げ→入れ物の5 cm上へ移動→下降→開く→5 cm上へ移動→閉じる。
    結果の height に、使った入れ物の高さ[mm]と出どころ(specified / default)を返す。"""
    target, error = _lookup(scan_id, target_id)
    if error:
        return error
    target_h, error = _height_mm(target_height_mm,
                                 _describe(target_id)["default_height_mm"],
                                 "target_height_mm")
    if error:
        return error
    if _held_grip_z is None:
        return _err("NOT_HOLDING",
                    "pick で掴んだ物がありません。")

    x, y, z = _release_point(target, target_h["mm"], _held_grip_z)

    # 掴んだ位置で真上に持ち上げてから運ぶ。carry 姿勢は爪先が低く、掴んだ物が
    # 箱の縁より下になるため使えない。
    # ready / home の姿勢(掴んだまま get_objects が ready に戻した後など)や、
    # 爪先がすでに十分高いときは持ち上げない。ready の爪先は作業範囲より土台に
    # 近く、その真上へは動けない。ready は机の上の物から離れているので、そこから
    # 入れ物の上へ直接向かっても縁に当たらない。
    # 持ち上げる位置に tip は使わない。tip は補正後の座標なので、move_to_pose に
    # 渡すと補正が二重にかかり、真上に上がらない
    tip = arm.get_state()["tip"]
    if not _arm_out_of_view() and tip["z"] < z + APPROACH_OFFSET - LIFT_TOL:
        if not _lock.acquire(blocking=False):
            return _err("BUSY", "アームは動作中です。完了を待ってください")
        try:
            if not arm.move_to_pose_fixed_wrist(*_held_grip_xy, z + APPROACH_OFFSET,
                                                _held_wrist):
                return _err("PLANNING_FAILED", "持ち上げに失敗しました")
        finally:
            _lock.release()
    result = _release(x, y, z)     # 16.2：release_object から _release へ
    if result["ok"]:
        _TABLE.clear()             # 机の上が変わったので、データを消して再撮影を強制
    result["height"] = target_h
    return result


# 作業の後の確認で、掴む物が元の位置に残っているとみなす距離[m]。転がった分も含める
VERIFY_RADIUS = 0.030


def _verify_placed(color: str, origin: tuple, others: list, target_xy: tuple) -> dict:
    """作業の後に撮り直し、掴んだ物がどこにあるかで成否を判定する。
    グリッパーからは掴めたかが分からない(角度は指令値しか返らない)ので、カメラで見る。
    others は、掴んだ物と同じ色の、ほかの物の元の位置。取り違えないように除く。"""
    scan = get_objects()               # ready にいるので、そのまま撮り直せる
    if not scan["ok"]:
        return {"verify": "unknown", "scan": scan}

    def near(p, q):
        return math.hypot(p[0] - q[0], p[1] - q[1]) <= VERIFY_RADIUS

    def xy(i):
        return _TABLE[i]["x"], _TABLE[i]["y"]

    boxes = [i for i in _TABLE if not _describe(i)["graspable"]]
    box = min(boxes, key=lambda i: math.dist(xy(i), target_xy), default=None)
    same = [i for i in _TABLE
            if _TABLE[i]["color"] == color and _describe(i)["graspable"]
            and not any(near(xy(i), p) for p in others)]
    if any(near(xy(i), origin) for i in same):
        verdict = "not_picked"         # 元の位置に残っている
    elif box is not None and any(_TABLE[i].get("inside") == box for i in same):
        verdict = "in_target"          # 入れ物の中にある
    elif any(not _TABLE[i].get("inside") for i in same):
        verdict = "dropped"            # 入れ物の外の、別の位置にある
    else:
        verdict = "unknown"            # 見つからない(箱の壁や影で見えないことがある)
    return {"verify": verdict, "scan": scan}


def _workspace_error(x: float, y: float, z: float) -> dict | None:
    """(x, y, z) とその APPROACH_OFFSET 上が作業範囲に入っていなければ、エラーを返す"""
    for label, height in (("対象位置", z), ("接近位置", z + APPROACH_OFFSET)):
        for axis, value in zip("xyz", (x, y, height)):
            lo, hi = WORKSPACE[axis]
            if not lo <= value <= hi:
                return _err("VALIDATION_ERROR",
                            f"入れ物に物を離す{label}の {axis}={value:.3f} は作業範囲外です"
                            f"(許容は {lo}〜{hi} m)。何も動かしていません。"
                            "入れ物を作業範囲の中に置き直すよう、ユーザーに伝えてください")
    return None


def _match(before: dict) -> int | None:
    """前の撮影での物(before)と同じ色で、位置が VERIFY_RADIUS 以内の物を、
    今の対応表から探して ID を返す。いくつかあれば、いちばん近いもの"""
    near = [(math.dist((o["x"], o["y"]), (before["x"], before["y"])), i)
            for i, o in _TABLE.items() if o["color"] == before["color"]]
    near = [(d, i) for d, i in near if d <= VERIFY_RADIUS]
    return min(near)[1] if near else None


@mcp.tool()
@guarded
def pick_and_place(scan_id: int, object_id: int, target_id: int,
                   object_height_mm: float | None = None,
                   target_height_mm: float | None = None,
                   stroke_mm: float | None = None) -> dict:
    """色・形・種類で指示された物を、入れ物(箱など)に入れるときはこれを使う。
    掴む(pick)→入れ物に入れる(place)→ready に戻る、までを1回で行う。
    object_id は掴む物の ID、target_id は入れ物の ID。どちらも直前の
    get_objects の結果から選び、scan_id と一緒に渡す。
    高さと幅は pick / place と同じく、ユーザーが言ったときだけ渡す。
    作業の前に机の上を撮り直す。渡された scan_id での ID の物と、同じ色で
    位置の近い物を撮り直した結果から探して使うので、少し前の撮影の scan_id でもよい。
    見つからなければ、何も動かさずに OBJECT_MOVED を返す(get_objects から選び直す)。
    途中で失敗したらそこで止まり、failed_stage に scan / pick / place / ready の
    どこで止まったかを返す。
    最後に机の上を撮り直し、物が入れ物に入ったかを確かめる。元の位置に残って
    いれば NOT_PICKED、入れ物の外にあれば DROPPED を返す(作業は失敗)。
    見つからなければ verify が unknown になる。結果の scan は撮り直した結果で、
    次の作業にはその scan_id と ID を使う。"""
    if target_id == object_id:
        return _err("VALIDATION_ERROR", "object_id と target_id に同じ ID は使えません")
    old = _SCANS.get(scan_id)
    if old is None:
        return _err("STALE_SCAN", f"scan_id={scan_id} は古すぎます。"
                    "get_objects を呼び直し、新しい結果の色で ID を選び直すこと")
    for i in (object_id, target_id):
        if i not in old:
            return _err("UNKNOWN_OBJECT_ID",
                        f"ID {i} は scan_id={scan_id} の結果にありません。使えるID: {sorted(old)}")

    # 作業の前に撮り直す。前の作業で物が動いたり、ID が振り直されたりしているため
    scan = get_objects()
    if not scan["ok"]:
        return {**scan, "failed_stage": "scan"}
    scan_id = _scan_id
    object_id, target_id = _match(old[object_id]), _match(old[target_id])
    if object_id is None or target_id is None or object_id == target_id:
        return {**_err("OBJECT_MOVED",
                       "撮り直すと、指定された物が前の撮影と同じ所に見つかりませんでした。"
                       "何も動かしていません。この結果の色で ID を選び直してください"),
                "failed_stage": "scan", "scan": scan}
    target, obj = _TABLE[target_id], _TABLE[object_id]

    # 掴む前に、入れ物に離す位置が作業範囲に入るかを確かめる。掴んだ後で
    # 分かると、物を掴んだまま止まってしまう。掴む高さは pick と同じ決め方
    obj_h, error = _height_mm(object_height_mm, _describe(object_id)["default_height_mm"],
                              "object_height_mm")
    if error:
        return error
    target_h, error = _height_mm(target_height_mm, _describe(target_id)["default_height_mm"],
                                 "target_height_mm")
    if error:
        return error
    grip_z = max(WORKSPACE["z"][0], obj_h["mm"] / 1000.0 / 2)
    if (error := _workspace_error(*_release_point(target, target_h["mm"], grip_z))):
        return {**error, "failed_stage": "scan", "scan": scan}
    # 作業の後の確認に使うので、掴む前の色と位置を覚えておく
    color, origin = obj["color"], (obj["x"], obj["y"])
    others = [(o["x"], o["y"]) for i, o in _TABLE.items()
              if i != object_id and o["color"] == color]
    target_xy = (target["x"], target["y"])

    picked = pick(scan_id, object_id, object_height_mm, stroke_mm)
    if not picked["ok"]:
        return {**picked, "failed_stage": "pick"}
    placed = place(scan_id, target_id, target_height_mm)
    if not placed["ok"]:
        return {**placed, "failed_stage": "place"}
    ready = move_named("ready")                   # 作業の後は ready へ戻す
    if not ready["ok"]:
        return {**ready, "failed_stage": "ready"}

    checked = _verify_placed(color, origin, others, target_xy)
    if checked["verify"] == "not_picked":
        return {**_err("NOT_PICKED",
                       f"作業の後に撮り直すと、{color}の物が元の位置に残っていました。"
                       "掴めなかったので、作業は失敗です。ユーザーに伝えてください"),
                "failed_stage": "verify", "scan": checked["scan"]}
    if checked["verify"] == "dropped":
        return {**_err("DROPPED",
                       f"作業の後に撮り直すと、{color}の物が入れ物の外にありました。"
                       "運ぶ途中で落としたので、作業は失敗です。ユーザーに伝えてください"),
                "failed_stage": "verify", "scan": checked["scan"]}
    message = ("掴んで入れ物に入れ、ready に戻りました" if checked["verify"] == "in_target"
               else f"作業は終わりましたが、撮り直しても{color}の物が見つかりませんでした。"
                    "入れ物に入ったかを、ユーザーに目で確かめてもらってください")
    return {**ready, "message": message, "verify": checked["verify"],
            "pick": {k: picked[k] for k in ("height", "grip") if k in picked},
            "place": {"height": placed["height"]}, "scan": checked["scan"]}


def main():
    global arm
    rclpy.init()
    arm = ArmCommander(config_dict=build_config())
    arm.confirm_cb = _confirm_cb          # 16.5：ARM_CONFIRM に関わらず渡す
    _load_poses()
    setup_camera()
    watch_robot_description()             # 16.5：モードの監視を始める
    confirm_on = CONFIRM_MODE or _mode != "MOCK"
    print("=" * 50)
    print(f"   モード: {_mode}     confirm: {'ON' if confirm_on else 'OFF'}")
    print("=" * 50)
    if _mode == "不明":
        print("!! MOCK と確認できませんでした。"
              "実機の可能性があるものとして扱います")
    if not CONFIRM_MODE and _mode != "MOCK":
        print("!! ARM_CONFIRM=0 ですが、MOCK ではないため確認を行います")
    print("ロボット操作ツール API: http://127.0.0.1:8000/mcp で受付中")
    mcp.run(transport="streamable-http")


if __name__ == "__main__":
    main()
