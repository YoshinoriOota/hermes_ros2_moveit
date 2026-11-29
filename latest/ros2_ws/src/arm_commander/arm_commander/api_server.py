#!/usr/bin/env python3
"""ロボット操作ツール API サーバー (MCP)"""
import functools
import math
import os
import threading
import traceback
import xml.etree.ElementTree as ET
from typing import Literal

import rclpy
from ament_index_python.packages import get_package_share_directory
from mcp.server.fastmcp import FastMCP
from moveit_configs_utils import MoveItConfigsBuilder

import cv2
import numpy as np

from arm_commander.commander import (
    ArmCommander, GRIP_MM_AMP, GRIP_MM_OFFSET, GRIP_MM_SCALE, GRIP_OPEN,
    GRIP_OPEN_MARGIN)
from arm_commander.camera import Camera
from arm_commander import vision

mcp = FastMCP("robot_arm", host="127.0.0.1", port=8000)
arm: ArmCommander = None  # main() で実体化する
_lock = threading.Lock()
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
        return _ok(f"({x}, {y}, {z}) へ移動しました",
                   target={"x": round(x, 3), "y": round(y, 3), "z": round(z, 3)})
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

def _run_object_steps(x, y, z, steps, message, stroke_mm=None) -> dict:
    """両方の目標位置を検証し、ロックを保持して一連の操作を実行する。"""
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
    return _catch(x, y, z, stroke_mm, stroke_mm)


def _catch(x: float, y: float, z: float,
           open_mm: float | None, close_mm: float | None,
           wrist: float = 0.0) -> dict:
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
        x, y, z, steps, "物を掴むための5手順を完了しました", close_mm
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
        x, y, z, steps, "物を離すための5手順を完了しました", stroke_mm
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
    result = release_object(x, y, z)
    if result["ok"]:
        _TABLE.clear()             # 机の上が変わったので、データを消して再撮影を強制
    result["height"] = target_h
    return result


# 作業の後の確認で、掴む物が元の位置に残っているとみなす距離[m]。転がった分も含める
VERIFY_RADIUS = 0.030
# 掴める物(ブロック)の上に積んだとき、上の物の底面の中心が下の物の底面の中心から
# これ以内なら積めたとみなす[m]。ブロックの短辺は 20 mm なので、横に並べた物
# (中心どうし 20 mm 以上)はこの範囲に入らない
STACK_RADIUS = 0.015


def _verify_placed(color: str, origin: tuple, others: list, target_xy: tuple,
                   stack: dict | None = None) -> dict:
    """作業の後に撮り直し、掴んだ物がどこにあるかで成否を判定する。
    グリッパーからは掴めたかが分からない(角度は指令値しか返らない)ので、カメラで見る。
    others は、掴んだ物と同じ色の、ほかの物の元の位置。取り違えないように除く。
    stack は、置き先が掴める物(ブロック)のときに渡す。
    {"base_xy": 下の物の底面の中心, "top_h": 積んだ物の上面の高さ[m]}。
    カメラは真上から見るので、同じ大きさの下の物は上の物に隠れて写らない。
    そのため「入れ物の中」ではなく、上の物の底面の中心が下の物の中心に近いかで見る"""
    scan = get_objects()               # ready にいるので、そのまま撮り直せる
    if not scan["ok"]:
        return {"verify": "unknown", "scan": scan}

    def near(p, q):
        return math.hypot(p[0] - q[0], p[1] - q[1]) <= VERIFY_RADIUS

    def xy(i):
        return _TABLE[i]["x"], _TABLE[i]["y"]

    if stack is not None:
        same = [i for i in _TABLE if _TABLE[i]["color"] == color
                and not any(near(xy(i), p) for p in others)]
        # 積んだ物は上面が高いので、写った位置は直下からずれる。上面の高さで底面の中心に戻す
        offsets = [math.dist(vision.base_center(_TABLE[i]["outline"], stack["top_h"]),
                             stack["base_xy"]) for i in same]
        if any(d <= STACK_RADIUS for d in offsets):
            return {"verify": "stacked", "scan": scan,
                    "offset_mm": round(min(offsets) * 1000)}
        if any(near(xy(i), origin) for i in same):
            return {"verify": "not_picked", "scan": scan}
        if same:
            return {"verify": "dropped", "scan": scan,
                    "offset_mm": round(min(offsets) * 1000)}
        return {"verify": "unknown", "scan": scan}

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
    見つからなければ verify が unknown になる。
    target_id が掴める物(graspable: true のブロック)なら、その上に積む。
    「〜の上に乗せて」はこれを使う。上の物の中心が下の物の中心から 15 mm 以内に
    あれば verify が stacked(成功)、offset_mm にそのずれを返す。下の物は上の物に
    隠れて撮り直しの結果から消えることがあるが、失敗ではない。結果の scan は撮り直した結果で、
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
    # 置き先が掴める物(ブロック)なら、入れるのではなく上に積む
    stack = None
    if _describe(target_id)["graspable"]:
        stack = {"base_xy": vision.base_center(target["outline"], target_h["mm"] / 1000.0),
                 "top_h": (target_h["mm"] + obj_h["mm"]) / 1000.0}

    picked = pick(scan_id, object_id, object_height_mm, stroke_mm)
    if not picked["ok"]:
        return {**picked, "failed_stage": "pick"}
    placed = place(scan_id, target_id, target_height_mm)
    if not placed["ok"]:
        return {**placed, "failed_stage": "place"}
    ready = move_named("ready")                   # 作業の後は ready へ戻す
    if not ready["ok"]:
        return {**ready, "failed_stage": "ready"}

    checked = _verify_placed(color, origin, others, target_xy, stack)
    if checked["verify"] == "stacked":
        return {**ready, "message": f"掴んで{target['color']}の物の上に積み、ready に戻りました",
                "verify": "stacked", "offset_mm": checked["offset_mm"],
                "pick": {k: picked[k] for k in ("height", "grip") if k in picked},
                "place": {"height": placed["height"]}, "scan": checked["scan"]}
    if checked["verify"] == "dropped" and stack is not None:
        return {**_err("DROPPED",
                       f"作業の後に撮り直すと、{color}の物が{target['color']}の物の上から"
                       f"{checked['offset_mm']} mm 離れた所にありました。積めなかったので、"
                       "作業は失敗です。ユーザーに伝えてください"),
                "failed_stage": "verify", "scan": checked["scan"]}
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


# ---- 物の横に置く(pick_and_place_beside) ----
# 向きの言葉と、机の上の単位ベクトル(base_link の x, y)の対応。
# アームから見た向き(x:前、y:左): 右 = Y のマイナス、左 = Y のプラス、
# 前 = X のプラス、後ろ = X のマイナス
SIDE_VECTORS = {"right": (0.0, -1.0), "left": (0.0, 1.0),
                "front": (1.0, 0.0), "back": (-1.0, 0.0)}
# 基準の物を寄せる向きの言葉(作業範囲外のとき、足りない量と一緒に返す)
AXIS_SIDES = {("x", 1): ("front", "前(奥)"), ("x", -1): ("back", "後ろ(手前)"),
              ("y", 1): ("left", "左"), ("y", -1): ("right", "右")}
DISTANCE_MAX_MM = 200.0  # 中心どうしの距離の上限[mm]。作業範囲より広い値は受けない
DEFAULT_DISTANCE_MM = 55.0  # 距離が指示に無いときに使う中心どうしの距離[mm]
FINGER_T = 0.010         # 爪の厚み[m](開閉の向き)。URDF の gripper_*_link の box 0.01
FINGER_W = 0.020         # 爪の幅[m](開閉と直角の向き)。URDF の box 0.02
CLEAR_MARGIN = 0.003     # 置いた物・爪と、ほかの物の間に空ける余裕[m]
PLACE_TOL_MM = 10.0      # 置いた後の確認で、指示との差をこれ以内なら成功とみなす[mm]


def _rect(center, d, a, len_d: float, len_a: float) -> np.ndarray:
    """center を中心に、d の向きに len_d、a の向きに len_a の長方形の4隅を返す"""
    c, d, a = np.asarray(center), np.asarray(d), np.asarray(a)
    hd, ha = d * len_d / 2, a * len_a / 2
    return np.float32([c + hd + ha, c - hd + ha, c - hd - ha, c + hd - ha])


def _overlaps(p: np.ndarray, q: np.ndarray) -> bool:
    """2つの凸多角形が重なるか"""
    area, _ = cv2.intersectConvexConvex(np.float32(p), np.float32(q))
    return area > 0.0


def _footprint(obj_id: int) -> np.ndarray:
    """対応表の物の、机の上の底面の輪郭(凸包)を返す。高さは get_objects の既定値"""
    h = _describe(obj_id)["default_height_mm"] / 1000.0
    hull = cv2.convexHull(np.float32(vision.base_outline(_TABLE[obj_id]["outline"], h)))
    return hull.reshape(-1, 2)


def _verify_beside(color: str, origin: tuple, others: list, ref_before: dict,
                   target: tuple, d, a, obj_h: float, ref_h: float) -> dict:
    """置いた後に撮り直し、掴んだ物と基準の物の中心どうしの位置を測る。
    掴んだ物は、同じ色の掴める物のうち、ほかの同じ色の物の元の位置にない、
    置く位置にいちばん近いものとみなす"""
    scan = get_objects()               # ready にいるので、そのまま撮り直せる
    if not scan["ok"]:
        return {"verify": "unknown", "scan": scan}
    ref_id = _match(ref_before)        # 基準の物は動いていないはず
    if ref_id is None:
        return {"verify": "unknown", "scan": scan}

    def near(p, q):
        return math.hypot(p[0] - q[0], p[1] - q[1]) <= VERIFY_RADIUS

    same = [i for i, o in _TABLE.items()
            if i != ref_id and o["color"] == color and _describe(i)["graspable"]
            and not any(near((o["x"], o["y"]), p) for p in others)]
    if any(near((_TABLE[i]["x"], _TABLE[i]["y"]), origin) for i in same):
        return {"verify": "not_picked", "scan": scan}
    if not same:
        return {"verify": "unknown", "scan": scan}
    red = min(same, key=lambda i: math.dist((_TABLE[i]["x"], _TABLE[i]["y"]), target))
    rc = np.array(vision.base_center(_TABLE[red]["outline"], obj_h))
    gc = np.array(vision.base_center(_TABLE[ref_id]["outline"], ref_h))
    v = rc - gc
    return {"verify": "measured", "scan": scan, "placed_id": red,
            "measured": {"distance_mm": round(float(np.hypot(*v)) * 1000, 1),
                         "along_mm": round(float(v @ np.asarray(d)) * 1000, 1),
                         "across_mm": round(float(v @ np.asarray(a)) * 1000, 1)}}


@mcp.tool()
@guarded
def pick_and_place_beside(scan_id: int, object_id: int, ref_id: int,
                          side: Literal["right", "left", "front", "back"],
                          distance_mm: float | None = None,
                          object_height_mm: float | None = None,
                          ref_height_mm: float | None = None,
                          stroke_mm: float | None = None) -> dict:
    """物を、別の物の右・左・前・後ろに、中心どうしの距離を指定して置くときはこれを使う。
    例:「緑のブロックの右3cmに赤いブロックを置いて」
    → object_id=赤の ID、ref_id=緑の ID、side="right"、distance_mm=30。
    座標は要らない。置く位置は ID と side と distance_mm から API が求める。
    side はユーザーの言葉をそのまま選ぶ: 右=right、左=left、前=front、後ろ=back。
    distance_mm は中心どうしの距離[mm]。ユーザーが言った値を mm に直して渡す(3cm→30)。
    ユーザーが距離を言わなければ省略する。省略すると 55 mm で置く。
    object_id(動かす物)は掴める物、ref_id(基準の物)は掴める物でも入れ物でもよい。
    どちらも直前の get_objects の結果から色で選び、scan_id と一緒に渡す。
    高さと幅は pick と同じく、ユーザーが言ったときだけ渡す。
    作業の前に撮り直し、置く位置が作業範囲の外なら OUT_OF_RANGE、基準の物に近すぎて
    爪や物が当たるなら TOO_CLOSE(置ける最小の距離を返す)、ほかの物と重なるなら
    OCCUPIED を返し、何も動かさない。そのときはユーザーに伝えて指示を待つ。
    置く物は基準の物と向きをそろえ、長辺どうしが平行になるように置く。
    掴む→置く位置の上へ移動→下ろす→開く→上へ戻る→閉じる→ready、までを1回で行う。
    結果の request に、使った向きと距離[mm]と出どころ(specified / default)を返す。
    最後に撮り直して中心どうしの距離を測り、measured に返す。指示との差が
    10 mm を超えれば MISPLACED(作業は失敗)。元の位置に残っていれば NOT_PICKED。
    途中で失敗したらそこで止まり、failed_stage に scan / pick / place / ready の
    どこで止まったかを返す。"""
    global _held_grip_z
    distance_source = "specified"
    if distance_mm is None:          # 距離が指示に無いときは既定値で置く
        distance_mm, distance_source = DEFAULT_DISTANCE_MM, "default"
    if side not in SIDE_VECTORS:
        return _err("VALIDATION_ERROR", "side は right / left / front / back のどれか")
    if _bad_number(distance_mm) or not 0 < distance_mm <= DISTANCE_MAX_MM:
        return _err("VALIDATION_ERROR",
                    f"distance_mm は 0 より大きく {DISTANCE_MAX_MM:.0f} 以下の数値[mm]で指定してください")
    if ref_id == object_id:
        return _err("VALIDATION_ERROR", "object_id と ref_id に同じ ID は使えません")
    # 使った向きと距離。距離が既定値かどうかを LLM がユーザーに伝えられるよう、結果に含める
    request = {"side": side, "distance_mm": distance_mm, "source": distance_source}
    old = _SCANS.get(scan_id)
    if old is None:
        return _err("STALE_SCAN", f"scan_id={scan_id} は古すぎます。"
                    "get_objects を呼び直し、新しい結果の色で ID を選び直すこと")
    for i in (object_id, ref_id):
        if i not in old:
            return _err("UNKNOWN_OBJECT_ID",
                        f"ID {i} は scan_id={scan_id} の結果にありません。使えるID: {sorted(old)}")

    # 作業の前に撮り直す(pick_and_place と同じ)
    scan = get_objects()
    if not scan["ok"]:
        return {**scan, "failed_stage": "scan"}
    scan_id = _scan_id
    object_id, ref_id = _match(old[object_id]), _match(old[ref_id])
    if object_id is None or ref_id is None or object_id == ref_id:
        return {**_err("OBJECT_MOVED",
                       "撮り直すと、指定された物が前の撮影と同じ所に見つかりませんでした。"
                       "何も動かしていません。この結果の色で ID を選び直してください"),
                "failed_stage": "scan", "scan": scan}
    obj, ref = _TABLE[object_id], _TABLE[ref_id]
    ref_before = ref                   # 置いた後の確認で、基準の物を探すのに使う
    if not _describe(object_id)["graspable"]:
        return _err("TOO_LARGE", f"ID {object_id} は入れ物の大きさで、掴めません")
    if obj.get("inside") or obj["touching"]:
        return {**_err("NOT_MEASURABLE",
                       f"ID {object_id} は一部が隠れていて、大きさを測れません"
                       "(入れ物の中や、ほかの物に接している物)。"
                       "離して置いてから get_objects で撮り直すよう、ユーザーに伝えてください"),
                "failed_stage": "scan", "scan": scan}

    obj_h, error = _height_mm(object_height_mm, _describe(object_id)["default_height_mm"],
                              "object_height_mm")
    if error:
        return error
    ref_h, error = _height_mm(ref_height_mm, _describe(ref_id)["default_height_mm"],
                              "ref_height_mm")
    if error:
        return error
    h = obj_h["mm"] / 1000.0

    # 動かす物がいまある位置(pick が掴む位置)も、掴む前に確かめる。pick の
    # VALIDATION_ERROR のままだと、置く位置の範囲外と取り違えられる
    ox, oy = vision.base_center(obj["outline"], h)
    oz = max(WORKSPACE["z"][0], h / 2)
    for label, height in (("掴む位置", oz), ("掴む位置の上", oz + APPROACH_OFFSET)):
        for axis, value in zip("xyz", (ox, oy, height)):
            lo, hi = WORKSPACE[axis]
            if lo <= value <= hi:
                continue
            if axis == "z":
                return {**_err("OUT_OF_RANGE",
                               f"動かす{obj['color']}の物の{label}の z={value:.3f} m は"
                               f"作業範囲外です(許容は {lo}〜{hi} m)。何も動かしていません。"
                               "物の高さを確認するよう、ユーザーに伝えてください"),
                        "out_of_range": "object",
                        "request": request, "failed_stage": "scan", "scan": scan}
            sign = 1 if value < lo else -1
            short_mm = int(np.ceil(round(((lo - value) if sign > 0 else (value - hi)) * 1000, 3)))
            word, label_ja = AXIS_SIDES[(axis, sign)]
            return {**_err("OUT_OF_RANGE",
                           f"動かす{obj['color']}の物がいまある位置の {axis}={value:.3f} m は"
                           f"作業範囲外で、掴めません(許容は {lo}〜{hi} m)。置く位置の問題では"
                           f"ありません。何も動かしていません。{obj['color']}の物を {label_ja} へ "
                           f"{short_mm} mm 以上寄せれば掴めます。そのことをユーザーに伝えてください"),
                    "out_of_range": "object",
                    "move_object": {"side": word, "mm": short_mm},
                    "request": request, "failed_stage": "scan", "scan": scan}

    # 置く位置(動かす物の底面の中心)= 基準の物の底面の中心 + 向き × 距離
    d = np.array(SIDE_VECTORS[side])
    a = np.array((-d[1], d[0]))                    # d と直角の向き。爪はこの向きに開閉する
    gc = np.array(vision.base_center(ref["outline"], ref_h["mm"] / 1000.0))
    tx, ty = (gc + d * distance_mm / 1000.0).tolist()
    grip_z = max(WORKSPACE["z"][0], h / 2)         # pick と同じ掴む高さ
    z = grip_z + RELEASE_MARGIN                    # 物の底が机から RELEASE_MARGIN 上で離す

    for label, height in (("置く位置", z), ("置く位置の上", z + APPROACH_OFFSET)):
        for axis, value in zip("xyz", (tx, ty, height)):
            lo, hi = WORKSPACE[axis]
            if not lo <= value <= hi:
                if axis == "z":
                    return {**_err("OUT_OF_RANGE",
                                   f"{label}の z={value:.3f} m は作業範囲外です"
                                   f"(許容は {lo}〜{hi} m)。何も動かしていません。"
                                   "物の高さを確認するよう、ユーザーに伝えてください"),
                            "request": request, "failed_stage": "scan", "scan": scan}
                # 範囲に入れるために基準の物を寄せる向きと量(切り上げ mm)
                sign = 1 if value < lo else -1
                short_mm = int(np.ceil(round(((lo - value) if sign > 0 else (value - hi)) * 1000, 3)))
                word, label_ja = AXIS_SIDES[(axis, sign)]
                return {**_err("OUT_OF_RANGE",
                               f"{label}の {axis}={value:.3f} m は作業範囲外です"
                               f"(許容は {lo}〜{hi} m)。何も動かしていません。"
                               f"基準の物を {label_ja} へ {short_mm} mm 以上寄せれば範囲に入ります。"
                               "そのことをユーザーに伝えてください"),
                        "out_of_range": "place",
                        "move_ref": {"side": word, "mm": short_mm},
                        "request": request, "failed_stage": "scan", "scan": scan}

    # 置いたときの物と爪の占める範囲。置く物は基準の物と向きをそろえ、長辺どうしを
    # 平行に並べる。爪は物の短辺を挟んでいるので、爪を基準の物の短辺の向き(j)に
    # 閉じれば、置いた物の短辺が j、長辺が u(j と直角)の向きになる。
    # 基準の物が正方形に近く向きが決まらないときは、爪を d と直角(a)に開閉させる
    ref_axes = vision.grip_axes(ref["outline"], ref_h["mm"] / 1000.0)
    if len(ref_axes) == 1:
        j = np.array(ref_axes[0])
        orientation = "aligned"
    else:
        j = a
        orientation = "free"
    u = np.array((-j[1], j[0]))
    size = vision.measure_size(obj["outline"], h)
    close_mm = stroke_mm if stroke_mm is not None else size["width_mm"]
    width = close_mm / 1000.0
    length = max(size["length_mm"] / 1000.0, width)
    gap = min(close_mm + GRIP_OPEN_MARGIN, STROKE_MAX) / 1000.0   # 開いた爪の内側の間隔
    m2 = 2 * CLEAR_MARGIN

    def shapes_at(dist_mm: float) -> list:
        """中心どうし dist_mm で置いたときの、物と2本の爪の長方形"""
        c = gc + d * dist_mm / 1000.0
        out = [_rect(c, u, j, length + m2, width + m2)]
        for s in (1, -1):
            out.append(_rect(c + s * j * (gap / 2 + FINGER_T / 2), u, j,
                             FINGER_W + m2, FINGER_T + m2))
        return out

    shapes = shapes_at(distance_mm)
    ref_fp = _footprint(ref_id)
    if any(_overlaps(p, ref_fp) for p in shapes):
        # 当たらなくなる最小の距離を 1 mm 刻みで探す
        need = next((mm for mm in range(math.ceil(distance_mm), int(DISTANCE_MAX_MM) + 1)
                     if not any(_overlaps(p, ref_fp) for p in shapes_at(mm))), None)
        hint = (f"向きをそろえて置くなら、約 {need} mm 以上離せば置けます。" if need
                else "この向きでは、距離の上限まで離しても当たります。")
        return {**_err("TOO_CLOSE",
                       f"中心どうし {distance_mm:.0f} mm では、置く物か爪が基準の物に当たります。"
                       f"{hint}何も動かしていません。距離を変えるか、ユーザーに確認してください"),
                "min_distance_mm": need, "request": request, "failed_stage": "scan", "scan": scan}
    for i in _TABLE:
        if i in (object_id, ref_id):
            continue
        if any(_overlaps(p, _footprint(i)) for p in shapes):
            return {**_err("OCCUPIED",
                           f"置く位置に{_TABLE[i]['color']}の物(ID {i})があり、当たります。"
                           "何も動かしていません。ユーザーに伝えてください"),
                    "request": request, "failed_stage": "scan", "scan": scan}

    # 置く位置で爪が j の向きに閉じる J5 を、掴む前に求めておく。掴んだ後で
    # 見つからないと、物を持ったまま止まってしまう
    wrist = arm.wrist_for_axes(tx, ty, z, [tuple(float(v) for v in j)])
    if wrist is None:
        return {**_err("PLANNING_FAILED",
                       "置く位置で爪の向きを合わせる手首の角度が見つかりません。"
                       "何も動かしていません"),
                "failed_stage": "scan", "scan": scan}

    # 作業の後の確認に使うので、掴む前の色と位置を覚えておく
    color, origin = obj["color"], (obj["x"], obj["y"])
    others = [(o["x"], o["y"]) for i, o in _TABLE.items()
              if i not in (object_id, ref_id) and o["color"] == color]

    picked = pick(scan_id, object_id, object_height_mm, stroke_mm)
    if not picked["ok"]:
        return {**picked, "failed_stage": "pick"}
    open_mm = picked["grip"]["close_mm"]          # 占める範囲の計算と同じ幅で開く

    # pick は対象の5 cm上で終わるので、そのまま置く位置の上へ向かう。
    # 爪の向きは置く位置で求めた wrist に固定する
    steps = [
        ("置く位置の5 cm上へ移動しました",
         lambda: arm.move_to_pose_fixed_wrist(tx, ty, z + APPROACH_OFFSET, wrist)),
        ("置く位置へ下ろしました",
         lambda: arm.move_to_pose_fixed_wrist(tx, ty, z, wrist)),
        ("グリッパーを開きました", lambda: arm.grip(False, open_mm)),
        ("置く位置の5 cm上へ移動しました",
         lambda: arm.move_to_pose_fixed_wrist(tx, ty, z + APPROACH_OFFSET, wrist)),
        ("グリッパーを閉じました", lambda: arm.grip(True)),
    ]
    placed = _run_object_steps(tx, ty, z, steps, "物を置くための5手順を完了しました",
                               open_mm)
    if placed["ok"] or "グリッパーを開きました" in placed.get("completed", []):
        _held_grip_z = None            # 物を離したので、もう何も掴んでいない
        _TABLE.clear()                 # 机の上が変わったので、再撮影を強制する
    if not placed["ok"]:
        return {**placed, "failed_stage": "place"}
    ready = move_named("ready")
    if not ready["ok"]:
        return {**ready, "failed_stage": "ready"}

    checked = _verify_beside(color, origin, others, ref_before, (tx, ty), d, a,
                             h, ref_h["mm"] / 1000.0)
    if checked["verify"] == "not_picked":
        return {**_err("NOT_PICKED",
                       f"作業の後に撮り直すと、{color}の物が元の位置に残っていました。"
                       "掴めなかったので、作業は失敗です。ユーザーに伝えてください"),
                "failed_stage": "verify", "scan": checked["scan"]}
    if checked["verify"] == "unknown":
        return {**ready, "verify": "unknown", "request": request, "scan": checked["scan"],
                "message": "置きましたが、撮り直しても位置を確かめられませんでした。"
                           "置いた位置を、ユーザーに目で確かめてもらってください"}
    meas = checked["measured"]
    err_mm = math.hypot(meas["along_mm"] - distance_mm, meas["across_mm"])
    if err_mm > PLACE_TOL_MM:
        return {**_err("MISPLACED",
                       f"置いた後に測ると、中心どうしの距離は {meas['distance_mm']:.0f} mm、"
                       f"指示の位置から {err_mm:.0f} mm ずれていました。作業は失敗です。"
                       "ユーザーに伝えてください"),
                "measured": meas, "request": request, "placed_id": checked["placed_id"],
                "failed_stage": "verify", "scan": checked["scan"]}
    return {**ready, "verify": "placed", "request": request, "measured": meas,
            "orientation": orientation, "placed_id": checked["placed_id"],
            "message": f"置いて ready に戻りました。撮り直して測った中心どうしの距離は"
                       f" {meas['distance_mm']:.0f} mm です",
            "pick": {k: picked[k] for k in ("height", "grip") if k in picked},
            "scan": checked["scan"]}


ARRANGE_SIDES = {"left_to_right": "right", "right_to_left": "left"}
ARRANGE_TOL_MM = 25.0   # 並べる途中は、ずれがこれ以内なら警告にして続ける[mm]


@mcp.tool()
@guarded
def arrange_in_row(scan_id: int, ids_in_order: list[int],
                   order: Literal["left_to_right", "right_to_left"] = "left_to_right",
                   distance_mm: float | None = None) -> dict:
    """物を横一列に並べるときはこれを使う。向きは考えなくてよい。
    例:「左から緑、青、赤に並べて」「緑を基準に、緑、青、赤と左から右に並べて」
    → ids_in_order=[緑の ID, 青の ID, 赤の ID]、order="left_to_right"。
    「右から〜」と言われたら、言われた順に ID を並べ order="right_to_left"。
    ids_in_order はユーザーが言った色の順に、直前の get_objects の ID を並べる。
    先頭の物が基準で、動かさない。2番目を先頭の隣に、3番目を2番目の隣に置く。
    distance_mm は隣どうしの中心の距離[mm]。ユーザーが言わなければ省略する。
    中で pick_and_place_beside を順に行い、1つ置くたびに撮り直す。
    置いた位置のずれが 25 mm 以内なら止めずに続け、arrange.done の warning に残す。
    途中で失敗したらそこで止まり、その失敗の結果(error, message など)に、
    arrange(置けた物と止まった段)を加えて返す。"""
    side = ARRANGE_SIDES.get(order)
    if side is None:
        return _err("VALIDATION_ERROR", "order は left_to_right / right_to_left のどちらか")
    if not 2 <= len(ids_in_order) <= 5 or len(set(ids_in_order)) != len(ids_in_order):
        return _err("VALIDATION_ERROR", "ids_in_order には異なる ID を 2〜5 個、並べる順に渡してください")
    old = _SCANS.get(scan_id)
    if old is None:
        return _err("STALE_SCAN", f"scan_id={scan_id} は古すぎます。"
                    "get_objects を呼び直し、新しい結果の色で ID を選び直すこと")
    for i in ids_in_order:
        if i not in old:
            return _err("UNKNOWN_OBJECT_ID",
                        f"ID {i} は scan_id={scan_id} の結果にありません。使えるID: {sorted(old)}")
    records = [old[i] for i in ids_in_order]       # 撮り直しても物を追えるよう、元の記録を残す
    colors = [r["color"] for r in records]
    done = []
    ref_cur = ids_in_order[0]                      # いまの撮影での基準の物の ID
    cur_scan = scan_id
    result = {}
    for k in range(1, len(records)):
        if k == 1:
            obj_cur = ids_in_order[1]
        else:
            obj_cur = _match(records[k])           # まだ動かしていない物を、いまの撮影で探す
            if obj_cur is None:
                return {**_err("OBJECT_MOVED",
                               f"{colors[k]}の物が、最初の撮影と同じ所に見つかりません。"
                               "ここで止めます。ユーザーに伝えてください"),
                        "arrange": {"done": done, "stopped_at": k, "order": colors},
                        "scan": result.get("scan")}
        result = pick_and_place_beside(cur_scan, obj_cur, ref_cur, side, distance_mm)
        step = {"object": colors[k], "ref": colors[k - 1], "side": side}
        # 置いた位置のずれが ARRANGE_TOL_MM 以内なら、警告を残して続ける。次の段は
        # 撮り直した実際の位置を基準にするので、ずれは後へ積み重ならない
        if result.get("error") == "MISPLACED" and "placed_id" in result:
            meas, req = result["measured"], result["request"]
            err_mm = math.hypot(meas["along_mm"] - req["distance_mm"], meas["across_mm"])
            if err_mm <= ARRANGE_TOL_MM:
                done.append({**step, "measured": meas,
                             "warning": f"指示の位置から {err_mm:.0f} mm ずれました"})
                ref_cur = result["placed_id"]
                cur_scan = _scan_id
                continue
        if not result.get("ok") or result.get("verify") != "placed":
            if result.get("ok"):           # 置いたが位置を確かめられなかった
                result = {**result, "ok": False, "error": "UNVERIFIED",
                          "message": f"{colors[k]}を置きましたが、撮り直しても位置を"
                                     "確かめられないので、ここで止めます。置いた位置を、"
                                     "ユーザーに目で確かめてもらってください"}
            return {**result, "arrange": {"done": done, "stopped_at": k,
                                          "failed": step, "order": colors}}
        done.append({**step, "measured": result["measured"]})
        ref_cur = result["placed_id"]              # 置いた物が次の基準になる
        cur_scan = _scan_id
    warned = [d for d in done if "warning" in d]
    note = (f"。ただし {'、'.join(d['object'] for d in warned)} は少しずれて置かれています"
            if warned else "")
    return {"ok": True,
            "message": f"{'、'.join(colors)}の順に並べ、ready に戻りました{note}",
            "arrange": {"done": done, "order": colors},
            "request": result.get("request"), "scan": result.get("scan")}


def main():
    global arm
    rclpy.init()
    arm = ArmCommander(config_dict=build_config())
    _load_poses()
    setup_camera()
    print("ロボット操作ツール API: http://127.0.0.1:8000/mcp で受付中")
    mcp.run(transport="streamable-http")


if __name__ == "__main__":
    main()
