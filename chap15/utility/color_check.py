#!/usr/bin/env python3
"""color_check.py — 色の検出がうまくいっているかを、画像と数値で確かめる。

vision.py と設定ファイル(color_ranges.yaml・camera_pose.yaml)の値で検出し、次の2段の画像を保存する。
  上: 検出の結果(輪郭・ID・色・幅、検出範囲と作業範囲の枠、カメラ直下点)
  下: 色ごとのマスク(どの画素が何色と判定されたかを塗り分けたもの)と、物ごとの重心・
      pick / place が実際に狙う点(vision.base_center())。狙う点の求め方は
      camera_pose.yaml の base_correction で決まる。base_outline のときは底面の輪郭も描く
端末には、ID ごとの大きさ・机座標・H・S・V・底面の中心を出す。
底面の中心は物の高さで変わる。高さを指定しなければ、api_server.py の既定値
(掴む物は DEFAULT_OBJECT_HEIGHT_MM、箱は DEFAULT_TARGET_HEIGHT_MM)を使う。

結果の画像は、いつも ~/ros2_ws/utility/color_check.png に保存する(上書きする)。

使い方(ROS 2 と ros2_ws の setup.bash を読み込んだ端末で):
    python3 color_check.py calib.png
    python3 color_check.py calib.png --height 40 --target-height 55   # 高さ[mm]を指定する
"""
import argparse
import importlib.util
import os
import re

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from arm_commander import vision

OUT_PATH = os.path.expanduser("~/ros2_ws/utility/color_check.png")
FONT_PATH = "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"
GRASP_MAX_MM = 62.0     # グリッパーの最大の開き[mm](api_server.py の STROKE_MAX)

# base_correction の方法ごとの説明(表示用)
METHOD = {
    "mid_height": "色の重心を、高さの半分の点とみなして直下点の方へ戻した点",
    "base_outline": "底面の輪郭を推定し、その中心",
    "none": "色の重心そのまま",
}

# マスクを塗る色(RGB)。色の名前ごとに見分けやすい色を当てる
PAINT = {
    "黒": (90, 60, 160),
    "茶": (150, 90, 40),
    "赤": (230, 30, 30),
    "橙": (210, 100, 0),
    "黄": (210, 210, 0),
    "緑": (30, 190, 60),
    "青": (30, 110, 255),
    "紫": (190, 40, 200),
}


def draw_text(img_bgr, items, size=18, stroke=(255, 255, 255)):
    """(位置, 文字, RGB) のリストを、日本語が出せるよう Pillow で書き込む"""
    pil = Image.fromarray(cv2.cvtColor(img_bgr, cv2.COLOR_BGR2RGB))
    draw = ImageDraw.Draw(pil)
    font = ImageFont.truetype(FONT_PATH, size)
    for (x, y), text, rgb in items:
        draw.text((x, y), text, font=font, fill=rgb,
                  stroke_width=3, stroke_fill=stroke)
    return cv2.cvtColor(np.array(pil), cv2.COLOR_RGB2BGR)


def api_server_text() -> str:
    """api_server.py の中身を返す。読み込む(import する)と MCP のライブラリなどが
    要るので、ファイルの値の行だけを読むのに使う"""
    return open(importlib.util.find_spec("arm_commander.api_server").origin).read()


def default_heights() -> tuple[float, float]:
    """api_server.py の、掴む物と箱の高さの既定値[mm]を返す"""
    text = api_server_text()
    get = lambda name: float(re.search(rf"^{name} = ([0-9.]+)", text, re.M).group(1))
    return get("DEFAULT_OBJECT_HEIGHT_MM"), get("DEFAULT_TARGET_HEIGHT_MM")


def workspace() -> tuple[tuple, tuple]:
    """api_server.py の作業範囲(WORKSPACE)の x・y の (下限, 上限)[m] を返す"""
    text = api_server_text()
    block = text[text.index("WORKSPACE = {"):]
    get = lambda axis: tuple(float(v) for v in re.search(
        rf'"{axis}":\s*\(\s*([-0-9.]+),\s*([-0-9.]+)\)', block).groups())
    return get("x"), get("y")


def to_pixel(calib: vision.Calibration, pts_m) -> np.ndarray:
    """机座標 (N, 2)[m] を、実際の画像上の点に戻す(to_table の逆)。
    vision.Calibration.to_image は歪みを戻さないので、ここでは歪みも付け直す"""
    und = cv2.perspectiveTransform(np.float32(pts_m).reshape(-1, 1, 2),
                                   np.linalg.inv(calib.H)).reshape(-1, 2)
    fx, fy, cx, cy = calib.K[0, 0], calib.K[1, 1], calib.K[0, 2], calib.K[1, 2]
    rays = np.column_stack([(und[:, 0] - cx) / fx, (und[:, 1] - cy) / fy,
                            np.ones(len(und))]).astype(np.float64)
    img, _ = cv2.projectPoints(rays, np.zeros(3), np.zeros(3), calib.K, calib.D)
    return img.reshape(-1, 2)


def frame_px(calib: vision.Calibration, xr: tuple, yr: tuple) -> np.ndarray:
    """机の上の長方形(x の範囲 xr、y の範囲 yr)[m] の枠を、画像上の点の列で返す。
    レンズの歪みで辺が曲がって写るので、辺を細かく区切ってから画像の点に戻す"""
    (x0, x1), (y0, y1) = xr, yr
    corners = [(x0, y0), (x0, y1), (x1, y1), (x1, y0), (x0, y0)]
    pts = [np.array(a) + (np.array(b) - np.array(a)) * t
           for a, b in zip(corners, corners[1:]) for t in np.linspace(0, 1, 40, endpoint=False)]
    return to_pixel(calib, pts).round().astype(np.int32)


def main():
    parser = argparse.ArgumentParser(description="色の検出結果を画像と数値で確かめる")
    parser.add_argument("image", help="確かめる画像")
    parser.add_argument("--height", type=float, help="掴む物の高さ[mm]。省略すると api_server.py の既定値")
    parser.add_argument("--target-height", type=float, help="箱の高さ[mm]。省略すると api_server.py の既定値")
    args = parser.parse_args()
    obj_default, target_default = default_heights()

    frame = cv2.imread(args.image)
    if frame is None:
        raise SystemExit(f"{args.image} が読めません")

    try:
        calib = vision.Calibration()
    except RuntimeError as e:
        raise SystemExit(str(e))
    drift = vision.marker_drift(frame, calib)
    print(f"マーカーのずれ: 最大 {drift['max_mm']} mm  見えない {drift['missing']}")
    print(f"狙う点の求め方: base_correction = {vision.BASE_CORRECTION}({METHOD[vision.BASE_CORRECTION]})")

    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    masks = vision.color_masks(hsv, vision.detect_mask(frame.shape, calib))
    found = vision.find_objects(frame, calib)
    box = frame_px(calib, vision.DETECT_X, vision.DETECT_Y)         # 検出範囲
    ws_x, ws_y = workspace()
    work = frame_px(calib, ws_x, ws_y)                              # 作業範囲(掴める範囲)
    print(f"検出範囲: x {vision.DETECT_X} y {vision.DETECT_Y} / 作業範囲: x {ws_x} y {ws_y}")
    nadir = calib.to_image([vision.NADIR])[0]

    # ---- 上段: 検出の結果 ----
    top = frame.copy()
    cv2.polylines(top, [box], True, (255, 255, 0), 2)                 # 検出範囲(水色)
    cv2.polylines(top, [work], True, (0, 140, 255), 2)                # 作業範囲(橙)
    cv2.drawMarker(top, tuple(int(v) for v in nadir), (255, 0, 255),
                   cv2.MARKER_CROSS, 24, 3)                           # カメラ直下点
    labels = [((int(nadir[0]) + 14, int(nadir[1]) - 12), "直下点", (200, 0, 200))]
    # 枠の名前は、画像でいちばん上の辺のそばに書く
    for outline, name, rgb in ((box, "検出範囲", (0, 170, 200)), (work, "作業範囲", (230, 110, 0))):
        top_pt = outline[np.argmin(outline[:, 1])]
        labels.append(((int(top_pt[0]) + 6, max(0, int(top_pt[1]) - 26)), name, rgb))
    h_ch, s_ch, v_ch = cv2.split(hsv)
    print("\nID  色   面積[px] 短辺×長辺[mm]  判定    机座標(x, y)[m]   "
          "H(10/50/90%)   S(10/50/90%)   V(10/50/90%)  底面の中心(x, y)[m] 重心との差 高さ")
    bases = []
    for i, f in enumerate(found, start=1):
        cv2.drawContours(top, [f["contour"]], -1, (0, 0, 255), 2)
        (w, l) = sorted(cv2.minAreaRect(np.float32(f["outline"]))[1])
        w_mm, l_mm = w * 1000, l * 1000
        kind = "掴める" if w_mm <= GRASP_MAX_MM else "箱"
        x, y, _, _ = cv2.boundingRect(f["contour"])
        labels.append(((x, max(0, y - 26)), f"{i} {f['color']} {w_mm:.0f}mm {kind}", (200, 0, 0)))
        m = np.zeros(frame.shape[:2], np.uint8)
        cv2.drawContours(m, [f["contour"]], -1, 255, -1)
        pct = [np.percentile(c[m > 0], [10, 50, 90]).astype(int) for c in (h_ch, s_ch, v_ch)]
        # pick / place が狙う底面の中心。高さは、掴む物と箱で別の値を使う
        if kind == "箱":
            h_mm = args.target_height if args.target_height is not None else target_default
        else:
            h_mm = args.height if args.height is not None else obj_default
        bx, by = vision.base_center(f["outline"], h_mm / 1000.0)
        bases.append((bx, by, vision.base_outline(f["outline"], h_mm / 1000.0)))
        shift = np.hypot(bx - f["x"], by - f["y"]) * 1000
        print(f"{i:>2}  {f['color']}  {f['area']:>7.0f}  {w_mm:>5.0f}×{l_mm:<5.0f}   "
              f"{kind:<5} ({f['x']:.3f}, {f['y']:+.3f})  "
              f"{str(list(pct[0])):<14} {str(list(pct[1])):<14} {str(list(pct[2])):<14} "
              f"({bx:.3f}, {by:+.3f})   {shift:5.1f} mm  {h_mm:.0f} mm")
    top = draw_text(top, labels)

    # ---- 下段: 色ごとのマスク ----
    bottom = (frame * 0.2).astype(np.uint8)                           # 元の画像を暗くして下地にする
    legend = []
    for name, m in masks.items():
        rgb = PAINT.get(name, (255, 255, 255))
        bottom[m > 0] = rgb[::-1]                                     # BGR で塗る
        count = int(cv2.countNonZero(m))
        if count:
            legend.append(((12, 10 + 26 * len(legend)), f"■ {name}  {count} px", rgb))
    legend.append(((12, 10 + 26 * len(legend)),
                   f"狙う点(黄色): {vision.BASE_CORRECTION}({METHOD[vision.BASE_CORRECTION]})",
                   (255, 230, 0)))
    cv2.polylines(bottom, [box], True, (255, 255, 0), 2)
    cv2.polylines(bottom, [work], True, (0, 140, 255), 2)
    # 検出した物ごとの重心(画像上)を白い十字と ID で、底面の輪郭を黄色の線で、
    # 底面の中心を黄色の点で示し、重心と中心を線でつなぐ。どの色の上でも見えるよう黒で縁取る
    for i, (f, (bx, by, base_outline)) in enumerate(zip(found, bases), start=1):
        c = (int(f["u"]), int(f["v"]))
        b = tuple(int(round(v)) for v in to_pixel(calib, [(bx, by)])[0])
        # 底面の輪郭(base_outline のとき、base_center はこの点の平均)。黒で縁取った黄色の線
        if vision.BASE_CORRECTION == "base_outline":
            poly = to_pixel(calib, base_outline).round().astype(np.int32)
            cv2.polylines(bottom, [poly], True, (0, 0, 0), 4)
            cv2.polylines(bottom, [poly], True, (0, 230, 255), 2)
        cv2.drawMarker(bottom, c, (0, 0, 0), cv2.MARKER_CROSS, 22, 5)
        cv2.drawMarker(bottom, c, (255, 255, 255), cv2.MARKER_CROSS, 20, 2)
        cv2.line(bottom, c, b, (255, 255, 255), 1)
        cv2.circle(bottom, b, 5, (0, 0, 0), -1)            # 十字と重なっても見えるよう、
        cv2.circle(bottom, b, 3, (0, 230, 255), -1)        # 上に黄色の点を置く
        legend.append(((c[0] + 10, c[1] - 30), str(i), (255, 255, 255)))
        # 狙う点の机座標[m]。ID と重ならないよう、点の右下に書く
        legend.append(((b[0] + 12, b[1] + 6), f"({bx:.3f}, {by:+.3f})", (255, 230, 0)))
    bottom = draw_text(bottom, legend, size=20, stroke=(0, 0, 0))

    cv2.imwrite(OUT_PATH, np.vstack([top, bottom]))
    print(f"\n結果の画像: {OUT_PATH}")
    print("  上: 検出の結果(赤い線=輪郭、水色の枠=検出範囲、橙の枠=作業範囲、紫の十字=カメラ直下点)")
    print("  下: 色ごとのマスク(判定された色で塗ってある。白い十字と数字=物ごとの重心と ID、"
          "黄色の点と数値=狙う点とその机座標[m]、黄色の線=底面の輪郭(base_outline のとき))")


if __name__ == "__main__":
    main()
