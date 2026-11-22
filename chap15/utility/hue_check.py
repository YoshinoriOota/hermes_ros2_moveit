#!/usr/bin/env python3
"""hue_check.py — 物ごとの色相(H)のヒストグラムを、色の範囲と並べて描く。

色の境目(color_ranges.yaml の colors と brown_hue)を決めるための道具。次を1枚の画像にする。
  1段目: H の値ごとの色
  2段目: COLORS の範囲(--hue で変える値)
  3段目: 茶の範囲 BROWN_HUE(--brown-hue で変える値)
  4段目: 検出範囲の中の、色のある画素全体のヒストグラム
  5段目以降: 検出した物ごとのヒストグラム
物ごとの画素は、色で判定された輪郭の周り(REGION_PX)の、白い板ではない画素。
ほかの物の輪郭の内側は除く。色の境目で抜けた側面なども含めるので、「1つの物が
2つの色に分かれるか」が分かる。
端末には、その画素が今の設定で何色と判定されたかの割合を出す。

結果の画像は、いつも ~/ros2_ws/utility/hue_check.png に保存する(上書きする)。

使い方(ROS 2 と ros2_ws の setup.bash を読み込んだ端末で):
    python3 hue_check.py calib.png
    python3 hue_check.py calib.png --hue 赤=0:10,150:180 --hue 紫=130:150
--hue などで、色の判定の値を変えて描ける(設定ファイルは書き換えない)。
変えた値は最後に、その値が置かれているファイル(color_ranges.yaml・camera_pose.yaml・
vision.py)へ書き写せる形で表示する。
"""
import argparse
import os

import cv2
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib import font_manager

from arm_commander import vision
from color_check import FONT_PATH, GRASP_MAX_MM

OUT_PATH = os.path.expanduser("~/ros2_ws/utility/hue_check.png")
REGION_PX = 15          # 輪郭の周りをこの距離[px]まで含める(抜けた側面を拾うため)
BOARD_SAT_MAX = 45      # これ未満の彩度で明るい画素は、白い板とみなす
INK, MUTED = "#222222", "#666666"


# 数値で変えられる値: (オプション名, vision モジュールの変数名, 型)
NUMBER_PARAMS = [
    ("--sat-min", "SAT_MIN", int),
    ("--val-max", "VAL_MAX", int),
    ("--brown-val-max", "BROWN_VAL_MAX", int),
    ("--brown-sat-max", "BROWN_SAT_MAX", int),
    ("--area-min", "AREA_MIN", int),
    ("--area-max", "AREA_MAX", int),
    ("--touch-px", "TOUCH_PX", int),
    ("--fragment-area", "FRAGMENT_AREA", int),
]
# 「下限:上限」で変えられる値: (オプション名, 変数名, 型)
RANGE_PARAMS = [
    ("--brown-hue", "BROWN_HUE", int),
    ("--detect-x", "DETECT_X", float),
    ("--detect-y", "DETECT_Y", float),
]


def parse_range(text: str, cast) -> tuple:
    """「下限:上限」を (下限, 上限) にする"""
    lo, hi = text.split(":")
    return cast(lo), cast(hi)


def add_param_arguments(parser) -> None:
    """色の判定などの値を変えるオプションを登録する"""
    for opt, name, _ in NUMBER_PARAMS:
        parser.add_argument(opt, help=f"vision.{name}(今は {getattr(vision, name)})")
    for opt, name, _ in RANGE_PARAMS:
        parser.add_argument(opt, metavar="下限:上限",
                            help=f"vision.{name}(今は {getattr(vision, name)})")
    parser.add_argument("--hue", action="append", metavar="名前=下限:上限",
                        help="色の名前と色相の範囲(vision.COLORS)。何回でも指定できる。"
                             "例: --hue 黄=17:35  --hue 赤=0:8,165:180")


# 値が置かれている場所: 変数名 → (ファイル, キー)。ここに無い値は vision.py にある
SETTING_FILE = {
    "SAT_MIN": ("color_ranges.yaml", "sat_min"),
    "VAL_MAX": ("color_ranges.yaml", "val_max"),
    "BROWN_VAL_MAX": ("color_ranges.yaml", "brown_val_max"),
    "BROWN_SAT_MAX": ("color_ranges.yaml", "brown_sat_max"),
    "BROWN_HUE": ("color_ranges.yaml", "brown_hue"),
    "DETECT_X": ("camera_pose.yaml", "detect_x"),
    "DETECT_Y": ("camera_pose.yaml", "detect_y"),
}


def setting_line(name: str, value) -> tuple[str, str]:
    """変えた値を、それが置かれているファイルに書き写せる形の (ファイル, 行) にする"""
    if name in SETTING_FILE:
        path, key = SETTING_FILE[name]
        text = f"[{value[0]}, {value[1]}]" if isinstance(value, tuple) else f"{value}"
        return path, f"{key}: {text}"
    return "vision.py", f"{name} = {value}"


def apply_params(args) -> list[tuple[str, str]]:
    """オプションで指定された値を vision モジュールに差し替え、変えた (ファイル, 行) を返す。
    vision.py の関数は呼ぶたびにモジュールの変数を読むので、処理はそのまま使える"""
    changed = []
    for opt, name, cast in NUMBER_PARAMS:
        value = getattr(args, opt[2:].replace("-", "_"))
        if value is not None:
            setattr(vision, name, cast(value))
            changed.append(setting_line(name, cast(value)))
    for opt, name, cast in RANGE_PARAMS:
        value = getattr(args, opt[2:].replace("-", "_"))
        if value is not None:
            setattr(vision, name, parse_range(value, cast))
            changed.append(setting_line(name, parse_range(value, cast)))
    if args.hue:
        # 「名前=下限:上限[,下限:上限]」。赤のように範囲が2つある色は、カンマで並べる
        new = {}
        for item in args.hue:
            name, ranges = item.split("=")
            new[name] = [parse_range(r, int) for r in ranges.split(",")]
        colors = [(n, lo, hi) for n, lo, hi in vision.COLORS if n not in new]
        colors += [(n, a, b) for n, rs in new.items() for a, b in rs]
        colors.sort(key=lambda c: c[1])               # color_ranges.yaml と同じく、色相の小さい順に並べる
        for (n1, _, hi1), (n2, lo2, _) in zip(colors, colors[1:]):
            if lo2 < hi1:
                print(f"!! 色相の範囲が重なっています: {n1} と {n2}({lo2}〜{hi1})。"
                      "重なった画素は両方の色になります")
        vision.COLORS = colors
        body = "\n".join(f"  - [{n}, {a}, {b}]" for n, a, b in colors)
        changed.append(("color_ranges.yaml", "colors:\n" + body))
    return changed


def hue_rgb(h: float):
    """OpenCV の H(0〜179)を、画面に描く色(RGB 0〜1)にする"""
    return cv2.cvtColor(np.uint8([[[int(h), 255, 255]]]), cv2.COLOR_HSV2RGB)[0, 0] / 255


def object_pixels(found, hsv, region):
    """物ごとに、輪郭の周りの白い板ではない画素のマスクを返す"""
    _, s, v = cv2.split(hsv)
    not_board = region & ((s >= BOARD_SAT_MAX) | (v < 150))
    near = np.ones((2 * REGION_PX + 1, 2 * REGION_PX + 1), np.uint8)
    filled = []
    for f in found:
        m = np.zeros(hsv.shape[:2], np.uint8)
        cv2.drawContours(m, [f["contour"]], -1, 255, -1)
        filled.append(m > 0)
    out = []
    for k, own in enumerate(filled):
        # 周りを広げても、ほかの物(隣の箱など)の画素は拾わない。自分の輪郭の内側は必ず含める
        others = np.zeros_like(own)
        for j, m in enumerate(filled):
            if j != k:
                others |= m
        grown = cv2.dilate(own.astype(np.uint8), near) > 0
        out.append((grown & not_board & ~others) | own)
    return out


def class_share(mask, masks) -> str:
    """mask の画素が、今の設定で何色と判定されたかの割合を文字にする"""
    total = int(mask.sum())
    shares = []
    for name, m in masks.items():
        k = int((mask & (m > 0)).sum())
        if k:
            shares.append((k, name))
    rest = total - sum(k for k, _ in shares)
    if rest > 0:
        shares.append((rest, "色なし"))
    shares.sort(reverse=True)
    return "  ".join(f"{name} {k * 100 / total:.0f}%" for k, name in shares if k * 100 / total >= 1)


def band(ax, label):
    ax.set_xlim(0, 180)
    ax.set_yticks([])
    for side in ("top", "right", "left"):
        ax.spines[side].set_visible(False)
    ax.tick_params(axis="x", labelsize=8, colors=MUTED)
    if label:                                   # 軸の左端のすぐ外に置く
        ax.text(-0.01, 0.5, label, ha="right", va="center", fontsize=10, color=MUTED,
                transform=ax.transAxes)


def main():
    try:
        vision.load_settings()              # オプションの説明に今の値を出すため、先に読む
    except RuntimeError as e:
        raise SystemExit(str(e))
    parser = argparse.ArgumentParser(description="物ごとの色相のヒストグラムを、色の範囲と並べて描く")
    parser.add_argument("image", help="描く画像")
    add_param_arguments(parser)
    args = parser.parse_args()
    changed = apply_params(args)

    frame = cv2.imread(args.image)
    if frame is None:
        raise SystemExit(f"{args.image} が読めません")
    source = os.path.basename(args.image)

    calib = vision.Calibration()
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    h_ch, s_ch, _ = cv2.split(hsv)
    region = vision.detect_mask(frame.shape, calib) > 0
    masks = vision.color_masks(hsv, region)
    # ID は color_check.py と同じ番号にする。黒は色相を見ないので描かない
    found = [(i, f) for i, f in enumerate(vision.find_objects(frame, calib), start=1)
             if f["color"] != "黒"]
    pixels = object_pixels([f for _, f in found], hsv, region)

    rows = [("検出範囲の全体", region & (s_ch >= vision.SAT_MIN), "")]
    print("ID  物                 画素   H(10/50/90%)   今の設定で判定される色の割合")
    for (i, f), m in zip(found, pixels):
        m &= s_ch >= vision.SAT_MIN                 # 色相は、色のある画素だけで数える
        kind = "箱" if vision.outline_width(f["outline"]) * 1000 > GRASP_MAX_MM else "ブロック"
        share = class_share(m, masks)
        p = np.percentile(h_ch[m], [10, 50, 90]).astype(int) if m.any() else []
        print(f"{i:>2}  {f['color']}の{kind:<8}  {int(m.sum()):>6}   {str(list(p)):<14} {share}")
        rows.append((f"ID{i} {f['color']}の{kind}", m, share))

    font_manager.fontManager.addfont(FONT_PATH)
    plt.rcParams["font.family"] = font_manager.FontProperties(fname=FONT_PATH).get_name()
    bounds = sorted({lo for _, lo, _ in vision.COLORS} | {hi for _, _, hi in vision.COLORS})
    fig = plt.figure(figsize=(11, 3.2 + 1.1 * len(rows)))
    gs = fig.add_gridspec(3 + len(rows), 1, hspace=0.75,
                          height_ratios=[0.45, 0.7, 0.45] + [1.0] * len(rows))

    ax = fig.add_subplot(gs[0])
    ax.imshow([[hue_rgb(h) for h in range(180)]], aspect="auto", extent=(0, 180, 0, 1))
    band(ax, "H の色")
    ax.set_xticks([])
    title = f"色相 H と色の範囲（{source}）"
    if changed:
        title += "　※ 設定ファイルの値から変えて描いています"
    ax.set_title(title, loc="left", fontsize=12, color=INK, pad=8)

    ax = fig.add_subplot(gs[1])
    for name, lo, hi in vision.COLORS:
        ax.barh(0.5, hi - lo, left=lo, height=0.8, color=hue_rgb((lo + hi) / 2),
                edgecolor="white", linewidth=2)
        ax.text((lo + hi) / 2, 0.5, name, ha="center", va="center", fontsize=11, color=INK,
                bbox=dict(boxstyle="round,pad=0.15", fc="white", ec="none", alpha=0.85))
    ax.set_ylim(0, 1)
    band(ax, "COLORS\n（--hue）")
    ax.set_xticks(bounds)

    ax = fig.add_subplot(gs[2])
    lo, hi = vision.BROWN_HUE
    ax.barh(0.5, hi - lo, left=lo, height=0.7, color="#96643a", edgecolor="white", linewidth=2)
    ax.text(hi + 2, 0.5, f"茶：V < {vision.BROWN_VAL_MAX} または S < {vision.BROWN_SAT_MAX} の画素"
            "（ほかの色より先に判定）", va="center", fontsize=9, color=INK)
    ax.set_ylim(0, 1)
    band(ax, "BROWN_HUE\n（--brown-hue）")
    ax.set_xticks([lo, hi])

    for k, (label, m, share) in enumerate(rows):
        ax = fig.add_subplot(gs[3 + k])
        cnt = np.bincount(h_ch[m], minlength=180)[:180]
        ax.bar(np.arange(180) + 0.5, cnt, width=1.0, color="#555555")
        for b in bounds:
            ax.axvline(b, color="#999999", lw=0.8, ls="--", zorder=0)
        band(ax, "")
        ax.set_xticks(bounds)
        ax.text(-0.01, 0.65, label, ha="right", va="center", fontsize=10, color=INK,
                transform=ax.transAxes)
        ax.text(-0.01, 0.25, f"{int(m.sum())} 画素", ha="right", va="center", fontsize=9,
                color=MUTED, transform=ax.transAxes)
        if share:
            ax.set_title(share, loc="right", fontsize=9, color=MUTED, pad=2)
    fig.text(0.01, 0.005, "ヒストグラム：色のある画素（S ≥ SAT_MIN）の色相の数。破線は COLORS の境目。"
             "境目をまたぐ山は、1つの物が2つの色に分かれる。右上は今の設定で判定される色の割合。",
             fontsize=8, color=MUTED)
    fig.savefig(OUT_PATH, dpi=150, bbox_inches="tight")
    print(f"\n結果の画像: {OUT_PATH}")
    if changed:
        for path in sorted({p for p, _ in changed}):
            print(f"\nこの値でよければ、{path} の次の行を書き換える:")
            for p, line in changed:
                if p == path:
                    print("  " + line.replace("\n", "\n  "))


if __name__ == "__main__":
    main()
