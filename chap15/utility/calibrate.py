#!/usr/bin/env python3
"""calibrate.py — 四隅のマーカーを検出し、画像座標→机座標の変換を求める"""
import os

import numpy as np
import cv2
import yaml

# マーカー中心の机座標[m]。定規で実測した値に書き換える
TABLE_XY = {
    0: (0.02, -0.205),
    1: (0.02,  0.205),
    2: (0.32,  0.205),
    3: (0.32, -0.205),
}
DICT = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
PARAMS = cv2.aruco.DetectorParameters_create()
# 結果の保存先。camera.yaml と同じ場所に置き、vision.py はここから読む
HOMOGRAPHY = os.path.expanduser("~/.ros/camera_info/homography.yaml")

# カメラのキャリブレーション結果
with open(os.path.expanduser("~/.ros/camera_info/camera.yaml")) as f:
    _info = yaml.safe_load(f)
# カメラの焦点距離やレンズの中心など
K = np.array(_info["camera_matrix"]["data"]).reshape(3, 3)
# カメラの歪係数
D = np.array(_info["distortion_coefficients"]["data"])


def undistort(pts):
    """画像上の点 (N, 2) からレンズの歪みを取り除く"""
    pts = np.float32(pts).reshape(-1, 1, 2)
    return cv2.undistortPoints(pts, K, D, P=K).reshape(-1, 2)


def detect_centers(image):
    """検出したマーカーの {id: 画像上の中心(u, v)} を返す"""
    corners, ids, _ = cv2.aruco.detectMarkers(image, DICT, parameters=PARAMS)
    if ids is None:
        return {}
    # corners[i] は4隅の座標。歪みを除いてから平均し、中心とする
    return {int(i): undistort(c[0]).mean(axis=0)
            for i, c in zip(ids.flatten(), corners)}

def check_squareness(image, H):
    """マーカーは正方形なので、変換後の4辺は揃うはず。揃わなければ
    TABLE_XY の値が実際の配置と違う。4点の残差では絶対に分からない誤りを、
    ここで初めて検出できる"""
    corners, ids, _ = cv2.aruco.detectMarkers(image, DICT, parameters=PARAMS)
    sides_all, worst = [], 0.0

    print("検算2: マーカーの一辺(正方形なら4辺が揃う)")
    for i, c in sorted(zip(ids.flatten(), corners), key=lambda t: t[0]):
        pts = cv2.perspectiveTransform(
            undistort(c[0]).reshape(-1, 1, 2), H).reshape(-1, 2)
        sides = [np.linalg.norm(pts[k] - pts[(k + 1) % 4]) * 1000
                 for k in range(4)]
        spread = (max(sides) - min(sides)) / np.mean(sides) * 100
        worst = max(worst, spread)
        sides_all += sides
        print(f"  id {int(i)}: 平均 {np.mean(sides):5.1f} mm  "
              f"ばらつき {spread:4.1f} %")

    print(f"  → 全体の平均 {np.mean(sides_all):.1f} mm")
    print("     印刷したマーカーの一辺と比べてください")
    if worst > 10.0:
        print(f"  !! ばらつきが {worst:.1f} % あります。TABLE_XY の値が"
              "実際の配置と違う可能性が高いので、測り直してください")
    return worst

def main():
    image = cv2.imread("calib.png")          # camera_check で保存した画像
    if image is None:                        # 読めないと後段が例外で落ちる
        raise SystemExit("calib.png が読めません。"
                         "camera_check で保存できているか確認してください")

    centers = detect_centers(image)

    missing = set(TABLE_XY) - set(centers)
    if missing:                              # 4枚そろわなければ較正しない
        raise SystemExit(f"マーカー {sorted(missing)} が検出できません。"
                         "照明・ピント・マーカーの写り込みを確認してください")

    src = np.float32([centers[i] for i in sorted(TABLE_XY)])      # 画像座標
    dst = np.float32([TABLE_XY[i] for i in sorted(TABLE_XY)])     # 机座標
    H, _ = cv2.findHomography(src, dst)

    with open(HOMOGRAPHY, "w") as f:
        # マーカーの机座標も残す。API は撮影のたびにこれと比べ、
        # カメラか板が動いていないかを確かめる
        yaml.safe_dump({"homography": H.tolist(),
                        "markers": {i: list(xy) for i, xy in TABLE_XY.items()}},
                       f)
    print(f"{HOMOGRAPHY} を保存しました")

    # 検算1:求めた行列で src を変換し、実測値とどれだけ違うかを見る。
    # ただし4点から作った行列なので、ここは必ず 0 に近い値になる。
    # 計算が破綻していないことしか確かめられない
    print("検算1: 較正に使った4点(必ず 0 に近くなる)")
    back = cv2.perspectiveTransform(src.reshape(-1, 1, 2), H).reshape(-1, 2)
    for i, (got, want) in enumerate(zip(back, dst)):
        err = np.linalg.norm(got - want) * 1000
        print(f"  id {i}: 誤差 {err:.1f} mm")

    print()
    check_squareness(image, H)

if __name__ == "__main__":
    main()
