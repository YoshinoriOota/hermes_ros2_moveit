#!/usr/bin/env python3
"""camera_check.py — 較正用の画像を1枚保存し、マーカーの写り具合を確かめる。

calib.png(較正に使う元の画像)と、検出したマーカーの枠を描いた
calib_marked.png(目で確かめる用)を保存する。GUI は開かない。
"""
import os

import cv2
import rclpy

from arm_commander.camera import Camera

OUT_DIR = os.path.expanduser("~/ros2_ws/utility")
DICT = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
PARAMS = cv2.aruco.DetectorParameters_create()


def main():
    rclpy.init()
    cam = Camera()
    log = cam.get_logger()
    try:
        frame = cam.grab()
    except RuntimeError as e:
        log.error(str(e))
        os._exit(1)

    h, w = frame.shape[:2]
    log.info(f"取得しました: {w} x {h}")
    # 較正に使う画像なので、描き込みのない元の1枚を先に保存する
    cv2.imwrite(os.path.join(OUT_DIR, "calib.png"), frame)

    corners, ids, _ = cv2.aruco.detectMarkers(frame, DICT, parameters=PARAMS)
    if ids is None:
        log.warn("ArUco マーカーは検出できませんでした")
        os._exit(1)
    log.info(f"検出したマーカー id: {sorted(int(i) for i in ids.flatten())}")
    marked = frame.copy()
    cv2.aruco.drawDetectedMarkers(marked, corners, ids)
    cv2.imwrite(os.path.join(OUT_DIR, "calib_marked.png"), marked)
    log.info(f"保存しました: {OUT_DIR}/calib.png, calib_marked.png")
    os._exit(0)


if __name__ == "__main__":
    main()
