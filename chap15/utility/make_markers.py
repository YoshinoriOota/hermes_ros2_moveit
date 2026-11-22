#!/usr/bin/env python3
"""make_markers.py — 較正用の ArUco マーカー4枚を PNG で出力する"""
import cv2
import numpy as np

DICT = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
SIDE_PX = 600      # マーカー本体の画素数
MARGIN_PX = 60     # 周囲の白余白。マーカーの1マス分以上とる

for marker_id in range(4):
    marker = cv2.aruco.drawMarker(DICT, marker_id, SIDE_PX)
    size = SIDE_PX + MARGIN_PX * 2
    canvas = np.full((size, size), 255, dtype=np.uint8)   # 白紙を作る
    canvas[MARGIN_PX:-MARGIN_PX, MARGIN_PX:-MARGIN_PX] = marker
    cv2.imwrite(f"aruco_{marker_id}.png", canvas)
    print(f"aruco_{marker_id}.png を出力しました")
