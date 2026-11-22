import numpy as np
from scipy.optimize import curve_fit

# 測定データ（爪が接触して 0 mm になった点は除く）
R = np.array([1.10, 0.90, 0.60, 0.30, 0.26,   # 閉じる方向 (radian)
              0.26, 0.30, 0.60, 0.90, 1.10])  # 開く方向 (radian)
D = np.array([47.5, 39.4, 26.7, 10.6, 7.9,    # 閉じる方向 (mm)
              6.3, 9.8, 25.5, 39.3, 47.7])    # 開く方向 (mm)

# モデル
def model(R, amp, scale, offset):
    return amp * np.sin(scale * R) + offset

# フィッティング
popt, pcov = curve_fit(model, R, D, p0=[60.0, 1.0, -5.0])  # p0: 初期値
amp, scale, offset = popt

print(f"GRIP_MM_AMP    = {amp}")
print(f"GRIP_MM_SCALE  = {scale}")
print(f"GRIP_MM_OFFSET = {offset}")
print("誤差 [mm] =", np.round(model(R, amp, scale, offset) - D, 1))
