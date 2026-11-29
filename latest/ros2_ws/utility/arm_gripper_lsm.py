import numpy as np

# 測定データ
R = np.array([0.00, 0.30, 0.60, 0.90, 1.10]) # (radian)
D = np.array([3.0, 14.0, 29.0, 42.0, 50.0])  # (mm)

GRIP_MM_BASE = D[0]

# 間隔 = GRIP_MM_BASE + GRIP_MM_PER_RAD * 角度 の最小二乗解
GRIP_MM_PER_RAD = np.sum(R * (D - GRIP_MM_BASE)) / np.sum(R * R)

print(f"GRIP_MM_PER_RAD = {GRIP_MM_PER_RAD}")
print("誤差 [mm] =", np.round(GRIP_MM_BASE + GRIP_MM_PER_RAD * R - D, 1))
