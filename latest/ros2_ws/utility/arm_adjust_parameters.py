#!/usr/bin/env python3
"""XY 到達誤差モデルと Z 沈み込みモデルの係数同定。

入力は 14_arm_configuration.md 14.4節の21点測定表（補正なしで測った理論値と実測値）。
段階1（成分別の線形最小二乗）で項を選び、段階2（同時非線形最小二乗）で
実装に使う4係数を決める。Z は距離 r と指定高さ z の線形式で求める。
実行には numpy と scipy が要る。
"""

import numpy as np
from scipy.optimize import least_squares

# --- 測定データ（mm）: 理論X Y Z, 実測X Y Z ---
DATA = np.array([
    [198,    1,  32,  185,    0,  16],
    [200,  101,  26,  200,   95,  12],
    [197, -100,  33,  185,  -90,  21],
    [147,   -3,  32,  145,    5,  30],
    [152,   98,  33,  160,   95,  28],
    [149,  -99,  31,  130,  -95,  22],
    [248,    0,  35,  240,    0,  17],
    [249,   98,  34,  250,   95,  14],
    [248, -101,  34,  235,  -90,  17],
    [180,   49,  45,  175,   40,  30],
    [184,  -53,  49,  170,  -50,  34],
    [220,   54,  51,  210,   45,  30],
    [219,  -52,  46,  205,  -50,  26],
    [181,   51, 100,  180,   45,  80],
    [180,  -49, 103,  170,  -50,  86],
    [221,   52, 101,  220,   45,  75],
    [224,  -50,  99,  210,  -45,  71],
    [179,   46, 151,  180,   40, 130],
    [176,  -51, 147,  170,  -50, 130],
    [223,   47, 151,  225,   45, 125],
    [219,  -47, 149,  215,  -50, 120],
], float)

P, M = DATA[:, 0:3], DATA[:, 3:6]
p, m = P[:, :2], M[:, :2]
N = len(P)

r_p = np.hypot(p[:, 0], p[:, 1])
th_p = np.arctan2(p[:, 1], p[:, 0])
r_m = np.hypot(m[:, 0], m[:, 1])
th_m = np.arctan2(m[:, 1], m[:, 0])
dr, dth = r_m - r_p, th_m - th_p
z_p = P[:, 2]

QUANT = 5.0 / np.sqrt(12)  # 実測 XY が5mm刻みであることによる量子化ノイズ


def rms(v):
    return float(np.sqrt(np.mean(np.asarray(v) ** 2)))


# =====================================================================
# 1. 誤差の分解
# =====================================================================
print("=== 1. 誤差の分解 ===")
print(" No.   r_p   th_p     dr   r*dth")
for i in range(N):
    print(f" {i+1:3d} {r_p[i]:6.1f} {np.degrees(th_p[i]):6.2f} "
          f"{dr[i]:6.2f} {r_p[i]*dth[i]:7.2f}")
print(f" RMS: 半径 {rms(dr):.2f} mm / 接線 {rms(r_p*dth):.2f} mm")
print(f"      XY 距離 {rms(np.linalg.norm(m - p, axis=1)):.2f} mm")
print("      ※ 接線成分は r_p*dth の近似なので、2成分の二乗和は XY 距離と厳密には一致しない")
print(f" 量子化ノイズ: 軸あたり {QUANT:.2f} mm / 2D {QUANT*np.sqrt(2):.2f} mm")

print("\n 左右の非対称（|th| < 5deg は中央として除く）:")
right = th_p < np.radians(-5)
left = th_p > np.radians(5)
center = ~right & ~left
print(f"  右側 (th<0, {right.sum()}点) dr 平均 {dr[right].mean():+.2f} mm")
print(f"  左側 (th>0, {left.sum()}点) dr 平均 {dr[left].mean():+.2f} mm")
print(f"  中央 No.{(np.where(center)[0]+1).tolist()}")

# =====================================================================
# 2. 段階1: 成分別の線形最小二乗
# =====================================================================
BASIS = {"1": np.ones(N), "r": r_p, "sin": np.sin(th_p),
         "r*sin": r_p*np.sin(th_p), "z*sin": z_p*np.sin(th_p)}


def linfit(y, keys):
    X = np.column_stack([BASIS[k] for k in keys])
    c = np.linalg.lstsq(X, y, rcond=None)[0]
    resid = y - X @ c
    r2 = 1 - (resid**2).sum() / ((y - y.mean())**2).sum()
    return c, resid, r2


def linfit_loo(y, keys):
    X = np.column_stack([BASIS[k] for k in keys])
    e = []
    for i in range(N):
        k = [j for j in range(N) if j != i]
        c = np.linalg.lstsq(X[k], y[k], rcond=None)[0]
        e.append(y[i] - X[i] @ c)
    return np.array(e)


print("\n=== 2. 段階1: 半径方向 dr の説明変数を選ぶ ===")
print(f"{'説明変数':22s} {'R2':>6} {'残差RMS':>8} {'LOO':>7}")
for keys in [("1", "r"), ("1", "sin"), ("1", "r", "sin"),
             ("1", "r", "sin", "r*sin"), ("1", "r", "sin", "z*sin")]:
    c, resid, r2 = linfit(dr, keys)
    print(f"{'+'.join(keys):22s} {r2:6.3f} {rms(resid):8.2f} "
          f"{rms(linfit_loo(dr, keys)):7.2f}   c={np.round(c, 5).tolist()}")

c_dr, resid_dr, r2_dr = linfit(dr, ("1", "r", "sin"))
print(f"\n dr = {c_dr[0]:+.3f} {c_dr[1]:+.5f}*r {c_dr[2]:+.3f}*sin(th)  [mm]")
print(f" 残差 RMS {rms(resid_dr):.2f} mm / 最大 {np.abs(resid_dr).max():.2f} mm "
      f"(No.{np.argmax(np.abs(resid_dr))+1})")
print(f" 残差が量子化ノイズ {QUANT:.2f} mm 以内: {(np.abs(resid_dr) <= QUANT).sum()}/{N} 点")
print(" No.  dr実測   モデル    残差")
for i in range(N):
    print(f" {i+1:3d} {dr[i]:7.2f} {dr[i]-resid_dr[i]:8.2f} {resid_dr[i]:7.2f}")

print("\n=== 段階1: 方位角 ===")
k1 = np.linalg.lstsq(th_p[:, None], dth, rcond=None)[0][0]
tan_resid = r_p * (dth - th_p * k1)
print(f" 全{N}点      : th_m = {1+k1:.4f}*th_p / 接線残差 RMS {rms(tan_resid):.2f} mm")
k_loo = []
for i in range(N):
    sel = [j for j in range(N) if j != i]
    k_loo.append(1 + np.linalg.lstsq(th_p[sel, None], dth[sel], rcond=None)[0][0])
k_loo = np.array(k_loo)
print(f" 1点ずつ除いたときの係数: {k_loo.min():.4f} 〜 {k_loo.max():.4f} "
      f"(最も動くのは No.{np.argmax(np.abs(k_loo-(1+k1)))+1} を除いたとき)")
sel = [j for j in range(N) if j != 5]  # No.6 を除外
k6 = np.linalg.lstsq(th_p[sel, None], dth[sel], rcond=None)[0][0]
print(f" No.6 除外   : th_m = {1+k6:.4f}*th_p / 接線残差 RMS "
      f"{rms(r_p[sel]*(dth[sel]-th_p[sel]*k6)):.2f} mm")
order = np.argsort(-np.abs(tan_resid))[:3]
print(" 接線残差の大きい点: " + ", ".join(f"No.{i+1} {tan_resid[i]:+.2f} mm" for i in order))

# =====================================================================
# 3. 段階2: 4係数の同時非線形最小二乗
# =====================================================================
def forward(q, pts):
    """予測座標 -> 実測座標。q = (a, b, c, k)"""
    a, b, c, k = q
    r = np.hypot(pts[:, 0], pts[:, 1])
    t = np.arctan2(pts[:, 1], pts[:, 0])
    r2 = (1 + a) * r + b + c * np.sin(t)
    t2 = k * t
    return np.column_stack([r2 * np.cos(t2), r2 * np.sin(t2)])


def solve(pts, meas, q0=(0.0, 0.0, 0.0, 1.0)):
    return least_squares(lambda q: (forward(q, pts) - meas).ravel(), q0).x


def loo_2d(pts, meas, solver):
    e = []
    for i in range(len(pts)):
        k = [j for j in range(len(pts)) if j != i]
        q = solver(pts[k], meas[k])
        e.append(((forward(q, pts[i:i+1]) - meas[i:i+1]) ** 2).sum())
    return float(np.sqrt(np.mean(e)))


q = solve(p, m)
err = np.linalg.norm(m - forward(q, p), axis=1)
print("\n=== 3. 段階2: 4係数の同時最小二乗 ===")
print(f" a = {q[0]:+.4f}  b = {q[1]:+.3f} mm  c = {q[2]:+.3f} mm  k = {q[3]:.4f}")
print(f" 当てはめ RMS {rms(err):.2f} mm / 最大 {err.max():.2f} mm (No.{np.argmax(err)+1}) / "
      f"LOO {loo_2d(p, m, solve):.2f} mm")
print(" 段階1との差:")
for nm, s1, s2 in [("a", c_dr[1], q[0]), ("b", c_dr[0], q[1]),
                   ("c", c_dr[2], q[2]), ("k", 1+k1, q[3])]:
    print(f"  {nm}: 段階1 {s1:+.5f} -> 段階2 {s2:+.5f}")
q1 = (c_dr[1], c_dr[0], c_dr[2], 1 + k1)
for deg in (30, -30):
    t = np.radians(deg)
    pt = np.array([[280*np.cos(t), 280*np.sin(t)]])
    d = np.linalg.norm(forward(q1, pt) - forward(q, pt))
    print(f"  r=280mm, th={deg:+d}deg での段階1と段階2の着地点の差 {d:.2f} mm")

# =====================================================================
# 4. 他モデルとの比較（LOO）
# =====================================================================
def umeyama(src, dst, with_scale):
    ms, md = src.mean(0), dst.mean(0)
    a_, b_ = src - ms, dst - md
    U, S, Vt = np.linalg.svd(b_.T @ a_ / len(src))
    D = np.diag([1.0, np.sign(np.linalg.det(U @ Vt))])
    R = U @ D @ Vt
    s = (S * np.diag(D)).sum() * len(src) / (a_**2).sum() if with_scale else 1.0
    return lambda x: (s * (R @ x.T)).T + (md - s * R @ ms)


MODELS = {
    "補正なし":                 (0, lambda s, d: (lambda x: x)),
    "平行移動のみ":             (2, lambda s, d: (lambda x, t=(d-s).mean(0): x + t)),
    "剛体変換":                 (3, lambda s, d: umeyama(s, d, False)),
    "相似変換":                 (4, lambda s, d: umeyama(s, d, True)),
    "本モデル(a,b,c,k)":        (4, lambda s, d: (lambda x, q=solve(s, d): forward(q, x))),
    "アフィン変換":             (6, lambda s, d: (lambda x, A=np.linalg.lstsq(
                                     np.c_[s, np.ones(len(s))], d, rcond=None)[0]:
                                     np.c_[x, np.ones(len(x))] @ A)),
}

print("\n=== 4. モデル比較 ===")
print(f"{'モデル':22s} {'自由度':>4} {'当てはめRMS':>10} {'LOO':>7}")
for name, (ndof, build) in MODELS.items():
    f = build(p, m)
    fit_rms = rms(np.linalg.norm(m - f(p), axis=1))
    e = []
    for i in range(N):
        k = [j for j in range(N) if j != i]
        e.append(((build(p[k], m[k])(p[i:i+1]) - m[i:i+1]) ** 2).sum())
    print(f"{name:22s} {ndof:4d} {fit_rms:10.2f} {np.sqrt(np.mean(e)):7.2f}")

# =====================================================================
# 5. Z 方向（沈み込み = 理論Z - 実測Z）
# =====================================================================
sag = P[:, 2] - M[:, 2]
print("\n=== 5. Z 方向 ===")
print(f" 沈み込み 平均 {sag.mean():.2f} mm / RMS {rms(sag):.2f} mm / "
      f"最小 {sag.min():.1f} 最大 {sag.max():.1f} mm")
for zc, lo, hi in [(30, 0, 40), (50, 40, 75), (100, 75, 125), (150, 125, 1e9)]:
    sel = (z_p >= lo) & (z_p < hi)
    print(f"  指定Z = {zc:3d} mm ({sel.sum()}点) 平均 {sag[sel].mean():5.2f} mm")
print(f"{'説明変数':10s} {'R2':>6} {'残差RMS':>8} {'LOO':>7}")
ZB = {"r": r_p, "z": z_p, "1": np.ones(N)}
cz = None
for keys in [("r", "1"), ("z", "1"), ("r", "z", "1")]:
    X = np.column_stack([ZB[k] for k in keys])
    c = np.linalg.lstsq(X, sag, rcond=None)[0]
    res = sag - X @ c
    r2 = 1 - (res**2).sum() / ((sag - sag.mean())**2).sum()
    e = []
    for i in range(N):
        k = [j for j in range(N) if j != i]
        e.append(sag[i] - X[i] @ np.linalg.lstsq(X[k], sag[k], rcond=None)[0])
    print(f"{'+'.join(keys):10s} {r2:6.3f} {rms(res):8.2f} {rms(e):7.2f}   c={np.round(c, 5).tolist()}")
    if keys == ("r", "z", "1"):
        cz = c
sag_a, sag_z, sag_b = cz[0], cz[1], cz[2] / 1000
print(f" 沈み込み = {cz[0]:.4f}*r {cz[1]:+.4f}*z {cz[2]:+.2f}  [mm]")
print(f" SAG_A = {sag_a:.4f}  SAG_Z = {sag_z:.4f}  SAG_B = {sag_b:.5f}  (単位 m)")
far = sag_a * r_p.max()/1000 + sag_z * z_p.max()/1000 + sag_b
print(f" 測定範囲の端 r = {r_p.max()/1000:.3f} m, z = {z_p.max()/1000:.3f} m での補正量 {far:.4f} m")

# =====================================================================
# 6. 逆写像の確認
# =====================================================================
A, B, C, K = -0.0344, -0.12, 16.85, 0.9650  # 実装に入れる丸めた値（mm 単位）


def inverse(gx, gy):
    """物理目標 -> IK 目標"""
    rg = np.hypot(gx, gy)
    ti = np.arctan2(gy, gx) / K
    ri = (rg - B - C * np.sin(ti)) / (1 + A)
    return ri * np.cos(ti), ri * np.sin(ti)


print("\n=== 6. 逆写像の確認（丸めた実装値）===")
print(" 物理目標         IK目標           着地点           誤差")
for gx, gy in [(200, 0), (150, -100), (200, 100), (250, -100), (220, 50)]:
    ix, iy = inverse(gx, gy)
    lx, ly = forward((A, B, C, K), np.array([[ix, iy]]))[0]
    print(f" ({gx:4.0f},{gy:5.0f})   ({ix:6.1f},{iy:6.1f})   "
          f"({lx:6.1f},{ly:6.1f})   {np.hypot(lx-gx, ly-gy):.3f} mm")
print(f"\n 係数を求めた範囲: r = {r_p.min():.0f}〜{r_p.max():.0f} mm, "
      f"th = {np.degrees(th_p.min()):.0f}〜{np.degrees(th_p.max()):+.0f} deg, "
      f"z = {z_p.min():.0f}〜{z_p.max():.0f} mm")
