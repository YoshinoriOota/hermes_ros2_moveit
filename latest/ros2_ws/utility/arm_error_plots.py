#!/usr/bin/env python3
"""14.5節と14.6節の図を原稿の測定表から描く。

  python3 arm_error_plots.py [出力フォルダ]

出力フォルダを省略すると、原稿の resources/Images/chap14 に次の7枚を上書きする。
実測値が未記入の表の図は描かない。
  predicted_measured_yx.png            上から見た理論値と実測値
  reach_vs_z_sag.png                   原点からの距離と沈み込み
  predicted_vs_corrected_measured_yx.png  剛体変換で補正した実測値
  predicted_measured_map_xy.png        14.5.3 Z 補正後の指定値と実測値（XY）
  predicted_measured_map_rz.png        14.5.3 Z 補正後の指定値と実測値（距離と高さ）
  refined_measured_map_xy.png          14.6.4 XY・Z 補正後の指定値と実測値（XY）
  refined_measured_map_rz.png          14.6.4 XY・Z 補正後の指定値と実測値（距離と高さ）
"""
import os, sys, numpy as np, matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
BOOK = os.path.expanduser("~/ドキュメント/保管庫/TechArticles/hermes_ros2_moveit")
out = sys.argv[1] if len(sys.argv) > 1 else os.path.join(BOOK, "resources/Images/chap14")
# 14.4 の表を原稿から直接読む（理論 = tf2_echo の値、実測 = 定規の値）[m]
import os, re
MD = os.path.join(BOOK, "14_arm_configuration.md")
lines = open(MD).read().split("\n")
h = next(k for k, l in enumerate(lines) if l.startswith("| No.") and "理論X" in l)
rows = []
for l in lines[h+2:]:
    if not l.startswith("|"): break
    c = [v.strip() for v in l.strip("|").split("|")]
    rows.append([float(c[0])] + [float(v) for v in c[4:10]])
a = np.array(rows)
no = a[:,0].astype(int); px,py,pz,mx,my,mz = (a[:,1:]*1000).T

# --- 上から見た図 ---
fig, ax = plt.subplots(figsize=(10.2, 7.5))
ax.axhline(0, color="0.6", lw=1.2); ax.axvline(0, color="0.6", lw=1.2)
for i in range(len(no)):
    ax.annotate("", xy=(my[i], mx[i]), xytext=(py[i], px[i]),
                arrowprops=dict(arrowstyle="->", color="0.35", lw=1.2))
ax.scatter(py, px, s=110, facecolors="none", edgecolors="#1f6fb4", linewidths=2.2, label="Predicted", zorder=3)
ax.scatter(my, mx, s=90, marker="x", color="#d62728", linewidths=2.2, label="Measured", zorder=4)
# 同じ XY に Z だけ違う点が重なるので、番号の位置を個別にずらす
OFF_XY = {14: (8, 8), 18: (8, -16), 10: (-4, -20), 16: (8, 8), 20: (-26, 8), 12: (8, -14),
          11: (-22, -18), 19: (10, -14), 17: (-26, 6), 21: (10, 4), 13: (10, -12), 15: (-26, 4)}
for i in range(len(no)):
    ax.annotate(str(no[i]), (my[i], mx[i]), xytext=OFF_XY.get(no[i], (6, 5)),
                textcoords="offset points", fontsize=11)
ax.set_xlim(130, -130); ax.set_ylim(-12, 270)
ax.set_xlabel("Y [mm]  (left = positive)", fontsize=12); ax.set_ylabel("X [mm]", fontsize=12)
ax.set_title("Top view: predicted vs measured tool-tip position", fontsize=14)
ax.grid(alpha=0.3); ax.legend(loc="lower right", fontsize=12)
fig.tight_layout(); fig.savefig(f"{out}/predicted_measured_yx.png", dpi=150); plt.close(fig)

# --- 距離と沈み込み ---
r = np.hypot(px, py); sag = pz - mz
k, b = np.polyfit(r, sag, 1)
r2 = 1 - np.sum((sag-(k*r+b))**2)/np.sum((sag-sag.mean())**2)
fig, ax = plt.subplots(figsize=(10, 6.5))
ax.axhline(0, color="0.5", lw=1.5)
ax.scatter(r, sag, s=110, color="#d62728", label="Measured sag", zorder=3)
xx = np.linspace(r.min()-5, r.max()+5, 2)
ax.plot(xx, k*xx+b, color="#1f6fb4", lw=2.5, label=f"Linear fit: sag = {k:.3f} r {b:+.1f} mm\nR2 = {r2:.2f}")
OFF_R = {16: (-22, 6), 20: (6, 6), 13: (6, -16), 19: (-22, 6), 10: (-8, -20), 11: (6, -18)}
for i in range(len(no)):
    ax.annotate(str(no[i]), (r[i], sag[i]), xytext=OFF_R.get(no[i], (6, 6)),
                textcoords="offset points", fontsize=11)
ax.set_xlabel(r"Predicted planar distance from origin  $r=\sqrt{x^2+y^2}$  [mm]", fontsize=12)
ax.set_ylabel("Z difference: predicted - measured [mm]", fontsize=12)
ax.set_title("Tool-tip reach and vertical sag", fontsize=14)
ax.grid(alpha=0.3); ax.legend(loc="upper left", fontsize=12)
fig.tight_layout(); fig.savefig(f"{out}/reach_vs_z_sag.png", dpi=180); plt.close(fig)

# 数値の要約
dx, dy = mx-px, my-py
print("dX mean %.1f  dY mean %.1f  sag mean %.1f  min %.1f max %.1f" % (dx.mean(), dy.mean(), sag.mean(), sag.min(), sag.max()))
print("fit k=%.3f b=%.1f R2=%.2f" % (k, b, r2))
ang = np.degrees(np.arctan2(my, mx) - np.arctan2(py, px)); print("angle diff deg mean %.2f" % ang.mean(), np.round(ang,1))
rm = np.hypot(mx,my); print("reach diff mean %.1f" % (rm-r).mean(), np.round(rm-r,1))
for z in (30,50,100,150):
    s = np.isclose(np.round(pz/10)*10, z, atol=6)
print("sag by row:", list(zip(no, np.round(sag,1), np.round(r,0))))

# --- 剛体変換の逆変換で補正した実測値（14.5）---
mm = np.column_stack([mx, my]); pp = np.column_stack([px, py])
pb, mb = pp.mean(0), mm.mean(0); pc, mc = pp - pb, mm - mb
A_ = np.sum(pc[:,0]*mc[:,0] + pc[:,1]*mc[:,1]); B_ = np.sum(pc[:,0]*mc[:,1] - pc[:,1]*mc[:,0])
psi = np.arctan2(B_, A_); R = np.array([[np.cos(psi), -np.sin(psi)], [np.sin(psi), np.cos(psi)]])
t = mb - R @ pb
cm = (R.T @ (mm - t).T).T          # 実測値を逆変換して予測座標系へ戻す
print("psi %.3f deg  t (%.3f, %.3f) mm" % (np.degrees(psi), t[0], t[1]))
fig, ax = plt.subplots(figsize=(10.2, 7.5))
ax.axhline(0, color="0.6", lw=1.2); ax.axvline(0, color="0.6", lw=1.2)
for i in range(len(no)):
    ax.annotate("", xy=(cm[i,1], cm[i,0]), xytext=(py[i], px[i]),
                arrowprops=dict(arrowstyle="->", color="0.45", lw=1.2))
ax.scatter(py, px, s=110, facecolors="none", edgecolors="#1f6fb4", linewidths=2.2, label="Predicted", zorder=3)
ax.scatter(cm[:,1], cm[:,0], s=90, color="#2e7d32", label="Measured (corrected)", zorder=4)
for i in range(len(no)):
    ax.annotate(str(no[i]), (cm[i,1], cm[i,0]), xytext=OFF_XY.get(no[i], (6, 5)),
                textcoords="offset points", fontsize=11)
ax.set_xlim(130, -130); ax.set_ylim(-12, 270)
ax.set_xlabel("Y [mm]  (left = positive)", fontsize=12); ax.set_ylabel("X [mm]", fontsize=12)
ax.set_title("Predicted vs corrected measured XY positions\n(inverse rigid-transform correction)", fontsize=14)
ax.grid(alpha=0.3); ax.legend(loc="lower right", fontsize=12)
fig.tight_layout(); fig.savefig(f"{out}/predicted_vs_corrected_measured_yx.png", dpi=150); plt.close(fig)
print("corrected resid RMS %.2f" % np.sqrt(np.mean(np.sum((cm-pp)**2,1))))
print("corrected |resid| by No:", [(int(no[i]), round(float(np.hypot(*(cm[i]-pp[i]))),1)) for i in range(len(no))])

# --- 補正後の確認（14.5.3 と 14.6.4）: 指定値と実測値を上から・横から見た図 ---
# 表の「理論」は補正後の IK 座標なので使わず、指定値と実測値を比べる
def plot_check(heading, name_xy, name_rz, xy_ylim=(135, 262), off_rz=None):
  s = next(k for k, l in enumerate(lines) if l.startswith(heading))
  h = next(k for k in range(s, len(lines)) if lines[k].startswith("| No."))
  rows = []
  for l in lines[h+2:]:
    if not l.startswith("|"): break
    c = [v.strip() for v in l.strip("|").split("|")]
    if "" in c[7:10]:                       # 実測値が未記入なら描かない
        print(f"{heading}: 実測値が未記入のため {name_xy} / {name_rz} は描きません"); return
    rows.append([float(v) for v in c[0:4] + c[7:10]])
  b8 = np.array(rows)
  no8 = b8[:,0].astype(int); gx,gy,gz,qx,qy,qz = (b8[:,1:]*1000).T
  fig, ax = plt.subplots(figsize=(12, 6.2))
  ax.axhline(0, color="0.6", lw=1.2); ax.axvline(0, color="0.6", lw=1.2)
  for i in range(len(no8)):
      ax.annotate("", xy=(qy[i], qx[i]), xytext=(gy[i], gx[i]),
                  arrowprops=dict(arrowstyle="->", color="0.35", lw=1.2))
  ax.scatter(gy, gx, s=110, facecolors="none", edgecolors="#1f6fb4", linewidths=2.2, label="Commanded", zorder=3)
  ax.scatter(qy, qx, s=90, marker="x", color="#d62728", linewidths=2.2, label="Measured", zorder=4)
  # 同じ位置に測れた点は番号をまとめ、矢印の向きの先へ番号を置く
  grp = {}
  for i in range(len(no8)):
      grp.setdefault((qy[i], qx[i]), []).append(i)
  for (yy, xx), idx in grp.items():
      i = idx[0]; v = np.array([-(qy[i]-gy[i]), qx[i]-gx[i]])   # 画面上の向き（Y軸は左が正）
      off = (-22, 6) if np.hypot(*v) < 1e-9 else tuple(v/np.hypot(*v)*15 + np.array([-4, -4]))
      ax.annotate(",".join(str(no8[j]) for j in idx), (yy, xx), xytext=off,
                  textcoords="offset points", fontsize=11)
  ax.set_xlim(118, -118); ax.set_ylim(*xy_ylim)
  out_of_view = [int(no8[i]) for i in range(len(no8)) if not (-118 <= qy[i] <= 118 and xy_ylim[0] <= qx[i] <= xy_ylim[1])]
  if out_of_view: print(f"{heading}: 上から見た図の範囲外の点 No.{out_of_view}")
  ax.set_aspect("equal")
  ax.set_xlabel("Y [mm]  (left = positive)", fontsize=12); ax.set_ylabel("X [mm]", fontsize=12)
  ax.set_title("Top view after compensation: commanded vs measured position", fontsize=14)
  ax.grid(alpha=0.3); ax.legend(loc="upper left", bbox_to_anchor=(1.01, 1), fontsize=12)
  fig.savefig(f"{out}/{name_xy}", dpi=150, bbox_inches="tight"); plt.close(fig)
  e = np.hypot(qx-gx, qy-gy)
  print(heading, "XY err by No:", [(int(no8[i]), round(float(qx[i]-gx[i]),1), round(float(qy[i]-gy[i]),1), round(float(e[i]),1)) for i in range(len(no8))])
  print(heading, "XY err RMS %.1f  dX mean %.1f  dY mean %.1f" % (np.sqrt(np.mean(e**2)), (qx-gx).mean(), (qy-gy).mean()))
  print(heading, "Z err (meas-cmd):", [(int(no8[i]), round(float(qz[i]-gz[i]),1)) for i in range(len(no8))])

  # --- 14.8 補正後の指定値と実測値（横から見た図：距離 r と高さ Z）---
  gr = np.hypot(gx, gy); qr = np.hypot(qx, qy)   # 指定点と実測点それぞれの原点からの距離
  fig, ax = plt.subplots(figsize=(11, 6.8))
  for zc in (30, 50, 100, 150):
      ax.axhline(zc, color="0.85", lw=1, zorder=1)
  for i in range(len(no8)):
      ax.annotate("", xy=(qr[i], qz[i]), xytext=(gr[i], gz[i]),
                  arrowprops=dict(arrowstyle="->", color="0.35", lw=1.2))
  ax.scatter(gr, gz, s=110, facecolors="none", edgecolors="#1f6fb4", linewidths=2.2, label="Commanded", zorder=3)
  ax.scatter(qr, qz, s=90, marker="x", color="#d62728", linewidths=2.2, label="Measured", zorder=4)
  # 同じ位置（1 mm 以内）に測れた点は番号をまとめる。近い点どうしは番号を左上・右上に分ける
  OFF_RZ = off_rz or {}
  grp = {}
  for i in range(len(no8)):
      grp.setdefault((round(qr[i]), qz[i]), []).append(i)
  for idx in grp.values():
      i = idx[0]
      ax.annotate(",".join(str(no8[j]) for j in idx), (qr[i], qz[i]), xytext=OFF_RZ.get(no8[i], (7, -14)),
                  textcoords="offset points", fontsize=11)
  ax.set_xlim(140, 280); ax.set_ylim(0, 170)
  ax.set_xlabel(r"Planar distance from origin  $r=\sqrt{x^2+y^2}$  [mm]", fontsize=12)
  ax.set_ylabel("Z [mm]", fontsize=12)
  ax.set_title("Side view after compensation: commanded vs measured height", fontsize=14)
  ax.grid(alpha=0.3); ax.legend(loc="upper left", bbox_to_anchor=(1.01, 1), fontsize=12)
  fig.savefig(f"{out}/{name_rz}", dpi=150, bbox_inches="tight"); plt.close(fig)
  dz8 = qz - gz
  print(heading, "dZ(meas-cmd) mean %.1f  RMS %.1f  min %.1f  max %.1f" % (dz8.mean(), np.sqrt(np.mean(dz8**2)), dz8.min(), dz8.max()))

# off_rz は横から見た図で近い点どうしの番号をずらす量（データごとに調整する）
plot_check("### 14.5.3", "predicted_measured_map_xy.png", "predicted_measured_map_rz.png",  # Z 補正だけ（14.5）
           xy_ylim=(128, 262),
           off_rz={19: (-16, 6), 17: (-16, 6), 21: (-16, 6), 13: (-18, 6), 10: (-18, 6), 3: (-14, 6)})
plot_check("### 14.6.4", "refined_measured_map_xy.png", "refined_measured_map_rz.png",      # XY と Z の補正（14.6）
           off_rz={19: (-16, 6), 18: (4, 6), 17: (-16, 6), 16: (4, 6), 10: (-18, 6),
                   13: (-18, 6), 12: (4, 6), 5: (-14, 6)})
