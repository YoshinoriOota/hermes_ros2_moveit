#!/usr/bin/env python3
"""vision.py — 机の上の対象物を検出し、番号と机座標の対応表を作る。

板と違う色の領域を色ごとに検出し、番号と色の名前を付ける。
それが何であるか（ブロックか箱か）は、色と幅からモデルが決める。
"""
import os

import cv2
import numpy as np
import yaml

HOMOGRAPHY = os.path.expanduser("~/.ros/camera_info/homography.yaml")
CAMERA_INFO = os.path.expanduser("~/.ros/camera_info/camera.yaml")
CAMERA_POSE = os.path.expanduser("~/.ros/camera_info/camera_pose.yaml")
COLOR_RANGES = os.path.expanduser("~/.ros/camera_info/color_ranges.yaml")
VIEW_PATH = "/tmp/arm_view.png"

# カメラの置き方と色の判定の値は、ビルドし直さずに変えられるよう、ファイルに置く。
# load_settings() が読んで入れる(Calibration() を作ると読まれる)
# camera_pose.yaml から読む値
CAM_HEIGHT = None       # [m] 板の上面 → レンズの中心
NADIR = None            # [m] カメラ直下点の机座標 (x, y)
DETECT_X = None         # [m] 検出する範囲。作業範囲より広く、マーカーで囲まれた内側に収める
DETECT_Y = None
BASE_CORRECTION = None  # 高さのある物の位置の直し方。"mid_height"・"base_outline"・"none"(base_center 参照)
# color_ranges.yaml から読む値
SAT_MIN = None          # 彩度の下限。これ以上を「色がある」とみなす
VAL_MAX = None          # 明度の上限。色が無く、これ以下の画素を「黒」とみなす
BROWN_HUE = None        # 茶とみなす色相(H)の範囲
BROWN_VAL_MAX = None    # これ未満の明度なら茶
BROWN_SAT_MAX = None    # これ未満の彩度なら茶
COLORS = None           # [(名前, H の下限, H の上限), ...]
_loaded = False

# 検出条件（要調整）
AREA_MIN = 300      # 面積(px)の下限：ノイズを捨てる
AREA_MAX = 20000    # 面積(px)の上限：机の縁や大きな影を捨てる
TOUCH_PX = 5        # この距離(px)以内にほかの物があれば「接している」とみなす
FRAGMENT_AREA = 800 # 面積(px)がこれ未満で、大きい物に接している領域は、その物の一部とみなして除く
SQUARE_TOL_MM = 5.0 # 長辺と短辺の差がこれ以下なら正方形とみなし、どちらの辺を挟んでもよい

# 四隅のマーカー(calibrate.py と同じ辞書)。撮影のたびに位置を確かめ、
# カメラか板が較正したときから動いていないかを調べる
ARUCO_DICT = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
ARUCO_PARAMS = cv2.aruco.DetectorParameters_create()
MARKER_TOL_MM = 5.0  # マーカーの位置のずれ[mm]がこれを超えたら、較正が合っていない


def load_settings() -> None:
    """camera_pose.yaml と color_ranges.yaml を読み、上の値に入れる。
    一度読んだら読み直さない(hue_check.py が値を差し替えて試すため)。
    ファイルが無い・読めないときは RuntimeError を出す。API サーバーはそれを受けて
    カメラ機能だけを無効にする。ずれた値のまま掴みに行かせないため、既定値では動かさない"""
    global CAM_HEIGHT, NADIR, DETECT_X, DETECT_Y, BASE_CORRECTION, _loaded
    global SAT_MIN, VAL_MAX, BROWN_HUE, BROWN_VAL_MAX, BROWN_SAT_MAX, COLORS
    if _loaded:
        return
    for path in (CAMERA_POSE, COLOR_RANGES):
        if not os.path.exists(path):
            raise RuntimeError(f"{path} がありません。カメラの設定ファイルを作成してください")
    try:
        with open(CAMERA_POSE) as f:
            pose = yaml.safe_load(f)
        CAM_HEIGHT = float(pose["cam_height"])
        NADIR = tuple(float(v) for v in pose["nadir"])
        DETECT_X = tuple(float(v) for v in pose["detect_x"])
        DETECT_Y = tuple(float(v) for v in pose["detect_y"])
        # 書いていなければ base_outline。true / false も読めるようにする
        # (方法の名前で選べるようにする前の camera_pose.yaml でも動くように)
        mode = pose.get("base_correction", "base_outline")
        mode = {True: "base_outline", False: "none"}.get(mode, mode)
        if mode not in ("mid_height", "base_outline", "none"):
            raise ValueError(f"base_correction={mode}(mid_height・base_outline・none のどれか)")
        BASE_CORRECTION = mode
        with open(COLOR_RANGES) as f:
            c = yaml.safe_load(f)
        SAT_MIN, VAL_MAX = int(c["sat_min"]), int(c["val_max"])
        BROWN_HUE = tuple(int(v) for v in c["brown_hue"])
        BROWN_VAL_MAX, BROWN_SAT_MAX = int(c["brown_val_max"]), int(c["brown_sat_max"])
        COLORS = [(str(n), int(lo), int(hi)) for n, lo, hi in c["colors"]]
    except (KeyError, TypeError, ValueError, yaml.YAMLError) as e:
        raise RuntimeError(f"カメラの設定ファイルの値が読めません: {e!r}") from e
    _loaded = True


class Calibration:
    """ 較正結果(レンズの歪みとホモグラフィ)をまとめて持つ"""

    def __init__(self):
        for path in (HOMOGRAPHY, CAMERA_INFO):
            if not os.path.exists(path):
                raise RuntimeError(
                    f"{path} がありません。カメラの較正を先に行ってください")
        load_settings()
        with open(HOMOGRAPHY) as f:
            data = yaml.safe_load(f)
        self.H = np.array(data["homography"])
        # 較正に使ったマーカー中心の机座標 {id: (x, y)}[m]
        self.markers = {int(k): tuple(v)
                        for k, v in (data.get("markers") or {}).items()}
        with open(CAMERA_INFO) as f:
            info = yaml.safe_load(f)
        self.K = np.array(info["camera_matrix"]["data"]).reshape(3, 3)
        self.D = np.array(info["distortion_coefficients"]["data"])

    def to_table(self, pts_px) -> np.ndarray:
        """画像上の点 (N, 2) を机座標 (N, 2) m に変換する"""
        pts = np.float32(pts_px).reshape(-1, 1, 2)
        pts = cv2.undistortPoints(pts, self.K, self.D, P=self.K)  # 歪みを除く
        return cv2.perspectiveTransform(pts, self.H).reshape(-1, 2)

    def to_image(self, pts_m) -> np.ndarray:
        """机座標 (N, 2) m を画像上の点に戻す。検出範囲のマスクを作るための
        おおよその位置なので、歪みは戻さない"""
        pts = np.float32(pts_m).reshape(-1, 1, 2)
        return cv2.perspectiveTransform(
            pts, np.linalg.inv(self.H)).reshape(-1, 2)


def marker_drift(image: np.ndarray, calib: Calibration) -> dict:
    """四隅のマーカーを検出し、較正したときの位置からのずれ[mm]を返す。
    検出した中心を今の較正で机座標に変換し、較正に使った机座標と比べる。
    カメラか板が動くと、較正が合わなくなり、ここで数 cm ずれる。
    どちらが動いたかは区別できない。
    返す値: {"max_mm": 最大のずれ(確かめられなければ None),
             "checked": 確かめたマーカーの id, "missing": 見つからなかった id}
    """
    if not calib.markers:
        return {"max_mm": None, "checked": [], "missing": []}
    corners, ids, _ = cv2.aruco.detectMarkers(
        image, ARUCO_DICT, parameters=ARUCO_PARAMS)
    found = {} if ids is None else {
        int(i): c[0] for i, c in zip(ids.flatten(), corners)}
    drift = {}
    for i, want in calib.markers.items():
        if i not in found:
            continue                    # 手やアームで隠れている
        x, y = calib.to_table(found[i]).mean(axis=0)  # 歪みを除いた4隅の平均
        drift[i] = float(np.hypot(x - want[0], y - want[1])) * 1000
    return {"max_mm": max(drift.values()) if drift else None,
            "checked": sorted(drift),
            "missing": sorted(set(calib.markers) - set(drift))}


def detect_mask(shape, calib: Calibration) -> np.ndarray:
    """検出する範囲を、画像上の白い四角形として返す"""
    (x0, x1), (y0, y1) = DETECT_X, DETECT_Y
    corners = calib.to_image([(x0, y0), (x0, y1), (x1, y1), (x1, y0)])
    mask = np.zeros(shape[:2], np.uint8)
    cv2.fillConvexPoly(mask, corners.astype(np.int32), 255)
    return mask


def color_masks(hsv: np.ndarray, region: np.ndarray) -> dict[str, np.ndarray]:
    """検出範囲の中の「板と違う色」の画素を、色の名前ごとのマスクに分ける"""
    h, s, v = cv2.split(hsv)
    region = region > 0
    colored = region & (s >= SAT_MIN)
    masks = {"黒": region & (s < SAT_MIN) & (v <= VAL_MAX)}   # 暗く色味の無いもの
    brown = (colored & (h >= BROWN_HUE[0]) & (h < BROWN_HUE[1])
             & ((v < BROWN_VAL_MAX) | (s < BROWN_SAT_MAX)))
    masks["茶"] = brown
    for name, lo, hi in COLORS:
        m = colored & ~brown & (h >= lo) & (h < hi)
        masks[name] = masks.get(name, np.zeros_like(m)) | m
    return {k: m.astype(np.uint8) * 255 for k, m in masks.items()}


def find_objects(image: np.ndarray, calib: Calibration) -> list[dict]:
    """机と違う色の領域を色ごとに検出し、色・重心・輪郭を机座標で返す。

    色ごとに分けるのは、箱の中に入れたブロックを箱と別の物として数えるため。
    まとめて検出すると、箱と中身が1つの輪郭になり、中身に番号が付かない。
    """
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    region = detect_mask(image.shape, calib)
    kernel = np.ones((5, 5), np.uint8)
    found = []
    for color, mask in color_masks(hsv, region).items():
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        contours, _ = cv2.findContours(
            mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
        for c in contours:
            area = float(cv2.contourArea(c))
            if not AREA_MIN <= area <= AREA_MAX:
                continue
            m = cv2.moments(c)
            u, v = m["m10"] / m["m00"], m["m01"] / m["m00"]   # 画像上の重心
            x, y = calib.to_table([(u, v)])[0]
            found.append({"u": u, "v": v, "x": float(x), "y": float(y),
                          "area": area, "color": color,
                          "contour": c,      # annotate が使う
                          "outline": calib.to_table(c.reshape(-1, 2))}) 
    found.sort(key=lambda f: -f["area"])     # 大きいものから順に番号を振る
    found = _drop_fragments(found, image.shape)
    # 重心が自分より大きい物の外形の内側にあれば、その物の中に入っている。
    # 中の物が箱の壁を隠すと、箱の輪郭はその物のまわりでへこむので、へこみを埋めた凸包で見る
    for i, f in enumerate(found, start=1):
        f["inside"] = next(
            (j for j, g in enumerate(found[:i - 1], start=1)
             if cv2.pointPolygonTest(cv2.convexHull(g["contour"]), (f["u"], f["v"]), False) > 0),
            None)
    # ほかの物に接している物は、一部が隠れて輪郭が欠けている可能性がある。
    # その輪郭から測った幅では閉じない(pick が使う)
    filled = []
    for f in found:
        m = np.zeros(image.shape[:2], np.uint8)
        cv2.drawContours(m, [f["contour"]], -1, 255, -1)
        filled.append(m)
    near = np.ones((2 * TOUCH_PX + 1, 2 * TOUCH_PX + 1), np.uint8)
    for f, m in zip(found, filled):
        grown = cv2.dilate(m, near)
        f["touching"] = any(cv2.countNonZero(cv2.bitwise_and(grown, other)) > 0
                            for other in filled if other is not m)
    return found


def _drop_fragments(found: list[dict], shape) -> list[dict]:
    """大きい物に接している小さな領域を、一覧から除く。

    赤いブロックの光った縁が色の薄い橙に写り、「茶」の別の物として数えられる
    ことがある。そのままでは実在しない物が一覧に載り、ブロックも「ほかの物に
    接している」ことになって、幅を画像から決められなくなる。
    本体の輪郭には足さない(足すと本体の幅が変わる)。
    """
    near = np.ones((2 * TOUCH_PX + 1, 2 * TOUCH_PX + 1), np.uint8)
    masks = []
    for f in found:
        m = np.zeros(shape[:2], np.uint8)
        cv2.drawContours(m, [f["contour"]], -1, 255, -1)
        masks.append(m)
    kept = []
    for i, f in enumerate(found):
        if f["area"] < FRAGMENT_AREA:
            grown = cv2.dilate(masks[i], near)
            if any(found[j]["area"] > f["area"]
                   and cv2.countNonZero(cv2.bitwise_and(grown, masks[j])) > 0
                   for j in range(len(found)) if j != i):
                continue                    # 大きい物の一部(光った縁や影)
        kept.append(f)
    return kept


def outline_width(outline: np.ndarray) -> float:
    """輪郭を囲む最小の長方形の、短い辺の長さ[m]を返す。

    側面の写り込みぶん実寸より大きめに出るが、掴めるかどうかの判定は
    大きめに見積もる側が安全なので、底面には戻さずそのまま使う。
    """
    (w, h) = cv2.minAreaRect(np.float32(outline))[1]
    return float(min(w, h))


def _rect_sides(outline: np.ndarray) -> tuple[float, float, np.ndarray]:
    """外接長方形の(短辺[m], 長辺[m], 短辺の向きの単位ベクトル)を返す"""
    p = cv2.boxPoints(cv2.minAreaRect(np.float32(outline)))
    a, b = p[1] - p[0], p[2] - p[1]
    la, lb = float(np.hypot(*a)), float(np.hypot(*b))
    return (la, lb, a / la) if la <= lb else (lb, la, b / lb)


def grip_axes(outline: np.ndarray, obj_h: float) -> list[tuple[float, float]]:
    """爪を閉じる向きの候補(机の上の単位ベクトル)を返す。

    爪は短辺の向きに閉じる。正方形に近い物は、どちらの辺でもよいので2つ返す。
    向きは、上面の写り込みを戻した輪郭(grip_width と同じ)から求める。
    """
    short, long_, axis = _rect_sides(_top_removed(outline, obj_h))
    axes = [(float(axis[0]), float(axis[1]))]
    if (long_ - short) * 1000 <= SQUARE_TOL_MM:
        axes.append((float(-axis[1]), float(axis[0])))
    return axes


def open_width(outline: np.ndarray, axes: list[tuple[float, float]]) -> float:
    """爪を axes の向きに閉じるとき、開く幅[m]を返す。

    写り込みを含む輪郭のまま、その向きの幅を測る。大きめに出るが、広く開く
    側に外れるだけなので安全。候補が2つあるときは大きい方をとる。
    """
    return float(max(np.ptp(outline @ np.array(a)) for a in axes))


def _top_removed(outline: np.ndarray, obj_h: float) -> np.ndarray:
    """重心より遠い点(上面の縁)だけを (H-h)/H 倍して直下点の側へ戻した輪郭"""
    if obj_h <= 0.0:
        return outline
    nadir = np.array(NADIR)
    r = np.hypot(*(outline - nadir).T)                  # 直下点からの距離
    r_center = np.hypot(*(outline.mean(axis=0) - nadir))
    k = (CAM_HEIGHT - obj_h) / CAM_HEIGHT
    scale = np.where(r > r_center, k, 1.0)[:, None]     # 遠い側(上面)だけ戻す
    return nadir + (outline - nadir) * scale


def grip_width(outline: np.ndarray, obj_h: float) -> float:
    """挟む幅[m]を推定して返す。閉じる幅に使う。

    カメラから見て、直下点に近い側の縁は底面、遠い側の縁は上面が写っている。
    重心より遠い点だけを (H-h)/H 倍して直下点の側へ戻し、上面の写り込みを
    除いてから、外接長方形の短辺をとる。base_outline のように方向ごとに
    作り直さないので、横方向の幅が縮まない。
    """
    return outline_width(_top_removed(outline, obj_h))


def measure_size(outline: np.ndarray, obj_h: float) -> dict:
    """カメラに写った大きさと、上面の写り込みを戻した大きさ[mm]を返す。
    width_mm は grip_width と同じ値で、pick が閉じる幅に使う値。
    """
    seen_short, seen_long, _ = _rect_sides(outline)
    short, long_, _ = _rect_sides(_top_removed(outline, obj_h))
    return {"seen_width_mm": round(seen_short * 1000, 1),
            "seen_length_mm": round(seen_long * 1000, 1),
            "width_mm": round(short * 1000, 1),
            "length_mm": round(long_ * 1000, 1)}


def base_outline(outline: np.ndarray, obj_h: float) -> np.ndarray:
    """輪郭(机座標)から、底面の輪郭を推定して返す。

    直下点から見た方向ごとに、近い側の縁は底面なのでそのまま使い、
    遠い側の縁は上面なので (H-h)/H 倍して直下点の側へ戻す。
    """
    if obj_h <= 0.0:
        return outline
    nadir = np.array(NADIR)
    # 直下点が対象の内側にあるときは、視差がほとんど効かないのでそのまま使う
    if cv2.pointPolygonTest(np.float32(outline), NADIR, False) >= 0:
        return outline

    d = outline - nadir
    r = np.hypot(d[:, 0], d[:, 1])    # 直下点からの距離
    a = np.arctan2(d[:, 1], d[:, 0])  # 直下点から見た方向
    if a.max() - a.min() > np.pi:     # 真後ろ(±180°)をまたぐときは 0〜360° にそろえる
        a = np.where(a < 0, a + 2 * np.pi, a)

    k = (CAM_HEIGHT - obj_h) / CAM_HEIGHT
    bins = max(6, min(24, len(outline) // 8)) # 1方向あたり 8 点前後になるように分ける
    edges = np.linspace(a.min(), a.max(), bins + 1)
    near, far = [], []
    for lo, hi in zip(edges[:-1], edges[1:]):
        sel = (a >= lo) & (a <= hi)
        if sel.sum() < 2:
            continue
        r_near, r_far = r[sel].min(), r[sel].max() * k
        if r_far <= r_near:           # 縁が片側しか取れない方向は使わない
            continue
        mid = (lo + hi) / 2
        direction = np.array([np.cos(mid), np.sin(mid)])
        near.append(nadir + r_near * direction)
        far.append(nadir + r_far * direction)
    if len(near) < 2:
        return outline
    return np.array(near + far[::-1]) # 近い縁 → 遠い縁の順に一周させる


def base_center(outline: np.ndarray, obj_h: float) -> tuple[float, float]:
    """高さ obj_h[m] の物の、机の上の中心[m]を返す(pick / place が狙う点)。
    BASE_CORRECTION で直し方を選ぶ。
      mid_height:   色の領域の重心を、高さの半分の点が写った位置とみなし、
                    (H - obj_h/2)/H 倍して直下点の方へ戻す。輪郭には底面から上面までが
                    写るので、その重心は高さの半分あたりの点が写った位置になる
      base_outline: 底面の輪郭を推定し(base_outline)、その点の平均をとる
      none:         直さない。色の領域の重心をそのまま返す"""
    m = cv2.moments(np.float32(outline))
    center = np.array([m["m10"] / m["m00"], m["m01"] / m["m00"]])
    if BASE_CORRECTION == "none" or obj_h <= 0.0:
        return float(center[0]), float(center[1])
    if BASE_CORRECTION == "mid_height":
        nadir = np.array(NADIR)
        x, y = nadir + (center - nadir) * (CAM_HEIGHT - obj_h / 2) / CAM_HEIGHT
        return float(x), float(y)
    x, y = base_outline(outline, obj_h).mean(axis=0)
    return float(x), float(y)


def describe(obj: dict, grasp_max_mm: float) -> dict:
    """get_objects が LLM へ返すオブジェクトの説明。座標も幅の数値は含めない。

    幅の数値を返すと、LLM がそれを pick の stroke_mm に流用し誤作動を招く。
    ここで写り込みで大きめに出た値で閉じると、ブロックを掴めず落としてしまう。
    LLM が知りたいのは「掴めるか(ブロックか入れ物か)」だけなので、真偽で返す。
    """
    d = {"color": obj["color"],
         "graspable": outline_width(obj["outline"]) * 1000 <= grasp_max_mm}
    if obj.get("inside"):
        d["inside"] = obj["inside"]
    return d


def annotate(image: np.ndarray, found: list[dict]) -> np.ndarray:
    """検出した物の輪郭を描き、その脇に番号を書き込んだ画像を返す。

    番号を対象物の上に重ねない。色や形が隠れると、モデルは「何が写っているか」
    を判断できない。
    """
    out = image.copy()
    for i, f in enumerate(found, start=1):
        cv2.drawContours(out, [f["contour"]], -1, (0, 0, 255), 2)  # 輪郭だけ描く
        x, y, w, _ = cv2.boundingRect(f["contour"])
        cx = x + w // 2
        # 番号は真上に置き、短い線でつなぐ。離して置くと、どの番号がどの物を
        # 指すのかをモデルが取り違えるため
        cv2.line(out, (cx, y - 2), (cx, max(12, y - 16)), (0, 0, 255), 2)
        pos = (cx - 11, max(11, y - 20))
        cv2.putText(out, str(i), pos, cv2.FONT_HERSHEY_SIMPLEX,
                    0.9, (255, 255, 255), 5)                       # 白い縁取り
        cv2.putText(out, str(i), pos, cv2.FONT_HERSHEY_SIMPLEX,
                    0.9, (0, 0, 255), 2)
    return out


def scan(image: np.ndarray, calib: Calibration) -> tuple[dict, str]:
    """1枚の画像から {番号: 検出結果} の対応表を作り、番号入りの画像を保存する。

    保存するのは検出範囲だけを切り出した画像。 板の外の棚や配線まで写っていると、
    モデルは机の上の物を見分けられない。
    """
    found = find_objects(image, calib)
    out = annotate(image, found)
    ys, xs = np.where(detect_mask(image.shape, calib) > 0)
    m = 20      # 切り出しの余白 (px)
    out = out[max(0, ys.min() - m):ys.max() + m,
              max(0, xs.min() - m):xs.max() + m]
    # モデルに渡す画像は拡大する。情報は増えないが、小さく写った対象の色をモデルが
    # 読み取りやすくなるため（カメラによるため要調整）
    out = cv2.resize(out, None, fx=2, fy=2, interpolation=cv2.INTER_CUBIC)
    cv2.imwrite(VIEW_PATH, out)
    return {i: f for i, f in enumerate(found, start=1)}, VIEW_PATH
