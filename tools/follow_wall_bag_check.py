#!/usr/bin/env python3
"""FollowWall 벽 맞추기를 실물 bag로 다시 잰다(오프라인, 읽기만).

플러그인 pode/pode_follow_wall의 wall_geometry.cpp(창, 거리 제한, RANSAC, 최소제곱, 지도 광선)를
그대로 옮겨 scan마다 벽 거리 · 각도 · e를 내고, 급행 줄 구간의 흔들림을 요약한다.

예:
  python3 tools/follow_wall_bag_check.py --bag <bag 폴더> --ns pode2 --scale 0.958 0.0046 \
      --out docs/follow_wall_lidar_2026-11-30/pode2
"""
import argparse
import csv
import json
import math
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

# ---- 플러그인 기본값(cleaner_follow_wall.yaml) ----


@dataclass
class Window:
    min_angle: float = 1.0472
    max_angle: float = 2.0944
    range: float = 0.30


@dataclass
class Fit:
    ransac_iterations: int = 40
    ransac_threshold: float = 0.01
    min_points: int = 8
    max_rms: float = 0.008


@dataclass
class Wall:
    window: Window = field(default_factory=Window)
    fit: Fit = field(default_factory=Fit)
    max_angle_diff: float = 0.15
    max_error: float = 0.06
    occupied_threshold: int = 65


WINDOW = Window()
WINDOW45 = Window(math.radians(45.0), math.radians(135.0), 0.30)  # 비교용 옆 ±45°
FIT = Fit()
WALL = Wall()
SCAN_TIMEOUT = 0.3
CONTROL_HZ = 20.0
RUN_GAP = 5.0  # 이보다 긴 scan 끊김은 lidar 꺼짐으로 보고 나눈다

# ---- std::mt19937와 libstdc++ uniform_int_distribution ----


class Mt19937:
    """std::mt19937(seed): 32비트 메르센 트위스터."""

    def __init__(self, seed):
        self.mt = [0] * 624
        self.mt[0] = seed & 0xFFFFFFFF
        for i in range(1, 624):
            prev = self.mt[i - 1]
            self.mt[i] = (1812433253 * (prev ^ (prev >> 30)) + i) & 0xFFFFFFFF
        self.idx = 624

    def _twist(self):
        mt = self.mt
        for i in range(624):
            y = (mt[i] & 0x80000000) | (mt[(i + 1) % 624] & 0x7FFFFFFF)
            v = mt[(i + 397) % 624] ^ (y >> 1)
            if y & 1:
                v ^= 0x9908B0DF
            mt[i] = v
        self.idx = 0

    def next(self):
        if self.idx >= 624:
            self._twist()
        y = self.mt[self.idx]
        self.idx += 1
        y ^= y >> 11
        y ^= (y << 7) & 0x9D2C5680
        y ^= (y << 15) & 0xEFC60000
        y ^= y >> 18
        return y & 0xFFFFFFFF


def uniform_int(mt, lo, hi):
    """libstdc++(GCC 11+) uniform_int_distribution: 32비트 엔진은 Lemire 곱셈 방식."""
    urange = hi - lo
    if urange == 0xFFFFFFFF:
        return lo + mt.next()
    n = urange + 1
    prod = mt.next() * n
    low = prod & 0xFFFFFFFF
    if low < n:
        thr = ((1 << 32) - n) % n
        while low < thr:
            prod = mt.next() * n
            low = prod & 0xFFFFFFFF
    return lo + (prod >> 32)


# ---- 직선 맞추기(wall_geometry.cpp fitLine, leastSquares) ----


@dataclass
class LineFit:
    ok: bool = False
    cx: float = 0.0
    cy: float = 0.0
    dx: float = 1.0
    dy: float = 0.0
    nx: float = 0.0
    ny: float = 1.0
    dist: float = 0.0
    rms: float = 0.0
    inliers: int = 0


def least_squares(pts):
    p = np.asarray(pts, dtype=float)
    c = p.mean(axis=0)
    u = p - c
    sxx = float((u[:, 0] ** 2).sum())
    syy = float((u[:, 1] ** 2).sum())
    sxy = float((u[:, 0] * u[:, 1]).sum())
    ang = 0.5 * math.atan2(2.0 * sxy, sxx - syy)
    f = LineFit(cx=float(c[0]), cy=float(c[1]), dx=math.cos(ang), dy=math.sin(ang))
    f.nx, f.ny = -f.dy, f.dx
    d = f.nx * f.cx + f.ny * f.cy
    if d < 0.0:
        f.nx, f.ny, d = -f.nx, -f.ny, -d
    f.dist = d
    r = p[:, 0] * f.nx + p[:, 1] * f.ny - d
    f.rms = math.sqrt(float((r * r).mean()))
    f.inliers = len(p)
    return f


def fit_line(points, params=FIT):
    n = len(points)
    need = max(2, params.min_points)
    if n < need:
        return LineFit(inliers=n)
    p = np.asarray(points, dtype=float)
    mt = Mt19937(42)  # 플러그인과 같은 고정 시드, 부를 때마다 새로
    best = None
    best_n = 0
    for _ in range(params.ransac_iterations):
        i = uniform_int(mt, 0, n - 1)
        j = uniform_int(mt, 0, n - 1)
        if i == j:
            j = (j + 1) % n
        ux, uy = p[j] - p[i]
        ln = math.hypot(ux, uy)
        if ln < 1e-6:
            continue
        nx, ny = -uy / ln, ux / ln
        res = np.abs(nx * (p[:, 0] - p[i, 0]) + ny * (p[:, 1] - p[i, 1]))
        mask = res <= params.ransac_threshold
        k = int(mask.sum())
        if k > best_n:
            best, best_n = mask, k
    if best_n < need:
        return LineFit(inliers=best_n)
    f = least_squares(p[best])
    f.ok = f.rms <= params.max_rms
    return f


# ---- scan 점, 창 ----


def scan_points(ranges, angle_min, angle_inc, range_min, range_max, tx, ty, tyaw, scale=None):
    """scan을 몸 기준 점으로(플러그인과 같은 거름). scale=(a, b)면 실제 = (읽음 − b) / a."""
    out = []
    counts = {"inf": 0, "below_min": 0, "above_max": 0}
    for i, r in enumerate(ranges):
        r = float(r)
        if not math.isfinite(r):
            counts["inf"] += 1
            continue
        if r < range_min:
            counts["below_min"] += 1
            continue
        if r > range_max:
            counts["above_max"] += 1
            continue
        if scale is not None:
            r = (r - scale[1]) / scale[0]
        a = angle_min + i * angle_inc + tyaw
        out.append((tx + r * math.cos(a), ty + r * math.sin(a)))
    return out, counts


def select_window(points, side, params=WINDOW):
    out = []
    for x, y in points:
        r = math.hypot(x, y)
        if not (r > 0.0) or r > params.range:
            continue
        a = math.atan2(y, x) * side
        if params.min_angle <= a <= params.max_angle:
            out.append((x, y))
    return out


def window_beams(n, angle_min, angle_inc, tyaw, side, params=WINDOW):
    """창 방향(몸 기준 빔 각도, lidar 위치 차는 무시)에 드는 빔 번호."""
    a = angle_min + np.arange(n) * angle_inc + tyaw
    a = np.arctan2(np.sin(a), np.cos(a)) * side
    return np.nonzero((a >= params.min_angle) & (a <= params.max_angle))[0]


# ---- 지도(OccupancyGrid), 광선 ----


@dataclass
class Grid:
    data: np.ndarray  # [iy, ix], 0 빈 칸, 100 점유, -1 미지
    resolution: float
    ox: float
    oy: float
    oyaw: float = 0.0


def load_map(yaml_path):
    """map_server trinary 규칙으로 pgm을 OccupancyGrid 값으로."""
    import yaml
    yaml_path = Path(yaml_path)
    meta = yaml.safe_load(yaml_path.read_text())
    raw = (yaml_path.parent / meta["image"]).read_bytes()
    parts = raw.split(maxsplit=4)
    w, h = int(parts[1]), int(parts[2])
    img = np.frombuffer(parts[4][: w * h], dtype=np.uint8).reshape(h, w)
    occ = (255.0 - img) / 255.0 if not meta.get("negate", 0) else img / 255.0
    data = np.full((h, w), -1, dtype=np.int8)
    data[occ > meta["occupied_thresh"]] = 100
    data[occ < meta["free_thresh"]] = 0
    data = np.flipud(data).copy()  # 맨 윗줄이 y 최대
    o = meta["origin"]
    return Grid(data, float(meta["resolution"]), float(o[0]), float(o[1]), float(o[2]))


def raycast(grid, x0, y0, theta, max_range, occupied_threshold):
    res = grid.resolution
    h, w = grid.data.shape
    # 지도 칸 좌표로 바꾼다
    c, s = math.cos(grid.oyaw), math.sin(grid.oyaw)
    rx, ry = x0 - grid.ox, y0 - grid.oy
    gx = (c * rx + s * ry) / res
    gy = (-s * rx + c * ry) / res
    dx, dy = math.cos(theta - grid.oyaw), math.sin(theta - grid.oyaw)
    ix, iy = int(math.floor(gx)), int(math.floor(gy))

    def cell(cx, cy):
        return int(grid.data[cy, cx])

    if ix < 0 or iy < 0 or ix >= w or iy >= h or cell(ix, iy) < 0:
        return -1.0
    if cell(ix, iy) >= occupied_threshold:
        return 0.0
    inf = math.inf
    sx = 1 if dx > 0.0 else -1
    sy = 1 if dy > 0.0 else -1
    tmax_x = inf if abs(dx) < 1e-12 else ((ix + (1 if dx > 0.0 else 0)) - gx) / dx
    tmax_y = inf if abs(dy) < 1e-12 else ((iy + (1 if dy > 0.0 else 0)) - gy) / dy
    tdx = inf if abs(dx) < 1e-12 else 1.0 / abs(dx)
    tdy = inf if abs(dy) < 1e-12 else 1.0 / abs(dy)
    tlimit = max_range / res
    while True:
        if tmax_x < tmax_y:
            t = tmax_x
            tmax_x += tdx
            ix += sx
        else:
            t = tmax_y
            tmax_y += tdy
            iy += sy
        if t > tlimit or ix < 0 or iy < 0 or ix >= w or iy >= h or cell(ix, iy) < 0:
            return -1.0
        if cell(ix, iy) >= occupied_threshold:
            return t * res


def expected_points(grid, pose, directions, max_range, occupied_threshold):
    x, y, yaw = pose
    out = []
    for px, py in directions:
        a = math.atan2(py, px)
        d = raycast(grid, x, y, yaw + a, max_range, occupied_threshold)
        if d > 0.0:
            out.append((d * math.cos(a), d * math.sin(a)))
    return out


@dataclass
class Measurement:
    valid: bool = False
    side: int = 0
    measured: LineFit = field(default_factory=LineFit)
    expected: LineFit = field(default_factory=LineFit)
    angle_diff: float = 0.0
    error: float = 0.0
    window_points: int = 0


def measure_side(scan_pts, grid, pose, side, params=WALL):
    m = Measurement(side=side)
    pts = select_window(scan_pts, side, params.window)
    m.window_points = len(pts)
    m.measured = fit_line(pts, params.fit)
    if not m.measured.ok:
        return m
    exp = expected_points(grid, pose, pts, params.window.range + params.max_error,
                          params.occupied_threshold)
    m.expected = fit_line(exp, params.fit)
    if not m.expected.ok:
        return m
    dot = m.measured.dx * m.expected.dx + m.measured.dy * m.expected.dy
    m.angle_diff = math.acos(min(1.0, abs(dot)))
    m.error = m.measured.dist - m.expected.dist
    m.valid = m.angle_diff <= params.max_angle_diff and abs(m.error) <= params.max_error
    return m


def measure_wall(scan_pts, grid, pose, params=WALL):
    """양쪽 가운데 믿을 만한 가까운 쪽(같으면 왼쪽)."""
    left = measure_side(scan_pts, grid, pose, 1, params)
    right = measure_side(scan_pts, grid, pose, -1, params)
    if left.valid and right.valid:
        return left if left.measured.dist <= right.measured.dist else right
    if left.valid:
        return left
    if right.valid:
        return right
    return Measurement()


# ---- scan 나이 ----


def tick_ages(stamps, rx, t0, t1, hz=CONTROL_HZ):
    """hz 주기마다 마지막으로 받은(rx ≤ 주기) scan의 나이(주기 − stamp). 받은 것이 없으면 nan.

    플러그인 콜백처럼 늦게 받은 옛 scan도 덮어쓴다.
    """
    stamps = np.asarray(stamps, dtype=float)
    rx = np.asarray(rx, dtype=float)
    order = np.argsort(rx, kind="stable")
    rx_s, st_s = rx[order], stamps[order]
    ticks = np.arange(t0, t1, 1.0 / hz)
    k = np.searchsorted(rx_s, ticks, side="right") - 1
    ages = np.full(len(ticks), np.nan)
    ok = k >= 0
    ages[ok] = ticks[ok] - st_s[k[ok]]
    return ticks, ages


def split_runs(stamps, gap):
    """gap보다 긴 끊김(lidar 꺼짐 등)으로 scan 흐름을 나눈 (처음, 끝) 번호."""
    runs = []
    start = 0
    for i in range(1, len(stamps)):
        if stamps[i] - stamps[i - 1] > gap:
            runs.append((start, i - 1))
            start = i
    if len(stamps):
        runs.append((start, len(stamps) - 1))
    return runs


# ---- 통계 ----


def pooled_diff_stats(segments):
    """구간마다 연속 차이를 구해 모은다(구간 사이 차이는 넣지 않음)."""
    diffs, vals = [], []
    for seg in segments:
        v = np.asarray([x if x is not None else np.nan for x in seg], dtype=float)
        vals.extend(v[np.isfinite(v)].tolist())
        # 바로 이웃한 두 scan이 모두 값이 있을 때만(실패 scan을 건너뛰지 않는다)
        d = np.diff(v)
        diffs.extend(d[np.isfinite(d)].tolist())
    if len(diffs) < 3:
        return {"n": len(vals)}
    d = np.asarray(diffs)
    v = np.asarray(vals)
    return {
        "n": int(len(v)),
        "mean": float(v.mean()),
        "median": float(np.median(v)),
        "sd": float(v.std(ddof=1)),
        "p95_abs_dev": float(np.percentile(np.abs(v - np.median(v)), 95)),
        "diff_sd_over_sqrt2": float(d.std(ddof=1) / math.sqrt(2.0)),
        "diff_p95_abs": float(np.percentile(np.abs(d), 95)),
    }


# ---- bag 읽기(rosbag2_py, 오프라인) ----


def _t(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def _yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def read_bag(uri, ns):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(uri), storage_id="mcap"),
                rosbag2_py.ConverterOptions("", ""))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    want = [f"/{ns}/scan", f"/{ns}/tf", f"/{ns}/tf_static"]
    # 토픽이 없는 bag(이름공간 다름 포함)은 빈 결과로 알린다
    if want[0] not in types:
        return [], np.asarray([]), np.asarray([]), {}
    want = [k for k in want if k in types]
    reader.set_filter(rosbag2_py.StorageFilter(topics=want))
    cls = {k: get_message(types[k]) for k in want}
    scans, odom, m2o, static = [], [], [], {}
    while reader.has_next():
        topic, data, rx = reader.read_next()
        msg = deserialize_message(data, cls[topic])
        rx = rx * 1e-9
        if topic.endswith("/scan"):
            scans.append({"stamp": _t(msg.header.stamp), "rx": rx, "frame": msg.header.frame_id,
                          "angle_min": msg.angle_min, "angle_inc": msg.angle_increment,
                          "range_min": msg.range_min, "range_max": msg.range_max,
                          "ranges": np.asarray(msg.ranges, dtype=np.float32)})
            continue
        for tr in msg.transforms:
            k = (tr.header.frame_id, tr.child_frame_id)
            tt = tr.transform
            v = (_t(tr.header.stamp), rx, tt.translation.x, tt.translation.y, _yaw(tt.rotation))
            if topic.endswith("tf_static"):
                static[k] = v
            elif k == ("odom", "base_footprint"):
                odom.append(v)
            elif k == ("map", "odom"):
                m2o.append(v)
    return scans, np.asarray(odom), np.asarray(m2o), static


def compose(a, b):
    ax, ay, ayaw = a
    bx, by, byaw = b
    return (ax + math.cos(ayaw) * bx - math.sin(ayaw) * by,
            ay + math.sin(ayaw) * bx + math.cos(ayaw) * by, ayaw + byaw)


def static_base_to(static, frame):
    """base_footprint ← frame 고정 변환(정적 tf 사슬을 따라 올라간다)."""
    parent = {c: (p, v) for (p, c), v in static.items()}
    chain = []
    f = frame
    while f in parent and f != "base_footprint":
        p, v = parent[f]
        chain.append((v[2], v[3], v[4]))
        f = p
    if f != "base_footprint":
        raise RuntimeError(f"base_footprint까지 정적 tf 사슬 없음: {frame}")
    out = (0.0, 0.0, 0.0)
    for tr in reversed(chain):
        out = compose(out, tr)
    return out


def pose_at(t, odom, m2o):
    """t에서 map ← base: 받은 map ← odom 중 최신(rx ≤ t) ∘ odom ← base 보간."""
    k = np.searchsorted(m2o[:, 1], t, side="right") - 1
    if k < 0:
        return None
    j = np.searchsorted(odom[:, 0], t)
    if j <= 0 or j >= len(odom):
        return None
    a, b = odom[j - 1], odom[j]
    if b[0] - a[0] > 0.2:
        return None
    s = (t - a[0]) / (b[0] - a[0])
    dyaw = math.remainder(b[4] - a[4], math.tau)
    ob = (a[2] + s * (b[2] - a[2]), a[3] + s * (b[3] - a[3]), a[4] + s * dyaw)
    mo = m2o[k]
    return compose((mo[2], mo[3], mo[4]), ob)


# ---- 급행 줄 구간 ----

# 도면(11-25 밤 줄자): 북쪽 벽 lidar 높이 면 y 0.986, 진열대 A 북쪽 면 y 0.794(x 0.654~1.574)
NORTH_WALL_Y = 0.986
SHELF_A_Y = 0.794
EXPRESS_X = (0.72, 1.50)  # 창(몸 중심 ±6 cm)이 진열대 A 끝을 넘지 않는 x
EXPRESS_Y = (0.85, 0.92)


def find_segments(times, poses, min_len=2.0, gap=0.5):
    """서쪽으로 급행 줄 위를 달린 연속 구간(시작, 끝 번호). 줄 밖 자세가 하나라도 끼면 나눈다."""
    segs = []
    open_seg = False
    for i, p in enumerate(poses):
        if p is None:
            continue  # 자세 없는 scan은 건너뛰고 분석에서도 뺀다
        x, y, yaw = p
        inside = (EXPRESS_X[0] <= x <= EXPRESS_X[1] and EXPRESS_Y[0] <= y <= EXPRESS_Y[1]
                  and abs(math.remainder(yaw - math.pi, math.tau)) < math.radians(20))
        if not inside:
            open_seg = False
            continue
        if open_seg and times[i] - times[segs[-1][1]] <= gap:
            segs[-1][1] = i
        else:
            segs.append([i, i])
            open_seg = True
    return [(a, b) for a, b in segs if times[b] - times[a] >= min_len]


def line_deg(f):
    """몸 x축에서 잰 직선 방향(도, ±90 안)."""
    return math.degrees(math.remainder(math.atan2(f.dy, f.dx), math.pi))


def analyse_scan(s, base_scan, grid, pose, scale):
    """scan 하나: 플러그인 창 양쪽과 ±45° 창 오른쪽을 잰다."""
    tx, ty, tyaw = base_scan
    row = {}
    for tag, sc in (("raw", None), ("cor", scale)):
        pts, counts = scan_points(s["ranges"], s["angle_min"], s["angle_inc"], s["range_min"],
                                  s["range_max"], tx, ty, tyaw, scale=sc)
        sides = {}
        for side, name in ((-1, "wall"), (1, "shelf")):
            m = measure_side(pts, grid, pose, side, WALL)
            sides[side] = m
            f = m.measured
            row[f"{name}_{tag}_ok"] = int(f.ok)
            row[f"{name}_{tag}_valid"] = int(m.valid)
            row[f"{name}_{tag}_dist"] = f.dist if f.ok else None
            row[f"{name}_{tag}_ang_deg"] = line_deg(f) if f.ok else None
            row[f"{name}_{tag}_rms"] = f.rms if f.ok else None
            row[f"{name}_{tag}_inliers"] = f.inliers
            row[f"{name}_{tag}_pts"] = m.window_points
            row[f"{name}_{tag}_exp"] = m.expected.dist if m.expected.ok else None
            row[f"{name}_{tag}_e"] = m.error if (f.ok and m.expected.ok) else None
            row[f"{name}_{tag}_angdiff_deg"] = (math.degrees(m.angle_diff)
                                                if (f.ok and m.expected.ok) else None)
        # measure_wall과 같은 규칙으로 고른 쪽: -1 벽, 1 진열대, 0 없음
        lv, rv = sides[1], sides[-1]
        if lv.valid and rv.valid:
            pick = 1 if lv.measured.dist <= rv.measured.dist else -1
        else:
            pick = 1 if lv.valid else (-1 if rv.valid else 0)
        row[f"pick_{tag}"] = pick
        if tag == "raw":
            w45 = select_window(pts, -1, WINDOW45)
            f45 = fit_line(w45, FIT)
            row["wall45_pts"] = len(w45)
            row["wall45_ok"] = int(f45.ok)
            row["wall45_dist"] = f45.dist if f45.ok else None
            row["wall45_ang_deg"] = line_deg(f45) if f45.ok else None
            row["wall45_rms"] = f45.rms if f45.ok else None
    n = len(s["ranges"])
    rr = s["ranges"]
    for side, name in ((-1, "wall"), (1, "shelf")):
        idx = window_beams(n, s["angle_min"], s["angle_inc"], tyaw, side, WINDOW)
        row[f"{name}_beams"] = int(len(idx))
        row[f"{name}_inf"] = int((~np.isfinite(rr[idx])).sum())
        row[f"{name}_short"] = int((np.isfinite(rr[idx]) & (rr[idx] < s["range_min"])).sum())
    idx = window_beams(n, s["angle_min"], s["angle_inc"], tyaw, -1, WINDOW45)
    row["wall45_beams"] = int(len(idx))
    row["wall45_inf"] = int((~np.isfinite(rr[idx])).sum())
    row["all_inf_ratio"] = float((~np.isfinite(rr)).mean())
    # 지도 벽선과 AMCL 자세로 본 거리(몸 중심 기준)
    row["amcl_wall_dist"] = NORTH_WALL_Y - pose[1]
    row["amcl_shelf_dist"] = pose[1] - SHELF_A_Y
    # lidar가 본 면의 map y(면이 x축과 나란하다고 보고)
    d = row["wall_raw_dist"]
    row["lidar_wall_y"] = pose[1] + d if d is not None else None
    d = row["shelf_raw_dist"]
    row["lidar_shelf_y"] = pose[1] - d if d is not None else None
    return row


def frac(rows, key):
    v = [r[key] for r in rows]
    return float(np.mean(v)) if v else float("nan")


def summarise(rows_by_seg, ages_by_seg, scans, segs_meta):
    rows = [r for seg in rows_by_seg for r in seg]
    out = {"segments": segs_meta, "scans": len(rows)}

    def seg_vals(key):
        return [[r[key] for r in seg] for seg in rows_by_seg]

    for name in ("wall", "shelf"):
        for tag in ("raw", "cor"):
            k = f"{name}_{tag}"
            out[k] = {
                "dist": pooled_diff_stats(seg_vals(f"{k}_dist")),
                "ang_deg": pooled_diff_stats(seg_vals(f"{k}_ang_deg")),
                "e": pooled_diff_stats(seg_vals(f"{k}_e")),
                "exp": pooled_diff_stats(seg_vals(f"{k}_exp")),
                "angdiff_deg_p95": float(np.nanpercentile(
                    [r[f"{k}_angdiff_deg"] if r[f"{k}_angdiff_deg"] is not None else np.nan
                     for r in rows], 95)) if rows else None,
                "rms_mm_median": float(np.nanmedian(
                    [r[f"{k}_rms"] * 1000 if r[f"{k}_rms"] is not None else np.nan for r in rows])),
                "ok_ratio": frac(rows, f"{k}_ok"),
                "valid_ratio": frac(rows, f"{k}_valid"),
                "pts_median": float(np.median([r[f"{k}_pts"] for r in rows])),
                "pts_min": int(min(r[f"{k}_pts"] for r in rows)),
                "inliers_median": float(np.median([r[f"{k}_inliers"] for r in rows])),
            }
        beams = sum(r[f"{name}_beams"] for r in rows)
        out[f"{name}_window_inf_ratio"] = sum(r[f"{name}_inf"] for r in rows) / beams
        out[f"{name}_window_short_ratio"] = sum(r[f"{name}_short"] for r in rows) / beams
        out[f"{name}_window_beams_per_scan"] = beams / len(rows)
    out["wall45"] = {
        "dist": pooled_diff_stats(seg_vals("wall45_dist")),
        "ang_deg": pooled_diff_stats(seg_vals("wall45_ang_deg")),
        "ok_ratio": frac(rows, "wall45_ok"),
        "pts_median": float(np.median([r["wall45_pts"] for r in rows])),
        "inf_ratio": sum(r["wall45_inf"] for r in rows) / sum(r["wall45_beams"] for r in rows),
    }
    out["amcl_wall_dist"] = pooled_diff_stats(seg_vals("amcl_wall_dist"))
    out["amcl_shelf_dist"] = pooled_diff_stats(seg_vals("amcl_shelf_dist"))
    out["lidar_wall_y"] = pooled_diff_stats(seg_vals("lidar_wall_y"))
    out["lidar_shelf_y"] = pooled_diff_stats(seg_vals("lidar_shelf_y"))
    # lidar − AMCL(지도 벽선) 차
    for name, tag in (("wall", "raw"), ("wall", "cor"), ("shelf", "raw"), ("shelf", "cor")):
        k = f"{name}_{tag}_dist"
        out[f"{name}_{tag}_minus_amcl"] = pooled_diff_stats(
            [[(r[k] - r[f"amcl_{name}_dist"]) if r[k] is not None else None for r in seg]
             for seg in rows_by_seg])
    out["all_inf_ratio_mean"] = float(np.mean([r["all_inf_ratio"] for r in rows]))
    # 플러그인이 고르는 쪽과 쪽 바뀜(바뀌면 거른 e를 0부터 다시 시작)
    for tag in ("raw", "cor"):
        picks = [[r[f"pick_{tag}"] for r in seg] for seg in rows_by_seg]
        flat = [p for seg in picks for p in seg]
        out[f"pick_{tag}"] = {
            "wall": flat.count(-1) / len(flat), "shelf": flat.count(1) / len(flat),
            "none": flat.count(0) / len(flat),
            "switches": int(sum(sum(1 for a, b in zip(seg, seg[1:]) if a != b) for seg in picks)),
        }
    # 시간: lidar가 꺼진 긴 끊김(> RUN_GAP)은 나눠서 본다
    st = np.array([s["stamp"] for s in scans])
    rx = np.array([s["rx"] for s in scans])
    runs = split_runs(st, RUN_GAP)
    dst = np.concatenate([np.diff(st[a:b + 1]) for a, b in runs if b > a])
    out["bag_runs"] = len(runs)
    out["bag_scan_interval"] = {
        "n": int(len(dst)), "median": float(np.median(dst)), "p99": float(np.percentile(dst, 99)),
        "max": float(dst.max()), "over_0.2": int((dst > 0.2).sum()),
        "over_0.3": int((dst > 0.3).sum()),
    }
    lat = rx - st
    out["bag_rx_minus_stamp"] = {"median": float(np.median(lat)),
                                 "p99": float(np.percentile(lat, 99)), "max": float(lat.max())}
    ages = np.concatenate(ages_by_seg) if ages_by_seg else np.array([])
    ages = ages[np.isfinite(ages)]
    out["segment_tick_age"] = {
        "ticks": int(len(ages)), "median": float(np.median(ages)),
        "p95": float(np.percentile(ages, 95)),
        "max": float(ages.max()), "over_timeout_ratio": float((ages > SCAN_TIMEOUT).mean()),
    }
    a_all = np.concatenate([tick_ages(st[a:b + 1], rx[a:b + 1], rx[a], rx[b])[1] for a, b in runs])
    a_all = a_all[np.isfinite(a_all)]
    out["bag_tick_age"] = {"ticks": int(len(a_all)), "p95": float(np.percentile(a_all, 95)),
                           "max": float(a_all.max()),
                           "over_timeout_ratio": float((a_all > SCAN_TIMEOUT).mean())}
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--bag", required=True)
    ap.add_argument("--ns", required=True)
    ap.add_argument("--map", default=str(Path(__file__).resolve().parent
                                         / "real_pode/maps/arena_v7_fine.yaml"))
    ap.add_argument("--scale", nargs=2, type=float, metavar=("A", "B"), required=True,
                    help="읽음 = A × 실제 + B")
    ap.add_argument("--out", required=True, help="결과 앞 이름(.csv, .json)")
    a = ap.parse_args()

    grid = load_map(a.map)
    scans, odom, m2o, static = read_bag(a.bag, a.ns)
    if not scans:
        print(json.dumps({"segments": [], "scans": 0, "note": "scan 없음"}))
        return
    # 위치를 못 붙이면 구간도 없다
    if len(odom) == 0 or len(m2o) == 0:
        print(json.dumps({"segments": [], "scans": len(scans), "note": "tf 없음"}))
        return
    frame = scans[0]["frame"]
    base_scan = static_base_to(static, frame)
    times = [s["stamp"] for s in scans]
    poses = [pose_at(t, odom, m2o) for t in times]
    segs = find_segments(times, poses)
    if not segs:
        print(json.dumps({"segments": [], "scans": 0, "note": "급행 줄 구간 없음"}))
        return
    rows_by_seg, ages_by_seg, meta = [], [], []
    t_rx = np.array([s["rx"] for s in scans])
    t_st = np.array(times)
    for i0, i1 in segs:
        seg_rows = []
        n_rows = 0
        for i in range(i0, i1 + 1):
            if poses[i] is None:
                # 자세 없는 scan에서 끊어 연속 차이가 그 scan을 건너뛰지 않게 한다
                if seg_rows:
                    rows_by_seg.append(seg_rows)
                    seg_rows = []
                continue
            r = analyse_scan(scans[i], base_scan, grid, poses[i], tuple(a.scale))
            r.update({"seg": len(meta), "stamp": times[i], "rx": scans[i]["rx"],
                      "x": poses[i][0], "y": poses[i][1], "yaw_deg": math.degrees(poses[i][2])})
            seg_rows.append(r)
            n_rows += 1
        if seg_rows:
            rows_by_seg.append(seg_rows)
        _, ages = tick_ages(t_st, t_rx, times[i0], times[i1])
        ages_by_seg.append(ages)
        meta.append({"t0": times[i0], "t1": times[i1], "dur": times[i1] - times[i0],
                     "x0": poses[i0][0], "x1": poses[i1][0], "scans": n_rows})
    summary = summarise(rows_by_seg, ages_by_seg, scans, meta)
    summary.update({"ns": a.ns, "bag": str(a.bag), "scale": a.scale, "base_scan": base_scan,
                    "bag_scans": len(scans)})
    out = Path(a.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    rows = [r for seg in rows_by_seg for r in seg]
    with open(out.with_suffix(".csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        for r in rows:
            w.writerow({k: (round(v, 6) if isinstance(v, float) else v) for k, v in r.items()})
    out.with_suffix(".json").write_text(json.dumps(summary, indent=1, ensure_ascii=False))
    print(json.dumps({"segments": meta, "scans": len(rows)}, indent=1))


if __name__ == "__main__":
    main()
