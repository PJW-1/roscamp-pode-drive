"""상자 · 좁은 곳 판정 도구가 함께 쓰는 셈(2026-12-09).

가져온 곳(셈은 바꾸지 않았다. box_gap만 몸이 상자에서 먼 표본을 중심 틈 − 발자국 반경으로 줄여 셈):
- G9 results/2026-12-06/cleaner_static_v3_gz/scripts/analyze.py: body_pts · rect_gap · in_poly · corner_inside ·
  box_gap(옛 object_gap의 상자 쪽), SimClock, rtf.
- G9b results/2026-12-06/cleaner_yield_gz/scripts/yield_metrics.py: Track · poly_gap · pair_gaps · falls_below ·
  solid_gap_fn · speeds · line_coverage · weighted · end_record · read_bag.
새로 더한 것: 새 관제 사건 문구(정규식)와 그 셈, line_coverage의 다리 끝 사건에 새 사건 셋.
시각은 모두 시뮬 시각이다. 사건은 (시각, code, source, detail) 기록 차례 그대로다.
"""
from __future__ import annotations

import json
import math
import re
from bisect import bisect_left
from pathlib import Path

import numpy as np

CONTACT_M = 0.005  # 접촉: 몸 틈이 이것 밑(G9 · G9b와 같음)
RTF_MIN = 0.9
STOP_V = 0.01
LINE_TOL_M = 0.03
LINE_STEP_M = 0.01
SAMPLE_PAIR_S = 0.05
PAIR_EXACT_M = 0.30
NEAR_SOLID_M = 0.12
NEAR_BOX_M = 0.05  # 중심 틈 − 발자국 반경이 이것 넘으면 상자 몸 틈은 그 값(근삿값, 실제보다 작다)

# ---- 새 관제 사건 문구(주 세션 확정 문구) ----
UNCLEANED = re.compile(r"^line (\d+) \(([-\d.]+), ([-\d.]+)\)-\(([-\d.]+), ([-\d.]+)\), ([\d.]+) m left "
                       r"uncleaned: (.*), box at \(([-\d.]+), ([-\d.]+)\)$")
BOX_BACKUP = re.compile(r"^backs up ([\d.]+) m from the box at \(([-\d.]+), ([-\d.]+)\) "
                        r"to \(([-\d.]+), ([-\d.]+)\)$")
KEEP_LINE = re.compile(r"^keeps line (\d+) to leave (\S+)'s way: (.*)$")
HOLD = re.compile(r"^holds for (\S+): (.*) \((.*)\)$")
DEADLOCK = re.compile(r"^(\S+) and it stood still (\d+) s while meeting, goes home$")
LAP_UNCLEANED = re.compile(r", uncleaned \[([\d, ]*)\]$")
COVERED = re.compile(r", covered ([\d.]+) of the clean grid")
WHAT = re.compile(r"^(line|edge|detour) (\d+)\b")


# ---- 사건 ----
def count(events, code, source=None):
    return sum(1 for _, c, s, _ in events if c == code and (source is None or s == source))


def first_index(events, code, source=None):
    return next((i for i, (_, c, s, _) in enumerate(events) if c == code and (source is None or s == source)),
                None)


def uncleaned_lines(events, source):
    """CLEAN_LINE_UNCLEANED 사건들: [{i, t, line, m, why, box}]. 문구가 다르면 line None."""
    out = []
    for i, (t, c, s, d) in enumerate(events):
        if c != "CLEAN_LINE_UNCLEANED" or s != source:
            continue
        m = UNCLEANED.match(d)
        out.append({"i": i, "t": t, "line": int(m.group(1)) if m else None,
                    "m": float(m.group(6)) if m else None, "why": m.group(7) if m else None,
                    "box": (float(m.group(8)), float(m.group(9))) if m else None, "detail": d})
    return out


def lap_done_note(detail):
    """CLEAN_LAP_DONE detail의 (덮은 비율, 못 닦은 줄 목록). 덧붙임이 없으면 목록은 []."""
    cov = COVERED.search(detail or "")
    unc = LAP_UNCLEANED.search(detail or "")
    lines = [int(x) for x in unc.group(1).replace(" ", "").split(",") if x] if unc else []
    return (float(cov.group(1)) if cov else None), lines


# ---- 몸 다각형과 틈 ----
def footprint():
    from fleet_core.coverage import FOOTPRINT
    return FOOTPRINT


def body_poly(x, y, yaw, fp=None):
    c, s = math.cos(yaw), math.sin(yaw)
    return [(x + c * px - s * py, y + s * px + c * py) for px, py in (fp or footprint())]


def body_pts(x, y, yaw, step=0.001, fp=None):
    poly = body_poly(x, y, yaw, fp)
    out = []
    for a, b in zip(poly, poly[1:] + poly[:1], strict=True):
        n = max(1, math.ceil(math.dist(a, b) / step))
        out += [(a[0] + (b[0] - a[0]) * i / n, a[1] + (b[1] - a[1]) * i / n) for i in range(n)]
    return np.array(out)


def rect_gap(pts, r):
    """점들(N x 2)과 사각형 [x0, y0, x1, y1]의 최소 거리(점이 안이면 0 이하)."""
    x0, y0, x1, y1 = r
    dx = np.maximum(np.maximum(x0 - pts[:, 0], 0.0), pts[:, 0] - x1)
    dy = np.maximum(np.maximum(y0 - pts[:, 1], 0.0), pts[:, 1] - y1)
    inside = -np.minimum.reduce([pts[:, 0] - x0, x1 - pts[:, 0], pts[:, 1] - y0, y1 - pts[:, 1]])
    d = np.where((dx > 0) | (dy > 0), np.hypot(dx, dy), inside)
    return float(d.min())


def in_poly(poly, p) -> bool:
    cx, cy = p
    inside = False
    for (ax, ay), (bx, by) in zip(poly, poly[1:] + poly[:1], strict=True):
        if (ay > cy) != (by > cy) and cx < ax + (cy - ay) * (bx - ax) / (by - ay):
            inside = not inside
    return inside


def corner_inside(poly, r) -> bool:
    x0, y0, x1, y1 = r
    return any(in_poly(poly, c) for c in ((x0, y0), (x0, y1), (x1, y0), (x1, y1)))


def box_rect(xy, half, half_y=None):
    hy = half if half_y is None else half_y
    return (xy[0] - half, xy[1] - hy, xy[0] + half, xy[1] + hy)


def box_gap(rect, x, y, yaw, fp=None):
    """(몸 발자국과 상자의 최소 틈, 상자가 몸 안으로 파고들었는가). 멀면 중심 틈 − 발자국 반경(근삿값)."""
    fp = fp or footprint()
    reach = max(math.hypot(px, py) for px, py in fp)
    x0, y0, x1, y1 = rect
    center = math.hypot(max(x0 - x, 0.0, x - x1), max(y0 - y, 0.0, y - y1))
    if center - reach > NEAR_BOX_M:
        return center - reach, False
    poly = body_poly(x, y, yaw, fp)
    pts = body_pts(x, y, yaw, fp=fp)
    return rect_gap(pts, rect), corner_inside(poly, rect)


def _cross(o, a, b):
    return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])


def seg_point_gap(p, a, b) -> float:
    ax, ay = a
    dx, dy = b[0] - ax, b[1] - ay
    n = dx * dx + dy * dy
    s = 0.0 if n == 0 else max(0.0, min(1.0, ((p[0] - ax) * dx + (p[1] - ay) * dy) / n))
    return math.hypot(p[0] - ax - s * dx, p[1] - ay - s * dy)


def seg_seg_gap(a, b, c, d) -> float:
    d1, d2, d3, d4 = _cross(c, d, a), _cross(c, d, b), _cross(a, b, c), _cross(a, b, d)
    if d1 * d2 < 0 and d3 * d4 < 0:
        return 0.0
    return min(seg_point_gap(a, c, d), seg_point_gap(b, c, d), seg_point_gap(c, a, b),
               seg_point_gap(d, a, b))


def poly_gap(p, q) -> float:
    """두 다각형 사이 최소 거리. 겹치면 0."""
    if any(in_poly(q, v) for v in p) or any(in_poly(p, v) for v in q):
        return 0.0
    pe, qe = list(zip(p, p[1:] + p[:1])), list(zip(q, q[1:] + q[:1]))
    return min(seg_seg_gap(a, b, c, d) for a, b in pe for c, d in qe)


# ---- 참 자세 표본 ----
class Track:
    """한 로봇의 참 자세 [(t, x, y, yaw)](시각 순)."""

    def __init__(self, seq):
        self.seq = sorted(seq)
        self.ts = [s[0] for s in self.seq]

    def __bool__(self):
        return bool(self.seq)

    def at(self, t, within=math.inf):
        if not self.seq:
            return None
        i = bisect_left(self.ts, t)
        best = min((j for j in (i - 1, i) if 0 <= j < len(self.seq)), key=lambda j: abs(self.ts[j] - t))
        return self.seq[best] if abs(self.ts[best] - t) <= within else None

    def between(self, t0, t1):
        return self.seq[bisect_left(self.ts, t0):bisect_left(self.ts, t1 + 1e-9)]


def pair_gaps(a: Track, b: Track, t0=-math.inf, t1=math.inf, fp=None):
    """[(t, 몸 틈)]: a의 표본마다 SAMPLE_PAIR_S 안의 b 표본과. 멀면 중심 거리 − 2 × 발자국 반경(근삿값)."""
    fp = fp or footprint()
    reach = max(math.hypot(x, y) for x, y in fp)
    out = []
    for t, x, y, yaw in a.between(t0, t1):
        q = b.at(t, SAMPLE_PAIR_S)
        if q is None:
            continue
        d = math.hypot(x - q[1], y - q[2])
        if d - 2 * reach > PAIR_EXACT_M:
            out.append((t, d - 2 * reach))
        else:
            out.append((t, poly_gap(body_poly(x, y, yaw, fp), body_poly(q[1], q[2], q[3], fp))))
    return out


def falls_below(gaps, limit) -> int:
    n, was = 0, False
    for _, g in gaps:
        now = g < limit
        n += now and not was
        was = now
    return n


def speeds(seq):
    out, j = [], 0
    for i, (t, x, y, _) in enumerate(seq):
        while j < i and t - seq[j + 1][0] >= 0.1:
            j += 1
        if j < i and t - seq[j][0] > 0:
            out.append((t, math.hypot(x - seq[j][1], y - seq[j][2]) / (t - seq[j][0])))
    return out


# 줄 · 우회 다리가 끝나는 사건(G9b 목록 + 새 사건)
LEG_END_CODES = ("CLEAN_SENT", "CLEAN_LINE_DONE", "CLEAN_YIELD", "CLEAN_HOME", "CLEAN_LAP_DONE",
                 "CLEAN_EDGE_LEG_DONE", "CLEAN_LINE_DEFERRED", "CLEAN_OBSTACLE", "CLEAN_NO_PROGRESS",
                 "CLEAN_LINE_UNCLEANED", "CLEAN_BOX_BACKUP", "CLEAN_STUCK")
CLEAN_LEGS = ("line", "detour")


def line_coverage(cleaner: Track, events, lines, t0, t1, source):
    """줄마다 참 자세 덮은 비율과 줄 길이(G9b 정의). 청소 다리 동안 자세가 하나도 없으면 (None, None)."""
    spans, start = [], None
    for t, code, src, detail in events:
        if src != source or code not in LEG_END_CODES:
            continue
        if start is not None:
            spans.append((start, t))
            start = None
        if code == "CLEAN_SENT" and (detail.split(" ", 1)[0] if detail else "") in CLEAN_LEGS:
            start = t
    if start is not None:
        spans.append((start, math.inf))
    pts = [(x, y) for s0, s1 in spans for t, x, y, _ in cleaner.between(max(s0, t0), min(s1, t1))]
    if not pts:
        return None, None
    arr = np.array(pts)
    cov, length = {}, {}
    for k, (a, b, *_) in enumerate(lines):
        span = math.dist(a, b)
        n = max(1, math.ceil(span / LINE_STEP_M))
        s = np.linspace(0.0, 1.0, n + 1)
        q = np.stack([a[0] + (b[0] - a[0]) * s, a[1] + (b[1] - a[1]) * s], axis=1)
        near = np.zeros(len(q), dtype=bool)
        for chunk in range(0, len(arr), 4000):
            d = np.hypot(q[:, None, 0] - arr[None, chunk:chunk + 4000, 0],
                         q[:, None, 1] - arr[None, chunk:chunk + 4000, 1])
            near |= (d <= LINE_TOL_M).any(axis=1)
        cov[k] = float(near.mean())
        length[k] = span
    return cov, length


def weighted(cov, length, keys):
    keys = [k for k in keys if k in cov]
    total = sum(length[k] for k in keys)
    return None if total <= 0 else sum(cov[k] * length[k] for k in keys) / total


def solid_gap_fn():
    """바깥 벽과 시뮬 진열대에 대한 몸 틈(겹치면 0)(G9b 그대로)."""
    from fleet_core.fleet_map import load_fleet_map
    site = load_fleet_map("v7")
    x0, y0, x1, y1 = site.bounds()
    shelves = [tuple(r) for r in (getattr(site, "sim_shelves", None) or ())]
    fp = footprint()
    reach = max(math.hypot(x, y) for x, y in fp)
    rects = [[(a, b), (c, b), (c, d), (a, d)] for a, b, c, d in shelves]

    def rect_center_gap(x, y, r):
        a, b, c, d = r
        return math.hypot(max(a - x, 0.0, x - c), max(b - y, 0.0, y - d))

    def gap(x, y, yaw):
        wall = min(x - x0, x1 - x, y - y0, y1 - y)
        near = [(r, rp) for r, rp in zip(shelves, rects) if rect_center_gap(x, y, r) <= NEAR_SOLID_M]
        far = [rect_center_gap(x, y, r) - reach for r in shelves if rect_center_gap(x, y, r) > NEAR_SOLID_M]
        if wall > NEAR_SOLID_M and not near:
            return min([wall - reach, *far])
        poly = body_poly(x, y, yaw, fp)
        g = (min(min(p[0] for p in poly) - x0, x1 - max(p[0] for p in poly),
                 min(p[1] for p in poly) - y0, y1 - max(p[1] for p in poly))
             if wall <= NEAR_SOLID_M else wall - reach)
        for _, rp in near:
            g = min(g, poly_gap(poly, rp))
        return max(min([g, *far]), 0.0)
    return gap


# ---- 시각 ----
class SimClock:
    """bag 받은 시각 -> 시뮬 시각(참 자세의 (받은 시각, header 시각)으로 잇는다)."""

    def __init__(self, pairs):
        pairs = sorted(pairs)
        self.recv = [p[0] for p in pairs]
        self.sim = [p[1] for p in pairs]

    def __call__(self, t):
        if not self.recv:
            return t
        i = bisect_left(self.recv, t)
        if i <= 0:
            return self.sim[0] + (t - self.recv[0])
        if i >= len(self.recv):
            return self.sim[-1] + (t - self.recv[-1])
        r0, r1, s0, s1 = self.recv[i - 1], self.recv[i], self.sim[i - 1], self.sim[i]
        return s0 if r1 == r0 else s0 + (s1 - s0) * (t - r0) / (r1 - r0)


def rtf(pairs):
    """(받은 시각, 시뮬 시각) 쌍의 시뮬 구간 / 받은 구간."""
    if len(pairs) < 2:
        return None
    pairs = sorted(pairs)
    wall = pairs[-1][0] - pairs[0][0]
    return None if wall <= 0 else (pairs[-1][1] - pairs[0][1]) / wall


# ---- 판 폴더 읽기 ----
def read_jsonl(path: Path):
    """덜 쓴 줄은 건너뛴다. 파일이 없으면 []."""
    if not path.exists():
        return []
    out = []
    for x in path.read_text(encoding="utf-8").splitlines():
        try:
            r = json.loads(x)
        except json.JSONDecodeError:
            continue
        if isinstance(r, dict):
            out.append(r)
    return out


def end_record(run_dir: Path):
    """end_watch.jsonl 또는 board_mover.jsonl의 마지막 끝 까닭. 없으면 None."""
    for name in ("end_watch.jsonl", "board_mover.jsonl"):
        ends = [r for r in read_jsonl(run_dir / name) if r.get("ev") == "end"]
        if ends:
            return ends[-1].get("why")
    return None


def read_bag(path, topics):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(path), storage_id="mcap"),
                rosbag2_py.ConverterOptions("cdr", "cdr"))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    reader.set_filter(rosbag2_py.StorageFilter(topics=[t for t in topics if t in types]))
    out = {t: [] for t in topics}
    cls = {t: get_message(types[t]) for t in topics if t in types}
    while reader.has_next():
        topic, data, t = reader.read_next()
        out[topic].append((t * 1e-9, deserialize_message(data, cls[topic])))
    return out


def _stamp(s):
    return s.sec + s.nanosec * 1e-9


def _yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def load_bag(run_dir: Path, robots, clock_robot):
    """판 폴더 bag의 (참 자세 {로봇: [(t, x, y, yaw)]}, 사건 [(t, code, source, detail)], 시계 쌍)."""
    topics = ["/central/events", *[f"/{r}/sim/truth" for r in robots]]
    bag = read_bag(run_dir / "bag", topics)
    pairs = [(t, _stamp(m.header.stamp)) for t, m in bag[f"/{clock_robot}/sim/truth"]]
    truth = {r: [(_stamp(m.header.stamp), m.pose.pose.position.x, m.pose.pose.position.y,
                  _yaw(m.pose.pose.orientation)) for _, m in bag[f"/{r}/sim/truth"]] for r in robots}
    clock = SimClock(pairs)
    events = [(_stamp(m.stamp) or clock(t), m.code, m.source, m.detail) for t, m in bag["/central/events"]]
    return truth, events, pairs


def clean_plan():
    from fleet_core import coverage
    from fleet_core.fleet_map import load_fleet_map
    return coverage.make_plan(load_fleet_map("v7"))
