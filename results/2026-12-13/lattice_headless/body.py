"""D2 길 모양 값(ROS 없이 시험한다): S자 수, 몸 다각형 최소 틈, 제자리 회전 합, 끝 방향 오차.

정의는 README 1.3(판 전 고정). 꺾임 묶음 · Douglas–Peucker · 지도 읽기는 기존
results/2026-12-11/narrow_gap_costmap/headless/geometry.py를 그대로 불러 쓴다(고치지 않음).
"""
import math
import sys
from pathlib import Path

import numpy as np
import yaml

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1] / "2026-12-11" / "narrow_gap_costmap" / "headless"))
import geometry as geo  # noqa: E402

S_PAIR_M = 0.30        # 이 길 거리 안에서 왼쪽 · 오른쪽이 바뀌면 S자 하나
SWEEP_STEP_DEG = 5.0   # 제자리 회전을 놓는 간격
SAME_XY_M = 1e-3       # 이보다 가까운 이웃 자세는 같은 자리(제자리 회전)
GAP_CAP_M = 0.30       # 이 거리 안에 막힌 칸이 없으면 틈을 이 값으로 적는다
END_MARGIN_M = 0.10    # gap_mid에서 빼는 양 끝 길 거리


def wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def footprint(text: str) -> np.ndarray:
    return np.array(yaml.safe_load(text), dtype=float)


# ---- S자 ----
def simplify_idx(points, tol: float = geo.DP_TOL_M) -> list[int]:
    """geo.simplify와 같은 Douglas–Peucker, 남긴 점의 번호를 돌려준다."""
    pts = [tuple(p[:2]) for p in points]
    if len(pts) < 3:
        return list(range(len(pts)))
    keep = [False] * len(pts)
    keep[0] = keep[-1] = True
    stack = [(0, len(pts) - 1)]
    while stack:
        i, j = stack.pop()
        best, k = -1.0, -1
        for m in range(i + 1, j):
            d = geo._seg_dist(pts[m], pts[i], pts[j])
            if d > best:
                best, k = d, m
        if k >= 0 and best > tol:
            keep[k] = True
            stack += [(i, k), (k, j)]
    return [i for i, kept in enumerate(keep) if kept]


def bend_groups(points) -> list[tuple[float, float, float]]:
    """geo.bends()가 세는 꺾임 묶음마다 (첫 꼭짓점 길 거리, 마지막 꼭짓점 길 거리, 부호 붙은 각 합 도)."""
    turns = geo._turns(geo.simplify([tuple(p[:2]) for p in points]))
    out, group, last = [], None, None

    def close(g):
        if g is not None and abs(g[2]) >= geo.BEND_COUNT_DEG:
            out.append(tuple(g))

    for s, d in turns:
        if abs(d) < geo.BEND_MIN_DEG:
            continue
        if last is not None and s - last[0] <= geo.BEND_MERGE_M and (d > 0) == (last[1] > 0):
            group[1] = s
            group[2] += d
        else:
            close(group)
            group = [s, s, d]
        last = (s, d)
    close(group)
    return out


def s_count(points) -> int:
    g = bend_groups(points)
    return sum(1 for a, b in zip(g, g[1:])
               if (a[2] > 0) != (b[2] > 0) and b[0] - a[1] <= S_PAIR_M)


# ---- 회전 · 끝 방향 ----
def in_place_rotation_deg(poses) -> float:
    total = 0.0
    for a, b in zip(poses, poses[1:]):
        if math.dist(a[:2], b[:2]) < SAME_XY_M:
            total += abs(wrap(b[2] - a[2]))
    return math.degrees(total)


def end_heading_error_deg(poses, goal_yaw: float) -> float:
    return abs(math.degrees(wrap(poses[-1][2] - goal_yaw)))


# ---- 몸 다각형을 놓는 자세(따라가는 로봇 모형) ----
def _sweep(a: float, b: float) -> list[float]:
    d = wrap(b - a)
    n = max(1, math.ceil(abs(math.degrees(d)) / SWEEP_STEP_DEG))
    return [a + d * k / n for k in range(n + 1)]


def body_poses(poses, start_yaw: float, goal_yaw: float) -> list[tuple[float, float, float, bool]]:
    """(x, y, yaw, 가운데인지). 가운데 = 출발 · 도착 회전이 아니고 양 끝 END_MARGIN_M 밖."""
    q = [tuple(poses[0][:2])]
    for p in poses[1:]:
        if math.dist(p[:2], q[-1]) >= SAME_XY_M:
            q.append(tuple(p[:2]))
    if len(q) == 1:
        return [(q[0][0], q[0][1], t, False) for t in _sweep(start_yaw, goal_yaw)]
    acc = [0.0]
    for a, b in zip(q, q[1:]):
        acc.append(acc[-1] + math.dist(a, b))
    total = acc[-1]

    def mid(i):
        return END_MARGIN_M <= acc[i] <= total - END_MARGIN_M

    idx = simplify_idx(q)
    heads = [math.atan2(q[j][1] - q[i][1], q[j][0] - q[i][0]) for i, j in zip(idx, idx[1:])]
    out = [(q[0][0], q[0][1], t, False) for t in _sweep(start_yaw, heads[0])]
    seg = 0
    for i, p in enumerate(q):
        while seg + 1 < len(heads) and i >= idx[seg + 1]:
            seg += 1
            # 꼭짓점: 들어오는 방향 -> 나가는 방향
            out += [(p[0], p[1], t, mid(i)) for t in _sweep(heads[seg - 1], heads[seg])]
        out.append((p[0], p[1], heads[seg], mid(i)))
    out += [(q[-1][0], q[-1][1], t, False) for t in _sweep(heads[-1], goal_yaw)]
    return out


# ---- 지도와 틈 ----
class Grid:
    """1 cm 지도의 막힌 칸(occ > occupied_thresh, geometry.occupied_cells와 같은 규칙)."""

    def __init__(self, map_yaml: Path):
        meta = yaml.safe_load(Path(map_yaml).read_text(encoding="utf-8"))
        img = geo.read_pgm(Path(map_yaml).parent / meta["image"])
        occ = (255 - img.astype(float)) / 255.0
        if meta.get("negate", 0):
            occ = 1.0 - occ
        self.occ = np.flipud(occ > float(meta["occupied_thresh"]))  # 0행 = 가장 남쪽
        self.res = float(meta["resolution"])
        self.ox, self.oy = (float(v) for v in meta["origin"][:2])

    def near(self, x: float, y: float, r: float) -> np.ndarray:
        """(x, y)에서 r 안의 막힌 칸 가운데 (k, 2)."""
        h, w = self.occ.shape
        c0, c1 = int((x - r - self.ox) / self.res) - 1, int((x + r - self.ox) / self.res) + 2
        r0, r1 = int((y - r - self.oy) / self.res) - 1, int((y + r - self.oy) / self.res) + 2
        c0, r0, c1, r1 = max(c0, 0), max(r0, 0), min(c1, w), min(r1, h)
        rows, cols = np.nonzero(self.occ[r0:r1, c0:c1])
        cx = self.ox + (cols + c0 + 0.5) * self.res
        cy = self.oy + (rows + r0 + 0.5) * self.res
        keep = np.hypot(cx - x, cy - y) <= r
        return np.stack([cx[keep], cy[keep]], axis=1)


def _inside(px: np.ndarray, py: np.ndarray, poly: np.ndarray) -> np.ndarray:
    """점들이 다각형 안인지(광선 교차)."""
    inside = np.zeros(px.shape, dtype=bool)
    n = len(poly)
    for k in range(n):
        x1, y1 = poly[k]
        x2, y2 = poly[(k + 1) % n]
        crosses = (y1 > py) != (y2 > py)
        with np.errstate(divide="ignore", invalid="ignore"):
            xint = x1 + (py - y1) * (x2 - x1) / (y2 - y1)
        inside ^= crosses & (px < xint)
    return inside


def _point_seg(px, py, ax, ay, bx, by):
    dx, dy = bx - ax, by - ay
    t = np.clip(((px - ax) * dx + (py - ay) * dy) / (dx * dx + dy * dy), 0.0, 1.0)
    return np.hypot(px - (ax + t * dx), py - (ay + t * dy))


def _seg_hits_boxes(ax, ay, bx, by, cx, cy, half) -> bool:
    """선분 A-B가 가운데 (cx, cy) · 반폭 half인 정사각형 하나라도와 만나는지(slab 방법)."""
    t0 = np.zeros(cx.shape)
    t1 = np.ones(cx.shape)
    for a, d, c in ((ax, bx - ax, cx), (ay, by - ay, cy)):
        lo, hi = c - half - a, c + half - a
        if abs(d) < 1e-15:
            ok = (lo <= 0.0) & (hi >= 0.0)
            t0 = np.where(ok, t0, 2.0)
            continue
        u, v = lo / d, hi / d
        t0 = np.maximum(t0, np.minimum(u, v))
        t1 = np.minimum(t1, np.maximum(u, v))
    return bool((t0 <= t1).any())


def polygon_gap(grid: Grid, fp: np.ndarray, x: float, y: float, yaw: float) -> float:
    """자세 (x, y, yaw)의 다각형에서 가장 가까운 막힌 칸(정사각형)까지 거리 m. 겹치면 0, 멀면 GAP_CAP_M."""
    radius = float(np.hypot(fp[:, 0], fp[:, 1]).max())
    cells = grid.near(x, y, radius + GAP_CAP_M + grid.res)
    if not len(cells):
        return GAP_CAP_M
    c, s = math.cos(yaw), math.sin(yaw)
    poly = np.stack([x + c * fp[:, 0] - s * fp[:, 1], y + s * fp[:, 0] + c * fp[:, 1]], axis=1)
    half = grid.res / 2.0
    # 칸 정사각형의 꼭짓점 · 변 가운데 · 가운데(9점)가 다각형 안이면 겹침
    offs = np.array([(i, j) for i in (-half, 0.0, half) for j in (-half, 0.0, half)])
    sx = (cells[:, None, 0] + offs[None, :, 0]).ravel()
    sy = (cells[:, None, 1] + offs[None, :, 1]).ravel()
    if _inside(sx, sy, poly).any():
        return 0.0
    # 다각형 변이 칸 정사각형을 지나가면 겹침(꼭짓점이 모두 서로 밖인 겹침도 잡는다)
    n = len(poly)
    for k in range(n):
        a, b = poly[k], poly[(k + 1) % n]
        if _seg_hits_boxes(a[0], a[1], b[0], b[1], cells[:, 0], cells[:, 1], half):
            return 0.0
    # 다각형 꼭짓점 -> 칸 정사각형
    dx = np.maximum(np.abs(poly[:, None, 0] - cells[None, :, 0]) - half, 0.0)
    dy = np.maximum(np.abs(poly[:, None, 1] - cells[None, :, 1]) - half, 0.0)
    best = float(np.hypot(dx, dy).min())
    if best == 0.0:
        return 0.0
    # 칸 꼭짓점 -> 다각형 변
    corners = offs[[0, 2, 6, 8]]
    kx = (cells[:, None, 0] + corners[None, :, 0]).ravel()
    ky = (cells[:, None, 1] + corners[None, :, 1]).ravel()
    for k in range(n):
        a, b = poly[k], poly[(k + 1) % n]
        best = min(best, float(_point_seg(kx, ky, a[0], a[1], b[0], b[1]).min()))
    return min(best, GAP_CAP_M)


def body_gaps(grid: Grid, fp: np.ndarray, poses, start_yaw: float, goal_yaw: float):
    """(전체 최소 틈, 가운데 최소 틈, 가장 좁은 자세 (x, y, yaw 도))."""
    best, best_mid, where = math.inf, math.inf, None
    for x, y, t, m in body_poses(poses, start_yaw, goal_yaw):
        g = polygon_gap(grid, fp, x, y, t)
        if g < best:
            best, where = g, (round(x, 3), round(y, 3), round(math.degrees(t), 1))
        if m:
            best_mid = min(best_mid, g)
    return best, (best_mid if best_mid < math.inf else float("nan")), where
