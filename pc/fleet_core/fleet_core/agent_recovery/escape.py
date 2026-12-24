# ---- RL 탈출(rl_escape)의 관제 쪽 계산: 지금 써도 되나, 따라갈 길, 빠져나왔나 ----
# 정책(store_arena_escape_E1)은 끼인 자리에서 주어진 길을 따라 나오도록만 배웠다. 학습과 같게: 길은 2.5 cm 격자에서
# 벽 · 진열대 · 금지 구역 · lidar에 보이는 것을 피해 다음 목표까지 새로 짜고, 로봇에서 0.30 m 안의 빈 칸에서 시작해
# 0.5 m 이상 남은 길을 준다(learning/store_arena/route_spec.py). 빠져나옴 = 몸 둘레 5 cm가 비고 금지 구역 밖이다.
# 사람 · 다른 로봇이 있는 자리는 배우지 않았다: 가까이 있거나, 있는지 알 수 없으면 쓰지 않는다. 순수 함수다
from __future__ import annotations

import heapq
import math
from dataclasses import replace
from itertools import pairwise

import numpy as np

from fleet_core.fleet_map.keepout import in_keepout, keepout_openings, keepout_rects

from . import known_map
from .contract import UNKNOWN_NEAR
from .local_map import BODY, TOUCH_M, _signed_gap
from .view import inside_held

LIMIT_S = 5.0  # 이만큼만 맡긴다. Isaac에서 빠져나온 시간의 가운데값은 0.95 s, 90 %는 2.2 s 안이었다
FREE_M = 0.05
UNSURE_S = 2.0  # 아직 확정되지 않은 추적도 이만큼 안에 본 것이면 사람이 있는 것으로 본다
PERSON_M = 0.6  # 5 s 동안 로봇이 갈 수 있는 거리(0.12 m/s)
ROBOT_M = 0.5
CELL_M = 0.025
INSCRIBED_M, INFLATION_M, SCALING = 0.07, 0.15, 15.0
ATTACH_M, MIN_WAY_M = 0.30, 0.5
CLOSED, INSCRIBED = 254.0, 253.0
SHELF, WALL, BOX, KEEPOUT = known_map.SHELF, known_map.WALL, "box", "keepout"
# 내주는 막힘 종류. 상자는 12-23 Gazebo에서 20번 가운데 7번 닿아 뺐고, 벽은 배운 적도 잰 적도 없다(results/2026-12-23/rl_escape_gz 6절).
# 진열대에 붙은 로봇에게도 내주지 않는다(사용자 지시 12-24: 막힌 자리 판에서 진열대에 닿았다). 금지 구역 안이라도 진열대에 붙었으면 뺀다
KINDS = (KEEPOUT,)
ON_MAP_M = 0.04  # 보이는 칸이 지도의 진열대 · 벽에서 이 안이면 그 진열대 · 벽이다(위치 오차 + 칸 크기)


# ---- 로봇이 보는 둘레로: 몸에서 가장 가까운 것까지, 빠져나왔나 ----
def body_gap(near) -> float:
    if not len(near.cells):
        return 1.0
    return float(_signed_gap(near.cells, BODY).min()) - near.cell_m


def free(site, near) -> bool:
    return (min(body_gap(near), known_map.gap(site, near.pose)) >= FREE_M  # 곁의 진열대는 costmap에 없을 수 있다
            and not in_keepout(site, *near.pose[:2]))


def tight_against(f) -> str:
    """무엇에 끼었나: 금지 구역 안이면 keepout, 지도에 없는 것이 5 cm 안에 보이면(진열대가 더 가까워도) box, 아니면 몸에서 가장 가까운
    shelf나 wall. 진열대 · 벽은 지도로도 재므로 costmap에서 지워져 있어도 되고, 지도보다 가까이 보이는 칸이 있으면 그 칸이 무엇인지를 따른다."""
    if in_keepout(f.site, *f.near.pose[:2]):
        return KEEPOUT
    known, kind = known_map.nearest(f.site, f.near.pose)
    if not len(f.near.cells):
        return kind
    wall, shelf = _to_map(f)
    gaps = _signed_gap(f.near.cells, BODY)
    off = gaps[np.minimum(wall, shelf) > ON_MAP_M]
    if len(off) and off.min() - f.near.cell_m < max(FREE_M, known):
        return BOX
    if known <= body_gap(f.near):
        return kind
    k = int(gaps.argmin())
    return WALL if wall[k] <= shelf[k] else SHELF


def against_shelf(f) -> bool:
    """몸이 지도의 진열대에 붙어 섰나(3 cm 안). 지도로도, 보이는 칸으로도 잰다."""
    if known_map.shelf_gap(f.site, f.pose) <= TOUCH_M:
        return True
    if f.near is None or not len(f.near.cells):
        return False
    _, shelf = _to_map(f)
    gaps = _signed_gap(f.near.cells, BODY)[shelf <= ON_MAP_M]
    return bool(len(gaps)) and float(gaps.min()) - f.near.cell_m <= TOUCH_M


def _to_map(f) -> tuple:
    """보이는 칸마다 (지도의 벽까지, 지도의 진열대까지)."""
    x, y = np.array(_seen(f.near)).T
    x0, y0, x1, y1 = f.site.bounds()
    return (np.minimum.reduce([x - x0, x1 - x, y - y0, y1 - y]),
            np.minimum.reduce([np.hypot(np.maximum(np.maximum(a - x, x - c), 0.0), np.maximum(np.maximum(b - y, y - d), 0.0)) for a, b, c, d in f.site.shelves]
                              or [np.full(len(x), np.inf)]))


# ---- 가까운 사람 · 로봇. 없으면 빈 글 ----
def company(f) -> str:
    if not f.sees_people:
        return "no fresh camera tracks, so a person nearby would not be seen"
    for p in f.people:
        spots = ((p["x"], p["y"]), (p["x2"], p["y2"]))
        if (p["valid"] or p["age_s"] <= UNSURE_S) and min(math.dist(f.pose[:2], q) for q in spots) < PERSON_M:
            return f"a {p['kind']} is within {PERSON_M:g} m"
    for o in f.others:
        if math.dist(f.pose[:2], (o.x, o.y)) < ROBOT_M:
            return f"{o.name} is within {ROBOT_M:g} m"
    return ""


# ---- 지금 써도 되나. 되면 (빈 글, 길), 안 되면 (까닭, 빈 길) ----
def check(f) -> tuple[str, tuple]:
    if f.near is None:
        return UNKNOWN_NEAR, ()
    if len(views := getattr(f.near, "views", ())) > 1:  # 물을 때: 서 있는 동안 받은 지도마다 되어야 한다. 길은 가장 새 것의 것이다
        first = None
        for view in views:
            got = check(replace(f, near=view))
            if got[0]:
                return got
            first = first or got
        return first
    if f.lost:
        return "the robot's pose does not fit the map, relocalize first", ()
    if free(f.site, f.near):
        return "the robot is not in a tight spot (5 cm free all around)", ()
    kind = tight_against(f)
    if kind not in KINDS or (kind == KEEPOUT and against_shelf(f)):
        return f"the escape policy is not for a robot against a {SHELF if kind == KEEPOUT else kind}", ()
    why = company(f)
    if why:
        return why, ()
    points = way(f)
    return ("", points) if points else ("no free way of 0.5 m or more toward the goal inside the zones it holds", ())


# ---- 따라갈 길 (x, y) ----
def way(f) -> tuple:
    """다음 목표들(f.ahead) 가운데 길이 0.5 m 이상 나오는 첫 목표까지. 없으면 빈 튜플."""
    xs, ys, cost = _grid(f)
    start = _start(f, xs, ys, cost)
    if not start:
        return ()
    for goal in f.ahead:
        cells = _search(cost, start, _cell(goal, xs, ys))
        if not cells:
            continue
        points = [(float(xs[i]), float(ys[j])) for i, j in cells]
        # 로봇은 가장 가까운 점부터 따라간다: 거기서 자르고, 그 점까지 곧게 갈 수 있는지 다시 본다
        points = points[min(range(len(points)), key=lambda k: math.dist(points[k], f.pose[:2])):]
        if not open_line(f, points[0]):
            continue
        if sum(math.dist(a, b) for a, b in pairwise(points)) >= MIN_WAY_M:
            return tuple(points)
    return ()


def _grid(f):
    """칸 중심과 Nav2 식 비용. 금지 구역(나가는 틈은 뺀다)과 쥐지 않은 자리는 막힌 칸이다."""
    x0, y0, x1, y1 = f.site.bounds()
    xs, ys = _axes(f.site)
    cx, cy = np.meshgrid(xs, ys, indexing="ij")
    gap = np.minimum.reduce([cx - x0, x1 - cx, cy - y0, y1 - cy])
    for a, b, c, d in f.site.shelves:
        gap = np.minimum(gap, np.hypot(np.maximum(np.maximum(a - cx, cx - c), 0.0),
                                       np.maximum(np.maximum(b - cy, cy - d), 0.0)))
    for x, y in _seen(f.near):
        gap = np.minimum(gap, np.hypot(cx - x, cy - y) - f.near.cell_m)
    for x, y, r in f.scene.discs:
        gap = np.minimum(gap, np.hypot(cx - x, cy - y) - r)
    cost = np.where(gap <= INFLATION_M, 252.0 * np.exp(-SCALING * np.maximum(gap - INSCRIBED_M, 0.0)), 0.0)
    cost[gap <= INSCRIBED_M] = INSCRIBED
    shut = np.zeros_like(cost, dtype=bool)
    for a, b, c, d in keepout_rects(f.site):
        shut |= (cx > a) & (cx < c) & (cy > b) & (cy < d)
    for a, b, c, d in keepout_openings(f.site):
        shut &= ~((cx > a) & (cx < c) & (cy > b) & (cy < d))
    held = np.zeros_like(shut)
    for zone in f.held:
        for a, b, c, d in f.site.zones[zone].rects:
            held |= (cx >= a) & (cx <= c) & (cy >= b) & (cy <= d)
    cost[shut | ~held | (gap <= 0.0)] = CLOSED
    return xs, ys, cost


def _axes(site) -> tuple:
    x0, y0, x1, y1 = site.bounds()
    return np.arange(x0 + CELL_M / 2, x1, CELL_M), np.arange(y0 + CELL_M / 2, y1, CELL_M)


def _seen(near):
    """lidar에 보이는 칸의 중심(map 틀)."""
    x, y, yaw = near.pose
    c, s = math.cos(yaw), math.sin(yaw)
    return [(x + a * c - b * s, y + a * s + b * c) for a, b in near.cells]


def _cell(p, xs, ys) -> tuple:
    return (min(max(int((p[0] - xs[0]) / CELL_M + 0.5), 0), len(xs) - 1),
            min(max(int((p[1] - ys[0]) / CELL_M + 0.5), 0), len(ys) - 1))


def _start(f, xs, ys, cost) -> list:
    """로봇에서 0.30 m 안의 빈 칸을 가까운 것부터. 사이에 진열대나 보이는 것이 있으면 뺀다(건너편 칸)."""
    x, y = f.pose[:2]
    found = []
    for i, j in np.argwhere(cost < INSCRIBED):
        p = (float(xs[i]), float(ys[j]))
        gap = math.dist((x, y), p)
        if gap <= ATTACH_M:
            found.append((gap, (int(i), int(j)), p))
    seen = np.array(_seen(f.near)).reshape(-1, 2)
    return [cell for _, cell, p in sorted(found) if open_line(f, p, seen)]


def open_line(f, b, seen=None) -> bool:
    """로봇에서 길의 첫 칸까지 곧게 갈 수 있나: 진열대 · 보이는 것이 사이에 없고, 쥔 구역 안이고, 금지 구역에 새로 들지 않는다
    (금지 구역 안에서 시작했으면 나가는 것만 된다)."""
    site, a = f.site, f.pose[:2]
    seen = np.array(_seen(f.near)).reshape(-1, 2) if seen is None else seen
    if not inside_held(site, f.held, a, b):
        return False
    n = max(1, math.ceil(math.dist(a, b) / 0.01))
    line = np.array([(a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n) for k in range(n + 1)])
    shut = [in_keepout(site, *p) for p in line.tolist()]
    if any(late and not early for early, late in pairwise(shut)):
        return False
    for x0, y0, x1, y1 in site.shelves:
        if ((line[:, 0] > x0) & (line[:, 0] < x1) & (line[:, 1] > y0) & (line[:, 1] < y1)).any():
            return False
    return not len(seen) or float(np.hypot(line[:, None, 0] - seen[None, :, 0],
                                           line[:, None, 1] - seen[None, :, 1]).min()) > f.near.cell_m


def _search(cost, starts: list, goal: tuple) -> list:
    """목표에서 거꾸로 퍼져, 갈 수 있는 시작 칸 가운데 로봇에 가장 가까운 것부터의 칸 목록. 없으면 빈 목록."""
    if cost[goal] >= INSCRIBED:
        return []
    nx, ny = cost.shape
    best, after, heap = {goal: 0.0}, {goal: None}, [(0.0, goal)]
    while heap:
        d, (i, j) = heapq.heappop(heap)
        if d > best[(i, j)]:
            continue
        for di, dj in ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)):
            a, b = i + di, j + dj
            if not (0 <= a < nx and 0 <= b < ny) or cost[a, b] >= INSCRIBED:
                continue
            if di and dj and (cost[a, j] >= INSCRIBED or cost[i, b] >= INSCRIBED):
                continue  # 막힌 모서리를 자르지 않는다
            step = d + math.hypot(di, dj) * (50.0 + 0.4 * (cost[i, j] + cost[a, b]))
            if step < best.get((a, b), math.inf):
                best[(a, b)], after[(a, b)] = step, (i, j)
                heapq.heappush(heap, (step, (a, b)))
    start = next((s for s in starts if s in best), None)
    cells = []
    while start is not None:
        cells.append(start)
        start = after[start]
    return cells
