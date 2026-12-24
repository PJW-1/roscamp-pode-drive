# ---- 지도에 있는 것(진열대 · 경기장 벽)과 몸 다각형 사이의 틈 ----
# 로봇의 local costmap에는 바로 곁의 진열대가 없을 수 있다: 3대 시뮬의 스캔 거르개(pode_scan_filter)는 가운데 통로와 진열대
# 끝에서 벽 · 진열대 5 cm 안의 점을 지우고, lidar는 몸에서 3 cm 안을 멀게 읽는다. 그래서 진열대 1.3 cm 옆에서 도는 것이 검사를
# 통과해 닿았다(12-24, results/2026-12-23/agent_gz_now 4.2절). 관제가 아는 진열대 · 벽은 지도와 보고 자세로 따로 본다.
# 몸은 원이 아니라 Nav2 발자국 다각형이다: 제자리에서 돌면 중심은 그대로여도 모서리가 다가간다. 순수 함수다
from __future__ import annotations

import math

from .local_map import BODY, BODY_REACH_M

_BODY = [(float(x), float(y)) for x, y in BODY]  # 볼록하고 반시계 방향
SHELF, WALL = "shelf", "wall"


def gap(site, pose) -> float:
    """몸에서 가장 가까운 진열대나 벽까지. 겹치면 음수(겹친 깊이)."""
    return nearest(site, pose)[0]


def nearest(site, pose) -> tuple[float, str]:
    x0, y0, x1, y1 = site.bounds()
    wall = min(min(x - x0, x1 - x, y - y0, y1 - y) for x, y in _body(pose))
    shelf = shelf_gap(site, pose)
    return (wall, WALL) if wall <= shelf else (shelf, SHELF)


def shelf_gap(site, pose) -> float:
    """몸에서 가장 가까운 진열대까지. 겹치면 음수."""
    body = _body(pose)
    return min((_apart(body, r) for r in site.shelves), default=math.inf)


def turn_room(site, xy) -> float:
    """제자리에서 한 바퀴 돌 때 가장 먼 모서리와 진열대 · 벽 사이에 남는 거리(음수면 닿는다)."""
    x0, y0, x1, y1 = site.bounds()
    room = min(xy[0] - x0, x1 - xy[0], xy[1] - y0, y1 - xy[1])
    return min([room, *(_to_rect(xy, r) for r in site.shelves)]) - BODY_REACH_M


def comes_closer(site, pose, poses, keep_m: float, nearer_m: float) -> bool:
    """pose에서 떠나 poses를 지나는 동안 진열대 · 벽과 keep_m을 못 남기는 자리가 있나. 이미 그보다 가까이 선 것에는(틀린 자리를
    믿어 겹쳐 보여도) nearer_m 넘게 더 다가가지만 않으면 된다."""
    def held(measure) -> bool:
        floor = min(measure(_body(pose)) - nearer_m, keep_m)
        return all(measure(b) >= floor for b in bodies)
    bodies = [_body(q) for q in poses]
    x0, y0, x1, y1 = site.bounds()
    sides = (lambda b: min(x for x, _ in b) - x0, lambda b: x1 - max(x for x, _ in b),
             lambda b: min(y for _, y in b) - y0, lambda b: y1 - max(y for _, y in b))
    near = [r for r in site.shelves if min(_to_rect(q, r) for q in (pose, *poses)) < BODY_REACH_M + keep_m]
    return not (all(held(side) for side in sides) and all(held(lambda b, r=r: _apart(b, r)) for r in near))


def _body(pose) -> list:
    x, y, c, s = pose[0], pose[1], math.cos(pose[2]), math.sin(pose[2])
    return [(x + a * c - b * s, y + a * s + b * c) for a, b in _BODY]


def _to_rect(p, r) -> float:
    return math.hypot(max(r[0] - p[0], 0.0, p[0] - r[2]), max(r[1] - p[1], 0.0, p[1] - r[3]))


def _apart(body, r) -> float:
    """볼록한 몸과 네모 사이의 거리. 겹치면 -(떼어 놓는 데 드는 가장 짧은 거리)."""
    corners = ((r[0], r[1]), (r[2], r[1]), (r[2], r[3]), (r[0], r[3]))
    deep = max(r[0] - max(x for x, _ in body), min(x for x, _ in body) - r[2],
               r[1] - max(y for _, y in body), min(y for _, y in body) - r[3])
    short = min(_to_rect(p, r) for p in body)
    for (ax, ay), (bx, by) in zip(body, [*body[1:], body[0]], strict=True):
        ex, ey = bx - ax, by - ay
        size = math.hypot(ex, ey)
        deep = max(deep, min((x - ax) * ey - (y - ay) * ex for x, y in corners) / size)  # 이 변의 바깥쪽이 +
        for x, y in corners:
            t = min(1.0, max(0.0, ((x - ax) * ex + (y - ay) * ey) / size ** 2))
            short = min(short, math.hypot(x - ax - t * ex, y - ay - t * ey))
    return deep if deep <= 0.0 else short

