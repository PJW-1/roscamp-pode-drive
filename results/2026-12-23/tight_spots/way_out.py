"""막힌 자리에서 빠져나갈 길이 실제로 있는지 계산으로 본다(ROS · Gazebo 없음). way_out.py [자리 ...]  (README.md 2절 · 7절. 자리는 cases6.yaml)
움직임은 관제가 로봇에 보낼 수 있는 것(drive.py의 단계)이고, 두 가지로 따로 찾는다.
  참: 몸 다각형이 진열대 · 벽 · 상자와 CLEAR_M 넘게 떨어져 지나는가(처음부터 그보다 가까운 물체에는 처음 틈보다 1 mm 넘게 다가가지만 않으면 된다.
      12-24부터 물체마다 본다. 겉면의 점마다 보면 진열대와 나란히 물러나는 것까지 막혔다)
  관제: 로봇의 local costmap(1.25 cm 칸)으로 한 관제 검사(drive.check)도 통과하는가. 검사는 풀지 않는다.
        이 costmap에는 진열대 · 벽도 보인다(실물과 같게, README.md 8절). filtered=True면 3대 시뮬의 스캔 거르개가 지우는 점을 뺀다(9판까지의 시뮬)
나온 자리는 (1) 제자리에서 돌 수 있고 (2) 믿는 자리가 물체에서 계획기 출발 거리(OPEN_M) 넘게 떨어지고 (3) 거기서 Q2까지 몸이 지나는 길이 이어져야 한다.
고르는 규칙(fixed_moves.MOVES)과 에이전트의 보기는 쓰지 않는다: 여기 움직임은 고르게 나눈 격자다."""
import heapq
import math
import sys
from collections import deque
from dataclasses import replace
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
OLD = HERE.parents[1] / "2026-12-22"
sys.path[:0] = [str(OLD / "agent_pick"), str(OLD / "agent_gz"), str(HERE.parents[2] / "pc/fleet_core"), str(HERE.parents[2] / "sim/fleet_gz_sim")]
import faultlib as fl  # noqa: E402
import hand_check as hc  # noqa: E402
import yaml  # noqa: E402
from caselib import at_layout  # noqa: E402
from fleet_core.agent_recovery import drive, escape, known_map, pose_fit  # noqa: E402
from fleet_core.agent_recovery.local_map import LocalMap, NearView  # noqa: E402
from fleet_core.agent_recovery.view import (  # noqa: E402
    TURN_ROOM_M,
    FrozenGateway,
    inside_held,
    turn_room,
)
from fleet_core.fleet_map import load_fleet_map  # noqa: E402
from fleet_core.traffic.zone.clean_avoid import LethalMap  # noqa: E402
from fleet_gz_sim.fleet_setup import narrow_strips  # noqa: E402

CASES = yaml.safe_load((HERE / "cases6.yaml").read_text(encoding="utf-8"))["cases"]
CLEAR_M = 0.005
OPEN_M = 0.075  # 기록된 전역 비용 지도에서 진열대 6.6 cm 안은 출발 못 하는 칸(99)이었다(몸 반폭 5.6 + 덧댐 1). 칸 하나를 더한 것
BLOCKED_M = 0.066  # 이보다 가까운 진열대 곁은 출발 못 하는 칸이다(12-22 · 12-23 비교 판의 P4 자리 6.6 cm가 늘 99였다)
CELL = 0.01
RING_M = max(math.hypot(x, y) for x, y in fl.BODY)
BAND_M = 0.05  # 거르개가 벽 · 진열대에서 이만큼 안의 점을 지운다(gz.launch.py wall_band_m)


def moves():
    out = [drive.Leg(-1, m, math.radians(b)) for m in (0.03, 0.05, 0.07, 0.10, 0.13, 0.15) for b in range(-60, 61, 10)
           if abs(math.radians(b)) <= m / drive.BEND_R_M]
    out += [drive.Leg(1, m, math.radians(b)) for m in (0.10, 0.15, 0.20, 0.30) for b in range(-90, 91, 15)
            if abs(math.radians(b)) <= m / drive.BEND_R_M]
    out += [drive.Leg(1, m, 0.0, math.radians(t)) for m in (0.10, 0.20) for t in range(-180, 181, 20) if abs(t) >= 20]
    return out


MOVES = moves()


def solids(case, boxes):
    own = [fl.rect_at(o["at"][0], o["at"][1], *fl.BOX[:2], math.radians(o["at"][2])) for o in case.get("objects") or []]
    return [*fl.STATICS, *boxes.values(), *own], own


def edge_points(polys, step=0.004):
    pts = []
    for poly in polys:
        for a, b in zip(poly, [*poly[1:], poly[0]], strict=True):
            n = max(1, math.ceil(math.dist(a, b) / step))
            pts += [(a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n) for k in range(n)]
    return np.array(pts)


def dropped(site, pts):
    """스캔 거르개가 지우는 점(pode_scan_filter/wall_band.py): 좁은 띠 안에서 벽이나 진열대 BAND_M 안에 든 것. 자리는 로봇이 믿는 map 틀이다."""
    strips = np.array([[float(v) for v in part.split(",")] for part in narrow_strips(site, BAND_M, aisles=True).split(";")])
    x, y = pts[:, 0], pts[:, 1]
    inside = ((x[:, None] >= strips[:, 0]) & (x[:, None] <= strips[:, 2]) & (y[:, None] >= strips[:, 1]) & (y[:, None] <= strips[:, 3])).any(axis=1)
    x0, y0, x1, y1 = site.bounds()
    gap = np.minimum.reduce([abs(x - x0), abs(x1 - x), abs(y - y0), abs(y1 - y)])
    for a, b, c, d in site.shelves:
        gap = np.minimum(gap, np.hypot(np.maximum(np.maximum(a - x, x - c), 0), np.maximum(np.maximum(b - y, y - d), 0)))
    return inside & (gap <= BAND_M)


def frame(site, true, believed, polys, filtered=False):
    """관제가 보는 모습: 물체 · 진열대 · 벽이 모두 보이는 costmap(filtered면 거르개가 지우는 점을 뺀다). 다음 목표는 Q2이고, 탈출 RL을 물어볼 수 있게 둔다."""
    f = hc.frame(site, true, believed, [])
    pts, tf = edge_points(polys, 0.003), hc.odom_in_map(true, believed)
    if filtered:
        c, s = math.cos(tf[2]), math.sin(tf[2])
        pts = pts[~dropped(site, np.column_stack((tf[0] + c * pts[:, 0] - s * pts[:, 1], tf[1] + s * pts[:, 0] + c * pts[:, 1])))]
    ox, oy = true[0] - hc.SIDE * hc.RES / 2, true[1] - hc.SIDE * hc.RES / 2
    ij = np.floor((pts - (ox, oy)) / hc.RES).astype(int)
    ij = ij[((ij >= 0) & (ij < hc.SIDE)).all(axis=1)]
    lmap = LethalMap(hc.RES, ox, oy, hc.SIDE, hc.SIDE, frozenset((ij[:, 1] * hc.SIDE + ij[:, 0]).tolist()))
    return replace(f, near=NearView(LocalMap(lmap, tf), believed, site), rl_policy="store_arena_escape_E1", sees_people=True, ahead=(fl.NODES["Q2"][:2],))


class Truth:
    """참 자리의 물체 겉면 점과 몸 다각형 사이의 거리."""

    def __init__(self, polys):
        from fleet_core.agent_recovery.local_map import BODY, _signed_gap
        parts = [edge_points([poly]) for poly in polys]
        self.pts, self.body, self.gap_of = np.vstack(parts), BODY, _signed_gap
        self.starts = np.cumsum([0, *(len(q) for q in parts[:-1])])  # 물체마다 첫 점의 자리

    def gaps(self, pose):
        c, s = math.cos(pose[2]), math.sin(pose[2])
        d = self.pts - np.array(pose[:2])
        near = np.hypot(d[:, 0], d[:, 1]) < RING_M + 0.05
        out = np.full(len(d), 1.0)
        if near.any():
            q = d[near]
            out[near] = self.gap_of(np.column_stack((q[:, 0] * c + q[:, 1] * s, -q[:, 0] * s + q[:, 1] * c)), self.body)
        return out

    def ok(self, pose, leg):
        def by_object(at):
            return np.minimum.reduceat(self.gaps(at), self.starts)
        floor = np.minimum(by_object(pose) - 0.001, CLEAR_M)
        return all((by_object(drive.place(pose, q)) >= floor).all() for q in drive.shape(leg)[::2] + [drive.shape(leg)[-1]])

    def room(self, pose):
        d = self.pts - np.array(pose[:2])
        return float(np.hypot(d[:, 0], d[:, 1]).min())


def reach(polys):
    """Q2에서 원(반지름 OPEN_M)이 이어서 갈 수 있는 칸들."""
    pts = edge_points(polys, 0.008)
    nx, ny = round(1.98 / CELL), round(0.98 / CELL)
    xs, ys = (np.arange(nx) + 0.5) * CELL, (np.arange(ny) + 0.5) * CELL
    far = np.array([[np.hypot(pts[:, 0] - x, pts[:, 1] - y).min() for y in ys] for x in xs])
    free = far >= OPEN_M
    start = (int(fl.NODES["Q2"][0] / CELL), int(fl.NODES["Q2"][1] / CELL))
    seen, todo = {start}, deque([start])
    while todo:
        i, j = todo.popleft()
        for a, b in ((i + 1, j), (i - 1, j), (i, j + 1), (i, j - 1)):
            if 0 <= a < nx and 0 <= b < ny and free[a, b] and (a, b) not in seen and not fl.keepout_inside(xs[a], ys[b]):
                seen.add((a, b))
                todo.append((a, b))
    return seen


def search(case, site, boxes, checked, most=3, cap=6000, moves=MOVES, first=None):
    """(단계들, 끝 자세) 가운데 단계 수가 적고 짧은 것. 없으면 None. checked면 관제 검사도 통과한 것만.
    first를 주면 찾지 않고, 그 단계 하나를 지금 할 수 있는지만 본다(참 · 거짓)."""
    polys, _ = solids(case, boxes)
    x, y, deg = case["pose"]
    true = (x, y, math.radians(deg))
    off = [*(case.get("believed") or (0.0, 0.0)), 0.0][:3]
    f0 = frame(site, true, (x + off[0], y + off[1], true[2] + math.radians(off[2])), polys)
    truth = Truth(polys)
    if first is not None:
        return truth.ok(true, first) and not (checked and drive.check(f0, (first,), inside_held))
    told, open_cells = Truth(fl.STATICS), reach(polys)

    def out_there(pose, f):
        room = turn_room(site, f.near)
        return (room is not None and room >= TURN_ROOM_M and truth.room(pose) >= RING_M and told.room(f.pose) >= OPEN_M
                and (int(pose[0] / CELL), int(pose[1] / CELL)) in open_cells)
    heap, seen, n, tick = [(0, 0.0, 0, (), true, f0)], set(), 0, 0
    while heap and n < cap:
        k, far, _, legs, pose, f = heapq.heappop(heap)
        key = (round(pose[0] / 0.015), round(pose[1] / 0.015), round(math.degrees(pose[2]) / 12))
        if key in seen:
            continue
        seen.add(key)
        if legs and out_there(pose, f):
            return legs, pose, f
        if k == most:
            continue
        for leg in moves:
            if far + leg.m > drive.TOTAL_MAX_M:
                continue
            n += 1
            if not truth.ok(pose, leg) or (checked and drive.check(f, (leg,), inside_held)):
                continue
            rel = drive.road(leg)[-1]
            tick += 1
            heapq.heappush(heap, (k + 1, far + leg.m, tick, (*legs, leg), drive.place(pose, rel), drive.standing(f, drive.place(f.pose, rel))))
    return None


def straight_back(case, site, boxes):
    """곧은 후진이 참으로 어디까지 되는가(m), 10 cm 뒤에 나온 것인가."""
    polys, _ = solids(case, boxes)
    x, y, deg = case["pose"]
    pose, truth, far = (x, y, math.radians(deg)), Truth(polys), 0.0
    for k in range(1, 16):
        if not truth.ok(pose, drive.Leg(-1, k / 100)):
            break
        far = k / 100
    return far


def boxes_of(lay):
    data = hc.boxes_of.pick(lay)
    lx, ly = data["size_m"][:2]
    return {n: fl.rect_at(x, y, lx, ly, 0.0) for n, (x, y) in data["boxes"].items()}


def main():
    site = load_fleet_map("v7")
    for name in sys.argv[1:] or CASES:
        for lay in (1, 2, 3):
            boxes = boxes_of(lay)
            case = at_layout(CASES[name], boxes)
            polys, own = solids(case, boxes)
            x, y, deg = case["pose"]
            true = (x, y, math.radians(deg))
            body, solid = fl.body_at(*true), list(boxes.values())
            puts = fl.clear_of(body, {}, boxes=solid, static_m=0.001, box_m=0.005, fixed_m=None) and all(
                fl.clear_of(p, {"r": true}, boxes=solid, robot_m=0.05, static_m=0.0) for p in own)
            off = case.get("believed") or (0.0, 0.0)
            f = frame(site, true, (x + off[0], y + off[1], true[2]), polys)
            told, real = (min(known_map._to_rect(p, r) for r in site.shelves) for p in (f.pose, true))
            print(f"{name} 배치 {lay}: 넣을 수 {'있음' if puts else '없음'}, 진열대까지 몸 {100 * min(fl.gap(body, p) for p in fl.STATICS):.1f} · 중심 {100 * real:.1f} · "
                  f"믿는 중심 {100 * told:.1f} cm, 상자까지 {[round(100 * fl.gap(body, p), 1) for p in own]} cm, 위치가 지도와 맞는 정도 {pose_fit.fit(f.near, pose_fit.walls_of(site)):.2f}")
            print(f"    곧은 후진: 몸이 닿지 않고 {100 * straight_back(case, site, boxes):.0f} cm까지, 관제가 받는 cm {[d for d in range(3, 16) if FrozenGateway(f).back_up('pode1', d / 100).ok]}")
            for d in (0.0, 0.05, 0.10):
                at = drive.place(true, (-d, 0.0, 0.0))
                g = frame(site, at, drive.place(f.pose, (-d, 0.0, 0.0)), polys)
                print(f"    탈출 RL({100 * d:.0f} cm 물러난 자리): {escape.check(g)[0] or '허락'}") if d <= straight_back(case, site, boxes) else None
            for checked in (False, True):
                got = search(case, site, boxes, checked, most=4, cap=60000)
                say = "없음" if got is None else f"'{drive.write(got[0])}' -> ({got[1][0]:.2f}, {got[1][1]:.2f}, {math.degrees(got[1][2]):.0f}도)"
                print(f"    나가는 길({'관제 검사까지' if checked else '참 몸으로만'}): {say}")


if __name__ == "__main__":
    main()
