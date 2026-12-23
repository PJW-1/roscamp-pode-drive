"""막힌 자리에서 빠져나갈 길이 실제로 있는지 계산으로 본다(ROS · Gazebo 없음). way_out.py [자리 ...]  (README.md 2절)
움직임은 관제가 로봇에 보낼 수 있는 것(drive.py의 단계)이고, 두 가지로 따로 찾는다.
  참: 몸 다각형이 진열대 · 벽 · 상자와 CLEAR_M 넘게 떨어져 지나는가(처음부터 그보다 가까운 것은 더 다가가지만 않으면 된다)
  관제: 로봇의 local costmap(1.25 cm 칸)으로 한 관제 검사(drive.check)도 통과하는가. 검사는 풀지 않는다
나온 자리는 (1) 제자리에서 돌 수 있고 (2) 믿는 자리가 물체에서 계획기 출발 거리(OPEN_M) 넘게 떨어지고 (3) 거기서 Q2까지 몸이 지나는 길이 이어져야 한다.
고르는 규칙(fixed_moves.MOVES)과 에이전트의 보기는 쓰지 않는다: 여기 움직임은 고르게 나눈 격자다."""
import heapq
import math
import sys
from collections import deque
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
OLD = HERE.parents[1] / "2026-12-22"
sys.path[:0] = [str(OLD / "agent_pick"), str(OLD / "agent_gz"), str(HERE.parents[2] / "pc/fleet_core")]
import faultlib as fl  # noqa: E402
import hand_check as hc  # noqa: E402
import yaml  # noqa: E402
from caselib import at_layout  # noqa: E402
from fleet_core.agent_recovery import drive  # noqa: E402
from fleet_core.agent_recovery.view import TURN_ROOM_M, inside_held  # noqa: E402
from fleet_core.fleet_map import load_fleet_map  # noqa: E402

CASES = yaml.safe_load((HERE / "cases.yaml").read_text(encoding="utf-8"))["cases"]
CLEAR_M = 0.005
OPEN_M = 0.075  # 기록된 전역 비용 지도에서 진열대 6.6 cm 안은 출발 못 하는 칸(99)이었다(몸 반폭 5.6 + 덧댐 1). 칸 하나를 더한 것
BLOCKED_M = 0.066  # 이보다 가까운 진열대 곁은 출발 못 하는 칸이다(12-22 · 12-23 비교 판의 P4 자리 6.6 cm가 늘 99였다)
CELL = 0.01
RING_M = max(math.hypot(x, y) for x, y in fl.BODY)


def moves():
    out = [drive.Leg(-1, m, math.radians(b)) for m in (0.03, 0.05, 0.07, 0.10, 0.13, 0.15) for b in range(-60, 61, 10)
           if abs(math.radians(b)) <= m / drive.BEND_R_M]
    out += [drive.Leg(1, m, math.radians(b)) for m in (0.10, 0.15, 0.20, 0.30) for b in range(-90, 91, 15)
            if abs(math.radians(b)) <= m / drive.BEND_R_M]
    out += [drive.Leg(1, m, 0.0, math.radians(t)) for m in (0.10, 0.20) for t in range(-180, 181, 20) if abs(t) >= 20]
    return out


MOVES = moves()


def solids(case, boxes):
    own = [fl.rect_at(o["at"][0], o["at"][1], *(o.get("size") or fl.BOX[:2]), o["at"][2]) for o in case.get("objects") or []]
    return [*fl.STATICS, *boxes.values(), *own], own


def edge_points(polys, step=0.004):
    pts = []
    for poly in polys:
        for a, b in zip(poly, [*poly[1:], poly[0]], strict=True):
            n = max(1, math.ceil(math.dist(a, b) / step))
            pts += [(a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n) for k in range(n)]
    return np.array(pts)


class Truth:
    """참 자리의 물체 겉면 점과 몸 다각형 사이의 거리."""

    def __init__(self, polys):
        from fleet_core.agent_recovery.local_map import BODY, _signed_gap
        self.pts, self.body, self.gap_of = edge_points(polys), BODY, _signed_gap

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
        floor = np.minimum(self.gaps(pose) - 0.001, CLEAR_M)
        return all((self.gaps(drive.place(pose, q)) >= floor).all() for q in drive.shape(leg)[::2] + [drive.shape(leg)[-1]])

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
    f0 = hc.frame(site, true, (x + off[0], y + off[1], true[2] + math.radians(off[2])), polys)
    truth = Truth(polys)
    if first is not None:
        return truth.ok(true, first) and not (checked and drive.check(f0, (first,), inside_held))
    told, open_cells = Truth(fl.STATICS), reach(polys)

    def out_there(pose, f):
        room = f.near.turn_room()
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
            body = fl.body_at(x, y, math.radians(deg))
            near = sorted(round(100 * fl.gap(body, p), 1) for p in polys)[:4]
            puts = fl.clear_of(body, {}, boxes=list(boxes.values()), static_m=0.001, box_m=0.005, fixed_m=None) and all(
                fl.clear_of(p, {"r": (x, y, math.radians(deg))}, boxes=list(boxes.values()), robot_m=0.05, static_m=0.0) for p in own)
            off = case.get("believed") or (0.0, 0.0)
            start = min(math.dist((x + off[0], y + off[1]), p) for p in map(tuple, edge_points(fl.STATICS)))
            print(f"{name} 배치 {lay}: 넣을 수 {'있음' if puts else '없음'}, 가까운 것 {near} cm, 믿는 중심에서 진열대 {100 * start:.1f} cm, "
                  f"곧은 후진 {100 * straight_back(case, site, boxes):.0f} cm까지")
            for checked in (False, True):
                got = search(case, site, boxes, checked)
                say = "없음" if got is None else f"'{drive.write(got[0])}' -> ({got[1][0]:.2f}, {got[1][1]:.2f}, {math.degrees(got[1][2]):.0f}도)"
                print(f"    {'관제 검사까지' if checked else '참 몸으로만  '}: {say}")


if __name__ == "__main__":
    main()
