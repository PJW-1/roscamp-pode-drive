#!/usr/bin/env python3
"""실물 비용 지도에서 진열대 · 벽이 지도보다 얼마나 밖에 찍히는지 재고, 물체로 세는 규칙 후보를 비교한다.

    python3 results/2026-12-17/clean_avoid_fix2/measure_offset.py > results/2026-12-17/clean_avoid_fix2/measure_offset.txt

재료는 replay_gaps.py와 같은 실물 판 13개다. 줄 다리를 달리는 동안 앞 0.40 m의 몸에 걸린 치명 칸만 모은다(다른 로봇 30 cm 안은 뺀다).
"""
import json
import math
from collections import defaultdict

from replay_gaps import RUNS, load_params, record
from fleet_core.fleet_map import load_fleet_map
from fleet_core.fleet_map.geometry import point_rect_distance
from fleet_core.traffic.zone.clean_avoid import LethalMap, length, project, walk
from fleet_core.traffic.zone.cleaning import CleanPlan

P, PLAN = load_params(), CleanPlan(load_fleet_map("v7"))
X0, Y0, X1, Y1 = PLAN.grid.box
A, *CENTRE = PLAN.solids[:3]
KEEPOUTS = [r for r in PLAN.known if r not in PLAN.solids]


def side(r, c):
    """사각형을 네 쪽으로 넓혀 점 c에 닿는 크기(관제의 CleanPlan.beyond_scan과 같은 셈)."""
    return max(r[0] - c[0], c[0] - r[2], r[1] - c[1], c[1] - r[3], 0.0)


def faces(c):
    """(거리, 이름, 넓힌 크기)를 가까운 순으로. 이름: A 북 진열대, west 가운데 진열대 서쪽 끝, shelf 그 밖의 진열대, keepout, wall."""
    out = [(point_rect_distance(r, *c), "keepout", side(r, c)) for r in KEEPOUTS]
    for r in PLAN.solids:
        out.append((point_rect_distance(r, *c), "A" if r == A else "west" if r in CENTRE and c[0] < r[0] else "shelf", side(r, c)))
    wall = min(c[0] - X0, X1 - c[0], c[1] - Y0, Y1 - c[1])
    return sorted([*out, (wall, "wall", wall)])


def cells():
    """[(판, 다리 번호, 칸 중심, 빈칸인가, faces, 이어 찍힌 장 수)]와 줄 다리 수."""
    rows, legs, memo = [], 0, {}
    for tag in RUNS:
        lmap = leg = None
        pos, age = {}, {}
        for text in record(tag).open():
            try:
                r = json.loads(text)
            except ValueError:
                continue
            kind, a = r.get("in"), r.get("args")
            if kind == "on_costmap":
                m = LethalMap.from_runs(*a[1:7], r["t"])
                old = age if lmap and r["t"] - lmap[1].at <= P.clean_avoid_map_age_s else {}
                lmap, age = (a[0], m), {k: old.get(k, 0) + 1 for k in m.cells}
            elif r.get("out") == "MoveCmd" and str(r.get("target_id", "")).startswith("clean_"):
                leg = None
                if r["target_id"].startswith("clean_line_"):
                    legs += 1
                    leg = r["robot"], r["goal_id"], [q[:2] for q in r["path"]], legs
            elif leg and (r.get("out") == "CancelCmd" and r.get("robot") == leg[0]
                          or kind == "on_move_result" and tuple(a[:2]) == leg[:2]):
                leg = None
            elif kind == "on_robot_state":
                pos[a[0]] = a[1:3]
                if not leg or a[0] != leg[0] or not lmap or lmap[0] != a[0] or r["t"] - lmap[1].at > P.clean_avoid_map_age_s:
                    continue
                m, pts = lmap[1], leg[2]
                here = project(pts, a[1:3])
                others = [q for n, q in pos.items() if n != a[0]]
                seen = {c for _, q in walk(pts, here, min(here + P.clean_avoid_look_m, length(pts)), PLAN.grid.res)
                        for c in m.near(q, P.footprint_radius_m) if all(math.dist(c, o) > P.near_m for o in others)}
                for c in seen:
                    if c not in memo:
                        cell = PLAN.grid.cell(c)
                        memo[c] = cell and (bool(PLAN.free[cell[1], cell[0]]), faces(c))
                    if memo[c]:
                        idx = round((c[1] - m.oy) / m.res - 0.5) * m.width + round((c[0] - m.ox) / m.res - 0.5)
                        rows.append((tag, leg[3], c, *memo[c], age[idx]))
    return rows, legs


def is_object(c):
    """사람이 놓은 물체가 있던 자리(1216 판의 가운데 진열대 북쪽 · 남쪽 벽)와 좁힌 남쪽 벽. 어긋남을 재는 표에서만 뺀다."""
    return c[1] < 0.17 and 0.95 < c[0] < 1.55 or 0.83 < c[0] < 1.02 and 0.404 < c[1] < 0.60


def blocked(rows, rule):
    return {r[1]: r for r in reversed(rows) if rule(r)}


def rule(shelf, west, wall, keepout, maps):
    pad = {"A": shelf, "shelf": shelf, "west": west, "wall": wall, "keepout": keepout}
    return lambda r: r[3] or r[4][0][0] > 0.07 or r[5] >= maps and all(g > pad[k] for _, k, g in r[4])


def main():
    rows, legs = cells()
    count = {n: defaultdict(set) for n in (1, 5)}
    for tag, leg, c, _, near, age in rows:
        # 북 진열대 남쪽 면은 금지 구역이 2 cm 앞까지 덮으므로 면에서 바로 잰다
        gap, name = (A[1] - c[1], "A") if A[0] <= c[0] <= A[2] and 0.64 < c[1] < A[1] else near[0][:2]
        if tag == "1214_s8_run1" or is_object(c) or name == "keepout":
            continue
        for n, q in count.items():
            if age >= n:
                q[name, int(gap * 100 + 1e-6)].add(leg)
    print(f"줄 다리 {legs}개. 몸에 걸린 칸이 지도의 면에서 떨어진 거리별 다리 수(물체를 놓은 자리와 1214_s8_run1은 뺌)")
    for name in ("A", "west", "shelf", "wall"):
        for n, q in count.items():
            print(f"  {name:6} {n}장 이상 이어짐: " + " ".join(f"{b}~{b + 1}cm {len(q[name, b])}" for b in range(1, 7)))
    base = blocked(rows, lambda r: r[3] or r[4][0][0] > 0.07)
    print(f"\n막힘으로 보는 줄 다리: 지금 규칙(모두 7 cm) {len(base)}")
    print("규칙(진열대 · 서쪽 끝 · 벽 · 금지 구역 cm, 장 수) → 새로 막힘으로 보는 다리")
    for v in ((.04, .04, .04, .04, 1), (.04, .05, .04, .015, 1), (.04, .05, .04, .015, 3), (.04, .05, .04, .015, 5),
              (.04, .05, .04, .015, 6), (.03, .05, .04, .015, 5), (.03, .05, .03, .015, 10)):
        got = blocked(rows, rule(*v))
        print(f"  {' · '.join(f'{x * 100:g}' for x in v[:4])}, {v[4]}장: +{len(got.keys() - base.keys())}")


if __name__ == "__main__":
    main()
