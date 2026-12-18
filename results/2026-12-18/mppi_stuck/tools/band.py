#!/usr/bin/env python3
"""band.py <판 폴더> <로봇>...: 그 로봇이 진열대 · 벽에 닿은(거리 0 이하) 자세마다 맞닿은 부분이 시뮬 스캔 거르개 띠
(fleet_setup.narrow_strips(v7, 0.05, aisles=True), 3대 판 기본) 안인지 본다(plan.md 4절 기준 2). 판 폴더에 band.json을 쓴다.
맞닿은 부분: 몸 다각형의 변과 진열대 · 벽 사각형의 변을 STEP 간격으로 짚어, 상대 도형 안이거나 TOUCH 안인 점 모두.
그 점이 모두 띠 사각형 안일 때만 "띠 안"이다(12-18 Codex: 처음 판은 꼭짓점끼리 가장 가까운 쌍의 가운데 한 점만 봤다)."""
import json
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE.parent / "gz"), str(HERE.parents[3] / "tools/nav_bench")]
import judge as jg  # noqa: E402
import metrics as mt  # noqa: E402
import movers as mv  # noqa: E402
from fleet_core.fleet_map import load_fleet_map  # noqa: E402
from fleet_gz_sim.fleet_setup import narrow_strips  # noqa: E402

STEP, TOUCH = 0.002, 0.001


def edge_points(poly):
    """다각형 변 위의 점을 STEP 간격으로(꼭짓점 포함)."""
    out = []
    for a, b in zip(poly, poly[1:] + poly[:1], strict=True):
        n = max(1, math.ceil(math.dist(a, b) / STEP))
        out += [(a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n) for k in range(n)]
    return out


def near(p, poly):
    """p가 poly 안이거나 변에서 TOUCH 안."""
    return mv._inside(p, poly) or min(mv._seg_dist(p, a, b) for a, b in zip(poly, poly[1:] + poly[:1], strict=True)) <= TOUCH


def contact_points(body, rect):
    return [p for p in edge_points(body) if near(p, rect)] + [q for q in edge_points(rect) if near(q, body)]


def main():
    folder, robots = Path(sys.argv[1]), sys.argv[2:]
    strips = [tuple(map(float, s.split(","))) for s in narrow_strips(load_fleet_map("v7"), 0.05, aisles=True).split("; ")]

    def in_band(p):
        return any(x0 <= p[0] <= x1 and y0 <= p[1] <= y1 for x0, y0, x1, y1 in strips)

    truth, _ = jg.read_bag(folder)
    body, statics = mt.footprint(), mt.arena_rects()
    out = {}
    for robot in robots:
        poses = outside = 0
        first = last = None
        worst = []
        for n, x, y, yaw in jg.dense(truth[robot]):
            poly = mv.to_world(body, x, y, yaw)
            for rect in statics:
                if mv.poly_dist(poly, rect) > 0.0:
                    continue
                pts = contact_points(poly, rect)
                bad = [p for p in pts if not in_band(p)]
                poses += 1
                outside += bool(bad)
                t = n * 0.02
                first = t if first is None else first
                last = t
                if bad and len(worst) < 5:
                    worst.append(dict(t=round(t, 2), robot_xy=[round(x, 3), round(y, 3)], outside=[[round(c, 3) for c in p] for p in bad[:3]]))
        verdict = "no contact" if not poses else "all inside the band" if not outside else "some outside the band"
        out[robot] = dict(contact_poses=poses, poses_outside=outside, first_t=first and round(first, 2), last_t=last and round(last, 2),
                          verdict=verdict, outside_examples=worst, step_m=STEP, touch_m=TOUCH)
        print(f"{folder.name} {robot}: {poses} contact poses (20 ms), {outside} with a contact point outside the band; "
              f"t {out[robot]['first_t']} ~ {out[robot]['last_t']} s: {verdict}")
    (folder / "band.json").write_text(json.dumps(out, indent=1))


if __name__ == "__main__":
    main()
