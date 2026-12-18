#!/usr/bin/env python3
"""band.py <판 폴더> <로봇>...: 그 로봇이 진열대 · 벽에 닿은(거리 0 이하) 자세마다 맞닿은 부분이 시뮬 스캔 거르개 띠
(fleet_setup.narrow_strips(v7, 0.05, aisles=True), 3대 판 기본) 안인지 본다(plan.md 4절 기준 2). 판 폴더에 band.json을 쓴다.
- 자세: 접촉 판정기(gz/judge.py distances)와 같이 기록된 자세와 그 사이 20 ms 자세 모두.
- 맞닿은 부분: 몸 다각형을 진열대 · 벽 사각형(TOUCH만큼 넓힘)으로 자른 다각형(Sutherland-Hodgman). 그 꼭짓점이 모두 띠 사각형
  하나 안이면 자른 다각형 전체가 그 사각형 안이다(볼록 사각형). 띠 두 개에 걸치면 띠 밖으로 친다(보수적).
(12-18 Codex: 처음 판은 꼭짓점 쌍 가운데 한 점, 둘째 판은 2 mm 표본과 20 ms 자세만 봤다)"""
import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE.parent / "gz"), str(HERE.parents[3] / "tools/nav_bench")]
import judge as jg  # noqa: E402
import metrics as mt  # noqa: E402
import movers as mv  # noqa: E402

TOUCH = 0.001


def clip(poly, rect, grow=TOUCH):
    """poly를 축 나란한 사각형 rect(grow만큼 넓힘)로 자른 다각형의 꼭짓점. 겹치지 않으면 []."""
    xs, ys = [p[0] for p in rect], [p[1] for p in rect]
    planes = ((0, min(xs) - grow, 1), (0, max(xs) + grow, -1), (1, min(ys) - grow, 1), (1, max(ys) + grow, -1))
    out = list(poly)
    for axis, edge, sign in planes:
        src, out = out, []
        for k, cur in enumerate(src):
            prev = src[k - 1]
            cin, pin = sign * (cur[axis] - edge) >= 0, sign * (prev[axis] - edge) >= 0
            if cin != pin:
                u = (edge - prev[axis]) / (cur[axis] - prev[axis])
                out.append((prev[0] + u * (cur[0] - prev[0]), prev[1] + u * (cur[1] - prev[1])))
            if cin:
                out.append(cur)
        if not out:
            return []
    return out


def inside_one(points, strips):
    """점이 모두 띠 사각형 (x0, y0, x1, y1) 하나 안인가."""
    return any(all(x0 <= x <= x1 and y0 <= y <= y1 for x, y in points) for x0, y0, x1, y1 in strips)


def poses(track):
    """기록된 자세 (t, x, y, yaw)와 그 사이 20 ms 자세(judge.dense, 시각 n * 0.02)를 시각 순으로."""
    return sorted(list(track) + [(n * 0.02, x, y, a) for n, x, y, a in jg.dense(track)])


def check(track, body, statics, strips):
    """닿은 자세 수, 그 가운데 맞닿은 부분이 띠 밖으로 나간 자세 수, 처음 · 끝 시각, 띠 밖 예 다섯."""
    hit, outside, first, last, examples = 0, 0, None, None, []
    for t, x, y, yaw in poses(track):
        poly = mv.to_world(body, x, y, yaw)
        for rect in statics:
            if mv.poly_dist(poly, rect) > 0.0:
                continue
            region = clip(poly, rect)
            hit += 1
            first = t if first is None else first
            last = t
            if not inside_one(region, strips):
                outside += 1
                if len(examples) < 5:
                    examples.append(dict(t=round(t, 2), robot_xy=[round(x, 3), round(y, 3)], region=[[round(c, 4) for c in p] for p in region]))
    return hit, outside, first, last, examples


def main():
    from fleet_core.fleet_map import load_fleet_map
    from fleet_gz_sim.fleet_setup import narrow_strips
    folder, robots = Path(sys.argv[1]), sys.argv[2:]
    strips = [tuple(map(float, s.split(","))) for s in narrow_strips(load_fleet_map("v7"), 0.05, aisles=True).split("; ")]
    truth, _ = jg.read_bag(folder)
    start = min(tr[0][0] for tr in truth.values() if tr)
    body, statics = mt.footprint(), mt.arena_rects()
    out = {}
    for robot in robots:
        hit, outside, first, last, examples = check(truth[robot], body, statics, strips)
        verdict = "no contact" if not hit else "all inside the band" if not outside else "some outside the band"
        out[robot] = dict(contact_poses=hit, poses_outside=outside, first_s=first and round(first - start, 2),
                          last_s=last and round(last - start, 2), verdict=verdict, outside_examples=examples, touch_m=TOUCH,
                          poses="recorded + 20 ms", region="body clipped by the rect grown by touch_m")
        print(f"{folder.name} {robot}: {hit} contact poses (recorded + 20 ms), {outside} with the contact region outside the band; "
              f"{out[robot]['first_s']} ~ {out[robot]['last_s']} s after the first truth sample: {verdict}")
    (folder / "band.json").write_text(json.dumps(out, indent=1))


if __name__ == "__main__":
    main()
