"""지그재그 자리(Z)에서 관제가 무엇을 보았을지 다시 계산한다(ROS · Gazebo 없음). zig_replay.py  (README.md 7.5절)
나오는 것: 탈출 RL 허락 여부(라이다 잡음 3 mm를 60번 섞은 셈도), 위치 의심(pose_doubt), 지도와 맞는 정도, AI에 준 여유와 움직임 보기.
판정에는 쓰지 않는다. 9판을 본 뒤에 까닭을 찾으려고 만들었다."""
import json
import math
from collections import Counter

import numpy as np
import way_out as w
from fleet_core.agent_recovery import view

NOISE_M, TIMES = 0.003, 60


def main():
    site, rng = w.load_fleet_map("v7"), np.random.default_rng(0)
    walls, edges, dropped = w.pose_fit.walls_of(site), w.edge_points, w.dropped
    for lay in (1, 2, 3):
        boxes = w.boxes_of(lay)
        case = w.at_layout(w.CASES["Z"], boxes)
        polys, _ = w.solids(case, boxes)
        x, y, deg = case["pose"]
        true, off = (x, y, math.radians(deg)), case["believed"]
        told = (x + off[0], y + off[1], true[2])
        for back in (0.0, 0.10):
            at, known = (w.drive.place(p, (-back, 0.0, 0.0)) for p in (true, told))
            f = w.frame(site, at, known, polys)
            s = view.snapshot(f)
            print(f"배치 {lay}, {100 * back:.0f} cm 물러난 자리: 탈출 RL {w.escape.check(f)[0] or '허락'}, 위치 의심 {s['pose_doubt']}, 맞는 정도 {w.pose_fit.fit(f.near, walls):.2f}")
            print("    clearance_m", s["clearance_m"], "around_m", s["around_m"])
            print("    moves", json.dumps([(m["steps"], m["can_turn_after"]) for m in s["moves"]]))
            w.edge_points = lambda p, step=0.004: (q := edges(p, step)) + rng.normal(0.0, NOISE_M, q.shape)
            got = Counter(w.escape.check(w.frame(site, at, known, polys))[0] or "허락" for _ in range(TIMES))
            w.edge_points = edges
            print(f"    잡음 {1000 * NOISE_M:.0f} mm {TIMES}번:", dict(got))
        w.dropped = lambda _site, pts: np.zeros(len(pts), bool)
        f = w.frame(site, true, told, polys)
        print(f"    거르개가 없으면: 맞는 정도 {w.pose_fit.fit(f.near, walls):.2f}, around_m 왼쪽 {f.near.around()['left']}")
        w.dropped = dropped
        print(f"    믿는 자리가 참과 같아도 위치 의심: {view.pose_doubt(w.frame(site, true, true, polys))}")


if __name__ == "__main__":
    main()
