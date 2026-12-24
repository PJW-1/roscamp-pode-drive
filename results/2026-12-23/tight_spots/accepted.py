"""두 자리(cases6.yaml)에서 관제 검사가 움직임을 얼마나 자주 받는지, AI에 어떤 보기가 가는지(ROS · Gazebo 없음). accepted.py  (README.md 8절)
costmap 칸(1.25 cm)은 odom 틀에 맞춰져 있어, 같은 자리라도 odom이 지도에서 돈 각도에 따라 칸의 모습이 다르다. way_out.py는 각도 하나만 보므로
여기서는 배치 셋 × 무작위 각도 TURNS개에 라이다 잡음 3 mm를 섞어 센다. 거르개는 없다. 판정에는 쓰지 않는다."""
import math
import random
from collections import Counter

import numpy as np
import way_out as w
from fleet_core.agent_recovery import drive
from fleet_core.agent_recovery.view import FrozenGateway, can_turn, pose_doubt, snapshot

TURNS, NOISE_M = 20, 0.003
MOVES = {"Z": ("back 0.10", "back 0.13 left 10; back 0.10 left 20", "back 0.15; back 0.08; back 0.15 left 40"),
         "F": ("back 0.10", "forward 0.15 right 15", "forward 0.15")}


def frame(site, true, told, polys, rng, noise):
    """way_out.frame에서 odom 틀만 무작위로 돌리고 옮긴 것."""
    a, tx, ty = rng.uniform(-math.pi, math.pi), rng.uniform(-1, 1), rng.uniform(-1, 1)
    c, s = math.cos(a), math.sin(a)

    def turned(p):
        return tx + c * p[0] - s * p[1], ty + s * p[0] + c * p[1]
    f = w.frame(site, true, told, polys)
    pts = w.edge_points(polys, 0.003)
    pts = pts + noise.normal(0.0, NOISE_M, pts.shape)
    pts = np.column_stack((tx + c * pts[:, 0] - s * pts[:, 1], ty + s * pts[:, 0] + c * pts[:, 1]))
    at, side, res = (*turned(true), true[2] + a), w.hc.SIDE, w.hc.RES
    ox, oy = (math.floor((v - side * res / 2) / res) * res for v in at[:2])
    ij = np.floor((pts - (ox, oy)) / res).astype(int)
    ij = ij[((ij >= 0) & (ij < side)).all(axis=1)]
    lmap = w.LethalMap(res, ox, oy, side, side, frozenset((ij[:, 1] * side + ij[:, 0]).tolist()))
    th = told[2] - at[2]
    c, s = math.cos(th), math.sin(th)
    tf = (told[0] - (c * at[0] - s * at[1]), told[1] - (s * at[0] + c * at[1]), th)
    return w.replace(f, near=w.NearView(w.LocalMap(lmap, tf), told, site), rl_policy="")


def main():
    site, rng, noise = w.load_fleet_map("v7"), random.Random(5), np.random.default_rng(5)
    walls = w.pose_fit.walls_of(site)
    for name, back in (("Z", 0.0), ("Z", 0.10), ("F", 0.0)):  # Z의 0.10은 AI 칸이 먼저 물러난 뒤의 자리
        frames = []
        for lay in (1, 2, 3):
            boxes = w.boxes_of(lay)
            case = w.at_layout(w.CASES[name], boxes)
            polys, own = w.solids(case, boxes)
            x, y, deg = case["pose"]
            true = (x, y, math.radians(deg))
            told = (x + case["believed"][0], y + case["believed"][1], true[2])
            true, told = (drive.place(p, (-back, 0.0, 0.0)) for p in (true, told))
            frames += [frame(site, true, told, polys, rng, noise) for _ in range(TURNS)]
        print(f"== {name}{f', {100 * back:.0f} cm 물러난 자리' if back else ''}: 위치 의심 {sum(map(pose_doubt, frames))}/{len(frames)}, "
              f"지도와 맞는 정도 {min(w.pose_fit.fit(f.near, walls) for f in frames):.2f} ~ {max(w.pose_fit.fit(f.near, walls) for f in frames):.2f}")
        for text in MOVES[name]:
            legs, at, near = drive.parse(text), true, []
            for leg in legs:
                near.append(min(w.fl.gap(w.fl.body_at(*drive.place(at, q)), p) for p in own for q in drive.shape(leg)))
                at = drive.place(at, drive.road(leg)[-1])
            ok = [f for f in frames if FrozenGateway(f).drive("pode1", text).ok]
            ends = [drive.standing(f, _end(f.pose, legs)) for f in ok]
            print(f"   '{text}': 받음 {len(ok)}/{len(frames)}, 거기서 돌 자리가 남 {sum(bool(can_turn(e)) for e in ends)}, 참 몸이 상자에 가장 가까울 때 {[round(100 * v, 1) for v in near]} cm")
        seen, turns, none = Counter(), Counter(), 0
        for f in frames[::3]:
            moves = snapshot(f)["moves"]
            none += not any(m["can_turn_after"] for m in moves)
            for m in moves:
                seen[m["steps"]] += 1
                turns[m["steps"]] += m["can_turn_after"]
        print(f"   AI에 가는 보기({len(frames[::3])}장면, 돌 자리가 나는 보기가 없는 장면 {none}):", ", ".join(f"'{k}' {n}(돌 자리 {turns[k]})" for k, n in seen.most_common(8)) or "없음")


def _end(pose, legs):
    for leg in legs:
        pose = drive.place(pose, drive.road(leg)[-1])
    return pose


if __name__ == "__main__":
    main()
