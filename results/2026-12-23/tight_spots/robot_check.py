"""로봇 자신의 Nav2 충돌 검사가 두 자리에서 얼마나 거절하는가(ROS · Gazebo 없음). robot_check.py [점검 판 폴더 ...]  (README.md 8.5절)
검사는 footprintCostAtPose와 같은 뜻으로 흉내 낸다: 발자국 다각형의 변이 지나는 costmap 칸에 치명 칸이 있으면 충돌이고, 선 자리에서 이미 충돌이면
어느 쪽으로도 보내지 않는다. 에이전트의 곧은 후진(BackUp)과 전진(FollowPathGuarded)이 이 검사를 쓴다. 실물 키트도 같다. 스캔 거르개는 없다.
판 폴더를 주면 관제 기록의 로봇 지도로 고장마다 선 자리에서 걸리는지도 찍는다. 판정에는 쓰지 않는다."""
import json
import math
import random
import sys
from pathlib import Path

import accepted
import numpy as np
import way_out as w
from fleet_core.agent_recovery import drive
from fleet_core.coverage import FOOTPRINT

AWAY_MM = (0, 3, 6, 9, 12, 16, 20)  # 자리를 진열대에서 이만큼 더 뗀다
TURNS = 40


def hits(near) -> bool:
    m, at = near.local.lmap, (*near._at, near._yaw)
    pts = [drive.place(at, (*p, 0.0))[:2] for p in FOOTPRINT]
    ij = [(math.floor((x - m.ox) / m.res), math.floor((y - m.oy) / m.res)) for x, y in pts]
    for (a, b), (c, d) in zip(ij, ij[1:] + ij[:1], strict=True):
        n = max(abs(c - a), abs(d - b), 1)
        if any(round(b + (d - b) * k / n) * m.width + round(a + (c - a) * k / n) in m.cells for k in range(n + 1)):
            return True
    return False


def recorded(folder, site, after=2.4):
    """고장마다 넣은 뒤 after s의 (고장, 로봇, 둘레)."""
    put = [r for r in map(json.loads, (folder / "faults.jsonl").read_text(encoding="utf-8").splitlines()) if r["what"] == "injected"]
    maps, poses = {}, {}
    for line in (folder / "fleet_record.jsonl").open(encoding="utf-8"):
        if '"on_local_costmap"' in line or '"on_robot_state"' in line:
            r = json.loads(line)
            (maps if r["in"] == "on_local_costmap" else poses).setdefault(r["args"][0], []).append((r["t"], r["args"][1:]))
    for f in put:
        t, who = f["t"] + after, f["target"]
        _, (res, ox, oy, wide, high, runs, tf, *_) = [x for x in maps.get(who, []) if x[0] <= t][-1]
        pose = tuple([x for x in poses[who] if x[0] <= t][-1][1][:3])
        cells = frozenset(i for a, n in runs for i in range(a, a + n))
        yield f["fault"], who, w.NearView(w.LocalMap(w.LethalMap(res, ox, oy, wide, high, cells), tuple(tf)), pose, site)


def main():
    site = w.load_fleet_map("v7")
    for folder in map(Path, sys.argv[1:]):
        for fault, who, near in recorded(folder, site):
            print(folder.parent.name, folder.name, fault, who, "선 자리에서 걸림" if hits(near) else "걸리지 않음")
    rng, noise = random.Random(5), np.random.default_rng(5)
    for name in "ZF":
        for mm in AWAY_MM:
            got = []
            for lay in (1, 2, 3):
                boxes = w.boxes_of(lay)
                case = w.at_layout(w.CASES[name], boxes)
                polys, _ = w.solids(case, boxes)
                x, y, deg = case["pose"]
                true, told = (x, y - mm / 1000, math.radians(deg)), (x, y + case["believed"][1], math.radians(deg))
                got += [hits(accepted.frame(site, true, told, polys, rng, noise).near) for _ in range(TURNS)]
            print(f"{name}: 중심에서 진열대 {100 * (site.shelves[0][1] - case['pose'][1]) + mm / 10:.1f} cm(+{mm} mm), 선 자리에서 걸림 {sum(got)}/{len(got)}")


if __name__ == "__main__":
    main()
