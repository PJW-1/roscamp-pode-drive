"""막는 상자 장면을 판 전에 계산으로 본다: 막힌 자리에서 관제가 받아 줄 행동과, 그 뒤 Q2까지 갈 길이 있는가. ROS와 Isaac 없이 돈다.

    python scene_check.py <feat/agent-recovery의 pc/fleet_core 폴더> <상자 x,y,크기 x,크기 y>...

관제의 검사(view.py, local_map.py)를 그대로 부른다. local costmap은 오차 없는 라이다 점으로 만든다. Q2 뒤의 길은 상자와 상관없다.
"""

import heapq
import logging
import math
import sys
from types import SimpleNamespace

import arena_map
import bridge_math as bm
import fleet_check as fc

SPARE = 0.010  # m, 지나가는 동안 몸이 상자와 벽에서 떨어져야 할 거리
TURN_RADIUS = 0.0846  # m, 회전 중심에서 가장 먼 몸 모서리
RES, CELLS = 0.0125, 160  # local costmap
Q2 = (1.66, 0.15)
# 칸에서 나와 선 자세와, 오른쪽으로 돌다 충돌 검사에 걸릴 자세(x, y, 방향 도). 관제가 아는 자리의 치우침은 계산 로봇 판에서 본 값
POSES = [(0.64, 0.188, 90), (0.64, 0.188, 66), (0.64, 0.194, 90), (0.64, 0.194, 74), (0.64, 0.199, 90)]
OFFSETS = ((0.0, 0.0), (-0.004, -0.011))
SHAPE = fc.footprint()


def clear(pose, solid) -> float:
    return min(fc.gap(fc.body(SHAPE, pose), [(b[0], b[1]), (b[2], b[1]), (b[2], b[3]), (b[0], b[3])]) for b in solid.values())


def way(x, y, solid):
    """몸을 원으로 보고(어느 쪽으로든 돌 수 있게) SPARE를 남기며 Q2까지 가는 1 cm 격자 길의 길이. 없으면 None."""
    def fits(n):
        return all(math.hypot(max(b[0] - n[0] / 100, 0, n[0] / 100 - b[2]), max(b[1] - n[1] / 100, 0, n[1] / 100 - b[3]))
                   >= TURN_RADIUS + SPARE for b in solid.values())

    start, goal = ((round(px * 100), round(py * 100)) for px, py in ((x, y), Q2))
    best, queue = {start: 0.0}, [(0.0, start)] if fits(start) else []
    while queue:
        d, n = heapq.heappop(queue)
        if n == goal:
            return round(d / 100, 2)
        for dx, dy in ((i, j) for i in (-1, 0, 1) for j in (-1, 0, 1) if i or j):
            m, e = (n[0] + dx, n[1] + dy), d + math.hypot(dx, dy)
            if e < best.get(m, math.inf) and fits(m):
                best[m] = e
                heapq.heappush(queue, (e, m))
    return None


def main() -> int:
    sys.path.insert(0, sys.argv[1])
    logging.disable(logging.WARNING)
    from fleet_core.agent_recovery import view
    from fleet_core.agent_recovery.geometry import Scene
    from fleet_core.agent_recovery.local_map import LocalMap, NearView
    from fleet_core.fleet_map import load_fleet_map
    from fleet_core.fleet_map.fleet_map import BODY_RADIUS_M

    site, scene = load_fleet_map("v7"), {f"box{i}": arena_map.box(t) for i, t in enumerate(sys.argv[2:])}
    solid = {**arena_map.boxes("v7"), **scene}
    bm.BOXES = tuple(((b[0] + b[2]) / 2, (b[1] + b[3]) / 2, b[2] - b[0], b[3] - b[1], b[4])
                     for name, b in solid.items() if not name.startswith("wall"))
    solvable = True
    for x, y, deg in POSES:
        for ex, ey in OFFSETS:
            true, known = (x, y, math.radians(deg)), (x + ex, y + ey, math.radians(deg))
            lidar, (ox, oy) = bm.lidar_pose(true), (math.floor((v - 1) / RES) * RES for v in (x, y))
            hits = ((a, bm.expected_hit(*lidar[:2], lidar[2] + a)[0]) for a in bm.ray_angles())
            cells = {int((lidar[1] + d * math.sin(lidar[2] + a) - oy) / RES) * CELLS
                     + int((lidar[0] + d * math.cos(lidar[2] + a) - ox) / RES)
                     for a, d in hits if abs(d * math.cos(lidar[2] + a)) < 0.9 and abs(d * math.sin(lidar[2] + a)) < 0.9}
            lmap = SimpleNamespace(ox=ox, oy=oy, width=CELLS, height=CELLS, res=RES, cells=sorted(cells), at=0.0)
            frame = view.Frame("pode1", "transport", known, "HALL", ("HALL",), site, Scene(site, BODY_RADIUS_M, []), (),
                               "blocked", near=NearView(LocalMap(lmap, (ex, ey, 0.0)), known))
            good = []
            for cm in range(3, 16):
                path = [(x - k / 200 * math.cos(true[2]), y - k / 200 * math.sin(true[2]), true[2]) for k in range(2 * cm + 1)]
                if (view._check_back(frame, cm / 100) is None and min(clear(p, solid) for p in path) >= SPARE
                        and way(*path[-1][:2], solid)):
                    good.append(cm)
            solvable &= bool(good)
            print(f"({x}, {y}, {deg}) known off {ex * 1000:.0f},{ey * 1000:.0f} mm: gap {clear(true, solid) * 1000:.1f} mm, "
                  f"back_up that frees it {good} cm, free_points {len(view.snapshot(frame)['free_points'])}")
    print("solvable from every pose" if solvable else "NOT solvable from some pose")
    return 0 if solvable else 1


if __name__ == "__main__":
    sys.exit(main())
