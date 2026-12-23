#!/usr/bin/env python3
"""줄 14개 × 도크 4개: 청소 로봇이 줄을 달리고 운반 로봇이 앞 자리에서 도크로 들어갈 때, 관제가 선 자리와 가장 가까운 중심 거리.

기하 계산이다(속도 0.15 m/s 고정, 달리다 서라고 하면 0.6 s 더 감, 줄 시작에서 막으면 움직이지 않음, 위치 오차 없음).
운반 로봇은 도킹을 시작하기 전에는 앞 자리에 서 있다. 인자 off를 주면 clean_close_skip_dock을 끈다. 실물 설정의 관제 검사(_clean_meeting)를 그대로 부른다.

    PYTHONPATH=pc/fleet_core:sim/fake_robots python3 results/2026-12-23/clean_close_dock/late_stop.py
"""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "pc/fleet_core/test"))
import test_zone_clean_close_dock as T  # noqa: E402
from fleet_core.traffic.mission import DOCK  # noqa: E402
from fleet_core.traffic.zone.robots import Goal  # noqa: E402

SPEED, LATE, TOUCH = 0.15, 0.6, 0.17


def world():
    return T.World({"pode1": "P-2", T.CLEANER_NAME: "P-1"}, T._real("off" not in sys.argv))


def along(a, b, d):
    r = min(1.0, max(0.0, d / math.dist(a, b)))
    return a[0] + (b[0] - a[0]) * r, a[1] + (b[1] - a[1]) * r


site = world().t.site
docks = {n: (site.node_pose(f.node)[:2], site.node_pose(n)[:2]) for n, f in site.fronts.items() if n != "P-1"}
rows, overlapped = [], 0
for k in range(14):
    w = world()
    _, a, b, _ = w.to_line(k)
    t, job, c, m = w.t, w.job, w.t._robots[T.CLEANER_NAME], w.t._robots["pode1"]
    for dock, (front, end) in docks.items():
        if min(math.dist(a, front), math.dist(a, end)) < TOUCH:
            overlapped += 1  # 줄 시작이 도크 자리와 겹친다: 보내기 전에 막는 자리라 여기서는 못 본다
            continue
        for lead in [x * 0.3 for x in range(-8, 9)]:  # 도킹이 줄보다 lead초 늦게 시작한다
            stop, at, low = None, None, 9.0
            for i in range(int((math.dist(a, b) + math.dist(front, end)) / SPEED / 0.1) + 30):
                now = i * 0.1
                p = along(a, b, SPEED * (now if stop is None else min(now, stop + LATE) if stop > 0 else 0.0))
                q = along(front, end, SPEED * (now - lead))
                low = min(low, math.dist(p, q))
                if stop is None and math.dist(p, b) > 1e-6:
                    w.pos[T.CLEANER_NAME], w.pos["pode1"] = p, q
                    w.now += 0.2
                    w.report()
                    w.report("pode1")
                    docking = now >= lead
                    m.goal, m.docking_to = (Goal(DOCK, 999), dock) if docking else (None, "")
                    m.route, m.phase, m.dest = None, "TO_WORK", ""
                    if t._clean_meeting(c, job)[0] is m:
                        stop, at = now, math.dist(p, q)
            rows.append((low, k, dock, at))
print(f"{len(rows)}장면(줄 시작이 도크와 겹쳐 뺀 줄 · 도크 {overlapped}쌍). 중심 {TOUCH} m에서 몸이 닿는다")
print(f"닿은 장면 {sum(r[0] < TOUCH for r in rows)}, 선 장면 {sum(r[3] is not None for r in rows)}, 가장 가까운 거리 {min(r[0] for r in rows):.3f} m")
for k, dock in sorted({(r[1], r[2]) for r in rows if r[0] < 0.25}):
    mine = [r for r in rows if r[1:3] == (k, dock)]
    print(f"  줄 {k} · {dock}: 가장 가까이 {min(r[0] for r in mine):.3f} m, 선 장면 {sum(r[3] is not None for r in mine)}/{len(mine)}")
