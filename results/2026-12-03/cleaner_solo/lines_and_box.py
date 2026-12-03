"""실물 청소 혼자 판 준비: v7 줄 순서와 좌표, 판 2 상자 후보 자리를 헤드리스로 미리 돌린다.

    PYTHONPATH=pc/fleet_core:sim/fake_robots:$PYTHONPATH python3 results/2026-12-03/cleaner_solo/lines_and_box.py
"""
import math

from fake_robots.world.injections import Obstacle
from fake_robots.world.world import ZoneWorld

OV = {"clean_edge_every": 0, "clean_max_laps": 1}


def run(seed, injections=(), until=900.0):
    w = ZoneWorld(layout="v7", seed=seed, robots={"pode2": "P-1"}, overrides=OV,
                  cleaners=("pode2",), orders=[], injections=list(injections))
    while w.t < until:
        w.step()
        if any(e.code == "CLEAN_LAPS_END" for _, e in w.events):
            break
    return w


w = run(1)
codes = [(round(t, 1), e.code, e.detail) for t, e in w.events if e.code.startswith("CLEAN_LINE") or e.code in ("CLEAN_LAP_START", "CLEAN_LAP_DONE")]
print("== 장애물 없음 seed 1")
for c in codes:
    print(c)


def job_of(w):
    return w.manager.traffic._cleaners["pode2"]


w0 = ZoneWorld(layout="v7", seed=1, robots={"pode2": "P-1"}, overrides=OV, cleaners=("pode2",), orders=[])
for _ in range(5):
    w0.step()
segs = job_of(w0).segs
print("== 줄 좌표(번호 = 줄 번호, 길이 m)")
for i, (a, b) in enumerate(segs):
    print(f"line {i:2d}: ({a[0]:.3f}, {a[1]:.3f}) -> ({b[0]:.3f}, {b[1]:.3f})  {math.dist(a, b):.2f}")

# ---- 판 2 상자 후보: 지름 10 cm 상자(반지름 0.05), 판 내내 놓임 ----
BOXES = {"A 줄2 가운데(서쪽 넓은 곳)": (0.375, 0.488), "B 줄3 가운데(서쪽 넓은 곳)": (0.388, 0.588),
         "C 줄6 가운데(가운데 통로)": (1.413, 0.638)}
COUNT = ("CLEAN_LINE_DONE", "CLEAN_LINE_DEFERRED", "CLEAN_DETOUR", "CLEAN_DETOUR_FAILED", "CLEAN_GAP",
         "CLEAN_STUCK", "CLEAN_LAP_DONE")
print("== 판 2 후보(헤드리스, seed 1~3, 900 s 끊음)")
for name, (x, y) in BOXES.items():
    for seed in (1, 2, 3):
        w = run(seed, [Obstacle(x, y, 0.05)])
        n = {c: sum(1 for _, e in w.events if e.code == c) for c in COUNT}
        blocked = sum(1 for _, e in w.events if e.code == "CLEAN_LINE_DEFERRED")
        done = [e.detail for _, e in w.events if e.code == "CLEAN_LAP_DONE"]
        end = [round(t) for t, e in w.events if e.code == "CLEAN_LAPS_END"]
        viol = sorted({v.code for v in w.invariants.violations})
        print(f"{name} seed {seed}: t={w.t:.0f}s", {k.replace('CLEAN_', ''): v for k, v in n.items() if v},
              "|", done[0] if done else "바퀴 안 끝남", "| 집에 섬", end[0] if end else "안 섬", "s | 위반", viol if viol else "없음")
