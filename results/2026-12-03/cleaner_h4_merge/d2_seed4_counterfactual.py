"""d2 seed 4 반사실: python3 d2_seed4_counterfactual.py   (레포 뿌리에서, ROS를 source하고)

H4 켬으로 돌리다가 정한 시각부터 clean_band_from_plan을 끈다(그 전까지 판은 같다). 시각마다 위반을 찍고,
60 s에 끈 판과 켬 판이 처음 갈린 사건, 켬 판 60~85 s의 pode1 · pode2와 청소 로봇 중심 거리 최소를 찍는다.
"""
import math
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
sys.path[:0] = [str(REPO / "pc/fleet_core"), str(REPO / "sim/fake_robots")]
from fake_robots.world.world import ZoneWorld  # noqa: E402

ROBOTS = {"pode1": "P-2", "pode2": "P-3", "pode3": "P-1"}


def run(off_at, until=130.0, near=False):
    w = ZoneWorld(layout="d2", seed=4, robots=dict(ROBOTS), overrides={"clean_band_from_plan": True},
                  cleaners=("pode3",))
    flipped, best = False, {}
    while w.t < until:
        if off_at is not None and not flipped and w.t >= off_at:
            object.__setattr__(w.params, "clean_band_from_plan", False)
            flipped = True
        w.step()
        if near and 60.0 <= w.t <= 85.0:
            c = w.robots["pode3"]
            for n in ("pode1", "pode2"):
                r = w.robots[n]
                d = math.hypot(r.x - c.x, r.y - c.y)
                if d < best.get(n, (math.inf,))[0]:
                    best[n] = (round(d, 3), round(w.t, 1))
    return w, best


base, best = run(None, near=True)
print("켬:", [f"{v.code} {v.robot} {v.t:.1f}" for v in base.violations], "60~85 s 최소 중심 거리", best)
for off_at in (0.0, 30.0, 44.0, 45.0, 60.0, 65.0, 70.0, 75.0, 78.0, 80.0, 84.0, 84.9):
    w, _ = run(off_at)
    print(f"{off_at:5.1f} s부터 끔:", [f"{v.code} {v.robot} {v.t:.1f}" for v in w.violations])
w60, _ = run(60.0)
eb = [(round(t, 1), e.code, e.detail) for t, e in base.events]
e6 = [(round(t, 1), e.code, e.detail) for t, e in w60.events]
for i, (a, b) in enumerate(zip(eb, e6)):
    if a != b:
        print("처음 갈린 사건\n  켬      :", eb[i:i + 2], "\n  60 s 끔 :", e6[i:i + 2])
        break
print("켬 판 80~106 s 청소 · 물러나기 사건")
for t, e in base.events:
    if 80 <= t <= 106 and (e.robot == "pode3" or e.code.startswith("RETREAT")):
        print(f"  {t:6.1f} {e.robot} {e.code} {e.detail}")
