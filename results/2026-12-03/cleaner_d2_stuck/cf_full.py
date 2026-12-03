"""대표 seed 판 전체 반사실: python3 results/2026-12-03/cleaner_d2_stuck/cf_full.py   (레포 뿌리에서)

H4 켬으로 돌리다가 정한 시각부터 clean_band_from_plan을 끈다(그 전까지 판은 같다). 끈 뒤로는 세계가 경로를
알리지 않고 관제도 곧은 선 띠를 쓴다. 판마다 청소 로봇의 CLEAN_HOME · CLEAN_STUCK 시각을 찍는다.
끄지 않은 판이 runs/on_<seed>.json의 STUCK 시각과 같은지 먼저 본다.
"""
import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
sys.path[:0] = [str(REPO / "pc/fleet_core"), str(REPO / "sim/fake_robots")]
from fake_robots.world.world import ZoneWorld  # noqa: E402

ROBOTS = {"pode1": "P-2", "pode2": "P-3", "pode3": "P-1"}
# seed: (끌 시각들, 볼 끝 시각)
CASES = {64: ((85.0, 88.0, 165.0, 170.0), 215.0), 111: ((145.0, 150.0, 154.0, 190.0), 215.0)}


def run(seed, off_at, until):
    w = ZoneWorld(layout="d2", seed=seed, robots=dict(ROBOTS), overrides={"clean_band_from_plan": True},
                  cleaners=("pode3",))
    flipped = False
    while w.t < until:
        if off_at is not None and not flipped and w.t >= off_at:
            object.__setattr__(w.params, "clean_band_from_plan", False)
            flipped = True
        w.step()
    return [(round(t, 1), e.code) for t, e in w.events
            if e.robot == "pode3" and e.code in ("CLEAN_HOME", "CLEAN_STUCK")]


for seed, (offs, until) in CASES.items():
    want = [round(s["t"], 1) for s in json.loads((HERE / "runs" / f"on_{seed}.json").read_text())["trace"]["stucks"]]
    base = run(seed, None, until)
    got = [t for t, c in base if c == "CLEAN_STUCK"]
    print(f"seed {seed} 켬 그대로: {base}  (기록된 STUCK {want}, 같음 {got == [t for t in want if t < until]})")
    for off_at in offs:
        print(f"  {off_at:5.1f} s부터 끔: {run(seed, off_at, until)}")
