"""시작 자리 확인(G11) 머리 없는 표: 지도에 광선을 쏘아 만든 가짜 스캔으로 점수와 복구를 잰다.

  python results/2026-12-06/loc_trust/headless_table.py [--trials N]

Gazebo는 쓰지 않는다. 손으로 놓은 오차(+-2 cm, +-3도), 라이다 잡음 0.02 m를 넣는다.
"""
import argparse
import math
import random
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
sys.path[:0] = [str(REPO / "pode" / "pode_fsm"), str(REPO / "pode" / "pode_fsm" / "test")]

from loc_scan_sim import (  # noqa: E402
    ANGLE_INC,
    ANGLE_MIN,
    MOUNT,
    RANGE_MAX,
    RANGE_MIN,
    RayMap,
    cast,
)
from pode_fsm.loc_trust import (  # noqa: E402
    TrustParams,
    WallMap,
    beams_from_scan,
    laser_pose,
    parse_slots,
    pick_slot,
    score,
)

SLOTS = "P-1:0.12,0.10,90;P-2:0.38,0.10,90;P-3:0.64,0.10,90"
MAPS = {"gazebo v7 (arena_v7_fine)": REPO / "sim/fleet_gz_sim/maps/arena_v7_fine.yaml",
        "real SLAM (arena_real_slam)": REPO / "tools/real_pode/maps/arena_real_slam.yaml"}


def run(trials: int, scale: float) -> list[tuple]:
    p = TrustParams()
    slots = parse_slots(SLOTS)
    at = {s.name: (s.x, s.y, s.yaw) for s in slots}
    rows = []
    for label, yaml in MAPS.items():
        rays, walls = RayMap.from_yaml(yaml), WallMap.from_yaml(yaml)
        cases = {}
        rnd = random.Random(7)
        for truth in at:
            for crowd in (False, True):
                peers = [at[n][:2] for n in at if n != truth] if crowd else []
                for t in range(trials):
                    tx, ty, tyaw = at[truth]
                    placed = (tx + rnd.uniform(-0.02, 0.02), ty + rnd.uniform(-0.02, 0.02),
                              tyaw + math.radians(rnd.uniform(-3, 3)))
                    ranges = cast(rays, placed, peers, noise=0.02, scale=scale, seed=t)
                    beams = beams_from_scan(ranges, ANGLE_MIN, ANGLE_INC, RANGE_MIN, RANGE_MAX, p)
                    for believed in at:
                        for dyaw in (0, 10, 15, 20, 30, -10, -15, -20, -30):
                            if believed != truth and dyaw:
                                continue
                            kind = ("correct" if believed == truth and not dyaw else
                                    f"heading {abs(dyaw)} deg" if believed == truth else
                                    f"slot {abs(int(believed[-1]) - int(truth[-1])) * 26} cm")
                            bx, by, byaw = at[believed]
                            base = (bx, by, byaw + math.radians(dyaw))
                            sc, _ = score(walls, laser_pose(base, MOUNT), beams, p, peers)
                            passed = sc >= p.threshold
                            pick = None
                            if not passed:
                                busy = set()
                                got = pick_slot(walls, beams, slots, MOUNT, peers, busy, p)
                                pick = got.slot or "-"
                            cases.setdefault(kind, []).append((sc, passed, pick, truth))
        for kind, got in sorted(cases.items()):
            n = len(got)
            fails = sum(not g[1] for g in got)
            right = sum(g[2] == g[3] for g in got if g[2])
            wrong = sum(g[2] not in (None, "-", g[3]) for g in got)
            refused = sum(g[2] == "-" for g in got)
            rows.append((label, kind, n, min(g[0] for g in got), max(g[0] for g in got),
                         fails, right, refused, wrong))
    return rows


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--trials", type=int, default=3)
    ap.add_argument("--scale", type=float, default=1.0, help="라이다 거리 배율(실물 0.958 확인용)")
    a = ap.parse_args()
    print(f"scale {a.scale}\n")
    print("| 지도 | 경우 | 판 수 | 점수 최소 | 점수 최대 | 통과 못 함 | 복구 맞음 | 복구 거절 |"
          " 복구 틀림 |")
    print("|---|---|---|---|---|---|---|---|---|")
    for label, kind, n, lo, hi, fails, right, refused, wrong in run(a.trials, a.scale):
        print(f"| {label} | {kind} | {n} | {lo:.2f} | {hi:.2f} | {fails} | {right} | {refused} |"
              f" {wrong} |")


if __name__ == "__main__":
    main()
