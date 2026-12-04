"""12-04 저녁 기록 고침 확인: 커밋된 settle_legs.csv로 기준 2번을 다시 세고, 6절 멈춘 자리의 goal 거리를 계산한다.
  python3 stall_check.py   # 저장소의 results/2026-12-04/mppi_settle에서 읽는다
"""
import csv
import math
import sys
from pathlib import Path

BASE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(BASE / "scripts"))
import settle_analyze as sa  # noqa: E402

GOAL_E3 = (0.64, 0.24)
# README 6절 표의 멈춘 자리
STOPS = {"v2 G 5": (0.493, 0.363), "v2 G_settle 9": (0.582, 0.317),
         "v1 G 5": (0.499, 0.365), "v1 G_settle 9": (0.566, 0.304)}


def main():
    for name, p in STOPS.items():
        print(f"goal 거리 {name}: {math.dist(p, GOAL_E3):.4f} m")
    for v in ("sim_v1", "sim_v2"):
        for cell in sorted((BASE / v).glob("ST_*")):
            rows = list(csv.DictReader(open(cell / "settle_legs.csv")))
            by = {}
            for r in rows:
                r["blocked"] = int(float(r["blocked"]))
                r["stall_far_s"] = float(r["stall_far_s"] or 0)
                by.setdefault(r["controller"], []).append(r)
            for c, legs in sorted(by.items()):
                st = [(r["leg"], r["repeat"], r["blocked"], round(r["stall_far_s"], 2)) for r in legs if sa.stalled(r)]
                print(f"{v} {cell.name} {c}: 구간 {len(legs)}, 10 s 멈춤 {len(st)} {st}")


if __name__ == "__main__":
    main()
