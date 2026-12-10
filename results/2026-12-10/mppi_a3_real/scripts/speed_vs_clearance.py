#!/usr/bin/env python3
"""motion/<TAG>의 CSV로 controller마다 '가장 가까운 라이다 거리' 구간별 명령 속도를 낸다(감속 확인용).
  python3 speed_vs_clearance.py motion/<TAG> [...]
주행 중(cmd vx > 0.01)인 cmd_vel만 센다. controller는 selector.csv의 마지막 고름을 따른다."""
import bisect
import math
import csv
import statistics
import sys

BINS = [(0.0, 0.10), (0.10, 0.15), (0.15, 0.20), (0.20, 0.30), (0.30, math.inf)]


def rows(path):
    with open(path, encoding="utf-8") as f:
        return list(csv.DictReader(f))


def short(name):
    return "RPP" if name == "FollowPathGoal" else name.replace("FollowPathMPPI_G_settle_", "")


def main(dirs):
    out = {}
    for d in dirs:
        sel = [(float(r["t"]), r["controller"]) for r in rows(f"{d}/selector.csv")]
        scan = rows(f"{d}/scan_min.csv")
        st = [float(r["t"]) for r in scan]
        for r in rows(f"{d}/cmd_vel.csv"):
            t, vx = float(r["t"]), float(r["vx"])
            if vx <= 0.01:
                continue
            i = bisect.bisect_right([s[0] for s in sel], t) - 1
            j = bisect.bisect_right(st, t) - 1
            if i < 0 or j < 0 or not scan[j]["all"]:
                continue
            c = float(scan[j]["all"])
            b = next(k for k, (lo, hi) in enumerate(BINS) if lo <= c < hi)
            out.setdefault(short(sel[i][1]), {}).setdefault(b, []).append(vx)
    print("controller | " + " | ".join(f"{lo:.2f}~{hi:.2f} m" if hi != math.inf else f">= {lo:.2f} m" for lo, hi in BINS))
    for ctl, d in sorted(out.items()):
        cells = [f"{statistics.fmean(d[k]):.3f} ({len(d[k])})" if k in d else "-" for k in range(len(BINS))]
        print(f"{ctl} | " + " | ".join(cells))


if __name__ == "__main__":
    main(sys.argv[1:])
