"""10 s 넘게 멈춘 구간이 어디서 멈췄는지 본다(기록용, 판정 없음).
  source /opt/ros/jazzy/setup.bash
  python3 stall_where.py --cell <칸 폴더(원자료)> --scen oe3 --legs <tune_legs.csv> [--ns /pode1]
- tune_legs.csv에서 blocked가 선 구간만 본다. 구간 시각은 legs/<...>.json의 t_start · t_end(시뮬 시각),
  위치는 sim/truth(머리 시각), 명령은 cmd_vel(bag 수신 시각을 truth의 수신 시각으로 맞춤)이다.
- 가장 긴 멈춤 = 시작 위치에서 MOVE_M 안에 머문 가장 긴 구간. 그때 구간 끝 자세까지의 거리와 명령 평균을 낸다.
"""
from __future__ import annotations

import argparse
import bisect
import csv
import json
import math
import sys
from pathlib import Path

MOVE_M = 0.05


def longest_still(samples, move_m=MOVE_M):
    """samples [(t, x, y)] 시각 순 → (시작 번호, 끝 번호). 시작 위치에서 move_m 안에 머문 가장 긴 구간."""
    best = (0, 0)
    for i in range(len(samples)):
        j = i
        while j + 1 < len(samples) and math.hypot(samples[j + 1][1] - samples[i][1],
                                                  samples[j + 1][2] - samples[i][2]) < move_m:
            j += 1
        if samples[j][0] - samples[i][0] > samples[best[1]][0] - samples[best[0]][0]:
            best = (i, j)
    return best


def describe(truth, cmds, t0, t1):
    """truth [(sim_t, rx, x, y)], cmds [(rx, v, w)] → 가장 긴 멈춤의 요약."""
    tt = [r[0] for r in truth]
    seg = truth[bisect.bisect_left(tt, t0):bisect.bisect_right(tt, t1)]
    thin = seg[::max(1, len(seg) // 600)]
    i, j = longest_still([(r[0], r[2], r[3]) for r in thin])
    a, b, end = thin[i], thin[j], seg[-1]
    c = [q for q in cmds if a[1] <= q[0] <= b[1]]
    n = max(1, len(c))
    return {"start_s": round(a[0] - t0, 2), "still_s": round(b[0] - a[0], 2), "left_s": round(t1 - b[0], 2),
            "to_end_m": round(math.hypot(a[2] - end[2], a[3] - end[3]), 3),
            "cmd_v_abs": round(sum(abs(q[1]) for q in c) / n, 4), "cmd_w_abs": round(sum(abs(q[2]) for q in c) / n, 4)}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--cell", required=True, type=Path)
    ap.add_argument("--scen", required=True)
    ap.add_argument("--legs", required=True, type=Path)
    ap.add_argument("--ns", default="/pode1")
    a = ap.parse_args(argv)
    with open(a.legs, encoding="utf-8") as fh:
        rows = [r for r in csv.DictReader(fh) if r["scenario"] == a.scen and r["blocked"] not in ("", "0", "False")]
    if not rows:
        print("[]")
        return 0
    sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "2026-12-02" / "mppi_pi4_real" / "analysis"))
    from bagio import read_path

    ns = a.ns.rstrip("/")
    b = read_path(a.cell / a.scen / "bag", {f"{ns}/sim/truth", f"{ns}/cmd_vel"})
    truth = [(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, rx, m.pose.pose.position.x, m.pose.pose.position.y)
             for rx, m in b[f"{ns}/sim/truth"]]
    cmds = [(rx, m.linear.x, m.angular.z) for rx, m in b[f"{ns}/cmd_vel"]]
    out = []
    for r in rows:
        name = f"{a.scen}_{r['leg']}_{r['controller']}_{r['repeat']}.json" if r["leg"] not in ("", "-") \
            else f"{a.scen}_{r['controller']}_{r['repeat']}.json"
        d = json.loads((a.cell / "legs" / name).read_text(encoding="utf-8"))
        out.append({"leg": r["leg"], "controller": r["controller"], "repeat": r["repeat"], "status": r["status"],
                    "time_s": round(float(r["time_s"]), 1), **describe(truth, cmds, d["t_start"], d["t_end"])})
    json.dump(out, sys.stdout, ensure_ascii=False, indent=1)
    return 0


if __name__ == "__main__":
    sys.exit(main())
