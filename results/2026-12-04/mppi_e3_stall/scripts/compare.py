"""stall_table json에서 멈춘 구간과 안 멈춘 구간을 견준다(기록용).
  python3 compare.py <stall_table json>
- 꼴 나눔: 앞(목표가 몸 기준 |방향| < 0.6 rad) / 옆(그 밖) / 출발(멈춤이 구간 시작 0.1 s 안, 목표 0.3 m 넘게).
"""
from __future__ import annotations

import json
import statistics as st
import sys


def kind(r):
    if r["still_start_s"] < 0.1 and r["goal_m"] > 0.3:
        return "출발"
    return "앞" if abs(r["goal_bearing_body"]) < 0.6 else "옆"


def med(v):
    v = [x for x in v if x is not None]
    return round(st.median(v), 4) if v else None


def main():
    rows = json.load(open(sys.argv[1]))
    stalls = [r for r in rows if r["stall"]]
    print("멈춤 꼴별 수 (칸, controller)")
    for k in ("앞", "옆", "출발"):
        g = [r for r in stalls if kind(r) == k]
        print(f"  {k}: {len(g)}", sorted({(r['cell'], r['controller'], r['leg']) for r in g}))
        if g:
            for f in ("goal_m", "along_m", "lat_m", "goal_bearing_body", "yaw_err", "still_s", "vx_abs", "w_abs",
                      "center_obst_m", "body_obst_m", "shelf5_center_m", "shelf2_center_m"):
                vals = [r[f] for r in g]
                print(f"     {f}: 가운데 {med(vals)}, 범위 {min(vals)} ~ {max(vals)}")
    print()
    print("oe3 · e3_box MPPI(N04 · N06 뺌) to_e3 / to_oout: 멈춤 대 안 멈춤")
    base = [r for r in rows if r["scenario"] in ("oe3", "e3_box") and "N0" not in r["controller"]]
    for leg in ("to_e3", "to_oout"):
        for s in (True, False):
            g = [r for r in base if r["leg"] == leg and r["stall"] == s and "at025_bearing_body" in r]
            if not g:
                continue
            band = sorted(r["band_s"] for r in g)
            print(f"  {leg} {'멈춤' if s else '안 멈춤'} n={len(g)}: 0.25 m 들 때 |방향| 가운데 "
                  f"{med([abs(r['at025_bearing_body']) for r in g])}, |yaw 오차| {med([abs(r['at025_yaw_err']) for r in g])},"
                  f" |옆| {med([abs(r['at025_lat_m']) for r in g])} m, vx@0.15 {med([r.get('vx_at_015') for r in g])},"
                  f" vx@0.12 {med([r.get('vx_at_012') for r in g])}, vx@0.10 {med([r.get('vx_at_010') for r in g])};"
                  f" 0.06~0.20 m 띠 시간 가운데 {med(band)} s, 5 s 넘음 {sum(b > 5 for b in band)}, 최대 {band[-1]} s")
    print()
    print("controller별 oe3 · e3_box 구간 수, 앞 꼴 멈춤 수, 띠 시간 5 s 넘는 구간 수")
    ctl = sorted({r["controller"] for r in base})
    for c in ctl:
        g = [r for r in base if r["controller"] == c]
        print(f"  {c}: {len(g)}, 앞 멈춤 {sum(1 for r in g if r['stall'] and kind(r) == '앞')},"
              f" 띠 5 s 넘음 {sum(1 for r in g if r['band_s'] > 5)}")


if __name__ == "__main__":
    main()
