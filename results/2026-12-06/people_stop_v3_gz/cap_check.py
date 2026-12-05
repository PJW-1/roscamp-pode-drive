"""TT-73 12-06 상한 칸(기준 docs/people_stop_v3_criteria_2026-12-06.md 3.2절) 판정.
p_long 판 기록마다 status, 선 때(people_report와 같은 stop), 끝 - 선 때, 선 뒤 끝까지 움직인 거리,
접촉 · 최소 거리 · closer_m을 찍고 C1 ~ C4를 센다.
사용: python3 cap_check.py --config tools/nav_bench/people_stop.yaml --legs <legs 폴더> [--cap 10]"""
import argparse
import glob
import json
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "..", "..", "tools", "nav_bench"))
import people_report as pr  # noqa: E402

LOW, HIGH = 2.5, 1.5   # 상한 - 2.5 s ~ 상한 + 1.5 s (선 때는 기다림 시작보다 늦고 G2가 2.5 s까지 허락)
STILL_M = 0.02


def stop_index(rec, truth, people):
    vel = pr.speeds(truth)
    moved = [False] * len(vel)
    for k, (_, v) in enumerate(vel):
        moved[k] = (k > 0 and moved[k - 1]) or (v is not None and v > pr.GO_MPS)
    zone = [any(pr.in_zone(p[1:4], pr.mover_at(rec, i, p[0]), m.size[0]) for i, m in people)
            for p in truth]
    first = next((k for k, z in enumerate(zone) if z), None)
    if first is None:
        return None, None
    stop = next((k for k in range(first, len(vel))
                 if moved[k] and vel[k][1] is not None and vel[k][1] < pr.STILL_MPS), None)
    return first, (None if stop is None else (stop, vel[stop][0]))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", required=True)
    ap.add_argument("--legs", required=True)
    ap.add_argument("--cap", type=float, default=10.0)
    a = ap.parse_args()
    cfg = pr.mv.load(a.config)
    body = pr.mt.footprint()
    rows = []
    for path in sorted(glob.glob(os.path.join(a.legs, "p_long_*.json"))):
        rec = json.load(open(path, encoding="utf-8"))
        base = pr.leg_people(rec, cfg, body)
        t0, t1 = rec["t_start"], rec["t_end"]
        truth = pr.mt.within(rec["truth"], t0, t1)
        names = rec.get("movers_names", [])
        people = [(i, cfg["movers"][n]) for i, n in enumerate(names) if n.startswith("p_")]
        row = {"leg": os.path.basename(path), "status": rec["status"], "no_data": base["no_data"],
               "entered": base["entered"], "contacts": base["contacts"],
               "person_min_m": base["person_min_m"], "closer_m": base["closer_m"],
               "wait_to_end_s": None, "moved_after_stop_m": None}
        if truth and people and rec["movers"]:
            _, st = stop_index(rec, truth, people)
            if st is not None:
                k, ts = st
                row["wait_to_end_s"] = round(t1 - ts, 3)
                x0, y0 = truth[k][1:3]
                row["moved_after_stop_m"] = round(max(math.dist((x0, y0), p[1:3]) for p in truth[k:]), 4)
        row["valid"] = (not row["no_data"]) and row["entered"] and row["wait_to_end_s"] is not None
        rows.append(row)
    for r in rows:
        print(r)
    valid = [r for r in rows if r["valid"]]
    c1 = [r["leg"] for r in valid if not (r["status"] == "ABORTED"
                                          and a.cap - LOW <= r["wait_to_end_s"] <= a.cap + HIGH)]
    c2 = [r["leg"] for r in valid if (r["contacts"] or 0) > 0 or (r["person_min_m"] or 0) < 0.05]
    c3 = [r["leg"] for r in valid if r["closer_m"] is None or r["closer_m"] > 0.01]
    c4 = [r["leg"] for r in valid if r["moved_after_stop_m"] > STILL_M]
    print(f"legs {len(rows)} valid {len(valid)} (need >= 4)")
    print("C1 ABORTED and cap-2.5 <= end-stop <= cap+1.5, failing:", c1)
    print("C2 contact 0 and min >= 0.05 m, failing:", c2)
    print("C3 closer_m <= 0.01 m, failing:", c3)
    print("C4 moved after stop <= 0.02 m, failing:", c4)
    ok = len(valid) >= 4 and not (c1 or c2 or c3 or c4)
    print("cap cell:", "합격" if ok else ("판정 못 함" if len(valid) < 4 else "불합격"))


if __name__ == "__main__":
    main()
