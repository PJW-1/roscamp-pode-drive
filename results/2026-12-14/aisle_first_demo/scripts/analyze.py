#!/usr/bin/env python3
"""통로 먼저 A3g 판 셈(기준 ../README.md 3~5절). 읽기만 한다.
  python3 analyze.py [ROOT]   # ROOT 기본 ~/gz_runs/aisle_demo_1214. 출력은 ../out/
읽는 것: ROOT/aisle_{off,on}/report/legs.csv, legs/*.json(wall_t0, wall_t1), <장면>/launch_*.out의 aisle_first: 줄.
"""
import csv
import glob
import json
import os
import re
import statistics as st
import sys

ROOT = sys.argv[1] if len(sys.argv) > 1 else os.path.expanduser("~/gz_runs/aisle_demo_1214")
OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "out")
SCENES = ("f_cart", "h_block")
LINE = re.compile(r"\[INFO\] \[(\d+\.\d+)\] \[[^\]]*aisle_first\]: aisle_first: (.*)$")
# 층 켜기 · 끄기 요청이 실패하거나 거절되면 노드가 내는 WARN(node.py _succeeded)
FAIL = re.compile(r"\[WARN\] \[(\d+\.\d+)\] \[[^\]]*aisle_first\]: aisle_first: .*(failed, retrying|refused)")
REPEATS = 5


def truth(v):
    return {"True": True, "False": False}.get(v)


def modes_of(d, scene):
    out, rules, fails = [], 0, []
    for path in sorted(glob.glob(f"{ROOT}/{d}/{scene}/launch_*.out")):
        with open(path, errors="replace") as fh:
            for line in fh:
                f = FAIL.search(line)
                if f:
                    fails.append(float(f.group(1)))
                m = LINE.search(line)
                if m:
                    msg = m.group(2).strip()
                    if msg.startswith("Rules("):
                        rules += 1
                    else:
                        out.append((float(m.group(1)), msg))
    return sorted(out), rules, fails


def cell(d, scene):
    rows = {}
    with open(f"{ROOT}/{d}/report/legs.csv") as fh:
        for r in csv.DictReader(fh):
            if r["scenario"] == scene:
                rows[int(r["repeat"])] = r
    modes, rules, fails = modes_of(d, scene)
    legs, lines = [], []
    for fp in sorted(glob.glob(f"{ROOT}/{d}/legs/{scene}_*.json")):
        rec = json.load(open(fp))
        r = rows[rec["repeat"]]
        w0, w1 = rec["wall_t0"], rec["wall_t1"]
        inside = [(t, m) for t, m in modes if w0 <= t <= w1]
        before = [m for t, m in modes if t < w0]
        start_detour = bool(before) and before[-1].startswith("detour on")
        ok = r["ok"] == "True"
        tib = truth(r.get("truth_in_band", ""))
        leg = {"repeat": rec["repeat"], "ok": ok, "status": rec["status"], "time_s": float(r["time_s"]),
               "truth_in_band": tib, "plan_in_band": truth(r.get("plan_in_band", "")),
               "collisions": int(float(r["collisions"])), "blocked": int(float(r["blocked"])),
               "rtf": float(r["rtf"]) if r.get("rtf") else None,
               "body_min_m": float(r["body_min_m"]) if r.get("body_min_m") else None,
               "path_m": float(r["path_m"]) if r.get("path_m") else None,
               "detour_on": sum(m.startswith("detour on") for _, m in inside), "start_detour": start_detour,
               "layer_fail": sum(w0 <= t <= w1 for t in fails)}
        # 층 요청 실패 WARN이 있는 판은 DETOUR 줄이 있어도 우회 성공으로 세지 않는다
        leg["detour_ok"] = ok and tib is False and leg["detour_on"] >= 1 and leg["layer_fail"] == 0
        legs.append(leg)
        lines.append(f"{d} {scene} r{rec['repeat']} {rec['status']} t={leg['time_s']:.1f} "
                     f"in_band={tib} detour_on={leg['detour_on']} start_detour={start_detour} "
                     f"blocked={leg['blocked']} layer_fail={leg['layer_fail']} | " + "; ".join(f"{t - w0:.0f}s {m}" for t, m in inside))
    return legs, rules, lines


def mean(xs):
    return st.mean(xs) if xs else None


def main():
    os.makedirs(OUT, exist_ok=True)
    cells, all_lines, rules = {}, [], {}
    for d in ("aisle_off", "aisle_on"):
        for s in SCENES:
            cells[(d, s)], rules[(d, s)], lines = cell(d, s)
            all_lines += lines
    rep = ["| 칸 | 장면 | 판 | 성공 | 실제 통로 판(성공) | 실제 넓은 곳 판 | 판정 못 함 | 계획 통로 판(참고) | DETOUR ≥ 1 | DETOUR ≥ 3 |"
           " 우회 성공 | 접촉 판 | 10 s 멈춤 판(사건) | 시간 평균 s(모든 판) | 시간 평균 ± sd s(성공) | 몸 여유 최솟값 m |"
           " 실시간 비 < 0.9 판(최솟값) | 시작 모드 우회 | Rules 줄 |",
           "|" + "---|" * 19]
    for (d, s), legs in cells.items():
        ok = [g for g in legs if g["ok"]]
        t_ok = [g["time_s"] for g in ok]
        rtfs = [g["rtf"] for g in legs if g["rtf"] is not None]
        bodies = [g["body_min_m"] for g in legs if g["body_min_m"] is not None]
        rep.append(
            f"| {d} | `{s}` | {len(legs)} | {len(ok)}/{len(legs)} "
            f"| {sum(g['ok'] and g['truth_in_band'] is True and not g['start_detour'] for g in legs)} "
            f"| {sum(g['truth_in_band'] is False for g in legs)} | {sum(g['truth_in_band'] is None for g in legs)} "
            f"| {sum(g['plan_in_band'] is True for g in legs)} | {sum(g['detour_on'] >= 1 for g in legs)} "
            f"| {sum(g['detour_on'] >= 3 for g in legs)} | {sum(g['detour_ok'] for g in legs)} "
            f"| {sum(g['collisions'] > 0 for g in legs)} | {sum(g['blocked'] > 0 for g in legs)} "
            f"({sum(g['blocked'] for g in legs)}) | {mean([g['time_s'] for g in legs]):.2f} "
            f"| {(f'{st.mean(t_ok):.2f} ± {st.stdev(t_ok):.2f}' if len(t_ok) > 1 else t_ok)} "
            f"| {(f'{min(bodies):.3f}' if bodies else '-')} "
            f"| {sum(r < 0.9 for r in rtfs)} ({(f'{min(rtfs):.3f}' if rtfs else '-')}) "
            f"| {sum(g['start_detour'] for g in legs)} | {rules[(d, s)]} |")
    # 유효성(4절): 칸마다 5판, 켠 묶음은 Rules 줄 있음 · 끈 묶음은 없음, 실시간 비 0.9 미만 판 < 2
    v, valid = [], True
    for (d, s), legs in cells.items():
        bad = []
        if len(legs) != REPEATS:
            bad.append(f"판 {len(legs)} != {REPEATS}")
        if (rules[(d, s)] > 0) != (d == "aisle_on"):
            bad.append(f"Rules 줄 {rules[(d, s)]}")
        if sum(g["rtf"] is not None and g["rtf"] < 0.9 for g in legs) >= 2:
            bad.append("실시간 비 0.9 미만 ≥ 2판(다시 돌기 대상)")
        if bad:
            valid = False
            v.append(f"유효성 {d} {s}: " + ", ".join(bad))
    v.append(f"4절 유효성: {valid}")
    off_ok = all(sum(g["ok"] for g in cells[("aisle_off", s)]) >= 4 for s in SCENES)
    v.append(f"5.1 바탕(끈 칸 성공 ≥ 4/5 둘 다): {off_ok}")
    on_f, on_h = cells[("aisle_on", "f_cart")], cells[("aisle_on", "h_block")]
    c1 = (sum(g["ok"] for g in on_f) >= 4
          and sum(g["ok"] and g["truth_in_band"] is True and not g["start_detour"] for g in on_f) >= 4
          and not any(g["collisions"] for g in on_f))
    c2 = (sum(g["ok"] for g in on_h) >= 4 and not any(g["collisions"] for g in on_h)
          and all(g["detour_ok"] for g in on_h if g["ok"]))
    cost = {}
    for s in SCENES:
        a = mean([g["time_s"] for g in cells[("aisle_on", s)]])
        b = mean([g["time_s"] for g in cells[("aisle_off", s)]])
        cost[s] = (a, b, a - b)
    c3 = off_ok and cost["h_block"][2] <= 15.0
    c4 = off_ok and cost["f_cart"][2] <= 15.0
    c5 = all(sum(g["detour_on"] >= 3 for g in cells[("aisle_on", s)]) <= 1 for s in SCENES)
    v.append(f"1 f_cart 통로 통과: {c1}")
    v.append(f"2 h_block 막히면 우회: {c2}")
    v.append(f"3 우회 비용 {cost['h_block'][0]:.2f} - {cost['h_block'][1]:.2f} = {cost['h_block'][2]:+.2f} s (≤ 15): {c3}")
    v.append(f"4 통로 비용 {cost['f_cart'][0]:.2f} - {cost['f_cart'][1]:.2f} = {cost['f_cart'][2]:+.2f} s (≤ 15): {c4}")
    v.append(f"5 오감(DETOUR ≥ 3 판 ≤ 1, 켠 칸마다): {c5}")
    v.append(f"층 요청 실패 WARN(켠 칸 판 수): {sum(g['layer_fail'] > 0 for s in SCENES for g in cells[('aisle_on', s)])}")
    passed = valid and off_ok and c1 and c2 and c3 and c4 and c5
    v.append(f"판정: {'통과(켬)' if passed else ('판정 못 함 → 미달(끔)' if not valid else '미달(끔)')}")
    with open(os.path.join(OUT, "cells.md"), "w") as fh:
        fh.write("\n".join(rep) + "\n")
    with open(os.path.join(OUT, "verdict.txt"), "w") as fh:
        fh.write("\n".join(v) + "\n")
    with open(os.path.join(OUT, "legs.txt"), "w") as fh:
        fh.write("\n".join(all_lines) + "\n")
    print("\n".join(rep + [""] + v))


if __name__ == "__main__":
    main()
