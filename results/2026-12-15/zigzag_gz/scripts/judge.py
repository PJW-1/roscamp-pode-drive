#!/usr/bin/env python3
"""지그재그(슬라럼) 판 셈(기준 ../README.md 3 ~ 5절). 읽기만 한다.
  python3 judge.py [ROOT]   # ROOT 기본 ~/gz_runs/zigzag_1215. 출력은 ../out/
읽는 것: ROOT/aisle_on/report/legs.csv, ROOT/aisle_on/legs/z_slalom_<컨트롤러>_<판>.json(wall_t0, wall_t1),
        ROOT/aisle_on/z_slalom/launch_*.out의 aisle_first: 줄.
판정은 A3g만 한다. RPP 줄은 있으면 참고로만 적는다.
"""
import csv
import glob
import json
import os
import re
import statistics as st
import sys

ROOT = sys.argv[1] if len(sys.argv) > 1 else os.path.expanduser("~/gz_runs/zigzag_1215")
D = os.path.join(ROOT, "aisle_on")
OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "out")
SCENE = "z_slalom"
A3G = "FollowPathMPPI_G_settle_A3_e_f_g"
RPP = "FollowPathGoal"
REPEATS = int(os.environ.get("ZZ_REPEATS", "5"))
LINE = re.compile(r"\[INFO\] \[(\d+\.\d+)\] \[[^\]]*aisle_first\]: aisle_first: (.*)$")
FAIL = re.compile(r"\[WARN\] \[(\d+\.\d+)\] \[[^\]]*aisle_first\]: aisle_first: .*(failed, retrying|refused)")


def truth(v):
    return {"True": True, "False": False}.get(v)


def num(v):
    return float(v) if v not in (None, "") else None


def modes():
    out, rules, fails = [], 0, []
    for path in sorted(glob.glob(f"{D}/{SCENE}/launch_*.out")):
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


def legs_of(ctl, rows, mode_lines, fails):
    legs = []
    for fp in sorted(glob.glob(f"{D}/legs/{SCENE}_{ctl}_*.json")):
        rec = json.load(open(fp))
        r = rows.get((ctl, rec["repeat"]))
        if r is None:
            continue
        w0, w1 = rec["wall_t0"], rec["wall_t1"]
        inside = [(t, m) for t, m in mode_lines if w0 <= t <= w1]
        before = [m for t, m in mode_lines if t < w0]
        ok = r["ok"] == "True"
        g = {"repeat": rec["repeat"], "status": rec["status"], "ok": ok,
             "time_s": num(r["time_s"]), "tib": truth(r.get("truth_in_band", "")),
             "collisions": int(float(r["collisions"])), "blocked": int(float(r["blocked"])),
             "body_min_m": num(r.get("body_min_m")), "doridori": num(r.get("doridori")),
             "rtf": num(r.get("rtf")),
             "detour_on": sum(m.startswith("detour on") for _, m in inside),
             "start_detour": bool(before) and before[-1].startswith("detour on"),
             "layer_fail": sum(w0 <= t <= w1 for t in fails),
             "modes": "; ".join(f"{t - w0:.0f}s {m}" for t, m in inside)}
        # 지그재그 통과: 성공 · 접촉 0 · 10 s 멈춤 0 · 실제 궤적이 통로 띠 안 · 통로 먼저가 우회를 켜지 않음(MPPI 혼자 지나감)
        g["zigzag"] = (ok and g["collisions"] == 0 and g["blocked"] == 0 and g["tib"] is True
                       and g["detour_on"] == 0 and not g["start_detour"])
        # 우회로 도착: 성공했지만 5 s 막혀 통로 먼저가 장애물 층을 켠 판
        g["arrived_by_detour"] = ok and g["collisions"] == 0 and g["detour_on"] >= 1
        g["fail_kind"] = ("접촉" if g["collisions"] else "도착 못 함" if not ok
                          else "10 s 멈춤" if g["blocked"] else "우회" if g["detour_on"] else
                          "통로 밖" if g["tib"] is not True else "")
        legs.append(g)
    return sorted(legs, key=lambda x: x["repeat"])


def per_min(g):
    if g["doridori"] is None or not g["time_s"]:
        return None
    return g["doridori"] / (g["time_s"] / 60.0)


def table(name, legs):
    lines = [f"### {name}", "",
             "| 판 | 결과 | 지그재그 통과 | 시간 s | 몸 여유 최소 m | 좌우 흔들림 /분 | 10 s 멈춤 | 접촉 | 통로 띠 안 | 우회 켬 | 모드 줄 |",
             "|---|---|---|---|---|---|---|---|---|---|---|"]
    for g in legs:
        pm = per_min(g)
        lines.append(f"| {g['repeat']} | {g['status']} | {'예' if g['zigzag'] else '아니오 (' + g['fail_kind'] + ')'} "
                     f"| {g['time_s']:.1f} | {('%.3f' % g['body_min_m']) if g['body_min_m'] is not None else '-'} "
                     f"| {('%.1f' % pm) if pm is not None else '-'} | {g['blocked']} | {g['collisions']} "
                     f"| {g['tib']} | {g['detour_on']} | {g['modes'] or '-'} |")
    return lines


def main():
    os.makedirs(OUT, exist_ok=True)
    rows = {}
    with open(f"{D}/report/legs.csv") as fh:
        for r in csv.DictReader(fh):
            if r["scenario"] == SCENE:
                rows[(r["controller"], int(r["repeat"]))] = r
    mode_lines, rules, fails = modes()
    a = legs_of(A3G, rows, mode_lines, fails)
    b = legs_of(RPP, rows, mode_lines, fails)
    rep = ["# 지그재그 판 결과(judge.py 출력)", ""] + table(f"A3g(판정) — {len(a)}판", a)
    if b:
        rep += [""] + table(f"RPP(참고, 판정 밖) — {len(b)}판", b)

    v = []
    # 유효성(4절)
    bad = []
    if rules == 0:
        bad.append("aisle_first Rules 줄 없음(노드가 안 뜸)")
    early = (len(a) < REPEATS and len(a) >= 3 and all(not g["zigzag"] for g in a[:3])
             and len({g["fail_kind"] for g in a[:3]}) == 1)
    if len(a) != REPEATS and not early:
        bad.append(f"A3g 판 {len(a)} != {REPEATS}(조기 종료 조건도 아님)")
    if sum(g["rtf"] is not None and g["rtf"] < 0.9 for g in a) >= 2:
        bad.append("실시간 비 0.9 미만 ≥ 2판(다시 돌기 대상)")
    if any(g["layer_fail"] for g in a):
        bad.append("층 요청 실패 WARN 있음")
    valid = not bad
    v.append("유효성: " + ("통과" if valid else "; ".join(bad)) + (" (조기 종료: 앞 3판 같은 실패)" if early else ""))

    n = len(a)
    zig = sum(g["zigzag"] for g in a)
    contact = sum(g["collisions"] > 0 for g in a)
    arrived = sum(g["ok"] for g in a)
    by_detour = sum(g["arrived_by_detour"] for g in a)
    t_zig = [g["time_s"] for g in a if g["zigzag"]]
    bodies = [g["body_min_m"] for g in a if g["body_min_m"] is not None]
    v.append(f"지그재그 통과(MPPI 혼자): {zig}/{n}")
    v.append(f"도착(모든 방법): {arrived}/{n}, 그중 우회로 도착 {by_detour}")
    v.append(f"접촉 판: {contact}")
    v.append(f"지그재그 통과 판 시간: {st.mean(t_zig):.1f} s" if t_zig else "지그재그 통과 판 시간: -")
    v.append(f"몸 여유 최솟값: {min(bodies):.3f} m" if bodies else "몸 여유 최솟값: -")

    if not valid:
        verdict = "판정 못 함"
    elif early:
        verdict = "미달(조기 종료)"
    elif zig >= 4 and contact == 0:
        verdict = "통과: 시뮬에서 MPPI가 지그재그를 혼자 지나감 → 실물 시도"
    elif arrived >= 4 and contact == 0:
        verdict = "부분: 도착은 하지만 MPPI 혼자는 미달(막혀서 우회 · 멈춤) → 원인 보기"
    else:
        verdict = "미달"
    v.append(f"판정(A3g): {verdict}")
    if b:
        v.append(f"참고 RPP: 지그재그 통과 {sum(g['zigzag'] for g in b)}/{len(b)}, 도착 {sum(g['ok'] for g in b)}/{len(b)}, "
                 f"우회로 도착 {sum(g['arrived_by_detour'] for g in b)}, 접촉 판 {sum(g['collisions'] > 0 for g in b)}")

    with open(os.path.join(OUT, "legs.md"), "w") as fh:
        fh.write("\n".join(rep) + "\n")
    with open(os.path.join(OUT, "verdict.txt"), "w") as fh:
        fh.write("\n".join(v) + "\n")
    print("\n".join(rep + [""] + v))


if __name__ == "__main__":
    main()
