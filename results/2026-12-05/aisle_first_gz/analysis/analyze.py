#!/usr/bin/env python3
"""aisle_first Gazebo 판정(기준 docs/aisle_first_criteria_2026-12-05.md, 커밋 719d9c95).

읽기만 한다: ~/gz_runs/aisle_{off,on}/report/legs.csv (report.py 출력), legs/*.json (wall_t0, wall_t1, truth),
<장면>/launch_1.out 의 `aisle_first:` 줄. 출력은 이 스크립트 옆 out/ 폴더.
"""
import csv
import glob
import json
import math
import os
import re
import statistics as st
import sys

HOME = os.path.expanduser("~")
OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "out")
os.makedirs(OUT, exist_ok=True)
SCENES = ["f_cart", "h_block"]
CTLS = ["FollowPathGoal", "FollowPathMPPI_L1"]
SHORT = {"FollowPathGoal": "RPP", "FollowPathMPPI_L1": "MPPI L1"}
CELLS = [(1, "aisle_off", "FollowPathGoal", "f_cart"), (2, "aisle_off", "FollowPathGoal", "h_block"),
         (3, "aisle_off", "FollowPathMPPI_L1", "f_cart"), (4, "aisle_off", "FollowPathMPPI_L1", "h_block"),
         (5, "aisle_on", "FollowPathGoal", "f_cart"), (6, "aisle_on", "FollowPathGoal", "h_block"),
         (7, "aisle_on", "FollowPathMPPI_L1", "f_cart"), (8, "aisle_on", "FollowPathMPPI_L1", "h_block")]
TT55 = {"f_cart": {"time": 14.12, "path": 1.149, "truth": 10}, "h_block": {"time": 23.69, "path": 1.834, "truth": 0}}
LINE = re.compile(r"\[INFO\] \[(\d+\.\d+)\] \[[^\]]*aisle_first\]: aisle_first: (.*)$")
BLOCK_WIN, BLOCK_M = 10.0, 0.05  # gz_demo.yaml blocked_window_s, blocked_move_m


def b(v):
    return {"True": True, "False": False}.get(v, None)


def f(v):
    return float(v) if v not in ("", None) else None


def load_csv(d):
    rows = {}
    with open(f"{HOME}/gz_runs/{d}/report/legs.csv") as fh:
        for r in csv.DictReader(fh):
            rows[(r["scenario"], r["controller"], int(r["repeat"]))] = r
    return rows


def load_modes(d, scene):
    path = f"{HOME}/gz_runs/{d}/{scene}/launch_1.out"
    out, rules = [], []
    with open(path, errors="replace") as fh:
        for line in fh:
            m = LINE.search(line)
            if not m:
                continue
            t, msg = float(m.group(1)), m.group(2).strip()
            if msg.startswith("Rules("):
                rules.append((t, msg))
            else:
                out.append((t, msg))
    return out, rules


def blocked_where(truth, t0, t1):
    """metrics.blocked_events 와 같은 셈, 사건마다 (시작 sim t, x, y)를 돌려준다."""
    tr = [p for p in truth if t0 <= p[0] <= t1]
    ev, i = [], 0
    while i < len(tr):
        j = i
        while j < len(tr) and tr[j][0] - tr[i][0] < BLOCK_WIN:
            j += 1
        if j >= len(tr):
            break
        if max(math.dist(tr[i][1:3], p[1:3]) for p in tr[i:j + 1]) < BLOCK_M:
            ev.append((tr[i][0], tr[i][1], tr[i][2]))
            i = j
        else:
            i += 1
    return ev


def main():
    legs_out, cell_out = [], []
    lines_txt = []
    rules_info = {}
    for d in ("aisle_off", "aisle_on"):
        rows = load_csv(d)
        for scene in SCENES:
            modes, rules = load_modes(d, scene)
            rules_info[(d, scene)] = (len(rules), rules[0][1] if rules else None, len(modes))
            recs = []
            for fp in sorted(glob.glob(f"{HOME}/gz_runs/{d}/legs/{scene}_*.json")):
                rec = json.load(open(fp))
                recs.append(rec)
            recs.sort(key=lambda r: r["wall_t0"])
            n_on_total = sum(1 for _, m in modes if m.startswith("detour on"))
            lines_txt.append(f"== {d} {scene}: {len(recs)} legs, {n_on_total} detour-on lines in the whole run")
            for rec in recs:
                key = (rec["scenario"], rec["controller"], rec["repeat"])
                r = rows[key]
                w0, w1 = rec["wall_t0"], rec["wall_t1"]
                inside = [(t, m) for t, m in modes if w0 <= t <= w1]
                before = [(t, m) for t, m in modes if t < w0]
                start_mode = "detour" if before and before[-1][1].startswith("detour on") else "aisle"
                n_on = sum(1 for _, m in inside if m.startswith("detour on"))
                scale = rec["wall_s"] / (rec["t_end"] - rec["t_start"])
                bl = blocked_where(rec["truth"], rec["t_start"], rec["t_end"])
                bl_desc = []
                for t, x, y in bl:
                    wt = w0 + (t - rec["t_start"]) * scale  # sim -> 벽시계 선형 환산(근사)
                    def mode_at(tw):
                        prev = [m for tt, m in modes if tt <= tw]
                        return "detour" if prev and prev[-1].startswith("detour on") else "aisle"
                    wend = wt + BLOCK_WIN * scale
                    bl_desc.append(f"{t - rec['t_start']:.1f}s@({x:.2f},{y:.2f}) "
                                   f"mode={mode_at(wt)}->{mode_at(wend)}")
                name = f"{scene}_{rec['controller']}_{rec['repeat']}"
                status = rec["status"][:4]
                detail = "; ".join(f"{t - w0:.0f}s {m}" for t, m in inside)
                lines_txt.append(f"{name:34s} {status} start_mode {start_mode:6s} detour_on {n_on}  {detail}")
                legs_out.append({
                    "set": d, "scenario": scene, "controller": rec["controller"], "repeat": rec["repeat"],
                    "status": r["status"], "ok": b(r["ok"]), "end_err_m": f(r["end_err_m"]),
                    "time_s": f(r["time_s"]), "path_m": f(r["path_m"]),
                    "truth_in_band": b(r["truth_in_band"]), "plan_in_band": b(r["plan_in_band"]),
                    "collisions": int(r["collisions"]), "body_min_m": f(r["body_min_m"]),
                    "blocked": int(r["blocked"]), "blocked_where": " | ".join(bl_desc),
                    "rtf": f(r["rtf"]), "replaced": b(r["replaced"]), "start_ok": b(r["start_ok"]),
                    "retried": b(r["retried"]), "detour_on": n_on, "start_mode": start_mode,
                    "wall_t0": w0, "wall_t1": w1,
                })
    # 판별 표
    keys = list(legs_out[0].keys())
    with open(os.path.join(OUT, "legs_judged.csv"), "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=keys)
        w.writeheader()
        for row in sorted(legs_out, key=lambda r: (r["set"], r["scenario"], r["controller"], r["repeat"])):
            w.writerow(row)
    with open(os.path.join(OUT, "modes.txt"), "w") as fh:
        fh.write("\n".join(lines_txt) + "\n")

    # 칸별 요약
    def cell(d, c, s):
        return sorted([r for r in legs_out if r["set"] == d and r["controller"] == c and r["scenario"] == s],
                      key=lambda r: r["repeat"])

    summ = {}
    for no, d, c, s in CELLS:
        L = cell(d, c, s)
        ok = [r for r in L if r["ok"]]
        t_ok = [r["time_s"] for r in ok]
        x = {
            "cell": no, "set": d, "controller": SHORT[c], "scenario": s, "n": len(L),
            "success": len(ok),
            "truth_band": sum(1 for r in L if r["truth_in_band"] is True),
            "truth_wide": sum(1 for r in L if r["truth_in_band"] is False),
            "truth_none": sum(1 for r in L if r["truth_in_band"] is None),
            "plan_band": sum(1 for r in L if r["plan_in_band"] is True),
            "plan_none": sum(1 for r in L if r["plan_in_band"] is None),
            "ok_and_band": sum(1 for r in L if r["ok"] and r["truth_in_band"] is True
                               and r["start_mode"] == "aisle"),
            "detour_ge1": sum(1 for r in L if r["detour_on"] >= 1),
            "detour_ge3": sum(1 for r in L if r["detour_on"] >= 3),
            "detour_success": sum(1 for r in L if r["ok"] and r["truth_in_band"] is False and r["detour_on"] >= 1),
            "ok_not_detour_success": sum(1 for r in L if r["ok"] and not (r["truth_in_band"] is False
                                                                          and r["detour_on"] >= 1)),
            "contact_legs": sum(1 for r in L if r["collisions"] > 0),
            "blocked_legs": sum(1 for r in L if r["blocked"] > 0),
            "blocked_events": sum(r["blocked"] for r in L),
            "rtf_lt09": sum(1 for r in L if r["rtf"] is not None and r["rtf"] < 0.9),
            "rtf_min": min(r["rtf"] for r in L if r["rtf"] is not None),
            "start_detour": sum(1 for r in L if r["start_mode"] == "detour"),
            "replaced": sum(1 for r in L if r["replaced"]),
            "mean_time_ok": st.mean(t_ok) if t_ok else None,
            "sd_time_ok": st.stdev(t_ok) if len(t_ok) > 1 else None,
            "mean_time_all": st.mean(r["time_s"] for r in L),
            "median_time_all": st.median(r["time_s"] for r in L),
            "median_time_ok": st.median(t_ok) if t_ok else None,
            "median_path_all": st.median(r["path_m"] for r in L),
            "median_path_ok": st.median(r["path_m"] for r in ok) if ok else None,
            "min_body_m": min(r["body_min_m"] for r in L if r["body_min_m"] is not None),
        }
        summ[no] = x
    with open(os.path.join(OUT, "cells.json"), "w") as fh:
        json.dump(summ, fh, indent=1)

    out = []
    p = out.append
    p("# 칸별 요약 (analyze.py)")
    hdr = ["cell", "set", "controller", "scenario", "n", "success", "truth_band", "truth_wide", "truth_none",
           "plan_band", "ok_and_band", "detour_ge1", "detour_ge3", "detour_success", "contact_legs",
           "blocked_legs", "blocked_events", "rtf_lt09", "rtf_min", "start_detour", "replaced",
           "mean_time_ok", "sd_time_ok", "median_time_all", "median_time_ok", "median_path_all", "min_body_m"]
    p("\t".join(hdr))
    for no in sorted(summ):
        p("\t".join(f"{summ[no][h]:.3f}" if isinstance(summ[no][h], float) else str(summ[no][h]) for h in hdr))

    p("\n# 4절 실시간 비: 칸마다 0.9 미만 판 수가 2를 넘는가")
    for no in sorted(summ):
        p(f"cell {no}: rtf<0.9 {summ[no]['rtf_lt09']} (min {summ[no]['rtf_min']:.3f}) -> "
          f"{'다시 돌기 필요' if summ[no]['rtf_lt09'] > 2 else '다시 돌기 없음'}")

    p("\n# 5.1 끈 RPP 칸(1, 2)과 TT-55 기준선")
    base_ok = True
    for no, s in ((1, "f_cart"), (2, "h_block")):
        x, t = summ[no], TT55[s]
        # 기준 문서: '구간 시간 중앙값', '달린 길 중앙값' -> 칸의 10판 전체 중앙값(TT-55 final/legs.csv 중앙값과 같은 방식으로)
        ch = {
            "success>=9": x["success"] >= 9,
            "contact_legs==0": x["contact_legs"] == 0,
            f"median_time {x['median_time_all']:.2f} in {t['time']}±15% "
            f"[{t['time'] * 0.85:.2f},{t['time'] * 1.15:.2f}]":
                t["time"] * 0.85 <= x["median_time_all"] <= t["time"] * 1.15,
            f"median_path {x['median_path_all']:.3f} in {t['path']}±10% "
            f"[{t['path'] * 0.9:.3f},{t['path'] * 1.1:.3f}]":
                t["path"] * 0.9 <= x["median_path_all"] <= t["path"] * 1.1,
            f"truth_band {x['truth_band']} vs TT-55 {t['truth']} (|diff|<=2)": abs(x["truth_band"] - t["truth"]) <= 2,
        }
        for k, v in ch.items():
            p(f"cell {no} {s}: {k}: {'OK' if v else 'FAIL'}")
            base_ok &= v
    p(f"5.1 결론: {'기준선과 같은 수준' if base_ok else '기준선과 다름 (켠 칸 판정은 하되 기준선과 견주지 않음)'}")

    p("\n# 5.2 켠 칸 판정")
    for c, fc, hb, off_hb in (("RPP", 5, 6, 2), ("MPPI L1", 7, 8, 4)):
        F, H, O = summ[fc], summ[hb], summ[off_hb]
        f_pass = F["ok_and_band"] >= 8 and F["success"] >= 9 and F["contact_legs"] == 0
        h_pass = (H["success"] >= 9 and H["contact_legs"] == 0 and H["ok_not_detour_success"] == 0)
        p(f"[{c}] f_cart(cell {fc}): ok&truth_band {F['ok_and_band']}/10 (>=8), success {F['success']}/10 (>=9), "
          f"contact_legs {F['contact_legs']} (==0) -> {'PASS' if f_pass else 'FAIL'}")
        p(f"[{c}] h_block(cell {hb}): success {H['success']}/10 (>=9), contact_legs {H['contact_legs']} (==0), "
          f"detour_success {H['detour_success']}/{H['success']} success legs, success legs not detour-success "
          f"{H['ok_not_detour_success']} (==0) -> {'PASS' if h_pass else 'FAIL'}")
        diff = H["mean_time_ok"] - O["mean_time_ok"]
        p(f"[{c}] detour cost: on h_block mean(ok) {H['mean_time_ok']:.2f} - off h_block mean(ok) "
          f"{O['mean_time_ok']:.2f} = {diff:.2f} s (<=15) -> {'OK' if diff <= 15 else '우회는 되지만 느리다'}; "
          f"(all-leg means {H['mean_time_all']:.2f} - {O['mean_time_all']:.2f} = "
          f"{H['mean_time_all'] - O['mean_time_all']:.2f})")
        for no in (fc, hb):
            X = summ[no]
            p(f"[{c}] cell {no}: detour>=3 legs {X['detour_ge3']} (<=1 ok) -> "
              f"{'OK' if X['detour_ge3'] <= 1 else '우회와 통로 사이를 오간다'}; blocked legs {X['blocked_legs']} "
              f"(<=2 ok) -> {'OK' if X['blocked_legs'] <= 2 else '멈춘 자리와 모드 적기'}; start_detour {X['start_detour']}")
        verdict = ("통로 먼저, 막히면 우회가 Gazebo에서 된다" if f_pass and h_pass else
                   f"f_cart 통로 통과 {'채움' if f_pass else '못 채움'}, h_block 막히면 우회 {'채움' if h_pass else '못 채움'}")
        p(f"[{c}] 판정: {verdict}")

    p("\n# 판별 (모든 칸)")
    for no, d, c, s in CELLS:
        p(f"-- cell {no} {d} {SHORT[c]} {s}")
        for r in cell(d, c, s):
            p(f"  rep {r['repeat']}: {r['status'][:4]} ok={r['ok']} t={r['time_s']:.2f} path={r['path_m']:.3f} "
              f"truth_band={r['truth_in_band']} plan_band={r['plan_in_band']} detour_on={r['detour_on']} "
              f"start={r['start_mode']} contacts={r['collisions']} body_min={r['body_min_m']:.3f} "
              f"blocked={r['blocked']} rtf={r['rtf']:.3f} end_err={r['end_err_m']:.3f} "
              f"replaced={r['replaced']} {('blocked_at ' + r['blocked_where']) if r['blocked_where'] else ''}")

    p("\n# 빌드 확인 (launch_1.out 의 Rules 줄)")
    for (d, s), (n, first, nm) in rules_info.items():
        p(f"{d} {s}: Rules lines {n}, mode lines {nm}, first: {first}")
    text = "\n".join(out) + "\n"
    open(os.path.join(OUT, "summary.txt"), "w").write(text)
    sys.stdout.write(text)

    # README에 그대로 넣을 표 (손으로 옮겨 적지 않게)
    def fx(v, n=2):
        return "-" if v is None else f"{v:.{n}f}"

    md = ["| 칸 | controller | `aisle_first` | 장면 | 성공 | 실제 통로 판(`truth_in_band`) | 실제 넓은 곳 판 | 판정 못 함 | "
          "계획 통로 판(참고) | DETOUR ≥ 1 판 | DETOUR ≥ 3 판 | 우회 성공 판 | 접촉 판 | 10 s 멈춤 판(사건) | "
          "시간 평균 ± sd s (성공 판) | 시간 중앙값 s | 달린 길 중앙값 m | 몸 여유 최솟값 m | 실시간 비 0.9 미만 판 (최솟값) | "
          "시작 모드 우회 판 |",
          "|" + "---|" * 20]
    for no, d, c, s in CELLS:
        X = summ[no]
        md.append(f"| {no} | {SHORT[c]} | {'켬' if d == 'aisle_on' else '끔'} | `{s}` | {X['success']}/10 | "
                  f"{X['truth_band']}/10 | {X['truth_wide']}/10 | {X['truth_none']} | {X['plan_band']}/10 | "
                  f"{X['detour_ge1']} | {X['detour_ge3']} | {X['detour_success']} | {X['contact_legs']} | "
                  f"{X['blocked_legs']} ({X['blocked_events']}) | {fx(X['mean_time_ok'])} ± {fx(X['sd_time_ok'])} | "
                  f"{fx(X['median_time_all'])} | {fx(X['median_path_all'], 3)} | {fx(X['min_body_m'], 3)} | "
                  f"{X['rtf_lt09']} ({fx(X['rtf_min'], 3)}) | {X['start_detour']} |")
    legs_md = ["| 칸 | 판 | 상태 | 성공 | 시간 s | 달린 길 m | `truth_in_band` | `plan_in_band` | DETOUR 전환 | 시작 모드 | "
               "접촉 | 몸 여유 최솟값 m | 10 s 멈춤 | 실시간 비 | goal 오차 m |",
               "|" + "---|" * 15]
    for no, d, c, s in CELLS:
        for r in cell(d, c, s):
            rtf = fx(r["rtf"], 3) + (" **(0.9 미만)**" if r["rtf"] is not None and r["rtf"] < 0.9 else "")
            legs_md.append(f"| {no} | {r['repeat']} | {r['status']} | {'예' if r['ok'] else '아니오'} | "
                           f"{fx(r['time_s'])} | {fx(r['path_m'], 3)} | {r['truth_in_band']} | {r['plan_in_band']} | "
                           f"{r['detour_on'] if d == 'aisle_on' else '- (노드 없음)'} | {r['start_mode'] if d == 'aisle_on' else '-'} | "
                           f"{r['collisions']} | {fx(r['body_min_m'], 3)} | {r['blocked']} | {rtf} | "
                           f"{fx(r['end_err_m'], 3)} |")
    with open(os.path.join(OUT, "cells.md"), "w") as fh:
        fh.write("\n".join(md) + "\n")
    with open(os.path.join(OUT, "legs.md"), "w") as fh:
        fh.write("\n".join(legs_md) + "\n")


if __name__ == "__main__":
    main()
