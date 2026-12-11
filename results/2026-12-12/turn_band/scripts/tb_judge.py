#!/usr/bin/env python3
"""감속 회전 구간 판 판정(docs/turn_band_shim_2026-12-12.md 2절). 칸 폴더는 바꾸지 않는다.
  python3 tb_judge.py --root ~/gz_runs/turn_band_2026-12-12/sim --out <결과 폴더> [--cell TB_drop]
- 유효 판: 실시간 비 ≥ 0.9, 모자라면 <칸>_r1에서 채움(a4_analyze.merge_cell, A3h와 같음). controller마다 5판.
- 구간 지표는 tools/nav_bench/metrics.leg_metrics 그대로(닿음 collisions, 몸 최소 거리 body_min_m, 시간 time_s, 성공 ok).
- 가던 중 제자리 회전: shim_metrics의 rot 조각 가운데 mid · other이고, 시작 때 출발 자리에서 0.05 m 밖인 것(2.1절).
- 0.5 s 넘는 멈춤: time_split의 멈춤 명령(|v| < 0.005, |w| < turn_wz) 덩어리가 0.5 s 넘음, 시작 때 goal arrive_m 안이면 뺌(2.1절).
"""
from __future__ import annotations

import argparse
import bisect
import json
import math
import statistics
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[3]
sys.path.insert(0, str(REPO / "results" / "2026-12-03" / "mppi_a4" / "sim"))
import a4_analyze as a4  # noqa: E402

sys.path.insert(0, str(a4.NAV))
import metrics as mt  # noqa: E402
import movers as mv  # noqa: E402
import shim_metrics as sm  # noqa: E402

SCENE = HERE.parent / "scenes" / "tb_drop.yaml"
CELL = "TB_drop"
A3G = "FollowPathMPPI_G_settle_A3_e_f_g"
TB = A3G + "_tb"
REPS = 5
SAFE_TOL_M = 0.005  # 몸 최소 거리 ≥ A3g − 이 값
START_M = 0.05  # 이 거리 안에서 시작한 rot 조각은 출발 회전
STOP_S = 0.5  # 이 시간을 넘는 멈춤 덩어리를 센다
MOVE_V, STOP_V = 1e-3, 0.005  # time_split과 같은 문턱(첫 움직임, 주행)


def within(rows, t0, t1):
    return [r for r in rows if t0 <= r[0] <= t1]


def in_drive_turns(rec):
    """가던 중 제자리 회전 조각 수. TimingShim compute_ms가 없으면(MPPI 판이 아님) None."""
    t0, t1 = rec["t_start"], rec["t_end"]
    compute_t = sorted(c[0] for c in rec.get("compute", []) if c[1] == rec["controller"] and t0 <= c[0] <= t1)
    truth = within(rec["truth"], t0, t1)
    if not compute_t or not truth:
        return None
    cmd = within(rec["cmd"], t0, t1)
    arr_t = [k[0] for k in within(rec.get("kept", []), t0, t1)]
    goal = rec["goal"]
    start = truth[0][1:3]
    labels = sm.label_cmds(cmd, compute_t)
    n = 0
    for i, _ in sm.episodes(cmd, labels):
        ts = cmd[i][0]
        pose = sm.pose_at(truth, ts)
        if math.hypot(goal["x"] - pose[0], goal["y"] - pose[1]) <= sm.XY_TOL:
            continue  # goal(도착)
        a = bisect.bisect_right(arr_t, ts) - 1
        if a == 0 and ts - arr_t[a] <= 0.3:
            continue  # first(첫 경로)
        if math.dist(pose[:2], start) < START_M:
            continue  # 출발 회전
        n += 1
    return n


def long_stops(rec, turn_wz, arrive_m):
    """0.5 s 넘는 멈춤 덩어리 수."""
    t0, t1 = rec["t_start"], rec["t_end"]
    cmd = within(rec["cmd"], t0, t1)
    truth = within(rec["truth"], t0, t1)
    goal = rec["goal"]
    first = next((c[0] for c in cmd if abs(c[1]) > MOVE_V or abs(c[2]) > MOVE_V), None)
    if first is None:
        return 0
    cmd = [c for c in cmd if c[0] >= first]

    def stop(c):
        return abs(c[1]) < STOP_V and abs(c[2]) < turn_wz

    n, i = 0, 0
    while i < len(cmd):
        if not stop(cmd[i]):
            i += 1
            continue
        j = i
        while j + 1 < len(cmd) and stop(cmd[j + 1]):
            j += 1
        end = cmd[j + 1][0] if j + 1 < len(cmd) else t1
        if end - cmd[i][0] > STOP_S:
            p = sm.pose_at(truth, cmd[i][0]) if truth else None
            if p is None or math.hypot(goal["x"] - p[0], goal["y"] - p[1]) > arrive_m:
                n += 1
        i = j + 1
    return n


def leg_rows(root: Path, cell: str, scene: Path = SCENE):
    cfg = {**mv.load(scene), "cmd_period_s": 0.05}
    body, statics = mt.footprint(), mt.arena_rects()
    used, info = a4.merge_cell(root, cell)
    # merge_cell은 실시간 비를 모르는 판(wall_s 없음)을 남긴다. 유효 판은 ≥ 0.9를 확인한 것만(기준 2.2절)
    info["unknown_rtf"] = sorted((r["controller"], r["repeat"]) for r, _ in used if a4.rtf(r) is None)
    used = [(r, s) for r, s in used if a4.rtf(r) is not None]
    rows = []
    for rec, src in used:
        m = mt.leg_metrics(rec, cfg, body, statics)
        m["turns_in_drive"] = in_drive_turns(rec)
        m["stops_over_0p5"] = long_stops(rec, cfg["turn_wz"], cfg["arrive_m"])
        m["source"] = src
        rows.append(m)
    return rows, info


def ctl_stats(rows, c):
    rs = [r for r in rows if r["controller"] == c]
    turns = [r["turns_in_drive"] for r in rs]
    gaps = [r["body_min_m"] for r in rs]
    return {"n": len(rs), "ok": sum(bool(r["ok"]) for r in rs),
            "turns": None if not rs or None in turns else sum(turns),
            "stops": sum(r["stops_over_0p5"] for r in rs),
            "collisions": sum(r["collisions"] for r in rs),
            "gap_min": None if not rs or None in gaps else min(gaps),
            "time_mean": statistics.fmean(r["time_s"] for r in rs) if rs else None}


def judge(g, t):
    """2.2절. 항목마다 (참 · 거짓 · None, 설명)과 등급."""
    items = {}
    if g["n"] != REPS or t["n"] != REPS:
        items["유효 판"] = (None, f"A3g {g['n']} · TB {t['n']}판(각 {REPS}판이어야 함)")
    else:
        items["유효 판"] = (True, f"각 {REPS}판")
    # 실패한 판이 있으면 미달, 실패는 없는데 판이 모자라면 모름
    ok = False if t["ok"] < t["n"] else (True if t["n"] == REPS else None)
    items["TB 성공 5/5(조임)"] = (ok, f"{t['ok']}/{t['n']}")
    if g["turns"] is None or t["turns"] is None:
        items["가던 중 제자리 회전 < A3g"] = (None, f"모름(A3g {g['turns']}, TB {t['turns']})")
    elif g["turns"] == 0:
        items["가던 중 제자리 회전 < A3g"] = (None, f"장면이 회전을 만들지 못함(A3g 0, TB {t['turns']})")
    else:
        items["가던 중 제자리 회전 < A3g"] = (t["turns"] < g["turns"], f"TB {t['turns']} · A3g {g['turns']}")
    if g["stops"] == 0:
        items["0.5 s 넘는 멈춤 < A3g"] = (None, f"A3g 멈춤 0(TB {t['stops']}), 받아들일지는 사용자 결정")
    else:
        items["0.5 s 넘는 멈춤 < A3g"] = (t["stops"] < g["stops"], f"TB {t['stops']} · A3g {g['stops']}")
    items["닿음 0"] = (t["collisions"] == 0, f"TB {t['collisions']}")
    if g["gap_min"] is None or t["gap_min"] is None:
        items["몸 최소 거리 ≥ A3g − 0.005"] = (None, "모름")
    else:
        items["몸 최소 거리 ≥ A3g − 0.005"] = (t["gap_min"] >= g["gap_min"] - SAFE_TOL_M,
                                         f"TB {t['gap_min']:.3f} · A3g {g['gap_min']:.3f} m")
    if g["time_mean"] is None or t["time_mean"] is None:
        items["구간 시간 ≤ A3g"] = (None, "모름")
    else:
        items["구간 시간 ≤ A3g"] = (t["time_mean"] <= g["time_mean"],
                                f"TB {t['time_mean']:.2f} · A3g {g['time_mean']:.2f} s")
    vals = [v for v, _ in items.values()]
    grade = "미달" if False in vals else ("판정 못 함" if None in vals else "통과")
    return items, grade


def mark(v):
    return {True: "채움", False: "**못 채움**", None: "판정 못 함"}[v]


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--root", type=Path, required=True)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--cell", default=CELL)
    a = ap.parse_args(argv)
    rows, info = leg_rows(a.root, a.cell)
    g, t = ctl_stats(rows, A3G), ctl_stats(rows, TB)
    items, grade = judge(g, t)
    a.out.mkdir(parents=True, exist_ok=True)
    keep = ("controller", "repeat", "source", "status", "ok", "time_s", "turns_in_drive", "stops_over_0p5",
            "collisions", "body_min_m", "turn_s", "stop_s", "rtf")
    legs = [{k: r.get(k) for k in keep} for r in rows]
    (a.out / "summary.json").write_text(json.dumps(
        {"grade": grade, "items": {k: [v, d] for k, (v, d) in items.items()}, "A3g": g, "TB": t,
         "merge": {k: str(v) for k, v in info.items()}, "legs": legs}, ensure_ascii=False, indent=1),
        encoding="utf-8")
    L = [f"# 감속 회전 구간 판정 ({a.cell})", "", f"**등급: {grade}**", "", "| 항목 | 판정 | 값 |", "|---|---|---|"]
    L += [f"| {k} | {mark(v)} | {d} |" for k, (v, d) in items.items()]
    L += ["", "| controller | 판 | 성공 | 시간 s | 가던 중 회전 | 0.5 s 멈춤 | 닿음 | 몸 최소 m | 실시간 비 |",
          "|---|---|---|---|---|---|---|---|---|"]
    for r in legs:
        f3 = (lambda x: "-" if x is None else f"{x:.3f}")
        L.append(f"| {'TB' if r['controller'] == TB else 'A3g'} | {r['repeat']} | {r['ok']} | {r['time_s']:.2f} | "
                 f"{r['turns_in_drive']} | {r['stops_over_0p5']} | {r['collisions']} | {f3(r['body_min_m'])} | "
                 f"{f3(r['rtf'])} |")
    L += ["", f"보충 · 뺀 판: {info}"]
    (a.out / "summary.md").write_text("\n".join(L) + "\n", encoding="utf-8")
    print("\n".join(L))
    return 0


if __name__ == "__main__":
    sys.exit(main())
