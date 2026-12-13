"""A3f + Lattice 합친 짧은 확인 판정(기준 11.7절).

  python3 al_judge.py --root ~/gz_runs/mppi_v2_2026-12-09/sim --out DIR [--cells AL_wide ...]

장면마다 5판, 10.2절 시연 기준 다섯(성공 전부 · 접촉 0 · 10 s 멈춤 0 · 회전 ≤ RPP + 1.0 s · 지나침 평균 ≤ 15°).
RPP는 오늘 같은 장면의 RPP + NavFn 칸을 가져온다(V4s 셋은 이 사슬 칸, oo_oi는 라티스 4차 칸, 없으면 3차 칸).
V4s_two는 카트 옆 통과 판 4/5 이상(11.3절 8/10과 같은 비율). 출발 전 제자리 회전 시간은 기록만 한다.
끝 코드: 0 = 다음 장면, 1 = 미달 또는 판정 못 함(멈추고 보고), 2 = 쓰는 법 오류."""
import argparse
import json
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import v2_analyze as va  # noqa: E402

REPO = HERE.parents[3]
MAIN = va.BASE + "_A3_e_f"
RPP = va.RPP
REPS_AL = 5
PASS_MIN_AL = 4
MOVE_M = 0.02  # 라티스 4차 gz_summary.start_turn과 같은 출발 문턱
CELLS = {"AL_wide": "v4s_wide", "AL_two": "v4s_two", "AL_hall": "v4s_hall", "AL_oo_oi": "oo_oi"}
V2_SIM = Path.home() / "gz_runs" / "mppi_v2_2026-12-09" / "sim"
LAT = [Path.home() / "gz_runs" / d for d in ("lattice_gz4_2026-12-10", "lattice_gz3_2026-12-10")]
REF = {"AL_wide": [(V2_SIM, "V4s_wide")], "AL_two": [(V2_SIM, "V4s_two")], "AL_hall": [(V2_SIM, "V4s_hall")],
       "AL_oo_oi": [(d, "oo_oi__navfn") for d in LAT]}
OO_OI = REPO / "results" / "2026-12-10" / "lattice_gz4" / "scenes" / "oo_oi.yaml"
if not OO_OI.exists():  # 합친 브랜치 밖에서 돌릴 때(라티스 worktree의 같은 파일)
    OO_OI = Path.home() / "ros2camp" / "wt" / "lattice-1209" / "results" / "2026-12-10" / "lattice_gz4" / "scenes" / "oo_oi.yaml"
va.sa.SCENES.setdefault("oo_oi", OO_OI)


SHIM = Path.home() / "gz_runs" / "mppi_v2_2026-12-09" / "ref_shim"


def ref_cell(cell):
    """RPP 기준 칸. 라티스 칸은 cell.txt가 없어 읽기 전용 자리(링크 + cell.txt)를 따로 만든다(남의 폴더는 안 건드림)."""
    for root, name in REF[cell]:
        d = root / name
        if not (d / "legs").is_dir():
            continue
        if (d / "cell.txt").exists():
            return root, name
        shim = SHIM / root.name / name
        (shim / "legs").mkdir(parents=True, exist_ok=True)
        goal = va.sa.mt_cfg(CELLS[cell])["goal"]
        if not (shim / CELLS[cell]).exists() and (d / CELLS[cell]).is_dir():  # launch 로그(주기 놓침)는 링크로
            (shim / CELLS[cell]).symlink_to(d / CELLS[cell])
        for f in sorted((d / "legs").glob("*.json")):  # 라티스 bench 기록에 없는 goal · leg를 장면 파일에서 채운 사본
            rec = json.loads(f.read_text(encoding="utf-8"))
            rec.setdefault("goal", goal)
            rec.setdefault("leg", "")
            rec.setdefault("compute", [])
            rec.setdefault("kept", rec.get("kept_plans", []))
            (shim / "legs" / f.name).write_text(json.dumps(rec), encoding="utf-8")
        reps = len({p.stem.rsplit("_", 1)[-1] for p in (d / "legs").glob(f"{CELLS[cell]}_{RPP}_*.json")})
        (shim / "cell.txt").write_text(f"cell {name} scenario {CELLS[cell]} controllers {RPP} repeats {reps}\n"
                                       f"source {d}\n", encoding="utf-8")
        return shim.parent, name
    return None, None


def start_turn(rec, turn_wz):
    """goal 뒤 참값이 MOVE_M 넘게 움직일 때까지의 시간과 그 안의 제자리 회전 시간(s)."""
    mt = va.sa.mt
    t0, t1 = rec["t_start"], rec["t_end"]
    truth = mt.within(rec["truth"], t0, t1)
    if not truth:
        return None, None
    first = truth[0][1:3]
    moved = next((p[0] for p in truth if math.dist(p[1:3], first) > MOVE_M), t1)
    return moved - t0, mt.time_split(mt.within(rec.get("cmd") or [], t0, moved), t0, moved, turn_wz)["turn_s"]


def judge(scen, s, r):
    """다섯 항목 {번호: True · False · None}과 까닭 목록."""
    it, why = {}, []
    need = REPS_AL * len(va.tp.SCENE_LEGS.get(scen, ("",)))
    if s is None:
        return {k: None for k in "12345"}, [f"{scen}: {va.short(MAIN)} 판 없음"]
    if s["legs"] < need:
        why.append(f"{scen}: 판 {s['legs']}/{need}(실시간 비로 버린 판 등, 보충 먼저)")
    it["1"] = s["ok"] == s["legs"] if s["legs"] else None
    it["2"] = None if s["unknown"] else s["contact"] == 0
    it["3"] = s["stalled"] == 0
    if r is None or not r["legs"]:
        it["4"] = None
        why.append(f"{scen}: RPP 기준 칸 없음")
    else:
        it["4"] = s["turn_mean"] <= r["turn_mean"] + va.DEMO_TURN_MARGIN_S
    if s["over_mean"] is None or not s["handoff_n"]:
        it["5"] = None
        why.append(f"{scen}: 지나침 모름(잰 넘김 0)")
    else:
        it["5"] = s["over_mean"] <= va.DEMO_OVER_MAX_DEG
    if scen in va.V4S_TWO_SCENES:
        n = s.get("passby_n")
        if n is None:
            why.append(f"{scen}: 카트 옆 통과 판 모름")
        elif n < PASS_MIN_AL:
            why.append(f"{scen}: 카트 옆 통과 판 {n}/{s['legs']} < {PASS_MIN_AL}")
    return it, why


def grade(it, why):
    if any(v is False for v in it.values()):
        return "미달"
    if why or any(v is None for v in it.values()):
        return "판정 못 함"
    return "통과"


def one_cell(root, cell, out):
    scen = CELLS[cell]
    _, rows, _, used = va.cell_rows(root, cell)
    keep = [i for i, (r, _) in enumerate(used) if r["controller"] == MAIN]
    rows, used = [rows[i] for i in keep], [used[i] for i in keep]
    rroot, rname = ref_cell(cell)
    rrows, rused = [], []
    if rroot is not None:
        _, rr, _, ru = va.cell_rows(rroot, rname)
        k2 = [i for i, (r, _) in enumerate(ru) if r["controller"] == RPP]
        rrows, rused = [rr[i] for i in k2], [ru[i] for i in k2]
    co = out / cell
    hd = co / "handoff"
    hd.mkdir(parents=True, exist_ok=True)
    handoffs = va.classify(root, scen, used, hd)
    st = va.ctl_stats(rows + rrows, scen, handoffs, va.skip_counts(hd))
    s, r = st.get(MAIN), st.get(RPP)
    it, why = judge(scen, s, r)
    turn_wz = va.sa.mt_cfg(scen)["turn_wz"]
    starts = {}
    for name, us in ((MAIN, used), (RPP, rused)):
        xs = [start_turn(rec, turn_wz) for rec, _ in us]
        starts[name] = {"wait_mean": va.mean([w for w, _ in xs if w is not None]) if xs else None,
                        "turn_mean": va.mean([t for _, t in xs if t is not None]) if xs else None, "n": len(xs)}
    src = None if rroot is None else rroot / rname
    if src is not None and (src / "cell.txt").read_text(encoding="utf-8").splitlines()[-1].startswith("source "):
        src = (src / "cell.txt").read_text(encoding="utf-8").splitlines()[-1].split(" ", 1)[1]
    return {"scene": scen, "items": it, "why": why, "grade": grade(it, why),
            "ref": None if src is None else str(src), "stats": {MAIN: s, RPP: r}, "start": starts}


def fmt(x, d=2):
    return "-" if x is None else f"{x:.{d}f}"


def table(res):
    mark = {True: "채움", False: "못 채움", None: "모름"}
    L = ["| 장면 | 1 성공 | 2 접촉 0 | 3 10 s 멈춤 0 | 4 회전 ≤ RPP + 1.0 (후보 · RPP) | 5 지나침 ≤ 15° | 출발 전 제자리 회전 s (후보 · RPP) | 판정 |",
         "|---|---|---|---|---|---|---|---|"]
    for cell, x in res.items():
        s, r, it = x["stats"][MAIN], x["stats"][RPP], x["items"]
        if s is None:
            L.append(f"| {x['scene']} | 판 없음 | | | | | | {x['grade']} |")
            continue
        L.append(f"| {x['scene']} | {mark[it['1']]} ({s['ok']}/{s['legs']}) | {mark[it['2']]} ({s['contact']}) | "
                 f"{mark[it['3']]} ({s['stalled']}) | {mark[it['4']]} ({fmt(s['turn_mean'])} · {fmt(r and r['turn_mean'])}) | "
                 f"{mark[it['5']]} ({fmt(s['over_mean'], 1)}°) | {fmt(x['start'][MAIN]['turn_mean'])} · "
                 f"{fmt(x['start'][RPP]['turn_mean'])} | **{x['grade']}** |")
    return L


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--root", type=Path, default=V2_SIM)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--cells", nargs="*", default=list(CELLS))
    a = ap.parse_args(argv)
    if any(c not in CELLS for c in a.cells):
        print(f"칸은 {list(CELLS)} 가운데서", file=sys.stderr)
        return 2
    res = {c: one_cell(a.root, c, a.out) for c in a.cells if (a.root / c / "legs").is_dir()}
    bad = [c for c, x in res.items() if x["grade"] != "통과"]
    head = (f"A3f + Lattice 확인(11.7절): {len(res)}장면 "
            + ("모두 통과" if not bad else f"멈춤 — {', '.join(f'{c} {res[c]['grade']}' for c in bad)}"))
    L = [f"**{head}**", "", *table(res), ""]
    for c, x in res.items():
        L += [f"- {c}: RPP 기준 칸 {x['ref']}" + (f"; 까닭 {'; '.join(x['why'])}" if x["why"] else "")]
    a.out.mkdir(parents=True, exist_ok=True)
    (a.out / "summary.md").write_text("\n".join(L) + "\n", encoding="utf-8")
    (a.out / "summary.json").write_text(json.dumps({"headline": head, "cells": res}, ensure_ascii=False, indent=1,
                                                   default=str), encoding="utf-8")
    print("\n".join(L))
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
