"""넘김 정착 칸 분석과 판정(docs/mppi_settle_criteria_2026-12-04.md 3 · 4 · 5절). 칸 폴더는 바꾸지 않는다.
  python3 settle_analyze.py --root <원자료>/sim --out <저장소>/results/2026-12-04/mppi_settle/sim \
      [--oe3 ST_oe3] [--box ST_e3box] [--no-handoff]
  python3 settle_analyze.py --valid-settle <칸>/<장면>   # 정착 요약 줄 확인만(연기 판용). 유효하면 0
- 칸마다 실시간 비 0.9 미만 판을 버리고 보충 칸(<칸>_r1)을 붙인다(a4_analyze.merge_cell).
- 구간 지표: tools/nav_bench/metrics.leg_metrics(주기 놓침은 그 구간의 원래 칸 launch 로그)와 settle_metrics.leg_settle.
- 넘김(넘길 때 |w|, 넘긴 뒤 지나침): a4_analyze.classify(handoff_classify.py를 칸 bag에). ROS 환경이 필요하다.
  --no-handoff면 건너뛴다(숫자로만 적는 항목이라 판정은 바뀌지 않는다).
- 유효 조건: <out>/<칸>/valid_<controller>.json(post_settle.sh가 g_valid.py로 만든다)의 valid.ok가 G와 G_settle에서 참,
  G_settle은 launch 로그의 정착 요약 줄이 handoffs > 0, settles > 0, G는 정착 요약 줄이 없음.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import re
import statistics
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[3]
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(REPO / "results" / "2026-12-03" / "mppi_a4" / "sim"))
sys.path.insert(0, str(REPO / "results" / "2026-12-03" / "mppi_0b6" / "sim"))
import a4_analyze as a4  # noqa: E402
import settle_metrics as stm  # noqa: E402

tp = a4.tp
sys.path.insert(0, str(a4.NAV))
import metrics as mt  # noqa: E402
import tune_report as tr  # noqa: E402

RPP = "FollowPathGoal"
G = "FollowPathMPPI_G"
GS = "FollowPathMPPI_G_settle"
ORDER = [GS, G, RPP]
DC = (G, GS)
REPS = 10
STALL_S = 10.0
CONTACT_M = tp.CONTACT_M
RTF_MIN = a4.RTF_MIN
W_HI = 0.4
SCENES = {"oe3": REPO / "docs" / "mppi_sim_tune_2026-12-02" / "oe3.yaml",
          "e3_box": REPO / "docs" / "mppi_sim_tune_2026-12-02" / "e3_box.yaml"}


def short(c):
    return "RPP" if c == RPP else c.replace("FollowPathMPPI_", "")


def f2(x, d=2):
    return "-" if x is None else f"{x:.{d}f}"


def mean(v):
    v = [x for x in v if x is not None]
    return statistics.fmean(v) if v else None


def quant(v, p):
    s = sorted(v)
    return s[min(len(s) - 1, int(p * len(s)))] if s else None


def cell_words(d: Path):
    return (d / "cell.txt").read_text(encoding="utf-8").splitlines()[0].split()


def cell_scene(d: Path):
    w = cell_words(d)
    return w[w.index("scenario") + 1]


def cell_ctls(d: Path):
    w = cell_words(d)
    return w[w.index("controllers") + 1:w.index("repeats")]


def stalled(r):
    return r["blocked"] > 0 or (r.get("stall_far_s") or 0) > STALL_S


# ---- 유효 조건 ----
def parse_settle(text: str, name: str):
    """마지막 정착 요약 줄의 값. 없으면 None."""
    found = None
    for line in text.splitlines():
        m = re.search(r"delay_comp_settle " + re.escape(name) + r": (.*)$", line)
        if m:
            found = m.group(1)
    if found is None:
        return None
    return {k: float(v) for k, v in re.findall(r"(\w+)=(-?[\d.]+)", found)}


def settle_ok(text: str, name: str):
    """G_settle: 줄이 있고 handoffs > 0, settles > 0이면 True, 줄이 없으면 None. G: 줄이 없으면 True."""
    s = parse_settle(text, name)
    if name == GS:
        if s is None or "handoffs" not in s or "settles" not in s:
            return None
        return s["handoffs"] > 0 and s["settles"] > 0
    return s is None


def launch_text(run: Path):
    return "\n".join(p.read_text(encoding="utf-8", errors="replace") for p in sorted(run.glob("launch_*.out")))


def cell_valid(root: Path, out_cell: Path, cell: str, scen: str):
    """{칸: {항목: True · False · None(모름)}}. 본 칸과 보충 칸(<칸>_r1, 돌린 것만)을 따로 본다."""
    out = {}
    for src, tag in ((cell, ""), (f"{cell}_r1", "r1_")):
        if not (root / src).is_dir():
            continue
        ctls = [c for c in cell_ctls(root / src) if c in DC] if tag else list(DC)
        text = launch_text(root / src / scen)
        v = {}
        for c in ctls:
            f = out_cell / f"valid_{tag}{c}.json"
            v[c] = json.loads(f.read_text(encoding="utf-8"))["valid"]["ok"] if f.is_file() else None
            v[f"{c}:settle"] = settle_ok(text, c)
        if tag:
            f = out_cell / "valid_r1_odom.json"
            v["odom"] = json.loads(f.read_text(encoding="utf-8"))["valid"]["odom_interval"] if f.is_file() else None
        out[src] = v
    return out


def settle_summary(root: Path, cell: str, scen: str):
    """칸 launch 로그의 G_settle 정착 요약 줄(숫자로만)."""
    return {src: parse_settle(launch_text(root / src / scen), GS)
            for src in (cell, f"{cell}_r1") if (root / src / scen).is_dir()}


# ---- 칸 ----
def mt_cfg(scen):
    import movers as mv
    return mv.load(SCENES[scen])


def cell_rows(root: Path, cell: str):
    scen = cell_scene(root / cell)
    cfg = {**mt_cfg(scen), "cmd_period_s": 0.05}
    body, statics = mt.footprint(), mt.arena_rects()
    used, info = a4.merge_cell(root, cell)
    missed, rows = {}, []
    for rec, src in used:
        if src not in missed:
            missed[src] = tr.cell_missed(root / src / "legs")
        row = mt.leg_metrics(rec, cfg, body, statics, missed=missed[src])
        row.update(stm.leg_settle(rec))
        row["compute_ms"] = [c[2] for c in rec.get("compute", [])
                             if c[1] == rec["controller"] and rec["t_start"] <= c[0] <= rec["t_end"]]
        row["source"] = src
        rows.append(row)
    return scen, rows, info, used


def handoff_stats(hrows):
    """handoff_classify 줄 → 넘길 때 |w| · 넘긴 뒤 지나침(숫자로만)."""
    if not hrows:
        return {"n": 0}
    w = [abs(a4.fnum(r["w_odom_h"])) for r in hrows]
    wc = [abs(a4.fnum(r["w_cmd_h"])) for r in hrows]
    ov = [math.degrees(a4.fnum(r["overshoot_size"])) for r in hrows]
    return {"n": len(hrows), "w_odom_mean": mean(w), "w_odom_p50": statistics.median(w),
            "w_hi_frac": sum(x >= W_HI for x in w) / len(w), "w_cmd_mean": mean(wc),
            "over_deg_mean": mean(ov), "over_deg_p50": statistics.median(ov), "over_deg_max": max(ov),
            "overshoot_frac": sum(r["class"] == "overshoot" for r in hrows) / len(hrows)}


def ctl_stats(rows, scen, handoffs=None):
    legs = tp.SCENE_LEGS.get(scen, ("",))
    handoffs = handoffs or {}
    out = {}
    for c in [c for c in ORDER if any(r["controller"] == c for r in rows)]:
        rs = [r for r in rows if r["controller"] == c]
        dc = c in DC
        comp = [x for r in rs for x in r["compute_ms"]]
        fast = [r for r in rs if r.get("rtf") is not None and r["rtf"] >= RTF_MIN]
        waits = [w for r in rs for w in (r["settle_waits"] or [])]
        s = {"legs": len(rs), "ok": sum(bool(r["ok"]) for r in rs), "complete": tp.complete(rs, legs, REPS),
             "extra": len(rs) > REPS * len(legs), "stalled": sum(stalled(r) for r in rs),
             "contact": sum(r["body_min_m"] is not None and r["body_min_m"] <= CONTACT_M for r in rs),
             "unknown": sum(r["body_min_m"] is None or r["time_s"] is None or (dc and r["reint_s"] is None)
                            for r in rs),
             "time_mean": mean(r["time_s"] for r in rs if r["ok"]),
             "reint_mean": mean(r["reint_s"] for r in rs) if dc else None,
             "reint_list": [r["reint_s"] for r in rs] if dc else [],
             "settle_s": mean(r["settle_s"] for r in rs) if dc else None,
             "settle_n": sum(r["settle_n"] or 0 for r in rs) if dc else None,
             "wait_mean": mean(waits), "wait_max": max(waits) if waits else None,
             "missed": None if any(r.get("missed_loops") is None for r in fast) else sum(r["missed_loops"] for r in fast),
             "missed_legs": len(fast),
             "comp_p50": quant(comp, 0.5), "comp_p95": quant(comp, 0.95),
             "comp_max": max(comp) if comp else None, "comp_over50": sum(x > 50.0 for x in comp),
             "handoff": handoff_stats(handoffs.get(c, [])) if dc else None, "dir": {}}
        for d in legs:
            rd = [r for r in rs if r["leg"] == d]
            s["dir"][d] = {"n": len(rd), "times": [r["time_s"] for r in rd if r["ok"]],
                           "reint_mean": mean(r["reint_s"] for r in rd) if dc else None,
                           "reint_n": sum(r["reint_n"] or 0 for r in rd) if dc else None,
                           "settle_s": mean(r["settle_s"] for r in rd) if dc else None}
        out[c] = s
    return out


# ---- 판정 (4절) ----
def judge(oe3, box, valid):
    """oe3 · box = ctl_stats 결과(없으면 None), valid = {칸: {항목: True/False/None}}."""
    out = {"why": []}
    cells = [("oe3", oe3), ("e3_box", box)]
    for name, st in cells:
        if st is None or GS not in st:
            out["why"].append(f"{name} 칸에 G_settle 없음")
    have = [(n, st[GS]) for n, st in cells if st is not None and GS in st]
    c1 = all(s["ok"] == s["legs"] for _, s in have)
    c2 = all(s["stalled"] == 0 for _, s in have)
    c3 = all(s["contact"] == 0 for _, s in have)
    for name, st in cells:
        for c in ORDER:
            if st is not None and (c not in st or not st[c]["complete"]):
                out["why"].append(f"{name} 칸 {short(c)} 구간 모자람(방향마다 {REPS}판)")
    if c1 and (len(have) < len(cells) or not all(s["complete"] for _, s in have)):
        c1 = None
    c4 = c5 = None
    if oe3 is not None and GS in oe3 and G in oe3:
        a, b = oe3[GS], oe3[G]
        # 4 · 5번은 두 controller 모두 구간이 다 있고(10판 그대로), 값을 모르는 구간이 없고,
        # G에 실패 구간이 없을 때만 견준다. 아니면 모름(부분 평균으로 미달을 내지 않는다)
        comparable = (a["complete"] and b["complete"] and not a["extra"] and not b["extra"]
                      and not a["unknown"] and not b["unknown"] and b["ok"] == b["legs"])
        if b["ok"] != b["legs"]:
            out["why"].append("oe3 칸 G 실패 구간 있음")
        if comparable:
            c4 = a["reint_mean"] < b["reint_mean"]
            out["reint"] = [a["reint_mean"], b["reint_mean"]]
            if a["ok"] == a["legs"]:
                c5 = a["time_mean"] <= b["time_mean"]
                out["time"] = [a["time_mean"], b["time_mean"]]
    else:
        out["why"].append("oe3 칸에 G 또는 G_settle 없음")
    for name, st in cells:
        for c in (GS, G):
            if st is not None and c in st:
                if st[c]["unknown"]:
                    out["why"].append(f"{name} 칸 {short(c)} 값을 모르는 구간 있음")
                if st[c]["extra"]:
                    out["why"].append(f"{name} 칸 {short(c)} 구간이 10판보다 많음")
    for cell, v in valid.items():
        for k, x in v.items():
            if x is not True:
                out["why"].append(f"{cell} {k} 유효 조건 {'못 채움' if x is False else '모름'}")
    out["items"] = {"1": c1, "2": c2, "3": c3, "4": c4, "5": c5}
    out["failed"] = [k for k, x in out["items"].items() if x is False]
    out["grade"] = "미달" if out["failed"] else (f"판정 못 함({out['why'][0]})" if out["why"] else "통과")
    return out


# ---- 표 ----
def tables(cells, verdict, valid, summaries):
    y = lambda b: "모름" if b is None else ("채움" if b else "못 채움")  # noqa: E731
    it = verdict["items"]
    rm, tm = verdict.get("reint", [None, None]), verdict.get("time", [None, None])
    L = ["# 넘김 정착 칸 요약 (settle_analyze.py가 만든다)", "",
         "- 기준: `docs/mppi_settle_criteria_2026-12-04.md` 3 · 4 · 5절.", "", "## 판정 (G_settle)", "",
         "| 1 성공 20/20 · 20/20 | 2 10 s 멈춤 0 | 3 접촉 0 | 4 oe3 재개입 < G (G_settle · G s/구간)"
         " | 5 oe3 평균 ≤ G (G_settle · G s) | 판정 |", "|---|---|---|---|---|---|",
         f"| {y(it['1'])} | {y(it['2'])} | {y(it['3'])} | {y(it['4'])} ({f2(rm[0])} · {f2(rm[1])})"
         f" | {y(it['5'])} ({f2(tm[0], 1)} · {f2(tm[1], 1)}) | **{verdict['grade']}** |"]
    if verdict["why"]:
        L += ["", "- 판정 못 함 까닭: " + "; ".join(dict.fromkeys(verdict["why"]))]
    L += ["", "## 유효 조건", ""]
    for cell, v in valid.items():
        L.append(f"- {cell}: " + ", ".join(f"{short(k)} {y(x)}" for k, x in v.items()))
    L += ["", "## 정착 요약 줄 (G_settle, 칸 launch 로그)", ""]
    for cell, s in summaries.items():
        L.append(f"- {cell}: {s if s else '없음'}")
    for cell, (scen, st, info) in cells.items():
        L += ["", f"## {cell} ({scen})", "",
              "| controller | 성공 | 시간 s (방향별 평균 ± SE) | RPP 대비 s (방향별, 2 SE, 비) | G_settle − G s (방향별, 2 SE)"
              " | 10 s 멈춤 | 접촉 | 재개입 s/구간 (방향별 s/구간 · 수) | 기다린 시간 s/구간 (토막 수, 평균 · 최대 s)"
              " | 주기 놓침 /구간 (합 / rtf ≥ 0.9 구간) | compute ms p50 · p95 · 최대 (> 50) |", "|" + "---|" * 11]
        for c, s in st.items():
            tt = ", ".join(f"{d} {f2(a4.mean_se(x['times'])[0], 1)} ± {f2(a4.mean_se(x['times'])[1], 1)}"
                           for d, x in s["dir"].items())
            rp = vg = "-"
            if RPP in st and c != RPP:
                parts = []
                for d, x in s["dir"].items():
                    dd, se = tp.welch(x["times"], st[RPP]["dir"][d]["times"])
                    mr = mean(st[RPP]["dir"][d]["times"])
                    ratio = None if not x["times"] or not mr else mean(x["times"]) / mr
                    parts.append(f"{d} {f2(dd, 1)} ({f2(None if se is None else 2 * se, 1)}, {f2(ratio)})")
                rp = ", ".join(parts)
            if c == GS and G in st:
                vg = ", ".join(f"{d} {f2(w[0], 1)} ({f2(None if w[1] is None else 2 * w[1], 1)})"
                               for d, x in s["dir"].items() for w in [tp.welch(x["times"], st[G]["dir"][d]["times"])])
            ri = "-" if c == RPP else (f"{f2(s['reint_mean'])} (" + ", ".join(
                f"{d} {f2(x['reint_mean'])} · {x['reint_n']}" for d, x in s["dir"].items()) + ")")
            wt = "-" if c == RPP else f"{f2(s['settle_s'])} ({s['settle_n']}, {f2(s['wait_mean'])} · {f2(s['wait_max'])})"
            per = None if s["missed"] is None or not s["missed_legs"] else s["missed"] / s["missed_legs"]
            L.append(f"| {short(c)} | {s['ok']}/{s['legs']} | {tt} | {rp} | {vg} | {s['stalled']} | {s['contact']}"
                     f" | {ri} | {wt} | {f2(per)} ({s['missed'] if s['missed'] is not None else '모름'} / {s['missed_legs']})"
                     f" | {f2(s['comp_p50'])} · {f2(s['comp_p95'])} · {f2(s['comp_max'])} ({s['comp_over50']}) |")
        L += ["", "넘김 (handoff_classify.py, 넘김 = 회전 · 정착 명령 조각 뒤 첫 v ≠ 0 명령):", "",
              "| controller | 넘김 수 | 넘길 때 \\|odom w\\| 평균 · 가운데 | \\|w\\| ≥ 0.4 비율 | 넘길 때 \\|명령 w\\| 평균"
              " | 넘긴 뒤 지나침 ° 평균 · 가운데 · 최대 | 지나침 꼴 비율 |", "|---|---|---|---|---|---|---|"]
        for c, s in st.items():
            h = s["handoff"]
            if not h:
                continue
            if not h.get("n"):
                L.append(f"| {short(c)} | 0 | - | - | - | - | - |")
                continue
            L.append(f"| {short(c)} | {h['n']} | {f2(h['w_odom_mean'])} · {f2(h['w_odom_p50'])} | {f2(h['w_hi_frac'])}"
                     f" | {f2(h['w_cmd_mean'])} | {f2(h['over_deg_mean'], 1)} · {f2(h['over_deg_p50'], 1)} ·"
                     f" {f2(h['over_deg_max'], 1)} | {f2(h['overshoot_frac'])} |")
        L += ["", f"- 실시간 비: 버린 판 {len(info['dropped'])}개 {info['dropped'] or ''}, 붙인 판 {info['added'] or '없음'},"
              f" 못 채운 판 {dict(info['short']) or '없음'}, 실시간 비를 모르는 구간 {info['legs_without_rtf']}"]
    return L


def write_csv(path, rows):
    keys = [k for k in rows[0] if k not in ("compute_ms",)]
    with open(path, "w", newline="", encoding="utf-8") as fh:
        w = csv.DictWriter(fh, fieldnames=keys, extrasaction="ignore", lineterminator="\n")
        w.writeheader()
        for r in rows:
            w.writerow({k: (json.dumps(v) if isinstance(v, list) else v) for k, v in r.items() if k in keys})


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--root", type=Path)
    ap.add_argument("--out", type=Path)
    ap.add_argument("--oe3", default="ST_oe3")
    ap.add_argument("--box", default="ST_e3box")
    ap.add_argument("--no-handoff", action="store_true")
    ap.add_argument("--valid-settle", type=Path, help="이 <칸>/<장면>의 정착 요약 줄만 본다(G_settle 켬, G 끔)")
    a = ap.parse_args(argv)
    if a.valid_settle:
        text = launch_text(a.valid_settle)
        on, off = settle_ok(text, GS), settle_ok(text, G)
        print(f"G_settle settle line: {on} ({parse_settle(text, GS)}), G has no settle line: {off}")
        return 0 if on and off else 1
    if not (a.root and a.out):
        ap.error("--root and --out are required")
    root, out = a.root.resolve(), a.out.resolve()
    cells, stats, valid, summaries = {}, {}, {}, {}
    for cell in (a.oe3, a.box):
        if not (root / cell / "legs").is_dir():
            continue
        scen, rows, info, used = cell_rows(root, cell)
        co = out / cell
        co.mkdir(parents=True, exist_ok=True)
        if rows:
            write_csv(co / "settle_legs.csv", rows)
        handoffs = None
        if not a.no_handoff:
            hd = co / "handoff"
            hd.mkdir(exist_ok=True)
            handoffs = a4.classify(root, cell, scen, used, hd)
        st = ctl_stats(rows, scen, handoffs)
        cells[cell] = (scen, st, info)
        stats[scen] = st
        valid.update(cell_valid(root, co, cell, scen))
        summaries.update(settle_summary(root, cell, scen))
    verdict = judge(stats.get("oe3"), stats.get("e3_box"), valid)
    L = tables(cells, verdict, valid, summaries)
    out.mkdir(parents=True, exist_ok=True)
    (out / "summary.md").write_text("\n".join(L) + "\n", encoding="utf-8")
    dump = {"verdict": verdict, "valid": valid, "settle_summary": summaries,
            "cells": {k: {"scen": s, "merge": i, "stats": st} for k, (s, st, i) in cells.items()}}
    (out / "summary.json").write_text(json.dumps(dump, ensure_ascii=False, indent=1, default=str), encoding="utf-8")
    print("\n".join(L))
    return 0


if __name__ == "__main__":
    sys.exit(main())
