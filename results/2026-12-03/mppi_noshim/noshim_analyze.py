"""RotationShim 없는 칸 분석과 판정(docs/mppi_noshim_criteria_2026-12-03.md 3 · 4 · 5절). 칸 폴더는 바꾸지 않는다.
  python3 noshim_analyze.py --root <원자료>/sim --out <저장소>/results/2026-12-03/mppi_noshim/sim \
      [--oe3 NS_oe3] [--box NS_e3box]
  python3 noshim_analyze.py --valid-l1 <칸>/<장면>   # L1_noshim 요약 줄 확인만(연기 판용). 유효하면 0
- 칸마다 실시간 비 0.9 미만 판을 버리고 보충 칸(<칸>_r1)을 붙인다(a4_analyze.merge_cell, 0b-7과 같은 규칙).
- 구간 지표는 tools/nav_bench/metrics.leg_metrics(주기 놓침은 그 구간의 원래 칸 launch 로그)와 noshim_metrics.leg_noshim.
- 유효 조건: <out>/<칸>/valid_<controller>.json(post_noshim.sh가 g_valid.py로 만든다)의 valid.ok가 G와 G_noshim에서 참,
  L1_noshim은 칸 launch 로그의 요약 줄이 calls > 0, predicted = 0.
- 판정은 G_noshim 하나. L1_noshim은 "옛 실패 재현 / 재현 안 됨"을 적기만 한다.
"""
from __future__ import annotations

import argparse
import csv
import json
import statistics
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(REPO / "results" / "2026-12-03" / "mppi_a4" / "sim"))
sys.path.insert(0, str(REPO / "results" / "2026-12-03" / "mppi_0b6" / "sim"))
import a4_analyze as a4  # noqa: E402
import noshim_metrics as nm  # noqa: E402

tp = a4.tp
sys.path.insert(0, str(a4.NAV))
import metrics as mt  # noqa: E402
import tune_report as tr  # noqa: E402

RPP = "FollowPathGoal"
G = "FollowPathMPPI_G"
NS = "FollowPathMPPI_G_noshim"
L1NS = "FollowPathMPPI_L1_noshim"
ORDER = [NS, L1NS, G, RPP]
REPS = 10
STALL_S = 10.0
CONTACT_M = tp.CONTACT_M
RTF_MIN = a4.RTF_MIN
SCENES = {"oe3": REPO / "docs" / "mppi_sim_tune_2026-12-02" / "oe3.yaml",
          "e3_box": REPO / "docs" / "mppi_sim_tune_2026-12-02" / "e3_box.yaml"}


def short(c):
    return "RPP" if c == RPP else c.replace("FollowPathMPPI_", "")


def f2(x, d=2):
    return "-" if x is None else f"{x:.{d}f}"


def mean(v):
    v = [x for x in v if x is not None]
    return statistics.fmean(v) if v else None


def cell_scene(d: Path):
    words = (d / "cell.txt").read_text(encoding="utf-8").splitlines()[0].split()
    return words[words.index("scenario") + 1]


def stalled(r):
    return r["blocked"] > 0 or (r.get("stall_far_s") or 0) > STALL_S


# ---- 유효 조건 ----
def l1_summary_ok(text: str):
    """L1_noshim 요약 줄: calls > 0이고 predicted = 0이면 True, 줄이 없으면 None."""
    import g_valid
    s = g_valid.parse_summary(text, L1NS)
    if not s or "calls" not in s or "predicted" not in s:
        return None
    return s["calls"] > 0 and s["predicted"] == 0


def launch_text(run: Path):
    return "\n".join(p.read_text(encoding="utf-8", errors="replace") for p in sorted(run.glob("launch_*.out")))


def cell_ctls(d: Path):
    words = (d / "cell.txt").read_text(encoding="utf-8").splitlines()[0].split()
    return words[words.index("controllers") + 1:words.index("repeats")]


def cell_valid(root: Path, out_cell: Path, cell: str, scen: str):
    """{칸: {controller: True · False · None(모름)}}. 본 칸은 지연 보상 controller 셋을 모두 보고(없으면 모름),
    보충 칸(<칸>_r1)이 있으면 그 칸에 돌린 것을 따로 본다(post_noshim.sh가 valid_r1_<controller>.json을 만든다)."""
    out = {}
    for src, tag, ctls in ((cell, "", (G, NS, L1NS)), (f"{cell}_r1", "r1_", None)):
        if not (root / src).is_dir():
            continue
        ctls = ctls or [c for c in cell_ctls(root / src) if c in (G, NS, L1NS)]
        v = {}
        for c in ctls:
            if c == L1NS:
                v[c] = l1_summary_ok(launch_text(root / src / scen))
            else:
                f = out_cell / f"valid_{tag}{c}.json"
                v[c] = json.loads(f.read_text(encoding="utf-8"))["valid"]["ok"] if f.is_file() else None
        if tag:
            # 보충 칸은 어떤 controller를 돌렸든 odom 간격을 따로 본다(post_noshim.sh의 valid_r1_odom.json)
            f = out_cell / "valid_r1_odom.json"
            v["odom"] = json.loads(f.read_text(encoding="utf-8"))["valid"]["odom_interval"] if f.is_file() else None
        out[src] = v
    return out


# ---- 칸 ----
def cell_rows(root: Path, cell: str):
    scen = cell_scene(root / cell)
    cfg = {**mt_cfg(scen), "cmd_period_s": 0.05}
    body, statics = mt.footprint(), mt.arena_rects()
    used, info = a4.merge_cell(root, cell)
    missed = {}
    rows = []
    for rec, src in used:
        if src not in missed:
            missed[src] = tr.cell_missed(root / src / "legs")
        row = mt.leg_metrics(rec, cfg, body, statics, missed=missed[src])
        row.update(nm.leg_noshim(rec))
        row["source"] = src
        rows.append(row)
    return scen, rows, info


def mt_cfg(scen):
    import movers as mv
    return mv.load(SCENES[scen])


def welch(a, b):
    return tp.welch(a, b)


def ctl_stats(rows, scen):
    legs = tp.SCENE_LEGS.get(scen, ("",))
    out = {}
    for c in [c for c in ORDER if any(r["controller"] == c for r in rows)]:
        rs = [r for r in rows if r["controller"] == c]
        ok_t = [r["time_s"] for r in rs if r["ok"]]
        over = [o for r in rs for o in r["overshoot_deg"]]
        comp = [x for r in rs for x in r["compute_ms"]]
        fast = [r for r in rs if r.get("rtf") is not None and r["rtf"] >= RTF_MIN]
        s = {"legs": len(rs), "ok": sum(bool(r["ok"]) for r in rs), "complete": tp.complete(rs, legs, REPS),
             "extra": len(rs) > REPS * len(legs),
             "stalled": sum(stalled(r) for r in rs), "contact": sum(r["body_min_m"] is not None and
                                                                    r["body_min_m"] <= CONTACT_M for r in rs),
             "unknown": sum(r["body_min_m"] is None or r["time_s"] is None for r in rs),
             "time_mean": mean(ok_t), "times": ok_t,
             "big_turn_s": mean(r["big_turn_s"] for r in rs), "big_turn_n": sum(r["big_turn_n"] for r in rs),
             "over_n": len(over), "over_mean": mean(over), "over_p50": statistics.median(over) if over else None,
             "over_max": max(over) if over else None, "over_gt5": sum(o > nm.OVER_DEG for o in over),
             "over_unknown": sum(r["overshoot_unknown"] for r in rs),
             "missed": None if any(r.get("missed_loops") is None for r in fast) else sum(r["missed_loops"] for r in fast),
             "missed_legs": len(fast),
             "comp_p50": nm.quant(comp, 0.5), "comp_p95": nm.quant(comp, 0.95),
             "comp_max": max(comp) if comp else None, "comp_over50": sum(x > 50.0 for x in comp),
             "dir": {}}
        for d in legs:
            rd = [r for r in rs if r["leg"] == d]
            s["dir"][d] = {"n": len(rd), "times": [r["time_s"] for r in rd if r["ok"]],
                           "err_abs_mean": mean(r["err_abs_mean"] for r in rd),
                           "err_abs_p95": mean(r["err_abs_p95"] for r in rd),
                           "err_over_s": mean(r["err_over_s"] for r in rd),
                           "flips": mean(r["err_flips"] for r in rd),
                           "flips_sum": sum(r["err_flips"] for r in rd)}
        out[c] = s
    return out


# ---- 판정 (4절) ----
def judge(oe3, box, valid):
    """oe3 · box = ctl_stats 결과(없으면 None), valid = {칸 이름: {controller: True/False/None}}."""
    out = {"items": {}, "why": []}
    cells = [("oe3", oe3), ("e3_box", box)]
    for name, st in cells:
        if st is None or NS not in st:
            out["why"].append(f"{name} 칸에 G_noshim 없음")
    have = [(n, st[NS]) for n, st in cells if st is not None and NS in st]
    # 본 실패(실패 · 멈춤 · 접촉 · 느림)만 미달로 낸다. 구간이 모자란 것은 판정 못 함
    c1 = all(s["ok"] == s["legs"] for _, s in have)
    c2 = all(s["stalled"] == 0 for _, s in have)
    c3 = all(s["contact"] == 0 for _, s in have)
    for name, st in cells:
        for c in ORDER:
            if st is not None and (c not in st or not st[c]["complete"]):
                out["why"].append(f"{name} 칸 {short(c)} 구간 모자람(방향마다 {REPS}판)")
    if c1 and (len(have) < len(cells) or not all(s["complete"] for _, s in have)):
        c1 = None
    c4 = None
    if oe3 is not None and NS in oe3 and G in oe3:
        a, b = oe3[NS], oe3[G]
        if b["ok"] != b["legs"]:
            out["why"].append("oe3 칸 G 실패 구간 있음")
        elif a["complete"] and b["complete"] and a["ok"] == a["legs"]:
            c4 = a["time_mean"] <= b["time_mean"]
            out["time"] = [a["time_mean"], b["time_mean"]]
    else:
        out["why"].append("oe3 칸에 G 없음")
    for _, s in have:
        if s["unknown"]:
            out["why"].append("값을 모르는 구간 있음")
        if s["extra"]:
            out["why"].append("구간이 10판보다 많음")
    for cell, v in valid.items():
        for c in (NS, G, L1NS, "odom"):
            if c in v and v[c] is not True:
                out["why"].append(f"{cell} {short(c)} 유효 조건 {'못 채움' if v[c] is False else '모름'}")
    out["items"] = {"1": c1, "2": c2, "3": c3, "4": c4}
    failed = [k for k, x in out["items"].items() if x is False]
    out["failed"] = failed
    out["grade"] = "미달" if failed else (f"판정 못 함({out['why'][0]})" if out["why"] else "통과")
    return out


def l1_word(oe3, box):
    """L1_noshim 옛 실패 재현 낱말(판정 아님)."""
    sts = [st[L1NS] for st in (oe3, box) if st is not None and L1NS in st]
    if not sts:
        return "자료 없음"
    bad = any(s["ok"] != s["legs"] or s["stalled"] > 0 for s in sts)
    slow = None
    if oe3 is not None and L1NS in oe3 and NS in oe3:
        d, se = welch(oe3[L1NS]["times"], oe3[NS]["times"])
        slow = d is not None and se is not None and d > 2 * se
    return "옛 실패 재현" if bad or slow else "재현 안 됨"


# ---- 표 ----
def tables(cells, verdict, word, valid):
    L = ["# RotationShim 없는 G 칸 요약 (noshim_analyze.py가 만든다)", "",
         "- 기준: `docs/mppi_noshim_criteria_2026-12-03.md` 3 · 4 · 5절.", "",
         "## 판정 (G_noshim)", "",
         "| 1 성공 20/20 · 20/20 | 2 10 s 멈춤 0 | 3 접촉 0 | 4 oe3 평균 ≤ G (G_noshim · G s) | 판정 |", "|---|---|---|---|---|"]
    y = lambda b: "모름" if b is None else ("채움" if b else "못 채움")  # noqa: E731
    it, tm = verdict["items"], verdict.get("time", [None, None])
    L.append(f"| {y(it['1'])} | {y(it['2'])} | {y(it['3'])} | {y(it['4'])} ({f2(tm[0], 1)} · {f2(tm[1], 1)}) | **{verdict['grade']}** |")
    if verdict["why"]:
        L += ["", "- 판정 못 함 까닭: " + "; ".join(dict.fromkeys(verdict["why"]))]
    L += ["", f"- L1_noshim(대조, 판정 아님): **{word}**", "", "## 유효 조건", ""]
    for cell, v in valid.items():
        L.append(f"- {cell}: " + ", ".join(f"{short(c)} {y(x)}" for c, x in v.items()))
    for cell, (scen, st, info) in cells.items():
        L += ["", f"## {cell} ({scen})", "",
              "| controller | 성공 | 시간 s (방향별 평균 ± SE) | RPP 대비 s (방향별, 2 SE, 비) | G_noshim − G s (방향별, 2 SE)"
              " | 10 s 멈춤 | 접촉 | 90° 넘는 회전 s/구간 (조각 수, 조각당 s)"
              " | 회전 끝 지나침 ° (평균 · 가운데 · 최대, > 5° 수 / 조각) | 주기 놓침 /구간 (합 / rtf ≥ 0.9 구간) | compute ms p50 · p95 · 최대 (> 50) |",
              "|" + "---|" * 11]
        for c, s in st.items():
            tt = ", ".join(f"{d} {f2(a4.mean_se(x['times'])[0], 1)} ± {f2(a4.mean_se(x['times'])[1], 1)}"
                           for d, x in s["dir"].items())
            rp = "-"
            if RPP in st and c != RPP:
                parts = []
                for d, x in s["dir"].items():
                    dd, se = welch(x["times"], st[RPP]["dir"][d]["times"])
                    mr = mean(st[RPP]["dir"][d]["times"])
                    ratio = None if not x["times"] or not mr else mean(x["times"]) / mr
                    parts.append(f"{d} {f2(dd, 1)} ({f2(None if se is None else 2 * se, 1)}, {f2(ratio)})")
                rp = ", ".join(parts)
            vg = "-"
            if c == NS and G in st:
                vg = ", ".join(f"{d} {f2(w[0], 1)} ({f2(None if w[1] is None else 2 * w[1], 1)})"
                               for d, x in s["dir"].items()
                               for w in [welch(x["times"], st[G]["dir"][d]["times"])])
            per_turn = None if not s["big_turn_n"] else s["big_turn_s"] * s["legs"] / s["big_turn_n"]
            per_leg = None if s["missed"] is None or not s["missed_legs"] else s["missed"] / s["missed_legs"]
            L.append(f"| {short(c)} | {s['ok']}/{s['legs']} | {tt} | {rp} | {vg} | {s['stalled']} | {s['contact']}"
                     f" | {f2(s['big_turn_s'])} ({s['big_turn_n']}, {f2(per_turn)}) | {f2(s['over_mean'], 1)} · {f2(s['over_p50'], 1)} ·"
                     f" {f2(s['over_max'], 1)}, {s['over_gt5']}/{s['over_n']} | {f2(per_leg)}"
                     f" ({s['missed'] if s['missed'] is not None else '모름'} / {s['missed_legs']}) | {f2(s['comp_p50'])} · {f2(s['comp_p95'])} · {f2(s['comp_max'])} ({s['comp_over50']}) |")
        L += ["", "경로 대비 방향 어긋남 (가운데 토막, 앞 0.10 m, 구간 평균):", "",
              "| controller | 방향 | 구간 | \\|e\\| 평균 rad | \\|e\\| p95 rad | \\|e\\| > 0.25 s/구간 | 부호 바뀜 /구간 (합) |",
              "|---|---|---|---|---|---|---|"]
        for c, s in st.items():
            for d, x in s["dir"].items():
                L.append(f"| {short(c)} | {d} | {x['n']} | {f2(x['err_abs_mean'], 3)} | {f2(x['err_abs_p95'], 3)}"
                         f" | {f2(x['err_over_s'])} | {f2(x['flips'])} ({x['flips_sum']}) |")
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
    ap.add_argument("--oe3", default="NS_oe3")
    ap.add_argument("--box", default="NS_e3box")
    ap.add_argument("--valid-l1", type=Path, help="이 <칸>/<장면>의 L1_noshim 요약 줄만 본다")
    a = ap.parse_args(argv)
    if a.valid_l1:
        ok = l1_summary_ok(launch_text(a.valid_l1))
        print(f"L1_noshim summary: {ok}")
        return 0 if ok else 1
    if not (a.root and a.out):
        ap.error("--root and --out are required")
    root, out = a.root.resolve(), a.out.resolve()
    cells, stats, valid = {}, {}, {}
    for cell in (a.oe3, a.box):
        if not (root / cell / "legs").is_dir():
            continue
        scen, rows, info = cell_rows(root, cell)
        co = out / cell
        co.mkdir(parents=True, exist_ok=True)
        if rows:
            write_csv(co / "noshim_legs.csv", rows)
        st = ctl_stats(rows, scen)
        cells[cell] = (scen, st, info)
        stats[scen] = st
        valid.update(cell_valid(root, co, cell, scen))
    verdict = judge(stats.get("oe3"), stats.get("e3_box"), valid)
    word = l1_word(stats.get("oe3"), stats.get("e3_box"))
    L = tables(cells, verdict, word, valid)
    out.mkdir(parents=True, exist_ok=True)
    (out / "summary.md").write_text("\n".join(L) + "\n", encoding="utf-8")
    dump = {"verdict": verdict, "l1_noshim": word, "valid": valid,
            "cells": {k: {"scen": s, "merge": i, "stats": st} for k, (s, st, i) in cells.items()}}
    (out / "summary.json").write_text(json.dumps(dump, ensure_ascii=False, indent=1, default=str), encoding="utf-8")
    print("\n".join(L))
    return 0


if __name__ == "__main__":
    sys.exit(main())
