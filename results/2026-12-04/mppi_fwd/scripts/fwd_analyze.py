"""후진 금지 칸 분석과 판정(docs/mppi_fwd_criteria_2026-12-04.md 3 · 4 · 5절). 칸 폴더는 바꾸지 않는다.
  python3 fwd_analyze.py --root <원자료>/sim --out <저장소>/results/2026-12-04/mppi_fwd/sim [--no-handoff]
  python3 fwd_analyze.py --short <원자료>/sim <칸>       # 구간별 실시간 비와 모자란 판("short <controller> <수>")
  python3 fwd_analyze.py --valid-smoke <칸 폴더> <장면>  # 연기 판: 정착 줄 없음 · G_fwd 후진 명령 0. 유효하면 0
- 정착 칸 도구(settle_analyze.py)를 그대로 쓴다: 구간 지표, 실시간 비 버림 · 보충(a4_analyze.merge_cell), 칸 통계.
  controller 목록만 G_fwd · G · RPP로 바꾸고, 후진 비율(fwd_metrics.py)과 버린 판까지 본 실패를 더한다.
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[3]
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(REPO / "results" / "2026-12-04" / "mppi_settle" / "scripts"))
import fwd_metrics as fm  # noqa: E402
import settle_analyze as sa  # noqa: E402

a4, tp, mt, tr, stm = sa.a4, sa.tp, sa.mt, sa.tr, sa.stm

RPP = sa.RPP
G = sa.G
GF = "FollowPathMPPI_G_fwd"
ORDER = [GF, G, RPP]
DC = (G, GF)
REPS = sa.REPS
CONTACT_M = sa.CONTACT_M
RTF_MIN = sa.RTF_MIN
def ctl_stats(rows, scen, handoffs=None):
    """settle_analyze.ctl_stats를 이 칸 controller 목록으로 부른다(모듈 값은 되돌린다)."""
    old = sa.ORDER, sa.DC
    sa.ORDER, sa.DC = ORDER, DC
    try:
        return sa.ctl_stats(rows, scen, handoffs)
    finally:
        sa.ORDER, sa.DC = old


def short(c):
    return "RPP" if c == RPP else c.replace("FollowPathMPPI_", "")


def bad(r):
    """본 실패: 실패 · 10 s 넘는 멈춤 · 접촉."""
    return {"fail": not r["ok"], "stall": sa.stalled(r),
            "contact": r["body_min_m"] is not None and r["body_min_m"] <= CONTACT_M}


# ---- 칸 ----
def cell_rows(root: Path, cell: str):
    """(장면, 쓸 구간 줄, 본 구간 줄(버린 판 · 보충 칸 남는 판 포함), 버림 · 보충 기록)."""
    scen = sa.cell_scene(root / cell)
    cfg = {**sa.mt_cfg(scen), "cmd_period_s": 0.05}
    body, statics = mt.footprint(), mt.arena_rects()
    missed = {}

    def row_of(rec, src):
        if src not in missed:
            missed[src] = tr.cell_missed(root / src / "legs")
        row = mt.leg_metrics(rec, cfg, body, statics, missed=missed[src])
        row.update(stm.leg_settle(rec))
        row.update(fm.leg_reverse(rec))
        row["compute_ms"] = [c[2] for c in rec.get("compute", [])
                             if c[1] == rec["controller"] and rec["t_start"] <= c[0] <= rec["t_end"]]
        row["source"] = src
        return row

    used, info = a4.merge_cell(root, cell)
    rows = [row_of(r, s) for r, s in used]
    seen = [row_of(r, src) for src in (cell, f"{cell}_r1") if (root / src / "legs").is_dir()
            for r in a4.load_legs(root / src)]
    return scen, rows, seen, info, used


def seen_bad(seen):
    """controller마다 본 구간 전체(버린 판 포함)의 실패 · 멈춤 · 접촉 수."""
    out = {}
    for c in ORDER:
        rc = [r for r in seen if r["controller"] == c]
        rs = [bad(r) for r in rc]
        out[c] = {k: sum(b[k] for b in rs) for k in ("fail", "stall", "contact")} | {"legs": len(rs)}
        # 몸 거리를 모르는 구간은 접촉 없음이 아니라 모름
        out[c]["unknown"] = sum(r["body_min_m"] is None for r in rc)
    return out


def reverse_stats(rows):
    """controller마다 후진 비율과 settle_cmd_n 합(숫자로만)."""
    out = {}
    for c in ORDER:
        rc = [r for r in rows if r["controller"] == c]
        if rc:
            sn = [r.get("settle_cmd_n") for r in rc]
            # 모르는 구간이 있으면(RPP는 늘) 합도 모름
            out[c] = fm.pooled(rc) | {"settle_cmd_n": None if any(x is None for x in sn) else sum(sn)}
    return out


def shortfall(root: Path, cell: str):
    """실시간 비 기록과 지금 모자란 판 수({controller: 수})."""
    lines = []
    for src in (cell, f"{cell}_r1"):
        if not (root / src / "legs").is_dir():
            continue
        for r in a4.load_legs(root / src):
            x = a4.rtf(r)
            lines.append(f"rtf {src} {r['controller']} {r['repeat']} {r['leg']} "
                         f"{'none' if x is None else f'{x:.3f}'}{' drop' if x is not None and x < RTF_MIN else ''}")
    _, info = a4.merge_cell(root, cell)
    need = {c: k for c, k in info["short"].items() if k > 0}
    # 실시간 비와 상관없이 원자료에서 구간이 빠진 판(본 칸 · 보충 칸 모두. 보충하지 않는다. 기준 5절)
    want = set(tp.SCENE_LEGS.get(sa.cell_scene(root / cell), ("",)))
    info["incomplete"] = {}
    for src in (cell, f"{cell}_r1"):
        if not (root / src / "legs").is_dir():
            continue
        raw = a4.load_legs(root / src)
        for c in sa.cell_ctls(root / src):
            have = {}
            for r in raw:
                if r["controller"] == c:
                    have.setdefault(r["repeat"], set()).add(r["leg"])
            n = int(sa.cell_words(root / src)[sa.cell_words(root / src).index("repeats") + 1])
            if len(have) < n or any(not want <= v for v in have.values()):
                info["incomplete"][c] = True
    return lines, need, info


# ---- 유효 조건 ----
def cell_valid(root: Path, out_cell: Path, cell: str, scen: str):
    """{칸: {항목: True · False · None(모름)}}. 본 칸과 보충 칸을 따로 본다.
    항목: <controller>(g_valid.py valid.ok), <controller>:settle(정착 요약 줄 없음), G_fwd:rev(후진 명령 0)."""
    out = {}
    for src, tag in ((cell, ""), (f"{cell}_r1", "r1_")):
        if not (root / src).is_dir():
            continue
        ctls = [c for c in sa.cell_ctls(root / src) if c in DC] if tag else list(DC)
        text = sa.launch_text(root / src / scen)
        legs = a4.load_legs(root / src)
        v = {}
        for c in ctls:
            f = out_cell / f"valid_{tag}{c}.json"
            v[c] = json.loads(f.read_text(encoding="utf-8"))["valid"]["ok"] if f.is_file() else None
            v[f"{c}:settle"] = sa.settle_ok(text, c)
        if GF in ctls:
            rv = [fm.leg_reverse(r) for r in legs if r["controller"] == GF]
            v[f"{GF}:rev"] = None if not rv or any(x["rev_n"] is None for x in rv) else sum(x["rev_n"] for x in rv) == 0
        if tag:
            f = out_cell / "valid_r1_odom.json"
            v["odom"] = json.loads(f.read_text(encoding="utf-8"))["valid"]["odom_interval"] if f.is_file() else None
        out[src] = v
    return out


# ---- 판정 (4절) ----
def judge(oe3, box, seen, valid):
    """oe3 · box = ctl_stats 결과, seen = {장면: seen_bad 결과}, valid = {칸: {항목: 값}}."""
    out = {"why": [], "seen": seen}
    cells = [("oe3", oe3), ("e3_box", box)]
    for name, st in cells:
        if st is None or GF not in st:
            out["why"].append(f"{name} 칸에 G_fwd 없음")
    have = [(n, st[GF]) for n, st in cells if st is not None and GF in st]
    sb = [seen.get(n, {}).get(GF, {}) for n, _ in cells]
    c1 = all(s["ok"] == s["legs"] for _, s in have) and not any(x.get("fail") for x in sb)
    c2 = all(s["stalled"] == 0 for _, s in have) and not any(x.get("stall") for x in sb)
    c3 = all(s["contact"] == 0 for _, s in have) and not any(x.get("contact") for x in sb)
    for name, st in cells:
        for c in ORDER:
            if st is not None and (c not in st or not st[c]["complete"]):
                out["why"].append(f"{name} 칸 {short(c)} 구간 모자람(방향마다 {REPS}판)")
    if c1 and (len(have) < len(cells) or not all(s["complete"] for _, s in have)):
        c1 = None
    c4 = c5 = None
    if oe3 is not None and GF in oe3 and G in oe3:
        a, b = oe3[GF], oe3[G]
        # 4번은 재개입 값만, 5번은 시간 값만 다 있으면 따로 견준다(다른 값을 몰라도 본 악화는 미달)
        r_known = all(x is not None for s in (a, b) for x in s["reint_list"])
        t_known = all(t is not None for s in (a, b) for x in s["dir"].values() for t in x["times"])
        comparable = (a["complete"] and b["complete"] and not a["extra"] and not b["extra"]
                      and b["ok"] == b["legs"])
        if b["ok"] != b["legs"]:
            out["why"].append("oe3 칸 G 실패 구간 있음")
        if comparable and r_known:
            d, se = tp.welch(a["reint_list"], b["reint_list"])
            out["reint"] = [a["reint_mean"], b["reint_mean"], d, se]
            c4 = None if d is None else d <= 2 * se
        if comparable and t_known:
            if a["ok"] == a["legs"]:
                dirs = {}
                for k in a["dir"]:
                    dirs[k] = tp.welch(a["dir"][k]["times"], b["dir"][k]["times"])
                out["time"] = dirs
                c5 = None if any(x[0] is None for x in dirs.values()) else all(x[0] <= 2 * x[1] for x in dirs.values())
    else:
        out["why"].append("oe3 칸에 G 또는 G_fwd 없음")
    for name, st in cells:
        if seen.get(name, {}).get(GF, {}).get("unknown"):
            out["why"].append(f"{name} 칸 G_fwd 버린 판까지 본 구간에 몸 거리를 모르는 구간 있음")
        for c in ORDER:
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
def tables(cells, verdict, valid):
    f2 = sa.f2
    y = lambda b: "모름" if b is None else ("채움" if b else "못 채움")  # noqa: E731
    it = verdict["items"]
    rm = verdict.get("reint", [None] * 4)
    tm = verdict.get("time", {})
    tt = ", ".join(f"{k} {f2(d, 1)} (2 SE {f2(None if se is None else 2 * se, 1)})" for k, (d, se) in tm.items()) or "-"
    L = ["# 후진 금지 칸 요약 (fwd_analyze.py가 만든다)", "",
         "- 기준: `docs/mppi_fwd_criteria_2026-12-04.md` 3 · 4 · 5절.", "", "## 판정 (G_fwd)", "",
         "| 1 성공 20/20 · 20/20 | 2 10 s 멈춤 0 | 3 접촉 0 | 4 oe3 재개입 G_fwd − G ≤ 2 SE (G_fwd · G s/구간, 차이 · SE)"
         " | 5 oe3 방향별 시간 G_fwd − G ≤ 2 SE (s) | 판정 |", "|---|---|---|---|---|---|",
         f"| {y(it['1'])} | {y(it['2'])} | {y(it['3'])} | {y(it['4'])} ({f2(rm[0])} · {f2(rm[1])}, {f2(rm[2])} · {f2(rm[3])})"
         f" | {y(it['5'])} ({tt}) | **{verdict['grade']}** |"]
    if verdict["why"]:
        L += ["", "- 판정 못 함 까닭: " + "; ".join(dict.fromkeys(verdict["why"]))]
    L += ["", "## 유효 조건", ""]
    for cell, v in valid.items():
        L.append(f"- {cell}: " + ", ".join(f"{short(k)} {y(x)}" for k, x in v.items()))
    for cell, (scen, st, info, rev, sb) in cells.items():
        L += ["", f"## {cell} ({scen})", "",
              "| controller | 성공 | 시간 s (방향별 평균 ± SE) | RPP 대비 s (방향별, 2 SE, 비) | G_fwd − G s (방향별, 2 SE)"
              " | 10 s 멈춤 | 접촉 | 움직일 때 후진 비율 (시간 가중 전체, 후진 명령 수 / 명령 수) | 재개입 s/구간 (방향별 s/구간 · 수)"
              " | 주기 놓침 /구간 (합 / rtf ≥ 0.9 구간) | compute ms p50 · p95 · 최대 (> 50) | 버린 판까지 본 실패 · 멈춤 · 접촉 (구간 수) |",
              "|" + "---|" * 12]
        for c, s in st.items():
            ts = ", ".join(f"{d} {f2(a4.mean_se(x['times'])[0], 1)} ± {f2(a4.mean_se(x['times'])[1], 1)}"
                           for d, x in s["dir"].items())
            rp = vg = "-"
            if RPP in st and c != RPP:
                parts = []
                for d, x in s["dir"].items():
                    dd, se = tp.welch(x["times"], st[RPP]["dir"][d]["times"])
                    mr = sa.mean(st[RPP]["dir"][d]["times"])
                    ratio = None if not x["times"] or not mr else sa.mean(x["times"]) / mr
                    parts.append(f"{d} {f2(dd, 1)} ({f2(None if se is None else 2 * se, 1)}, {f2(ratio)})")
                rp = ", ".join(parts)
            if c == GF and G in st:
                vg = ", ".join(f"{d} {f2(w[0], 1)} ({f2(None if w[1] is None else 2 * w[1], 1)})"
                               for d, x in s["dir"].items() for w in [tp.welch(x["times"], st[G]["dir"][d]["times"])])
            rv = rev.get(c, {})
            rt = f"{f2(rv.get('move_frac'), 3)} ({f2(rv.get('time_frac'), 3)}, {rv.get('rev_n')} / {rv.get('cmd_n')}, settle_cmd_n {rv.get('settle_cmd_n')})"
            ri = "-" if c == RPP else (f"{f2(s['reint_mean'])} (" + ", ".join(
                f"{d} {f2(x['reint_mean'])} · {x['reint_n']}" for d, x in s["dir"].items()) + ")")
            per = None if s["missed"] is None or not s["missed_legs"] else s["missed"] / s["missed_legs"]
            b = sb.get(c, {})
            L.append(f"| {short(c)} | {s['ok']}/{s['legs']} | {ts} | {rp} | {vg} | {s['stalled']} | {s['contact']} | {rt}"
                     f" | {ri} | {f2(per)} ({s['missed'] if s['missed'] is not None else '모름'} / {s['missed_legs']})"
                     f" | {f2(s['comp_p50'])} · {f2(s['comp_p95'])} · {f2(s['comp_max'])} ({s['comp_over50']})"
                     f" | {b.get('fail')} · {b.get('stall')} · {b.get('contact')} ({b.get('legs')}) |")
        L += ["", "넘김 (handoff_classify.py, 숫자로만):", "",
              "| controller | 넘김 수 | 넘길 때 \\|odom w\\| 평균 · 가운데 | \\|w\\| ≥ 0.4 비율 | 넘긴 뒤 지나침 ° 평균 · 가운데 · 최대"
              " | 지나침 꼴 비율 |", "|---|---|---|---|---|---|"]
        for c, s in st.items():
            h = s["handoff"]
            if not h:
                continue
            if not h.get("n"):
                L.append(f"| {short(c)} | 0 | - | - | - | - |")
                continue
            L.append(f"| {short(c)} | {h['n']} | {f2(h['w_odom_mean'])} · {f2(h['w_odom_p50'])} | {f2(h['w_hi_frac'])}"
                     f" | {f2(h['over_deg_mean'], 1)} · {f2(h['over_deg_p50'], 1)} · {f2(h['over_deg_max'], 1)}"
                     f" | {f2(h['overshoot_frac'])} |")
        L += ["", f"- 실시간 비: 버린 판 {len(info['dropped'])}개 {info['dropped'] or ''}, 붙인 판 {info['added'] or '없음'},"
              f" 못 채운 판 {dict(info['short']) or '없음'}, 실시간 비를 모르는 구간 {info['legs_without_rtf']}"]
    return L


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--root", type=Path)
    ap.add_argument("--out", type=Path)
    ap.add_argument("--oe3", default="FW_oe3")
    ap.add_argument("--box", default="FW_e3box")
    ap.add_argument("--no-handoff", action="store_true")
    ap.add_argument("--short", nargs=2, metavar=("ROOT", "CELL"))
    ap.add_argument("--valid-smoke", nargs=2, metavar=("CELL_DIR", "SCENE"))
    a = ap.parse_args(argv)
    if a.short:
        lines, need, info = shortfall(Path(a.short[0]), a.short[1])
        print("\n".join(lines))
        print(f"dropped {info['dropped']} added {info['added']} legs_without_rtf {info['legs_without_rtf']}")
        for c, k in need.items():
            print(f"short {c} {k}")
        for c in info["incomplete"]:
            print(f"incomplete {c}")
        return 0
    if a.valid_smoke:
        d = Path(a.valid_smoke[0])
        text = sa.launch_text(d / a.valid_smoke[1])
        rv = [fm.leg_reverse(r) for r in a4.load_legs(d) if r["controller"] == GF]
        rev_ok = bool(rv) and all(x["rev_n"] == 0 for x in rv)
        off = {c: sa.settle_ok(text, c) for c in DC}
        print(f"G_fwd legs {len(rv)} reverse cmds {[x['rev_n'] for x in rv]} ok {rev_ok}, no settle line {off}")
        return 0 if rev_ok and all(off.values()) else 1
    if not (a.root and a.out):
        ap.error("--root and --out are required")
    root, out = a.root.resolve(), a.out.resolve()
    cells, stats, seen, valid = {}, {}, {}, {}
    for cell in (a.oe3, a.box):
        if not (root / cell / "legs").is_dir():
            continue
        scen, rows, seen_rows, info, used = cell_rows(root, cell)
        co = out / cell
        co.mkdir(parents=True, exist_ok=True)
        if rows:
            sa.write_csv(co / "fwd_legs.csv", rows)
        handoffs = None
        if not a.no_handoff:
            hd = co / "handoff"
            hd.mkdir(exist_ok=True)
            handoffs = a4.classify(root, cell, scen, used, hd)
        st = ctl_stats(rows, scen, handoffs)
        sb = seen_bad(seen_rows)
        cells[cell] = (scen, st, info, reverse_stats(rows), sb)
        stats[scen], seen[scen] = st, sb
        valid.update(cell_valid(root, co, cell, scen))
    verdict = judge(stats.get("oe3"), stats.get("e3_box"), seen, valid)
    L = tables(cells, verdict, valid)
    out.mkdir(parents=True, exist_ok=True)
    (out / "summary.md").write_text("\n".join(L) + "\n", encoding="utf-8")
    dump = {"verdict": verdict, "valid": valid,
            "cells": {k: {"scen": s, "merge": i, "stats": st, "reverse": rv, "seen_bad": sb}
                      for k, (s, st, i, rv, sb) in cells.items()}}
    (out / "summary.json").write_text(json.dumps(dump, ensure_ascii=False, indent=1, default=str), encoding="utf-8")
    print("\n".join(L))
    return 0


if __name__ == "__main__":
    sys.exit(main())
