"""A4 시뮬 칸 분석(docs/mppi_a4_criteria_2026-12-03.md 3~5절). 칸 폴더는 바꾸지 않는다. 합친 구간은
<root>/_merged/<칸>에, 결과는 --out에 쓴다.
  python3 a4_analyze.py --root /home/pjw/gz_runs/n3_a4/sim --out <저장소>/results/2026-12-03/mppi_a4/sim
- 칸마다: rtf < 0.9 구간이 하나라도 있는 판(controller, repeat)을 버리고, 보충 칸(<칸>_r1)의 판을 판 번호 순으로
  모자란 수만큼 붙인다(붙인 판의 repeat는 100 + 원래 번호, 본 칸의 그 controller 구간을 모두 가진 판만).
  합친 구간으로 tune_report.py 표를 만든다.
- 넘김 꼴: controller마다 쓴 구간의 시작 ~ 끝(sim 초)을 창으로 handoff_classify.py를 칸 bag에 돌린다(--ns /pode1).
- 판정: 기준 문서 5.1~5.7을 그대로 적용한다. 실물 기준은 results/2026-12-03/mppi_a4/real/handoffs_1202_l1.csv와
  실물 재개입 3.4 s/구간(앞 기준 문서 4절)이다.
"""
import argparse
import collections
import csv
import glob
import json
import math
import shutil
import statistics
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[3]
NAV = REPO / "tools" / "nav_bench"
CLS = REPO / "results" / "2026-12-02" / "mppi_pi4_real" / "analysis" / "handoff_classify.py"
REAL_CSV = REPO / "results" / "2026-12-03" / "mppi_a4" / "real" / "handoffs_1202_l1.csv"
sys.path.insert(0, str(NAV))
import tune_pick as tp  # noqa: E402

OE3 = ("oe3", "docs/mppi_sim_tune_2026-12-02/oe3.yaml")
CELLS = {"D1": OE3, "D0": OE3, "D2": OE3,
         "P_c_moving": ("c_moving", "tools/nav_bench/scenarios.yaml"),
         "P_e3box": ("e3_box", "docs/mppi_sim_tune_2026-12-02/e3_box.yaml")}
L1, C, E, P, RPP = ("FollowPathMPPI_L1", "FollowPathMPPI_S_open", "FollowPathMPPI_E_wz02",
                    "FollowPathMPPI_P_a035w3", "FollowPathGoal")
CLASSES = ["attach", "overshoot", "slow", "wrong_way", "wobble", "other"]
KO = {"attach": "붙음", "overshoot": "지나침", "slow": "느림", "wrong_way": "엉뚱한 방향", "wobble": "출렁임",
      "other": "기타"}
RTF_MIN, MIN_H, REAL_REINT = 0.9, 20, 3.4
EPS = 1e-9  # 비율 차이 문턱(0.10)을 부동소수점 오차 없이 비교


def rtf(r):
    if r.get("t_end") is None or r.get("t_start") is None or not r.get("wall_s"):
        return None
    return (r["t_end"] - r["t_start"]) / r["wall_s"]


def load_legs(d: Path):
    out = []
    for f in sorted(glob.glob(str(d / "legs" / "*.json"))):
        with open(f, encoding="utf-8") as fh:
            out.append(json.load(fh))
    return out


def merge_cell(root: Path, cell: str):
    """쓸 구간 [(구간 기록, 출처 칸)]과 보충 기록을 낸다."""
    main = load_legs(root / cell)
    top = load_legs(root / f"{cell}_r1") if (root / f"{cell}_r1").is_dir() else []
    slow = sorted({(r["controller"], r["repeat"]) for r in main if (x := rtf(r)) is not None and x < RTF_MIN})
    used = [(r, cell) for r in main if (r["controller"], r["repeat"]) not in set(slow)]
    need = collections.Counter(c for c, _ in slow)
    top_slow = {(r["controller"], r["repeat"]) for r in top if (x := rtf(r)) is not None and x < RTF_MIN}
    added, short = {}, {}
    for c, k in need.items():
        want = {r["leg"] for r in main if r["controller"] == c}
        if any(r.get("scenario") == "oe3" for r in main):  # oe3 한 판은 두 방향 모두(원본에 한쪽이 없어도)
            want |= set(tp.S_LEGS)
        have = collections.defaultdict(set)
        for r in top:
            if r["controller"] == c:
                have[r["repeat"]].add(r["leg"])
        reps = sorted(n for n, legs in have.items() if want <= legs and (c, n) not in top_slow)[:k]
        for r in top:
            if r["controller"] == c and r["repeat"] in reps:
                r = dict(r, repeat=100 + r["repeat"])
                used.append((r, f"{cell}_r1"))
        added[c], short[c] = reps, k - len(reps)
    no_rtf = sum(1 for r in main if rtf(r) is None)
    return used, {"dropped": slow, "added": added, "short": short, "legs_without_rtf": no_rtf}


def welch(a, b):
    return tp.welch(a, b)


def mean_se(v):
    v = [x for x in v if x is not None]
    if not v:
        return None, None
    return statistics.fmean(v), (statistics.stdev(v) / math.sqrt(len(v)) if len(v) > 1 else None)


def classify(root: Path, cell: str, scen: str, used, out: Path):
    """controller마다 넘김 줄(csv dict)을 모은다."""
    rows = collections.defaultdict(list)
    for src in sorted({s for _, s in used}):
        bag = root / src / scen / "bag"
        for ctl in sorted({r["controller"] for r, s in used if s == src}):
            if ctl == RPP:
                continue
            win = out / f"windows_{src}_{ctl}.csv"
            with open(win, "w", newline="", encoding="utf-8") as fh:
                w = csv.writer(fh)
                w.writerow(["t0", "t1"])
                for r, s in used:
                    if s == src and r["controller"] == ctl:
                        w.writerow([r["t_start"], r["t_end"]])
            hc, hs = out / f"handoffs_{src}_{ctl}.csv", out / f"summary_{src}_{ctl}.json"
            p = subprocess.run([sys.executable, "-B", str(CLS), "--bag", str(bag), "--ns", "/pode1", "--out", str(hc),
                                "--summary", str(hs), "--windows", str(win)],
                               capture_output=True, text=True, cwd=str(CLS.parent))
            (out / f"handoff_stdout_{src}_{ctl}.txt").write_text(p.stdout + p.stderr, encoding="utf-8")
            if p.returncode != 0:
                raise RuntimeError(f"handoff_classify failed for {src} {ctl}: {p.stderr[-500:]}")
            with open(hc, encoding="utf-8") as fh:
                rows[ctl] += list(csv.DictReader(fh))
    return rows


def fnum(x):
    return None if x in (None, "", "None", "nan") else float(x)


def hstats(rows):
    n = len(rows)
    cnt = {k: sum(r["class"] == k for r in rows) for k in CLASSES}
    ratio = {k: (v / n if n else None) for k, v in cnt.items()}
    cond = {k: (sum(int(r[f"c_{k}"]) for r in rows) / n if n else None) for k in CLASSES[:-1]}
    clean = [r for r in rows if r["next_rot_in_window"] != "True"]
    hi = [r for r in rows if abs(fnum(r["w_odom_h"])) >= 0.4]
    lo = [r for r in rows if abs(fnum(r["w_odom_h"])) < 0.4]
    bb = [r for r in rows if fnum(r["w_pre"]) is not None]
    med = lambda v: statistics.median(v) if v else None  # noqa: E731
    return {
        "n": n, "count": cnt, "ratio": ratio, "cond_ratio": cond,
        "clean_n": len(clean), "clean_ratio": {k: (sum(r["class"] == k for r in clean) / len(clean) if clean else None)
                                               for k in CLASSES},
        "w_split": {"hi_n": len(hi), "hi_overshoot": sum(r["class"] == "overshoot" for r in hi),
                    "lo_n": len(lo), "lo_overshoot": sum(r["class"] == "overshoot" for r in lo)},
        "b_trace": (sum(abs(fnum(r["w_first"]) - fnum(r["w_pre"])) <= 0.1 for r in bb) / len(bb)) if bb else None,
        "b_n": len(bb),
        "w_odom_h_abs_p50": med([abs(fnum(r["w_odom_h"])) for r in rows]),
        "w_cmd_h_abs_p50": med([abs(fnum(r["w_cmd_h"])) for r in rows]),
        "w_odom_h_abs_mean": statistics.fmean([abs(fnum(r["w_odom_h"])) for r in rows]) if rows else None,
        "w_cmd_h_abs_mean": statistics.fmean([abs(fnum(r["w_cmd_h"])) for r in rows]) if rows else None,
    }


def leg_stats(legs):
    reint = [r["mid_reint_cmd_s"] for r in legs if r["mid_reint_cmd_s"] is not None]
    dori = [float(r["doridori"]) / (r["time_s"] / 60.0) for r in legs
            if r.get("doridori") not in (None, "", "None") and r["time_s"]]
    m, se = mean_se(reint)
    dm, dse = mean_se(dori)
    return {"legs": len(legs), "ok": sum(bool(r["ok"]) for r in legs), "reint": reint, "reint_mean": m,
            "reint_se": se, "dori": dori, "dori_mean": dm, "dori_se": dse, "contact_reps": tp.contact_reps(legs),
            "blocked_legs": sum(r["blocked"] > 0 for r in legs), "turn_mean": tp.mean(r["turn_s"] for r in legs),
            "time_mean": tp.mean(r["time_s"] for r in legs if r["ok"])}


def lower_by(a, b):
    """a가 b보다 2 SE 넘게 낮은가(Welch, 구간 단위)."""
    d, se = welch(a, b)
    return d is not None and se is not None and -d > 2 * se, d, se


def grade(full_a, full_b):
    return "지지" if full_a and full_b else ("약함" if full_a or full_b else "배제")


def verdicts(H, S):
    """H[(칸, controller)] = 넘김 통계, S[(칸, controller)] = 구간 통계."""
    v = {}
    # 5.1 a
    k0, k1, k2 = ("D0", L1), ("D1", L1), ("D2", L1)
    if all(k in H for k in (k0, k1, k2)):
        ns = [H[k]["n"] for k in (k0, k1, k2)]
        r0, r1, r2 = (H[k]["ratio"]["overshoot"] for k in (k0, k1, k2))
        m0, m1, m2 = (S[k]["reint_mean"] for k in (k0, k1, k2))
        d, se = welch(S[k2]["reint"], S[k0]["reint"])
        re_thr = d is not None and se is not None and d > 2 * se
        re_full = re_thr and None not in (m0, m1, m2) and m0 < m1 < m2
        if min(ns) < MIN_H:
            v["a"] = {"grade": "판정 못 함", "why": f"넘김 수 {ns} 가운데 20 미만", "reint": [m0, m1, m2]}
        else:
            ov_thr = r2 - r0 >= 0.10 - EPS
            ov_full = ov_thr and r0 < r1 < r2
            g = "지지" if ov_full and re_full else ("배제" if not ov_thr and not re_thr else "약함")
            v["a"] = {"grade": g, "overshoot": [r0, r1, r2], "reint": [m0, m1, m2], "reint_d2_d0": [d, se],
                      "ov_full": ov_full, "ov_thr": ov_thr, "re_full": re_full, "re_thr": re_thr, "n": ns}

    def pair(ctl, cls_keys, extra=None):
        a, b = ("D1", ctl), ("D1", L1)
        if a not in H or b not in H:
            return None
        if min(H[a]["n"], H[b]["n"]) < MIN_H:
            return {"grade": "판정 못 함", "n": [H[a]["n"], H[b]["n"]]}
        ra = sum(H[a]["ratio"][k] for k in cls_keys)
        rb = sum(H[b]["ratio"][k] for k in cls_keys)
        cls_ok = rb - ra >= 0.10 - EPS
        re_ok, d, se = lower_by(S[a]["reint"], S[b]["reint"])
        return {"grade": grade(cls_ok, re_ok), "ratio": [ra, rb], "cls_ok": cls_ok, "reint": [S[a]["reint_mean"],
                S[b]["reint_mean"]], "reint_diff": [d, se], "re_ok": re_ok, "n": [H[a]["n"], H[b]["n"]]}

    v["c"] = pair(C, ["overshoot", "slow"])
    v["d"] = pair(P, ["slow"])
    a, b = ("D1", E), ("D1", L1)
    if a in H and b in H:
        if min(H[a]["n"], H[b]["n"]) < MIN_H:
            v["e"] = {"grade": "판정 못 함", "n": [H[a]["n"], H[b]["n"]]}
        else:
            we, wl = H[a]["ratio"]["wobble"], H[b]["ratio"]["wobble"]
            dori_ok, d, se = lower_by(S[a]["dori"], S[b]["dori"])
            if wl < 0.05 - EPS:
                g, cls_ok = "배제", False
                why = "L1 출렁임 비율 < 0.05: 넘김 실패의 주된 꼴이 아님"
            else:
                cls_ok = we <= 0.5 * wl + EPS and wl - we >= 0.05 - EPS
                g, why = grade(cls_ok, dori_ok), ""
            v["e"] = {"grade": g, "why": why, "wobble": [we, wl], "cls_ok": cls_ok, "dori": [S[a]["dori_mean"],
                      S[b]["dori_mean"]], "dori_diff": [d, se], "dori_ok": dori_ok, "n": [H[a]["n"], H[b]["n"]]}
    return v


def b_grade(x):
    if x is None:
        return "판정 못 함"
    return "약함(추정)" if x >= 0.5 else ("배제(추정)" if x < 0.2 else "판정 못 함")


def reproduce(Hs, Ss, real):
    if Hs is None or Ss is None:
        return None
    re = Ss["reint_mean"]
    c3 = re is not None and 0.5 * REAL_REINT - EPS <= re <= 1.5 * REAL_REINT + EPS
    if min(Hs["n"], real["n"]) < MIN_H:  # 기준 문서 5절 표기: 넘김 20개 미만인 쪽은 꼴 비율로 판정하지 않는다
        return {"grade": "판정 못 함(①②), ③ " + ("채움" if c3 else "못 채움"), "n": [Hs["n"], real["n"]],
                "reint": re, "c": [None, None, c3]}
    top_sim = max(CLASSES, key=lambda k: Hs["ratio"][k])
    top_real = max(CLASSES, key=lambda k: real["ratio"][k])
    tvd = 0.5 * sum(abs(Hs["ratio"][k] - real["ratio"][k]) for k in CLASSES)
    c1, c2 = top_sim == top_real, tvd <= 0.25 + EPS
    g = "재현" if c1 and c2 and c3 else ("부분 재현" if c3 and (c1 or c2) else "재현 안 됨")
    return {"grade": g, "top": [top_sim, top_real], "tvd": tvd, "reint": re, "c": [c1, c2, c3]}


def finalize_p(passes):
    """5.7: P는 D1 S 규칙과 c_moving · e3_box 둘 다 채워야 통과. 칸이 없으면 판정 못 함(D1에서 떨어졌으면 False)."""
    if P not in passes:
        return
    sub = [passes[P].get(c) for c in ("P_c_moving", "P_e3box")]
    if passes[P].get("pass") is False or any(x is not None and not x["ok"] for x in sub):
        passes[P]["final"] = False  # 하나라도 못 채우면 나머지가 없어도 불통과
    elif "pass" not in passes[P]:
        passes[P]["final"] = "판정 못 함(D1 칸 없음)"
    elif any(x is None for x in sub):
        passes[P]["final"] = "판정 못 함(c_moving 또는 e3_box 칸 없음)"
    else:
        passes[P]["final"] = True


def pct(x):
    return "-" if x is None else f"{100 * x:.0f} %"


def f2(x, d=2):
    return "-" if x is None else f"{x:.{d}f}"


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--root", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--cells", nargs="*", default=list(CELLS))
    a = ap.parse_args(argv)
    root, out = Path(a.root), Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    H, S, merge_info, s_rows = {}, {}, {}, {}
    for cell in a.cells:
        if not (root / cell / "legs").is_dir():
            print(f"{cell}: 칸 원본 없음, 건너뜀")
            continue
        scen, cfg = CELLS[cell]
        co = out / cell
        co.mkdir(exist_ok=True)
        used, info = merge_cell(root, cell)
        merge_info[cell] = info
        md = root / "_merged" / cell
        shutil.rmtree(md, ignore_errors=True)
        md.mkdir(parents=True)
        for r, _ in used:
            name = f"{r['scenario']}_{r['leg']}_{r['controller']}_{r['repeat']}.json" if r["leg"] else \
                f"{r['scenario']}_{r['controller']}_{r['repeat']}.json"
            with open(md / name, "w", encoding="utf-8") as fh:
                json.dump(r, fh)
        p = subprocess.run([sys.executable, "-B", str(NAV / "tune_report.py"), "--config", str(REPO / cfg),
                            "--legs", str(md), "--out", str(co)], capture_output=True, text=True)
        (co / "tune_report.log").write_text(p.stdout + p.stderr, encoding="utf-8")
        if p.returncode != 0:
            raise RuntimeError(f"tune_report failed for {cell}: {p.stderr[-500:]}")
        rows = tp.load([co / "tune_legs.csv"])
        s_rows[cell] = rows
        for src in [cell, f"{cell}_r1"]:
            for f in ("cell.txt", "runs.txt"):
                if (root / src / f).is_file():
                    shutil.copy(root / src / f, co / (f if src == cell else f"r1_{f}"))
        hrows = classify(root, cell, scen, used, co)
        for ctl in sorted({r["controller"] for r in rows}):
            S[(cell, ctl)] = leg_stats([r for r in rows if r["controller"] == ctl])
            if ctl in hrows:
                H[(cell, ctl)] = hstats(hrows[ctl])
    with open(REAL_CSV, encoding="utf-8") as fh:
        real = hstats(list(csv.DictReader(fh)))
    V = verdicts(H, S)
    V["b"] = {"real": [real["b_trace"], b_grade(real["b_trace"]), real["b_n"]]}
    if ("D1", L1) in H:
        x = H[("D1", L1)]
        V["b"]["sim_D1"] = [x["b_trace"], b_grade(x["b_trace"]), x["b_n"]]
    V["reproduce"] = reproduce(H.get(("D1", L1)), S.get(("D1", L1)), real)
    # 5.7 E · P 통과(앞 문서 6절 S 규칙, 시간 규칙 포함) + P의 c_moving · e3_box 접촉 · 멈춤
    passes = {}
    if "D1" in s_rows:
        st = tp.s_table(s_rows["D1"], cands=[C, E, P], rpp_time=True)
        st.pop("_ref")
        passes = {c: {"pass": st[c]["pass"], "checks": st[c]["checks"], "reint": st[c]["reint"]}
                  for c in (C, E, P) if c in st}
    for cell in ("P_c_moving", "P_e3box"):
        if (cell, P) in S and (cell, L1) in S:
            passes.setdefault(P, {})[cell] = {
                "contact_P": S[(cell, P)]["contact_reps"], "contact_L1": S[(cell, L1)]["contact_reps"],
                "blocked_P": S[(cell, P)]["blocked_legs"],
                "ok": S[(cell, P)]["contact_reps"] <= S[(cell, L1)]["contact_reps"] and S[(cell, P)]["blocked_legs"] == 0}
    finalize_p(passes)
    V["pass"] = passes
    dump = {"merge": merge_info, "handoff": {f"{c}|{k}": v for (c, k), v in H.items()},
            "legs": {f"{c}|{k}": {kk: vv for kk, vv in v.items() if kk not in ("reint", "dori")} for (c, k), v in S.items()},
            "real_1202_l1": real, "verdicts": V}
    (out / "summary.json").write_text(json.dumps(dump, ensure_ascii=False, indent=1, default=str), encoding="utf-8")
    # 표
    L = ["# A4 시뮬 칸 요약(a4_analyze.py가 만든다)", "",
         "| 칸 | controller | 넘김 | " + " | ".join(KO[k] for k in CLASSES) +
         " | 창 안 다음 개입 없음만 지나침 | 넘길 때 odom w 절댓값 ≥ 0.4 지나침 | < 0.4 지나침 | 넘길 때 odom w 절댓값 p50 | 넘길 때 명령 w 절댓값 p50 | b 흔적 |",
         "|" + "---|" * (9 + len(CLASSES))]
    for (cell, ctl), h in sorted(H.items()):
        ws = h["w_split"]
        L.append(f"| {cell} | {ctl} | {h['n']} | " + " | ".join(f"{h['count'][k]} ({pct(h['ratio'][k])})" for k in CLASSES)
                 + f" | {pct(h['clean_ratio']['overshoot'])} (n {h['clean_n']}) | {ws['hi_overshoot']}/{ws['hi_n']}"
                 f" | {ws['lo_overshoot']}/{ws['lo_n']} | {f2(h['w_odom_h_abs_p50'])} | {f2(h['w_cmd_h_abs_p50'])}"
                 f" | {pct(h['b_trace'])} |")
    ws = real["w_split"]
    L.append(f"| 실물 1202_l1 | L1 | {real['n']} | " + " | ".join(f"{real['count'][k]} ({pct(real['ratio'][k])})"
             for k in CLASSES) + f" | {pct(real['clean_ratio']['overshoot'])} (n {real['clean_n']})"
             f" | {ws['hi_overshoot']}/{ws['hi_n']} | {ws['lo_overshoot']}/{ws['lo_n']} | {f2(real['w_odom_h_abs_p50'])}"
             f" | {f2(real['w_cmd_h_abs_p50'])} | {pct(real['b_trace'])} |")
    L += ["", "| 칸 | controller | 구간 | 성공 | 재개입 s/구간 (± SE) | w 바뀜/분 (± SE) | 회전 s/구간 | 시간 s (성공) | 접촉 판 | 10 s 멈춤 구간 |",
          "|---|---|---|---|---|---|---|---|---|---|"]
    for (cell, ctl), s in sorted(S.items()):
        L.append(f"| {cell} | {ctl} | {s['legs']} | {s['ok']}/{s['legs']} | {f2(s['reint_mean'])} ± {f2(s['reint_se'])}"
                 f" | {f2(s['dori_mean'], 1)} ± {f2(s['dori_se'], 1)} | {f2(s['turn_mean'])} | {f2(s['time_mean'], 1)}"
                 f" | {s['contact_reps']} | {s['blocked_legs']} |")
    L += ["", "## 판정(기준 문서 5절)", "", "```", json.dumps({k: v for k, v in V.items()}, ensure_ascii=False, indent=1,
                                                         default=str), "```", "",
          "## 실시간 비 보충", "", "```", json.dumps(merge_info, ensure_ascii=False, default=str), "```"]
    (out / "summary.md").write_text("\n".join(L) + "\n", encoding="utf-8")
    print("\n".join(L))


if __name__ == "__main__":
    main()
