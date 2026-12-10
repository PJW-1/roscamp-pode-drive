"""0b-6 시뮬 칸 분석(docs/mppi_0b6_time_rule_2026-12-03.md 3.1절 · 3.2절 · 5절). 칸 폴더는 바꾸지 않는다.
  python3 b6_analyze.py --root ~/ros2camp/podedrive_ws/mppi_0b6_2026-12-03/sim --out <저장소>/results/2026-12-03/mppi_0b6/sim
      [--cells N_oe3 N_e3box ...] [--judge N_oe3:N_e3box] [--cands FollowPathMPPI_N04 FollowPathMPPI_N06]
- 칸마다 장면 · 설정은 그 칸의 cell.txt에서 읽는다. 실시간 비 0.9 미만 판 버리기와 보충 칸(<칸>_r1) 붙이기, 구간 표,
  넘김 꼴 분류는 A4의 a4_analyze.py 함수를 그대로 쓴다(같은 정의 · 같은 도구).
- 3.1절 판정: --judge "<oe3 칸>:<e3_box 칸>"의 후보마다 ① 지나침 비율이 L1보다 0.10 이상 낮음, ② 재개입 s/구간이
  L1보다 2 SE 넘게 낮음, ③ 두 칸 모두 성공 10/10 · 접촉 판이 L1보다 늘지 않음 · 10 s 넘는 멈춤 0.
  10 s 넘는 멈춤은 BLOCKED 사건이 있거나 goal 밖 멈춤(stall_far_s)이 10 s를 넘는 구간으로 센다.
- 판정하지 않는 경우: 넘김 20개 미만, L1의 구간이 모자람, 후보나 L1에 값을 모르는 구간(몸 거리 · 재개입 · 실시간 비)이
  있음. e3_box 칸이 없거나 그 칸에 후보가 없으면 ①②만 내고 ③은 "판정 못 함"으로 둔다(③을 채운 것으로 치지 않는다).
- 3.2절 판정: --judge32 "<oe3 칸>:<e3_box 칸>"의 후보(--cands32)마다 1 두 칸 모두 성공 · 멈춤 0 · 접촉 판이 L1보다 늘지 않음,
  2 oe3 방향마다 성공 구간 시간 차이(후보 − L1)가 2 SE 이하, 3 oe3 칸 재개입 평균이 L1의 절반 이하(5.3절).
  허용 오차는 없다. 본 실패(구간 모자람 · 실패 · 멈춤 · 늘어난 접촉 · 느림 · 재개입)는 값을 모르는 구간이 있어도 "미달"로 내고,
  실패가 없는데 값을 모르는 구간 · 10판보다 많은 구간 · 모자란 L1 · 없는 e3_box 칸(장면이 e3_box인 칸만 센다)이 있으면 "판정 못 함"이다.
- 5.4절 민감도: --sens <oe3 칸>의 FollowPathMPPI_G* 마다 그 칸 하나에서 위 세 항목(1번은 그 칸 몫만)을 보고
  견딤 · 못 견딤 · 판정 못 함으로 낸다. 기준 G와의 재개입 차이(Welch)는 적기만 한다.
- oe3 칸의 L1 줄마다 A4 5.6 재현 규칙(실물 1202_l1 대비)을 함께 낸다(5.2 맞추기).
"""
import argparse
import csv
import json
import shutil
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[3]
A4 = REPO / "results" / "2026-12-03" / "mppi_a4" / "sim"
sys.path.insert(0, str(A4))
import a4_analyze as a4  # noqa: E402

tp = a4.tp
L1, RPP = a4.L1, a4.RPP
STALL_S = 10.0
NEED_REPS = 10
EPS = a4.EPS


def cell_info(d: Path):
    """cell.txt 첫 줄에서 장면과 설정 파일을 읽는다."""
    words = (d / "cell.txt").read_text(encoding="utf-8").splitlines()[0].split()
    return words[words.index("scenario") + 1], words[words.index("config") + 1]


def cell_controllers(d: Path):
    """cell.txt 첫 줄에서 그 칸에 돌린 controller 이름들을 읽는다."""
    words = (d / "cell.txt").read_text(encoding="utf-8").splitlines()[0].split()
    return words[words.index("controllers") + 1:words.index("repeats")]


def stalled(legs):
    return sum(r["blocked"] > 0 or (r.get("stall_far_s") or 0) > STALL_S for r in legs)


def safety(legs, scen, no_rtf=0):
    """3.1절 ③의 한 칸 몫: 구간이 다 있고 모두 성공, 멈춤 0. 접촉 판 수는 L1과 견주려고 함께 낸다.
    unknown = 몸 거리나 재개입 값이 없는 구간 수 + 실시간 비를 모르는 구간 수(no_rtf)."""
    want = tp.SCENE_LEGS.get(scen, ("",))
    full = tp.complete(legs, want, NEED_REPS)
    unknown = sum(r["body_min_m"] is None or r.get("mid_reint_cmd_s") is None for r in legs) + no_rtf
    return {"legs": len(legs), "ok": sum(bool(r["ok"]) for r in legs), "complete": full,
            "contact_reps": tp.contact_reps(legs), "stalled": stalled(legs), "unknown": unknown,
            "extra": len(legs) > NEED_REPS * len(want)}


def grade_31(Hc, Hl, Sc, Sl, safe):
    """3.1절 등급. safe = 칸마다 (후보 안전, L1 안전). 칸이 없거나 그 칸에 후보가 없으면 None을 넣는다."""
    have = [p for p in safe if p is not None]
    ok3 = all(c["complete"] and c["ok"] == c["legs"] and c["stalled"] == 0 and c["contact_reps"] <= b["contact_reps"]
              for c, b in have)
    # 있는 칸에서 못 채웠으면 못 채움, 다 채웠어도 빠진 칸이 있으면 모름
    s3 = False if not ok3 else (None if len(have) < len(safe) or not have else True)
    out = {"n": [Hc["n"], Hl["n"]], "overshoot": [Hc["ratio"]["overshoot"], Hl["ratio"]["overshoot"]],
           "reint": [Sc["reint_mean"], Sl["reint_mean"]], "c3": s3}
    if min(Hc["n"], Hl["n"]) < a4.MIN_H:
        return {**out, "grade": "판정 못 함", "why": "넘김 20개 미만"}
    if any(not b["complete"] for _, b in have):
        return {**out, "c3": None, "grade": "판정 못 함(L1 구간 모자람)"}
    if any(c["unknown"] or b["unknown"] for c, b in have):
        return {**out, "c3": None, "grade": "판정 못 함(값을 모르는 구간 있음)"}
    c1 = Hl["ratio"]["overshoot"] - Hc["ratio"]["overshoot"] >= 0.10 - EPS
    c2, d, se = a4.lower_by(Sc["reint"], Sl["reint"])
    g = a4.grade(c1, c2)
    verdict = g if s3 else ("③ 못 채움" if s3 is False else "③ 판정 못 함(e3_box 칸 없음)")
    return {**out, "c1": c1, "c2": c2, "reint_diff": [d, se], "grade_12": g, "grade": verdict}


def grade_32(Sc, Sl, Tc, Tl, safe):
    """3.2절 판정(지연 보상 칸). Tc · Tl = oe3 방향별 성공 구간 시간, safe = [(후보, L1) oe3 칸, e3_box 칸 또는 None].
    1 성공 · 멈춤 0 · 접촉 판이 L1보다 늘지 않음(두 칸), 2 방향마다 후보 − L1 ≤ 2 SE, 3 재개입 ≤ L1의 절반.
    허용 오차를 두지 않는다. 본 실패는 값을 모르는 구간이 있어도 "미달"로 낸다."""
    have = [p for p in safe if p is not None]
    out = {"reint": [Sc["reint_mean"], Sl["reint_mean"]]}

    def why(c, b):
        """이 칸의 값을 믿고 견줄 수 없는 이유(없으면 None)."""
        if not b["complete"]:
            return "L1 구간 모자람"
        if c["unknown"] or b["unknown"]:
            return "값을 모르는 구간 있음"
        if c.get("extra") or b.get("extra"):
            return "구간이 10판보다 많음"
        return None

    whys = [w for w in (why(c, b) for c, b in have) if w]
    # 1: 본 실패(구간 모자람 · 실패 · 멈춤)는 그대로 실패. 접촉은 L1 수를 믿을 수 있을 때만 견준다
    bad1 = any(not c["complete"] or c["ok"] != c["legs"] or c["stalled"] > 0 for c, _ in have) or \
        any(c["contact_reps"] > b["contact_reps"] for c, b in have if why(_CLEAN, b) is None)
    c1 = False if bad1 else (None if whys or len(have) < len(safe) else True)
    # 2 · 3: oe3 칸(첫 칸) 값을 믿을 수 있을 때만
    c2 = c3 = None
    if have and safe[0] is not None and why(*safe[0]) is None:
        time = {d: tp.welch(Tc.get(d, []), Tl[d]) for d in Tl}
        out["time"] = {d: [v[0], v[1]] for d, v in time.items()}
        if any(d is not None and se is not None and d > 2 * se for d, se in time.values()):
            c2 = False
        elif any(d is None or se is None for d, se in time.values()):
            whys.append("시간을 견줄 구간 모자람")
        else:
            c2 = True
        c3 = Sc["reint_mean"] <= 0.5 * Sl["reint_mean"]
    failed = [k for k, ok in (("1", c1), ("2", c2), ("3", c3)) if ok is False]
    out.update(c1=c1, c2=c2, c3=c3, failed=failed)
    if failed:
        return {**out, "grade": "미달"}
    if whys:
        return {**out, "grade": f"판정 못 함({whys[0]})"}
    if len(have) < len(safe):
        return {**out, "grade": "판정 못 함(e3_box 칸 없음)"}
    return {**out, "grade": "통과"}


_CLEAN = {"unknown": 0, "complete": True}


def safe_pairs32(m, cells, box, cand):
    """3.2절에 쓸 칸별 (후보 안전, L1 안전). 첫 칸은 oe3 장면이어야 하고, 둘째 칸은 e3_box 장면일 때만 센다."""
    if m.get("scen") != "oe3":
        raise ValueError("3.2절의 첫 칸은 oe3 장면이어야 한다")
    b = cells.get(box) if box else None
    ok = b is not None and b.get("scen") == "e3_box" and cand in b["safe"] and L1 in b["safe"]
    return [(m["safe"][cand], m["safe"][L1]), (b["safe"][cand], b["safe"][L1]) if ok else None]


def safe_pairs(m, cells, box, cand):
    """③에 쓸 칸별 (후보 안전, L1 안전). e3_box 칸이 없거나 그 칸에 후보나 L1이 없으면 그 자리는 None."""
    b = cells.get(box, {}).get("safe", {}) if box else {}
    return [(m["safe"][cand], m["safe"][L1]), (b[cand], b[L1]) if cand in b and L1 in b else None]


def run_cell(root: Path, cell: str, out: Path):
    scen, cfg = cell_info(root / cell)
    co = out / cell
    co.mkdir(parents=True, exist_ok=True)
    used, info = a4.merge_cell(root, cell)
    md = root / "_merged" / cell
    shutil.rmtree(md, ignore_errors=True)
    md.mkdir(parents=True)
    for r, _ in used:
        name = f"{r['scenario']}_{r['leg']}_{r['controller']}_{r['repeat']}.json" if r["leg"] else \
            f"{r['scenario']}_{r['controller']}_{r['repeat']}.json"
        with open(md / name, "w", encoding="utf-8") as fh:
            json.dump(r, fh)
    p = subprocess.run([sys.executable, "-B", str(a4.NAV / "tune_report.py"), "--config", cfg, "--legs", str(md),
                        "--out", str(co)], capture_output=True, text=True)
    (co / "tune_report.log").write_text(p.stdout + p.stderr, encoding="utf-8")
    if p.returncode != 0:
        raise RuntimeError(f"tune_report failed for {cell}: {p.stderr[-500:]}")
    rows = tp.load([co / "tune_legs.csv"])
    for src in [cell, f"{cell}_r1"]:
        for f in ("cell.txt", "runs.txt"):
            if (root / src / f).is_file():
                shutil.copy(root / src / f, co / (f if src == cell else f"r1_{f}"))
    hrows = a4.classify(root, cell, scen, used, co)
    H, S, SAFE, T, TR = {}, {}, {}, {}, {}
    for ctl in sorted({r["controller"] for r in rows}):
        legs = [r for r in rows if r["controller"] == ctl]
        no_rtf = sum(a4.rtf(r) is None for r, _ in used if r["controller"] == ctl)
        S[ctl], SAFE[ctl] = a4.leg_stats(legs), safety(legs, scen, no_rtf)
        T[ctl] = {d or "-": a4.mean_se([r["time_s"] for r in legs if r["leg"] == d and r["ok"]])
                  for d in tp.SCENE_LEGS.get(scen, ("",))}
        TR[ctl] = {d or "-": [r["time_s"] for r in legs if r["leg"] == d and r["ok"]]
                   for d in tp.SCENE_LEGS.get(scen, ("",))}
        if ctl in hrows:
            H[ctl] = a4.hstats(hrows[ctl])
    return {"scen": scen, "merge": info, "H": H, "S": S, "safe": SAFE, "time": T, "times": TR}


def grade_sens(m, cand):
    """5.4절 민감도 판정: oe3 칸 하나에서 3.2절 세 항목(1번은 이 칸 몫만). 낱말은 견딤 · 못 견딤 · 판정 못 함."""
    if m.get("scen") != "oe3":
        raise ValueError("민감도 칸은 oe3 장면이어야 한다")
    v = grade_32(m["S"][cand], m["S"][L1], m["times"][cand], m["times"][L1], [(m["safe"][cand], m["safe"][L1])])
    v["grade"] = {"통과": "견딤", "미달": "못 견딤"}.get(v["grade"], v["grade"])
    return v


BASE_G = "FollowPathMPPI_G"


def sens_rows(m, names):
    """5.4절 표의 줄: 칸에 돌리기로 한 FollowPathMPPI_G* 마다 한 줄. 기준 G는 값만 내고 판정하지 않는다.
    자료가 없는 설정도 줄로 남긴다."""
    out = {}
    for cand in [n for n in names if n.startswith(BASE_G)]:
        if L1 not in m["S"]:
            out[cand] = {"reint": [None, None], "grade": "판정 못 함(L1 자료 없음)"}
        elif cand not in m["S"]:
            out[cand] = {"reint": [None, m["S"][L1]["reint_mean"]], "grade": "판정 못 함(자료 없음)"}
        else:
            v = grade_sens(m, cand)
            if cand == BASE_G:
                v["grade"] = "기준(판정 안 함)"
            elif BASE_G in m["S"]:
                v["vs_g"] = list(tp.welch(m["S"][cand]["reint"], m["S"][BASE_G]["reint"]))
            out[cand] = v
    return out


def pct(x):
    return "-" if x is None else f"{100 * x:.0f} %"


def f2(x, d=2):
    return "-" if x is None else f"{x:.{d}f}"


def short(c):
    return "RPP" if c == RPP else c.replace("FollowPathMPPI_", "")


def tables(cells, real):
    L = ["# 0b-6 시뮬 칸 요약(b6_analyze.py가 만든다)", ""]
    L += ["## 넘김 꼴 (겹치지 않는 꼴)", "",
          "| 칸 | controller | 넘김 | 붙음 | 지나침 | 느림 | 엉뚱한 방향 | 출렁임 | 기타 | 넘길 때 \\|odom w\\| ≥ 0.4 지나침"
          " | < 0.4 지나침 | 넘길 때 \\|odom w\\| p50 · 평균 | 넘길 때 \\|명령 w\\| p50 · 평균 |", "|" + "---|" * 13]

    def hrow(name, ctl, h):
        r, w = h["ratio"], h["w_split"]
        return (f"| {name} | {ctl} | {h['n']} | {pct(r['attach'])} | {pct(r['overshoot'])} | {pct(r['slow'])}"
                f" | {pct(r['wrong_way'])} | {pct(r['wobble'])} | {pct(r['other'])} | {w['hi_overshoot']}/{w['hi_n']}"
                f" | {w['lo_overshoot']}/{w['lo_n']} | {f2(h['w_odom_h_abs_p50'])} · {f2(h['w_odom_h_abs_mean'])}"
                f" | {f2(h['w_cmd_h_abs_p50'])} · {f2(h['w_cmd_h_abs_mean'])} |")
    for cell, c in cells.items():
        for ctl, h in c["H"].items():
            L.append(hrow(cell, short(ctl), h))
    L.append(hrow("실물 1202_l1", "L1", real))
    L += ["", "## 구간 숫자", "",
          "| 칸 | controller | 성공 | A↔B 시간 s (구간별 평균 ± SE) | 제자리 회전 s/구간 | 재개입 s/구간 (± SE) | 접촉 판"
          " | 10 s 넘는 멈춤 구간 | 값을 모르는 구간 |", "|" + "---|" * 9]
    for cell, c in cells.items():
        for ctl, s in c["S"].items():
            sf = c["safe"][ctl]
            tt = ", ".join(f"{d} {f2(m, 1)} ± {f2(se, 1)}" for d, (m, se) in c["time"][ctl].items())
            L.append(f"| {cell} | {short(ctl)} | {sf['ok']}/{sf['legs']} | {tt} | {f2(s['turn_mean'], 1)}"
                     f" | {f2(s['reint_mean'])} ± {f2(s['reint_se'])} | {sf['contact_reps']} | {sf['stalled']} | {sf['unknown']} |")
    return L


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--root", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--cells", nargs="*")
    ap.add_argument("--judge", nargs="*", default=[], help="<oe3 칸>:<e3_box 칸>(e3_box 칸은 비워도 된다)")
    ap.add_argument("--cands", nargs="*", default=["FollowPathMPPI_N04", "FollowPathMPPI_N06"])
    ap.add_argument("--judge32", nargs="*", default=[], help="3.2절: <oe3 칸>:<e3_box 칸>")
    ap.add_argument("--cands32", nargs="*", default=["FollowPathMPPI_G"])
    ap.add_argument("--sens", nargs="*", default=[], help="5.4절: 민감도 칸(oe3). L1과 기준 G를 뺀 FollowPathMPPI_G_* 를 본다")
    a = ap.parse_args(argv)
    root, out = Path(a.root).resolve(), Path(a.out).resolve()  # 분류 도구가 다른 폴더에서 돌아도 같은 곳을 쓴다
    out.mkdir(parents=True, exist_ok=True)
    names = a.cells or sorted(d.name for d in root.iterdir()
                              if (d / "legs").is_dir() and not d.name.endswith("_r1") and d.name != "_merged")
    cells = {c: run_cell(root, c, out) for c in names}
    with open(a4.REAL_CSV, encoding="utf-8") as fh:
        real = a4.hstats(list(csv.DictReader(fh)))
    V = {"3.1": {}, "3.2": {}, "sens": {}, "reproduce": {}}
    for cell in a.sens:
        for cand, v in sens_rows(cells[cell], cell_controllers(root / cell)).items():
            V["sens"][f"{cell}|{short(cand)}"] = v
    for spec in a.judge:
        main_cell, _, box = spec.partition(":")
        m = cells[main_cell]
        for cand in a.cands:
            if cand not in m["H"] or L1 not in m["H"]:
                continue
            safe = safe_pairs(m, cells, box, cand)
            v = grade_31(m["H"][cand], m["H"][L1], m["S"][cand], m["S"][L1], safe)
            v["box_cell"] = box if safe[1] is not None else None
            V["3.1"][f"{main_cell}|{short(cand)}"] = v
    for spec in a.judge32:
        main_cell, _, box = spec.partition(":")
        m = cells[main_cell]
        for cand in a.cands32:
            if cand not in m["S"] or L1 not in m["S"]:
                continue
            safe = safe_pairs32(m, cells, box, cand)
            v = grade_32(m["S"][cand], m["S"][L1], m["times"][cand], m["times"][L1], safe)
            v["box_cell"] = box if safe[1] is not None else None
            V["3.2"][f"{main_cell}|{short(cand)}"] = v
    for cell, c in cells.items():
        if c["scen"] == "oe3" and L1 in c["H"]:
            V["reproduce"][cell] = a4.reproduce(c["H"][L1], c["S"][L1], real)
    dump = {"cells": {k: {"scen": c["scen"], "merge": c["merge"], "handoff": c["H"], "safe": c["safe"],
                          "time": c["time"],
                          "legs": {ctl: {kk: vv for kk, vv in s.items() if kk not in ("reint", "dori")}
                                   for ctl, s in c["S"].items()}} for k, c in cells.items()},
            "real_1202_l1": real, "verdicts": V}
    (out / "summary.json").write_text(json.dumps(dump, ensure_ascii=False, indent=1, default=str), encoding="utf-8")
    L = tables(cells, real)
    L += ["", "## 3.1절 판정 (회전 늦추기)", "",
          "| 칸 | 후보 | 넘김 (후보 · L1) | ① 지나침 후보 · L1 | ② 재개입 후보 · L1 (차이, 2 SE) | ①② 등급 | ③ | 판정 |",
          "|" + "---|" * 8]
    for k, v in V["3.1"].items():
        cell, cand = k.split("|")
        d, se = v.get("reint_diff", [None, None])
        L.append(f"| {cell}{' + ' + v['box_cell'] if v['box_cell'] else ''} | {cand} | {v['n'][0]} · {v['n'][1]}"
                 f" | {pct(v['overshoot'][0])} · {pct(v['overshoot'][1])} {'채움' if v.get('c1') else '못 채움'}"
                 f" | {f2(v['reint'][0])} · {f2(v['reint'][1])} ({f2(d)}, {f2(None if se is None else 2 * se)})"
                 f" {'채움' if v.get('c2') else '못 채움'} | {v.get('grade_12', '-')} | {'모름' if v['c3'] is None else ('채움' if v['c3'] else '못 채움')}"
                 f" | **{v['grade']}** |")
    if V["3.2"]:
        L += ["", "## 3.2절 판정 (지연 보상)", "",
              "| 칸 | 후보 | 1 성공 · 멈춤 · 접촉 | 2 A↔B 후보 − L1 s (2 SE) | 3 재개입 후보 · L1 (절반 이하) | 판정 |",
              "|" + "---|" * 6]
        y3 = lambda b: "-" if b is None else ("채움" if b else "못 채움")  # noqa: E731
        for k, v in V["3.2"].items():
            cell, cand = k.split("|")
            tt = ", ".join(f"{d} {f2(x[0], 1)} ({f2(None if x[1] is None else 2 * x[1], 1)})"
                           for d, x in v.get("time", {}).items())
            L.append(f"| {cell}{' + ' + v['box_cell'] if v['box_cell'] else ''} | {cand} | {y3(v.get('c1'))}"
                     f" | {tt} {y3(v.get('c2'))} | {f2(v['reint'][0])} · {f2(v['reint'][1])} {y3(v.get('c3'))}"
                     f" | **{v['grade']}** |")
    if V["sens"]:
        L += ["", "## 5.4절 민감도 (d · τ ±20 %, 같은 칸 L1 기준)", "",
              "| 칸 | 설정 | 1 성공 · 멈춤 · 접촉 | 2 A↔B 설정 − L1 s (2 SE) | 3 재개입 설정 · L1 (절반 이하) | 재개입 설정 − G (2 SE) | 판정 |",
              "|" + "---|" * 7]
        ys = lambda b: "-" if b is None else ("채움" if b else "못 채움")  # noqa: E731
        for k, v in V["sens"].items():
            cell, cand = k.split("|")
            tt = ", ".join(f"{d} {f2(x[0], 1)} ({f2(None if x[1] is None else 2 * x[1], 1)})"
                           for d, x in v.get("time", {}).items())
            vg = v.get("vs_g")
            vs = "-" if not vg else f"{f2(vg[0])} ({f2(None if vg[1] is None else 2 * vg[1])})"
            L.append(f"| {cell} | {cand} | {ys(v.get('c1'))} | {tt} {ys(v.get('c2'))}"
                     f" | {f2(v['reint'][0])} · {f2(v['reint'][1])} {ys(v.get('c3'))} | {vs} | **{v['grade']}** |")
    L += ["", "## A4 5.6 재현 규칙 (oe3 칸의 L1 대 실물 1202_l1)", "",
          "| 칸 | ① 가장 많은 꼴 (시뮬 · 실물) | ② 총변동거리 (≤ 0.25) | ③ 재개입 s/구간 (1.7~5.1) | 판정 |", "|---|---|---|---|---|"]
    for cell, r in V["reproduce"].items():
        if r is None:
            continue
        top = " · ".join(a4.KO[x] for x in r["top"]) if "top" in r else "-"
        c = r["c"]
        y = lambda b: "-" if b is None else ("채움" if b else "못 채움")  # noqa: E731
        L.append(f"| {cell} | {top} {y(c[0])} | {f2(r.get('tvd'))} {y(c[1])} | {f2(r['reint'])} {y(c[2])} | **{r['grade']}** |")
    L += ["", "## 실시간 비로 버린 판과 보충", ""]
    for cell, c in cells.items():
        i = c["merge"]
        L.append(f"- {cell}: 버린 판 {len(i['dropped'])}개 {i['dropped'] or ''}, 붙인 판 {i['added'] or '없음'},"
                 f" 못 채운 판 {dict(i['short']) or '없음'}, 실시간 비를 모르는 구간 {i['legs_without_rtf']}")
    (out / "summary.md").write_text("\n".join(L) + "\n", encoding="utf-8")
    print("\n".join(L))
    return 0


if __name__ == "__main__":
    sys.exit(main())
