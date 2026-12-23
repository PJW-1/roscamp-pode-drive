#!/usr/bin/env python3
"""README 3.3절 후보 비교: 판마다 (a) · (b) · (c), 까닭, 지금 규칙의 정당한 멈춤 가운데 남은 것, 고르는 규칙.

사용법: python3 compare_candidates.py <출력 md> <run,run,...> <기준 per_bag> <이름=per_bag> [<이름=per_bag> ...]
  - "남는다"(3.3절): 후보의 멈춤 덩이가 기준 정당한 멈춤의 [첫 걸림 - 0.5 s, 끝]과 겹치고, 그 후보 멈춤이 정당으로 판정된 것.
  - 고르기(3.3절 차례): 1 남은 수가 가장 많음, 2 괜히 멈춤 / 전진 10분이 가장 적음, 3 괜히 멈춘 시간 비율이 가장 낮음.
    기준 per_bag은 후보가 아니다(비교 줄로만 적는다).
"""
import json
import sys
from collections import Counter
from pathlib import Path

CAUSES = ["turn_in_place", "wall_shelf", "self_return", "scan_gap", "other"]
KEEP_BEFORE = 0.5


def load(d, runs):
    rows = []
    for run in runs:
        for f in sorted(Path(d).glob(f"{run}_pode*.json")):
            rows.append(json.loads(f.read_text()))
    return rows


def metrics(rows):
    fwd = sum(r["fwd_s"] for r in rows)
    bad = [(r, e) for r in rows for e in r["events"] if e["stop"] and not e["justified"]]
    bad_s = sum(e["stop_s"] for _, e in bad)
    causes = Counter(e["cause"] for _, e in bad)
    cause_s = Counter()
    for _, e in bad:
        cause_s[e["cause"]] += e["stop_s"]
    return dict(fwd=fwd, bad=len(bad), rate=len(bad) / (fwd / 600.0), bad_s=bad_s, frac=bad_s / fwd,
                just=sum(r["justified_stops"] for r in rows), dodge=sum(r["dodge_candidates"] for r in rows),
                dodge_bad=sum(r["unjustified_dodges"] for r in rows), causes=causes, cause_s=cause_s)


def base_justified(rows):
    return [(r["run"], r["robot"], e) for r in rows for e in r["events"] if e["stop"] and e["justified"]]


def kept(base_rows, cand_rows):
    by = {(r["run"], r["robot"]): r for r in cand_rows}
    out = []
    for run, robot, e in base_justified(base_rows):
        lo, hi = e["t0"] - KEEP_BEFORE, e["t0"] + e["dur"]
        match = [c for c in by[(run, robot)]["events"]
                 if c["stop"] and c["t0"] <= hi + 1e-9 and c["t0"] + c["dur"] >= lo - 1e-9]
        good = [c for c in match if c["justified"]]
        out.append(dict(run=run, robot=robot, t0=e["t0"], why=e["justified"], kept=bool(good),
                        overlapping_stops=len(match), cand=good[0] if good else (match[0] if match else None)))
    return out


def main():
    out, runs, base = Path(sys.argv[1]), sys.argv[2].split(","), sys.argv[3]
    cands = [a.split("=", 1) for a in sys.argv[4:]]
    base_rows = load(base, runs)
    allm = {"기준(지금 규칙)": (metrics(base_rows), kept(base_rows, base_rows))}
    for name, d in cands:
        rows = load(d, runs)
        allm[name] = (metrics(rows), kept(base_rows, rows))
    L = [f"자료: {', '.join(runs)}. 기준 per_bag `{Path(base).name}`, 후보 "
         + ", ".join(f"{n} `{Path(d).name}`" for n, d in cands) + "\n"]
    n_base = len(base_justified(base_rows))
    L.append("| 판 | 전진 s | 괜히 멈춤 | (a) / 전진 10분 (바 1) | 괜히 멈춘 s | (b) 비율 (바 1 %) | (c) 괜히 비키기 후보 (바 0) "
             "| 정당한 멈춤 | 기준 정당한 멈춤 가운데 남음 |")
    L.append("|---|---|---|---|---|---|---|---|---|")
    for name, (m, k) in allm.items():
        ok = lambda c: "" if c else " **불합격**"  # noqa: E731
        L.append(f"| {name} | {m['fwd']:.1f} | {m['bad']} | {m['rate']:.1f}{ok(m['rate'] <= 1)} | {m['bad_s']:.2f} | "
                 f"{100 * m['frac']:.2f} %{ok(m['frac'] <= 0.01)} | {m['dodge_bad']} (후보 {m['dodge']}){ok(m['dodge_bad'] == 0)} | "
                 f"{m['just']} | {sum(x['kept'] for x in k)} / {n_base} |")
    L.append("")
    L.append("괜히 멈춤의 까닭(첫 걸림, 수 (멈춘 시간 s))\n")
    L.append("| 판 | " + " | ".join(CAUSES) + " |")
    L.append("|---|" + "---|" * len(CAUSES))
    for name, (m, _) in allm.items():
        L.append(f"| {name} | " + " | ".join(f"{m['causes'][c]} ({m['cause_s'][c]:.2f})" for c in CAUSES) + " |")
    L.append("")
    L.append("기준 정당한 멈춤마다 남았나(O = 남음, x = 안 남음; 괄호는 겹친 후보 멈춤 수와 그 판정)\n")
    L.append("| bag | 로봇 | t0 | 기준 이유 | " + " | ".join(n for n, _ in cands) + " |")
    L.append("|---|---|---|---|" + "---|" * len(cands))
    for i, (run, robot, e) in enumerate(base_justified(base_rows)):
        cells = []
        for name, _ in cands:
            x = allm[name][1][i]
            c = x["cand"]
            note = f"{x['overlapping_stops']}" + (f", t0 {c['t0']} {c['justified'] or '괜히'}" if c else "")
            cells.append(f"{'O' if x['kept'] else 'x'} ({note})")
        L.append(f"| {run} | {robot} | {e['t0']} | {e['justified']} | " + " | ".join(cells) + " |")
    L.append("")
    if cands:
        order = sorted((n for n, _ in cands),
                       key=lambda n: (-sum(x["kept"] for x in allm[n][1]), allm[n][0]["rate"], allm[n][0]["frac"]))
        best = order[0]
        kb = sum(x["kept"] for x in allm[best][1])
        tied1 = [n for n in order if sum(x["kept"] for x in allm[n][1]) == kb]
        step = 1
        if len(tied1) > 1:
            step = 2
            tied2 = [n for n in tied1 if allm[n][0]["rate"] == allm[best][0]["rate"]]
            if len(tied2) > 1:
                step = 3
                tied3 = [n for n in tied2 if allm[n][0]["frac"] == allm[best][0]["frac"]]
                if len(tied3) > 1:
                    best, step = "동률(" + ", ".join(tied3) + ")", "없음: 3단계까지 같음"
        L.append(f"고르는 규칙(3.3절 차례): 차례 {' > '.join(order)}; 고른 것 **{best}**, 정한 단계 {step}"
                 f"(1단계 남은 수가 같은 후보: {', '.join(tied1)})")
        print(f"choice {best} (rule step {step}); order {order}")
    out.write_text("\n".join(L) + "\n", encoding="utf-8", newline="\n")
    for name, (m, k) in allm.items():
        print(f"{name}: fwd {m['fwd']:.1f} s, unjust {m['bad']} ({m['rate']:.1f}/10min), {m['bad_s']:.2f} s "
              f"({100 * m['frac']:.2f} %), dodge unjust {m['dodge_bad']}/{m['dodge']}, justified {m['just']}, "
              f"kept {sum(x['kept'] for x in k)}/{n_base}, causes {dict(m['causes'])}")


if __name__ == "__main__":
    main()
