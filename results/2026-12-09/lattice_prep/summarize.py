#!/usr/bin/env python3
"""갈래 CSV를 표로: python3 summarize.py <원자료 폴더> [갈래 ...] (갈래를 안 주면 그 폴더에서 돈 갈래)"""
import csv
import math
import statistics
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "tools" / "real_pode"))
import plan_time as pt  # noqa: E402

VARIANTS = ("navfn", "lattice_pad0", "lattice_pad001", "lattice_r005_pad0", "lattice_r005_pad001",
            "lattice_noae_pad0", "lattice_noae_pad001", "lattice_r005_noae_pad0", "lattice_r005_noae_pad001")
SHORT = {"navfn": "NavFn", "lattice_pad0": "L·0", "lattice_pad001": "L·0.01",
         "lattice_r005_pad0": "r05·0", "lattice_r005_pad001": "r05·0.01",
         "lattice_noae_pad0": "AE끔·0", "lattice_noae_pad001": "AE끔·0.01",
         "lattice_r005_noae_pad0": "r05+AE끔·0", "lattice_r005_noae_pad001": "r05+AE끔·0.01"}
# NavFn보다 이만큼 넘게 길면 "긴 다리"로 센다
LONG_M = 0.1
INCOMPLETE = set()
MISSING = {}


def variants_in(folder: Path) -> list:
    """그 폴더에서 돈 갈래(CSV나 끝 코드가 있는 것)만, VARIANTS 순서로."""
    return [v for v in VARIANTS if (folder / f"{v}.csv").exists() or (folder / f"{v}.rc").exists()]


def load(folder: Path, variants=VARIANTS) -> dict:
    """이번 판에 돌린 갈래만 읽는다. CSV가 없는 갈래는 MISSING에 끝 코드와 함께 적는다."""
    out = {}
    MISSING.clear()
    for v in variants:
        path = folder / f"{v}.csv"
        if not path.exists():
            rc = folder / f"{v}.rc"
            MISSING[v] = rc.read_text().strip() if rc.exists() else "없음"
            continue
        if path.exists():
            with open(path, encoding="utf-8") as f:
                rows = list(csv.DictReader(f))
            for r in rows:
                r["ok"] = r["ok"] == "True"
            out[v] = rows
            rc = folder / f"{v}.rc"
            if not rc.exists() or rc.read_text().strip() != "0":
                # plan_time이 끝까지 돌지 못한 갈래: 표에 불완전으로 적는다
                INCOMPLETE.add(v)
    return out


def _f(x, fmt):
    return "-" if x is None or (isinstance(x, float) and math.isnan(x)) else format(x, fmt)


def totals(data: dict) -> dict:
    """갈래마다 합계: 호출, 실패 호출, 실패 다리, p50 · p95 · 최대 ms, 길이 합, NavFn보다 LONG_M 넘게 긴 다리 수."""
    vs = [v for v in VARIANTS if v in data]
    legs = list(dict.fromkeys(r["leg"] for v in vs for r in data[v]))
    lengths = {v: {leg: pt.summarize([r for r in data[v] if r["leg"] == leg])["length_m"] for leg in legs}
               for v in vs}
    out = {}
    for v in vs:
        rows = data[v]
        s = pt.summarize(rows)
        ms = [float(r["plan_ms"]) for r in rows if r["ok"]]
        failed = [leg for leg in legs if any(not r["ok"] for r in rows if r["leg"] == leg)]
        per_leg = list(lengths[v].values())
        total = sum(per_leg) if per_leg and not any(math.isnan(x) for x in per_leg) else float("nan")
        long_legs = None
        # 어느 쪽이든 길이가 없는 다리가 있으면 셀 수 없다("-")
        if "navfn" in lengths and not any(math.isnan(lengths[v][leg]) or math.isnan(lengths["navfn"][leg])
                                          for leg in legs):
            nav = lengths["navfn"]
            long_legs = sum(1 for leg in legs if round(lengths[v][leg] - nav[leg], 6) > LONG_M)
        out[v] = {"calls": s["calls"], "fail": s["fail"], "failed_legs": len(failed), "p50": s["p50_ms"],
                  "p95": s["p95_ms"], "max": max(ms) if ms else None, "length": total, "long_legs": long_legs,
                  "complete": v not in INCOMPLETE}
    return out


def table(data: dict) -> str:
    vs = [v for v in VARIANTS if v in data]
    lines = ["## 갈래 합계", "",
             f"| 갈래 | 호출 | 실패 호출 | 실패 다리 | p50 ms | p95 ms | 최대 ms | 길이 합 m | NavFn보다 {LONG_M} m 넘게 긴 다리 |",
             "|---|---|---|---|---|---|---|---|---|"]
    legs = list(dict.fromkeys(r["leg"] for v in vs for r in data[v]))
    for v, rc in MISSING.items():
        lines.append(f"| {SHORT[v]} (결과 없음, rc={rc}) | - | - | - | - | - | - | - | - |")
    for v, t in totals(data).items():
        mark = " (불완전)" if not t["complete"] else ""
        lines.append(f"| {SHORT[v]}{mark} | {t['calls']} | {t['fail']} | {t['failed_legs']} | {_f(t['p50'], '.1f')} | "
                     f"{_f(t['p95'], '.1f')} | {_f(t['max'], '.1f')} | {_f(t['length'], '.3f')} | "
                     f"{'-' if t['long_legs'] is None else t['long_legs']} |")
    head = " | ".join(f"길이 {SHORT[v]}" for v in vs) + " | " + " | ".join(f"p95 {SHORT[v]}" for v in vs)
    lines += ["", "## 다리별 (길이 m 중앙값, p95 ms, 실패는 `실패 n/호출`)", "",
              f"| 다리 | {head} | 실패 |", "|---" * (1 + 2 * len(vs) + 1) + "|"]
    for leg in legs:
        cells, p95s, fails = [], [], []
        for v in vs:
            s = pt.summarize([r for r in data[v] if r["leg"] == leg])
            cells.append(_f(s["length_m"], ".3f"))
            p95s.append(_f(s["p95_ms"], ".1f"))
            if s["fail"]:
                fails.append(f"{SHORT[v]} {s['fail']}/{s['calls']}")
        lines.append(f"| {leg} | {' | '.join(cells)} | {' | '.join(p95s)} | {', '.join(fails) or '-'} |")
    return "\n".join(lines)


def errors(data: dict) -> str:
    out = []
    for v, rows in data.items():
        bad = [r for r in rows if not r["ok"]]
        for key in dict.fromkeys((r["leg"], r["error_code"], r["error_msg"]) for r in bad):
            out.append(f"- {SHORT[v]} {key[0]}: code {key[1]} {key[2]}")
    return "\n".join(["", "## 실패 내용", ""] + (out or ["- 없음"]))


if __name__ == "__main__":
    if len(sys.argv) < 2:
        sys.exit(f"usage: summarize.py FOLDER [{' '.join(VARIANTS)}]")
    picked = sys.argv[2:] or variants_in(Path(sys.argv[1]))
    bad = [v for v in picked if v not in VARIANTS]
    if bad:
        sys.exit(f"usage: summarize.py FOLDER [{' '.join(VARIANTS)}]")
    d = load(Path(sys.argv[1]), picked)
    print(table(d) + "\n" + errors(d))
