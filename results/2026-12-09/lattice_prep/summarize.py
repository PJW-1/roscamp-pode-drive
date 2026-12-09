#!/usr/bin/env python3
"""갈래 CSV를 표로: python3 summarize.py <원자료 폴더> [갈래 ...] (갈래를 안 주면 셋 다)"""
import csv
import math
import statistics
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "tools" / "real_pode"))
import plan_time as pt  # noqa: E402

VARIANTS = ("navfn", "lattice_pad0", "lattice_pad001")
SHORT = {"navfn": "NavFn", "lattice_pad0": "L·0", "lattice_pad001": "L·0.01"}
INCOMPLETE = set()
MISSING = {}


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


def table(data: dict) -> str:
    vs = [v for v in VARIANTS if v in data]
    lines = ["## 갈래 합계", "",
             "| 갈래 | 호출 | 실패 호출 | 실패 다리 | p50 ms | p95 ms | 최대 ms | 길이 합 m |",
             "|---|---|---|---|---|---|---|---|"]
    legs = list(dict.fromkeys(r["leg"] for v in vs for r in data[v]))
    for v, rc in MISSING.items():
        lines.append(f"| {SHORT[v]} (결과 없음, rc={rc}) | - | - | - | - | - | - | - |")
    for v in vs:
        rows = data[v]
        s = pt.summarize(rows)
        ms = [float(r["plan_ms"]) for r in rows if r["ok"]]
        failed = [leg for leg in legs if any(not r["ok"] for r in rows if r["leg"] == leg)]
        per_leg = [pt.summarize([r for r in rows if r["leg"] == leg])["length_m"] for leg in legs]
        total = sum(per_leg) if not any(math.isnan(x) for x in per_leg) else float("nan")
        mark = " (불완전)" if v in INCOMPLETE else ""
        lines.append(f"| {SHORT[v]}{mark} | {s['calls']} | {s['fail']} | {len(failed)} | {_f(s['p50_ms'], '.1f')} | "
                     f"{_f(s['p95_ms'], '.1f')} | {_f(max(ms) if ms else None, '.1f')} | {_f(total, '.3f')} |")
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
    picked = sys.argv[2:] or list(VARIANTS)
    bad = [v for v in picked if v not in VARIANTS]
    if len(sys.argv) < 2 or bad:
        sys.exit(f"usage: summarize.py FOLDER [{' '.join(VARIANTS)}]")
    d = load(Path(sys.argv[1]), picked)
    print(table(d) + "\n" + errors(d))
