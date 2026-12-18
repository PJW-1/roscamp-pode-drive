#!/usr/bin/env python3
"""관제 기록 재생 판정: test/real1217-gz-2026-12-18(2b575a638)의 Gazebo 네 판 관제 기록을 ROS 없이 다시 넣는다.

    python results/2026-12-18/yield_stall/replay_check.py --out verdict          # 네 판을 프로세스 넷으로
    python results/2026-12-18/yield_stall/replay_check.py --report verdict       # 저장한 결과로 표만 다시

칸(재생할 때의 관제 파라미터 = 기록의 파라미터 + 아래 스위치):
  끔        스위치 없음. 기록과 같은 명령 · 사건이 나오는지도 본다(tools/replay.py)
  짝        끔으로 재생하며 비킬 자리 찾기(_clean_yield_leg)를 부를 때마다 같은 상태에서 켬(clean_yield_fast)도 불러
            결정(비킬 자리 · 없음=집으로 감)과 시간을 견준다. 켬의 결과는 버린다(사건도 내지 않는다)
  멈춤 켬   clean_yield_fast
  되풀이 켬 clean_close_on_pose
  둘 다     둘 다 켬
켬 칸은 기록의 로봇 보고를 그대로 넣으므로(열린 고리) 결정이 달라진 뒤의 상태는 실제 판과 다르다.
시간은 이 PC(Windows Python)의 벽시계로 잰 값이다.
"""
from __future__ import annotations

import argparse
import gzip
import json
import math
import subprocess
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path[:0] = [str(ROOT / "tools"), str(ROOT / "pc/fleet_core")]

SOURCE = "2b575a638"  # test/real1217-gz-2026-12-18
RUNS = ("run1", "box3_1", "box3_2", "box3_3")
CELLS = {"끔": {}, "짝": {}, "멈춤 켬": {"clean_yield_fast": True},
         "되풀이 켬": {"clean_close_on_pose": True},
         "둘 다": {"clean_yield_fast": True, "clean_close_on_pose": True}}
LIMIT_S = 1.5  # 로봇이 관제 신호를 잃고 서는 시간(HEARTBEAT_LOST)
FLAP_S = 1.0


def record(name: str) -> Path:
    """기록을 git에서 꺼내 풀어 둔다(이미 있으면 그대로)."""
    out = HERE / "records" / f"{name}.jsonl"
    if not out.exists():
        out.parent.mkdir(exist_ok=True)
        raw = subprocess.run(["git", "-C", str(ROOT), "show",
                              f"{SOURCE}:results/2026-12-18/real1217_gz/out/{name}/fleet_record.jsonl.gz"],
                             check=True, capture_output=True).stdout
        out.write_bytes(gzip.decompress(raw))
    return out


def flaps(events) -> list:
    """[(t, 까닭)]: 청소 로봇이 세워진 뒤 FLAP_S 안에 다시 보내지고, 다시 FLAP_S 안에 세워진 보냄."""
    seq = [(t, "stop", d) if c == "CLEAN_YIELD" and d.startswith("stops for") else (t, "send", d)
           for t, robot, c, d in events if c in ("CLEAN_YIELD", "CLEAN_SENT")
           and (c == "CLEAN_SENT" or d.startswith("stops for"))]
    return [(b[0], a[2]) for a, b, c in zip(seq, seq[1:], seq[2:], strict=False)
            if (a[1], b[1], c[1]) == ("stop", "send", "stop") and b[0] - a[0] <= FLAP_S + 1e-9
            and c[0] - b[0] <= FLAP_S + 1e-9]


def play(name: str, cell: str) -> dict:
    import replay as rp

    path = record(name)
    lines, (head, *rest), _ = rp._read(path)
    head = dict(head, params={**head["params"], **CELLS[cell]})
    now = [0.0]
    core = rp.start_core(head, lambda: now[0])
    produced = []
    core.record_to(produced.append)
    t = core.traffic
    calls, pairs = [], []
    real = t._clean_yield_leg

    def timed(m, other):
        t0 = time.perf_counter()
        leg = real(m, other)
        took = time.perf_counter() - t0
        calls.append((now[0], took, leg is not None))
        if cell == "짝":
            params, event, out = t.params, t._event, len(t._out)
            t.params, t._event = replace(params, clean_yield_fast=True), lambda *a, **k: None
            try:
                t1 = time.perf_counter()
                fast = real(m, other)
                fast_s = time.perf_counter() - t1
            finally:
                t.params, t._event = params, event
                del t._out[out:]
            end = lambda g: None if g is None else [round(v, 4) for v in g.points[-1]]  # noqa: E731
            pairs.append({"t": now[0], "for": other.name, "off": end(leg), "on": end(fast),
                          "off_s": round(took, 4), "on_s": round(fast_s, 4),
                          "on_points": None if fast is None else len(fast.points),
                          "off_points": None if leg is None else len(leg.points)})
        return leg

    t._clean_yield_leg = timed
    took, began = [], time.perf_counter()
    for entry in rest:
        if "in" not in entry:
            continue
        now[0] = entry["t"]
        t0 = time.perf_counter()
        getattr(core, entry["in"])(*rp._arguments(entry))
        took.append((time.perf_counter() - t0, entry["t"], entry["in"]))
    events = [(e["t"], e["robot"], e["code"], e["detail"]) for e in map(json.loads, produced)
              if e.get("out") == "EventOut"]
    cleaners = set(head.get("cleaners", ()))
    mine = [e for e in events if e[1] in cleaners]
    slow = sorted(took, reverse=True)[:5]
    # 끔: 바꾼 코드의 끔 동작이 기록과 같은가. 짝: 켬을 함께 불러도 같은가(그림자 호출이 상태를 바꾸지 않았는가).
    # 첫 줄은 코어를 만든 입력이라 뺀다(tools/replay.py와 같음)
    same = lines[1:] == produced[1:] if cell in ("끔", "짝") else None
    return {"run": name, "cell": cell, "inputs": len(took), "wall_s": round(time.perf_counter() - began, 1),
            "max_s": round(slow[0][0], 4), "slow": [[round(s, 4), round(at, 2), what] for s, at, what in slow],
            "over_limit": sum(s >= LIMIT_S for s, *_ in took), "over_half": sum(s > 0.5 for s, *_ in took),
            "yield_calls": len(calls), "yield_max_s": round(max((s for _, s, _ in calls), default=0.0), 4),
            "yield_found": sum(found for *_, found in calls),
            "yields_sent": sum(c == "CLEAN_YIELD" and (" for " in d) and " to (" in d for _, _, c, d in mine),
            "homes": sum(c == "CLEAN_HOME" for _, _, c, d in mine),
            "budget_cut": sum(c == "CLEAN_YIELD" and "stops looking" in d for _, _, c, d in mine),
            "stops": sum(c == "CLEAN_YIELD" and d.startswith("stops for") for _, _, c, d in mine),
            "flaps": flaps(mine), "same_as_record": same, "pairs": pairs}


def report(rows: list) -> str:
    by = {(r["run"], r["cell"]): r for r in rows}
    cells = [c for c in CELLS if any((n, c) in by for n in RUNS)]
    out = [f"관제 기록 재생: {SOURCE}의 네 판, 시간은 이 PC(Windows Python) 벽시계", "",
           "| 칸 | " + " | ".join(RUNS) + " |", "|---|" + "---|" * len(RUNS)]

    def line(name, f):
        out.append(f"| {name} | " + " | ".join(" · ".join(f(by[n, c]) for c in cells if (n, c) in by) for n in RUNS) + " |")

    out[2] = "| 잰 것(칸 " + " · ".join(cells) + ") | " + " | ".join(RUNS) + " |"
    line("한 입력에 가장 오래 걸린 시간(s)", lambda r: f"{r['max_s']:.2f}")
    line(f"{LIMIT_S} s 넘은 입력 수", lambda r: str(r["over_limit"]))
    line("0.5 s 넘은 입력 수", lambda r: str(r["over_half"]))
    line("비킬 자리 찾기 호출 수", lambda r: str(r["yield_calls"]))
    line("그 가운데 가장 긴 것(s)", lambda r: f"{r['yield_max_s']:.2f}")
    line("시간 상한으로 그친 수", lambda r: str(r["budget_cut"]))
    line("비키러 감(CLEAN_YIELD … to)", lambda r: str(r["yields_sent"]))
    line("집으로 감(CLEAN_HOME)", lambda r: str(r["homes"]))
    line("세움(stops for)", lambda r: str(r["stops"]))
    line(f"보냈다 세웠다 되풀이({FLAP_S:g} s 안)", lambda r: str(len(r["flaps"])))
    line("기록과 같음(끔 · 짝만)", lambda r: "-" if r["same_as_record"] is None else ("같음" if r["same_as_record"] else "다름"))
    out += ["", "짝: 같은 상태에서 끔 · 켬(clean_yield_fast)의 비킬 자리 찾기 결과", "",
            "| 판 | 부름 | 둘 다 없음(집으로) | 같은 자리 | 다른 자리 | 끔 없음 · 켬 자리 | 끔 자리 · 켬 없음 | 끔 가장 긴(s) | 켬 가장 긴(s) |",
            "|---|---|---|---|---|---|---|---|---|"]
    for n in RUNS:
        r = by.get((n, "짝"))
        if r is None:
            continue
        ps = r["pairs"]
        both_none = sum(p["off"] is None and p["on"] is None for p in ps)
        same = sum(p["off"] is not None and p["on"] is not None and p["off"] == p["on"] for p in ps)
        diff = sum(p["off"] is not None and p["on"] is not None and p["off"] != p["on"] for p in ps)
        only_on = sum(p["off"] is None and p["on"] is not None for p in ps)
        only_off = sum(p["off"] is not None and p["on"] is None for p in ps)
        out.append(f"| {n} | {len(ps)} | {both_none} | {same} | {diff} | {only_on} | {only_off} | "
                   f"{max((p['off_s'] for p in ps), default=0):.2f} | {max((p['on_s'] for p in ps), default=0):.2f} |")
    for n in RUNS:
        r = by.get((n, "짝"))
        for p in (r or {}).get("pairs", []):
            if p["off"] != p["on"]:
                out.append(f"- {n} {p['t']:.1f} s {p['for']}에게: 끔 {p['off'] or '없음(집으로)'} · 켬 {p['on'] or '없음(집으로)'}"
                           f" (끔 {p['off_s']:.2f} s · 켬 {p['on_s']:.2f} s)")
    out += ["", "되풀이(끔 칸)의 때와 까닭:"]
    for n in RUNS:
        r = by.get((n, "끔"))
        if r:
            out.append(f"- {n}: " + (", ".join(f"{t:.1f} s({why.split(': ', 1)[-1][:30]})" for t, why in r["flaps"]) or "없음"))
    out += ["", "가장 오래 걸린 입력(칸마다 앞 셋):"]
    for r in rows:
        out.append(f"- {r['run']} {r['cell']}: " + ", ".join(f"{at:.1f} s {what} {s:.2f} s" for s, at, what in r["slow"][:3]))
    return "\n".join(out)


def verdict(rows: list) -> list:
    """(항목, 통과). 기준은 README.md 3절."""
    by = {(r["run"], r["cell"]): r for r in rows}
    have = all((n, c) in by for n in RUNS for c in CELLS)
    fast = [by[n, c] for n in RUNS for c in ("멈춤 켬", "둘 다") if (n, c) in by]
    close = [by[n, c] for n in RUNS for c in ("되풀이 켬", "둘 다") if (n, c) in by]
    longest = max((r["max_s"] for r in fast), default=math.inf)
    flapped = sum(len(r["flaps"]) for r in close)
    off_same = all(by[n, c]["same_as_record"] for n in RUNS for c in ("끔", "짝") if (n, c) in by)
    return [(f"재생: 네 판 × 다섯 칸 {len(rows)}/{len(RUNS) * len(CELLS)}", have),
            ("끔 · 짝 재생이 기록과 같음(끔 동작이 그대로)", off_same),
            (f"멈춤 고침: clean_yield_fast 켠 칸의 한 입력 최대 {longest:.2f} s < {LIMIT_S} s", longest < LIMIT_S),
            (f"되풀이 고침: clean_close_on_pose 켠 칸의 {FLAP_S:g} s 안 보냈다 세웠다 되풀이 {flapped}번(0이어야 함)", flapped == 0)]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="replay")
    ap.add_argument("--report")
    ap.add_argument("--runs", nargs="+", default=list(RUNS))
    ap.add_argument("--cells", nargs="+", default=list(CELLS))
    ap.add_argument("--jobs", type=int, default=6)
    args = ap.parse_args()
    log = HERE / f"replay_{args.report or args.out}.jsonl"
    rows = [json.loads(x) for x in log.read_text(encoding="utf-8").splitlines()] if log.exists() else []
    if not args.report:
        for name in args.runs:
            record(name)
        have = {(r["run"], r["cell"]) for r in rows}
        todo = [(n, c) for n in args.runs for c in args.cells if (n, c) not in have]
        with ProcessPoolExecutor(args.jobs) as pool:
            for row in pool.map(play, *zip(*todo, strict=True)) if todo else ():
                rows.append(row)
                with log.open("a", encoding="utf-8") as f:
                    f.write(json.dumps(row, ensure_ascii=False) + "\n")
                print(f"{row['run']} {row['cell']}: 최대 {row['max_s']:.2f} s, 되풀이 {len(row['flaps'])}, "
                      f"비킴 찾기 {row['yield_calls']}번, 기록과 같음 {row['same_as_record']}, 벽시계 {row['wall_s']} s", flush=True)
    text = report(rows)
    checks = verdict(rows)
    text += "\n\n" + "\n".join(f"- {name}: {'통과' if ok else '미달'}" for name, ok in checks)
    log.with_suffix(".md").write_text(text + "\n", encoding="utf-8")
    print(text)


if __name__ == "__main__":
    main()
