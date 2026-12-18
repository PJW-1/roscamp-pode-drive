#!/usr/bin/env python3
"""2바퀴째 포기(README 10.4 G) 고침 재기: test/real1217-gz-2026-12-18(2b575a638)의 관제 기록 네 판을 ROS 없이
다시 넣고, 칸마다 바퀴별로 넘긴 줄 수를 센다.

    python results/2026-12-18/clean_fixes/measure_G.py --out G                    # 네 판 × 두 칸
    python results/2026-12-18/clean_fixes/measure_G.py --out try --runs run1 --until 120

칸(재생할 때의 관제 파라미터 = 기록의 파라미터 + 아래 스위치):
  끔  스위치 없음. 기록과 같은 명령 · 사건이 나오는지도 본다
  켬  clean_conflict_skip_start
켬 칸은 기록의 로봇 보고를 그대로 넣으므로(열린 고리) 결정이 달라진 뒤의 상태는 실제 판과 다르다.
특히 켬에서 새로 보낸 줄은 로봇이 실제로 달리지 않았으므로, 덮은 줄 수는 끔과 같은 판에서만 견줄 수 있다.
"""
from __future__ import annotations

import argparse
import json
import re
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path[:0] = [str(ROOT / "tools"), str(ROOT / "pc/fleet_core"), str(ROOT / "results/2026-12-18/yield_stall")]

from replay_check import RUNS, SOURCE, record  # noqa: E402

CELLS = {"끔": {}, "켬": {"clean_conflict_skip_start": True}}
NEAR = re.compile(r"stands near")
LAP_START = re.compile(r"^lap (\d+),")
LAP_DONE = re.compile(r"^lap (\d+) in [\d.]+ s: (\d+)/(\d+) lines, .* covered ([\d.]+) of the clean grid")


def play(name: str, cell: str, until: float | None) -> dict:
    import replay as rp

    lines, (head, *rest), _ = rp._read(record(name))
    head = dict(head, params={**head["params"], **CELLS[cell]})
    now = [0.0]
    core = rp.start_core(head, lambda: now[0])
    produced = []
    core.record_to(produced.append)
    fed = len(lines)
    for i, entry in enumerate(rest, start=1):
        if "in" not in entry:
            continue
        if until is not None and entry["t"] > until:
            fed = i
            break
        now[0] = entry["t"]
        getattr(core, entry["in"])(*rp._arguments(entry))
    cleaners = set(head.get("cleaners", ()))
    events = [(e["t"], e["code"], e["detail"]) for e in map(json.loads, produced)
              if e.get("out") == "EventOut" and e.get("robot") in cleaners]
    laps, lap = {}, 0

    def at(n):
        return laps.setdefault(n, {"lap": n, "lines_skipped": 0, "near_skipped": 0, "edges_skipped": 0,
                                   "avoid_skipped": 0, "deferred": 0, "done": None})

    for t, code, detail in events:
        if code == "CLEAN_LAP_START" and (hit := LAP_START.match(detail)):
            lap = int(hit.group(1))
            at(lap)
        elif code == "CLEAN_LINE_SKIPPED":
            row = at(lap)
            if detail.startswith("edge "):
                row["edges_skipped"] += 1
            else:
                row["lines_skipped"] += 1
                row["near_skipped"] += bool(NEAR.search(detail))
        elif code == "CLEAN_SKIPPED":
            at(lap)["avoid_skipped"] += 1
        elif code == "CLEAN_LINE_DEFERRED":
            at(lap)["deferred"] += 1
        elif code == "CLEAN_LAP_DONE" and (hit := LAP_DONE.match(detail)):
            at(int(hit.group(1)))["done"] = {"t": t, "lines": int(hit.group(2)), "of": int(hit.group(3)),
                                             "covered": float(hit.group(4))}
    # 끔: 바꾼 코드의 끔 동작이 기록과 같은가(첫 줄은 코어를 만든 입력이라 뺀다, tools/replay.py와 같음)
    same = lines[1:fed] == produced[1:] if cell == "끔" else None
    return {"run": name, "cell": cell, "until": until, "laps": [laps[k] for k in sorted(laps)],
            "same_as_record": same}


def report(rows: list) -> str:
    out = [f"2바퀴째 포기(G) 재기: {SOURCE}의 관제 기록 다시 넣기", "",
           "| 판 | 칸 | 바퀴 | 넘긴 줄(CLEAN_LINE_SKIPPED) | 그중 곁에 선 로봇 | 넘긴 가장자리 | 물체로 넘김(CLEAN_SKIPPED) "
           "| 미룸 | 바퀴 끝(CLEAN_LAP_DONE) 덮은 줄 · 덮은 비율 | 기록과 같음 |",
           "|---|---|---|---|---|---|---|---|---|---|"]
    for r in rows:
        same = "-" if r["same_as_record"] is None else ("같음" if r["same_as_record"] else "다름")
        until = "" if r["until"] is None else f" (~{r['until']:g} s)"
        for lap in r["laps"] or [{"lap": "-"}]:
            done = lap.get("done")
            end = "-" if not done else f"{done['lines']}/{done['of']} · {done['covered']:.3f} ({done['t']:.1f} s)"
            out.append(f"| {r['run']}{until} | {r['cell']} | {lap['lap']} | {lap.get('lines_skipped', '-')} | "
                       f"{lap.get('near_skipped', '-')} | {lap.get('edges_skipped', '-')} | "
                       f"{lap.get('avoid_skipped', '-')} | {lap.get('deferred', '-')} | {end} | {same} |")
    return "\n".join(out)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="G")
    ap.add_argument("--runs", nargs="+", default=list(RUNS), choices=RUNS)
    ap.add_argument("--cells", nargs="+", default=list(CELLS), choices=list(CELLS))
    ap.add_argument("--until", type=float, default=None, help="이 시각(s)까지의 입력만 넣는다")
    ap.add_argument("--jobs", type=int, default=4)
    args = ap.parse_args()
    for name in args.runs:
        record(name)
    todo = [(n, c, args.until) for n in args.runs for c in args.cells]
    log = HERE / f"measure_{args.out}.jsonl"
    rows = []
    with ProcessPoolExecutor(args.jobs) as pool, log.open("w", encoding="utf-8") as f:
        for row in pool.map(play, *zip(*todo, strict=True)):
            rows.append(row)
            f.write(json.dumps(row, ensure_ascii=False) + "\n")
            print(f"{row['run']} {row['cell']}: 바퀴 {len(row['laps'])}, 넘긴 줄 "
                  f"{[lap['lines_skipped'] for lap in row['laps']]}, 기록과 같음 {row['same_as_record']}", flush=True)
    text = report(rows)
    log.with_suffix(".md").write_text(text + "\n", encoding="utf-8")
    print(text)


if __name__ == "__main__":
    main()
