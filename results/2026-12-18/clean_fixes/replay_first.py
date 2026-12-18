"""판정 뒤에 더한 분석(README 4절): 켬 칸 다시 넣기는 열린 고리라, 켬이 바탕과 다른 명령을 낸 뒤로는 기록 속
로봇이 그 goal에 결과를 주지 않아 관제가 다리 결과를 끝없이 기다린다. 그래서 칸마다 바탕과 처음 달라진 결정이
무엇이고 언제인지, 그때까지의 수, 재생 끝에 관제가 무엇을 기다리는지 본다. 집 만남(D)은 box3_1의 접촉 상황만
보도록 190 s부터 켠 재생도 돌린다.

    python results/2026-12-18/clean_fixes/replay_first.py --out after
"""
from __future__ import annotations

import argparse
import json
import sys
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path[:0] = [str(HERE), str(HERE.parent / "yield_stall"), str(ROOT / "tools"), str(ROOT / "pc/fleet_core")]

from replay_check import RUNS, record  # noqa: E402
from replay_fixes import BASE, CELLS  # noqa: E402

ITEMS = ("집 만남 켬", "되풀이 켬", "첫 점 켬", "복귀 검사 켬", "띠 앞만 켬", "여유 0 켬")
SWITCH = {("box3_1", "집 만남 켬 190 s부터"): ("집 만남 켬", 190.0)}


def play(name: str, cell: str, switch_at: float | None = None) -> dict:
    """cell을 처음부터(또는 switch_at부터) 켜고 다시 넣는다. 낸 줄 전부와 끝 상태를 돌려준다."""
    import replay as rp

    lines, (head, *rest), _ = rp._read(record(name))
    on = CELLS[cell]
    head = dict(head, params={**head["params"], **(BASE if switch_at is not None else on)})
    now = [0.0]
    core = rp.start_core(head, lambda: now[0])
    produced = []
    core.record_to(produced.append)
    t = core.traffic
    switched = switch_at is None
    for entry in rest:
        if "in" not in entry:
            continue
        if not switched and entry["t"] >= switch_at:
            t.params, switched = replace(t.params, **on), True
        now[0] = entry["t"]
        getattr(core, entry["in"])(*rp._arguments(entry))
    cleaners = tuple(head.get("cleaners", ()))
    ends = {}
    for c in cleaners:
        job, m = t._cleaners[c], t._robots[c]
        ends[c] = {"stage": job.stage, "homing": job.homing, "goal_id": job.goal_id,
                   "leg": None if job.leg is None else job.leg.kind,
                   "robot_goal": None if m.goal is None else [m.goal.kind, m.goal.id, m.goal.mode],
                   "routed": t._clean_routed(c), "home_met": getattr(job, "home_met", "")}
    return {"run": name, "cell": cell, "switch_at": switch_at, "lines": produced[1:], "ends": ends,
            "cleaners": cleaners, "end_t": now[0]}


def _event(line: str):
    e = json.loads(line)
    return e.get("t"), e.get("robot"), e.get("code") or e.get("out"), (e.get("detail") or "")[:150]


def compare(base: dict, cell: dict) -> dict:
    a, b = base["lines"], cell["lines"]
    first = next((i for i, (x, y) in enumerate(zip(a, b, strict=False)) if x != y), min(len(a), len(b)))

    def summary(lines):
        evs = [json.loads(x) for x in lines]
        mine = [e for e in evs if e.get("out") == "EventOut" and e.get("robot") in cell["cleaners"]]
        return {"sent": sum(e["code"] == "CLEAN_SENT" for e in mine),
                "stops": sum(e["code"] == "CLEAN_YIELD" and e["detail"].startswith("stops for") for e in mine),
                "skipped": sum(e["code"] in ("CLEAN_LINE_SKIPPED", "CLEAN_SKIPPED") for e in mine),
                "homes": sum(e["code"] == "CLEAN_HOME" for e in mine)}
    differ = None
    if first < max(len(a), len(b)):
        differ = {"base": _event(a[first]) if first < len(a) else None,
                  "cell": _event(b[first]) if first < len(b) else None}
    last_sent = max((json.loads(x)["t"] for x in b if '"CLEAN_SENT"' in x), default=None)
    return {"run": cell["run"], "cell": cell["cell"], "switch_at": cell["switch_at"],
            "first_index": first, "differ": differ, "before": summary(b[:first]),
            "base_all": summary(a), "cell_all": summary(b), "last_sent_t": last_sent,
            "end_t": cell["end_t"], "ends": cell["ends"],
            "home_stops": [_event(x)[::3] for x in b if "on the way home" in x and "stops for" in x]}


def work(args):
    name, cell, switch_at = args
    return play(name, cell, switch_at)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="after")
    ap.add_argument("--jobs", type=int, default=3)
    args = ap.parse_args()
    todo = [(run, "바탕", None) for run in RUNS] + [(run, c, None) for run in RUNS for c in ITEMS]
    todo += [(run, cell, at) for (run, _), (cell, at) in SWITCH.items()]
    with ProcessPoolExecutor(args.jobs) as pool:
        got = list(pool.map(work, todo))
    base = {r["run"]: r for r in got if r["cell"] == "바탕" and r["switch_at"] is None}
    rows = [compare(base[r["run"]], r) for r in got if not (r["cell"] == "바탕" and r["switch_at"] is None)]
    log = HERE / f"first_{args.out}.jsonl"
    log.write_text("".join(json.dumps(r, ensure_ascii=False) + "\n" for r in rows), encoding="utf-8")
    out = []
    for r in rows:
        tag = f"{r['run']} {r['cell']}" + (f" ({r['switch_at']:g} s부터)" if r["switch_at"] is not None else "")
        d = r["differ"]
        out.append(f"- {tag}: 처음 달라진 줄 #{r['first_index']}"
                   + (f" 바탕 {d['base']} / 켬 {d['cell']}" if d else " 없음(바탕과 같음)"))
        out.append(f"  그때까지 켬: {r['before']}, 전체 바탕 {r['base_all']} · 켬 {r['cell_all']}, "
                   f"켬 마지막 CLEAN_SENT {r['last_sent_t']} s / 재생 끝 {r['end_t']} s, 끝 상태 {r['ends']}")
        if r["home_stops"]:
            out.append(f"  집 가다 섬: {r['home_stops']}")
    text = "\n".join(out)
    (HERE / f"first_{args.out}.md").write_text(text + "\n", encoding="utf-8", newline="\n")
    print(text)


if __name__ == "__main__":
    main()
