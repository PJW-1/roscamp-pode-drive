"""관제 쪽 고침의 기록 다시 넣기: 12-18 Gazebo 네 판(run1 · box3_1 · box3_2 · box3_3)의 관제 입력을 그대로 다시 넣고
스위치마다 관제가 낸 결정을 센다. 로봇 자세는 기록 그대로 들어가므로(열린 고리) "섰다"는 관제가 세우라고 낸 때다.
기준은 README.md 3절.

    python results/2026-12-18/clean_fixes/replay_fixes.py --out verdict        # 판정(모든 칸 x 네 판)
    python results/2026-12-18/clean_fixes/replay_fixes.py --report verdict     # 저장한 결과로 표 · 판정만
"""
from __future__ import annotations

import argparse
import json
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path[:0] = [str(HERE), str(HERE.parent / "yield_stall"), str(ROOT / "tools"), str(ROOT / "pc/fleet_core")]

from replay_check import FLAP_S, LIMIT_S, RUNS, flaps, record  # noqa: E402

BASE = {"clean_yield_fast": True}  # 오늘 real_1217.conf에 켠 것(yield_stall 판정 통과)
OFF = "끔"
CELLS = {
    OFF: {},  # 기록 설정 그대로: 바꾼 코드의 끔 동작이 기록과 같은가
    "바탕": dict(BASE),
    "집 만남 켬": {**BASE, "clean_home_meet": True},
    "되풀이 켬": {**BASE, "clean_close_on_pose": True, "clean_close_margin_m": 0.03},
    "되풀이 여유 0": {**BASE, "clean_close_on_pose": True},  # 앞 판정(4.5)의 동작, 견주기만
    "첫 점 켬": {**BASE, "clean_conflict_skip_start": True},
    "복귀 검사 켬": {**BASE, "clean_rejoin_check": True},
    "띠 앞만 켬": {**BASE, "clean_yield_band_ahead": True},
    "여유 0 켬": {**BASE, "clean_yield_margin_zero": True},
}
CONTACT = {"box3_1": 198.7}  # 접촉 시각(test/real1217-gz-2026-12-18 README 10.7)


def _stop_s(mine, end: float) -> float:
    """청소 로봇이 "stops for"로 선 뒤 다음 다리를 보내기까지 시간의 합(관제가 세워 둔 시간)."""
    total, since = 0.0, None
    for at, _, code, detail in mine:
        if code == "CLEAN_YIELD" and detail.startswith("stops for") and since is None:
            since = at
        elif code == "CLEAN_SENT" and since is not None:
            total, since = total + at - since, None
    return total + (end - since if since is not None else 0.0)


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
    cleaners = tuple(head.get("cleaners", ()))
    took, began, home_held, last = [], time.perf_counter(), 0.0, None
    for entry in rest:
        if "in" not in entry:
            continue
        if last is not None and any(getattr(t._cleaners.get(c), "home_met", "") for c in cleaners):
            home_held += entry["t"] - last
        now[0] = last = entry["t"]
        t0 = time.perf_counter()
        getattr(core, entry["in"])(*rp._arguments(entry))
        took.append((time.perf_counter() - t0, entry["t"], entry["in"]))
    events = [(e["t"], e["robot"], e["code"], e["detail"]) for e in map(json.loads, produced)
              if e.get("out") == "EventOut"]
    mine = [e for e in events if e[1] in cleaners]
    end = last or 0.0
    slow = sorted(took, reverse=True)[:3]
    home_stops = [(round(at, 2), d) for at, _, c, d in mine
                  if c == "CLEAN_YIELD" and d.startswith("stops for") and " on the way home: " in d]
    contact = CONTACT.get(name)
    return {"run": name, "cell": cell, "inputs": len(took), "wall_s": round(time.perf_counter() - began, 1),
            "same_as_record": lines[1:] == produced[1:] if cell == OFF else None,
            "max_s": round(slow[0][0], 4), "slow": [[round(s, 4), round(at, 2), what] for s, at, what in slow],
            "over_limit": sum(s >= LIMIT_S for s, *_ in took),
            "flaps": [round(a, 2) for a, *_ in flaps(mine)],
            "stops": sum(c == "CLEAN_YIELD" and d.startswith("stops for") for _, _, c, d in mine),
            "stop_s": round(_stop_s(mine, end), 1),
            "home_stops": home_stops, "home_held_s": round(home_held, 1),
            "home_goes_on": sum(c == "CLEAN_YIELD" and d.startswith("goes on home") for _, _, c, d in mine),
            "first_home_stop_before_contact": (min((a for a, _ in home_stops if a < contact), default=None)
                                               if contact else None),
            "homes": sum(c == "CLEAN_HOME" for _, _, c, d in mine),
            "homes_no_place": sum(c == "CLEAN_HOME" and "no place" in d for _, _, c, d in mine),
            "skipped": sum(c in ("CLEAN_LINE_SKIPPED", "CLEAN_SKIPPED") for _, _, c, d in mine),
            "skipped_near": sum(c == "CLEAN_LINE_SKIPPED" and " stands near" in d for _, _, c, d in mine),
            "sent": sum(c == "CLEAN_SENT" for _, _, c, d in mine),
            "events": [[round(a, 2), c, d] for a, _, c, d in mine if c in ("CLEAN_YIELD", "CLEAN_HOME")]}


ROWS = (("관제 한 번 가장 긴(s)", lambda r: r["max_s"]), (f"{LIMIT_S} s 넘은 입력", lambda r: r["over_limit"]),
        (f"보냈다 세웠다 되풀이({FLAP_S:.0f} s 안)", lambda r: len(r["flaps"])),
        ("세운 수(stops for)", lambda r: r["stops"]), ("세워 둔 시간(s)", lambda r: r["stop_s"]),
        ("집 가다 섬", lambda r: len(r["home_stops"])), ("집 가다 세워 둔 시간(s)", lambda r: r["home_held_s"]),
        ("집 가다 오래 서서 다시 감", lambda r: r["home_goes_on"]),
        ("집으로 감(CLEAN_HOME)", lambda r: r["homes"]), ("그중 비킬 곳 없음", lambda r: r["homes_no_place"]),
        ("넘긴 줄", lambda r: r["skipped"]), ("그중 곁에 선 로봇(stands near)", lambda r: r["skipped_near"]),
        ("보낸 다리(CLEAN_SENT)", lambda r: r["sent"]))


def report(rows: list) -> str:
    by = {(r["run"], r["cell"]): r for r in rows}
    cells = [c for c in CELLS if any(k[1] == c for k in by)]
    out = []
    for run in RUNS:
        out += [f"**{run}**", "", "| 잰 것 | " + " | ".join(cells) + " |", "|---" * (len(cells) + 1) + "|"]
        for label, get in ROWS:
            out.append(f"| {label} | " + " | ".join(str(get(by[run, c])) if (run, c) in by else "-"
                                                   for c in cells) + " |")
        if (run, OFF) in by:
            out.append(f"| 끔이 기록과 같음 | {by[run, OFF]['same_as_record']} |" + " |" * (len(cells) - 1))
        out.append("")
    for run in RUNS:
        for c in cells:
            r = by.get((run, c))
            if r and r["home_stops"]:
                out.append(f"- {run} {c} 집 가다 섬: " + ", ".join(f"{a} s {d}" for a, d in r["home_stops"]))
            if r and r["flaps"]:
                out.append(f"- {run} {c} 되풀이: {r['flaps']}")
    return "\n".join(out)


def verdict(rows: list) -> list:
    """README 3.2의 기준. 결과를 본 뒤 바꾸지 않는다."""
    by = {(r["run"], r["cell"]): r for r in rows}
    got = []
    if all((run, OFF) in by for run in RUNS):
        got.append(("R1 끔이 네 판 기록과 같음", all(by[run, OFF]["same_as_record"] for run in RUNS)))
    for c in CELLS:
        if all((run, c) in by for run in RUNS):
            got.append((f"R2 {c}: 관제 한 번 {LIMIT_S} s 아래", all(by[run, c]["max_s"] < LIMIT_S for run in RUNS)))
    if ("box3_1", "집 만남 켬") in by:
        got.append(("R3 집 만남: box3_1 접촉(198.7 s) 전에 섬",
                    by["box3_1", "집 만남 켬"]["first_home_stop_before_contact"] is not None))
    if all((run, c) in by for run in RUNS for c in ("바탕", "되풀이 켬")):
        got.append(("R4 되풀이 켬: 되풀이 0번(참고, 사용자 결정으로 켬에는 쓰지 않음)",
                    sum(len(by[run, "되풀이 켬"]["flaps"]) for run in RUNS) == 0))
        got.append(("R4b 되풀이 켬: 되풀이 수가 바탕보다 줄었음",
                    sum(len(by[run, "되풀이 켬"]["flaps"]) for run in RUNS)
                    < sum(len(by[run, "바탕"]["flaps"]) for run in RUNS)))
    if all((run, c) in by for run in RUNS for c in ("바탕", "첫 점 켬")):
        got.append(("R5 첫 점 켬: 곁에 선 로봇으로 넘긴 줄이 바탕보다 줄었음",
                    sum(by[run, "첫 점 켬"]["skipped_near"] for run in RUNS)
                    < sum(by[run, "바탕"]["skipped_near"] for run in RUNS)))
    bc = [c for c in ("띠 앞만 켬", "여유 0 켬") if all((run, c) in by for run in RUNS)]
    if bc and all((run, "바탕") in by for run in RUNS):
        base = sum(by[run, "바탕"]["homes_no_place"] for run in RUNS)
        got_bc = {c: sum(by[run, c]["homes_no_place"] for run in RUNS) for c in bc}
        fewer = sorted((n, c != "띠 앞만 켬", c) for c, n in got_bc.items() if n < base)
        pick = fewer[0][2] if fewer else "없음"
        got.append((f"R7 B · C: 비킬 곳 없어 집으로 감 바탕 {base}, " + ", ".join(f"{c} {n}" for c, n in got_bc.items())
                    + f" → 고른 칸: {pick}", bool(fewer)))
    return got


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--runs", nargs="+", default=list(RUNS), choices=list(RUNS))
    ap.add_argument("--cells", nargs="+", default=list(CELLS), choices=list(CELLS))
    ap.add_argument("--out", default="dev")
    ap.add_argument("--report")
    ap.add_argument("--jobs", type=int, default=4)
    args = ap.parse_args()
    name = args.report or args.out
    log = HERE / f"replay_{name}.jsonl"
    if not args.report:
        todo = [(run, c) for run in args.runs for c in args.cells]
        rows = []
        with ProcessPoolExecutor(args.jobs) as pool, log.open("w", encoding="utf-8") as f:
            for row in pool.map(play, *zip(*todo, strict=True)):
                rows.append(row)
                f.write(json.dumps(row, ensure_ascii=False) + "\n")
                print(f"{row['run']} {row['cell']}: 가장 긴 {row['max_s']} s, 되풀이 {len(row['flaps'])}, "
                      f"집 가다 섬 {len(row['home_stops'])}, 기록과 같음 {row['same_as_record']}", flush=True)
    rows = [json.loads(x) for x in log.read_text(encoding="utf-8").splitlines() if x.strip()]
    text = report(rows) + "\n\n" + "\n".join(f"- {'통과' if ok else '불합격'}: {what}" for what, ok in verdict(rows))
    (HERE / f"replay_{name}.md").write_text(text + "\n", encoding="utf-8", newline="\n")
    print(text)


if __name__ == "__main__":
    main()
