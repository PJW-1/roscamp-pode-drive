#!/usr/bin/env python3
"""헛걸음(F, results/2026-12-18/real1217_gz README 10.2)을 관제 기록 다시 넣기로 잰다: clean_rejoin_check 끔 · 켬.

    python results/2026-12-18/clean_fixes/measure_F.py --out F            # 네 판 × 두 칸
    python results/2026-12-18/clean_fixes/measure_F.py --out F_try --runs run1 --until 120

기록은 test/real1217-gz-2026-12-18(2b575a638)의 네 판이다(yield_stall/replay_check.py의 record()가 꺼낸다).
칸: 끔 = 기록의 파라미터 그대로, 켬 = 거기에 clean_rejoin_check: true.
켬 칸은 기록의 로봇 보고를 그대로 넣으므로(열린 고리) 결정이 달라진 뒤의 상태는 실제 판과 다르다.

칸마다 낸다:
  (a) 보낸 다리 수: 우회(줄 위 물체를 돌아 복귀점으로) · 줄 시작 가기(_avoid_transit의 Nav2 goal) · 다시 시도 줄.
      다시 거둬 다시 보낸 것도 한 번씩 센다
  (b) 그 가운데 보낼 때 복귀점 앞 clean_avoid_look_m이 막혔던 것(지금 비용 지도 · 앞서 본 물체 칸만)
  (c) 복귀점 뒤 남은 줄이 clean_rejoin_min_m 이하였던 것((b)와 겹칠 수 있다)
      (b) · (c)는 켬 칸과 같은 검사(_rejoin_why)를 보낼 때 그림자로 불러 판단한다(결과는 버린다)
  (d) (b) · (c) 다리를 보낸 때부터 그 goal이 끝나거나 거둬질 때까지의 시간 합(재생 시각)
  (e) 이 검사로 새로 적힌 건너뜀(CLEAN_AVOID_GAP · CLEAN_SKIPPED의 까닭이 이 검사인 것) 수
  (f) 기록과 같은지(끔 칸만. --until이면 그 시각까지 낸 것이 기록의 앞부분과 같은지)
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
sys.path[:0] = [str(HERE.parent / "yield_stall"), str(ROOT / "tools"), str(ROOT / "pc/fleet_core")]

from replay_check import RUNS, record  # noqa: E402

CELLS = {"끔": {}, "켬": {"clean_rejoin_check": True}}
KINDS = ("우회", "줄 시작 가기", "다시 시도")
REASONS = ("the line ahead of", "of the line is left beyond")  # _rejoin_why의 까닭


def classify(t, job, leg) -> str | None:
    from fleet_core.traffic.zone.cleaning import DETOUR, LINE

    d = job.detour
    if leg.kind == DETOUR and d is not None and d.avoid:
        # _avoid_transit은 줄 시작(s0 0)과 막은 칸(hit)을 적고, _avoid_go는 hit을 적지 않는다
        return "줄 시작 가기" if d.s0 == 0.0 and d.hit is not None else "우회"
    if leg.kind == LINE and leg.line in job.avoid_retry:
        return "다시 시도"
    return None


def probe(t, m, job, leg, kind: str) -> dict:
    """보낼 때의 복귀점 앞 검사(켬 칸과 같은 판단). 상태는 바꾸지 않는다."""
    k = leg.line
    seg = job.segs[k]
    s_back = job.detour.s_back if kind != "다시 시도" else 0.0
    lmap = t._avoid_map(m)
    params = t.params
    t.params = replace(params, clean_rejoin_check=True)
    try:
        why, _ = t._rejoin_why(m, job, seg, s_back, lmap)
        back = t._avoid_point(seg, s_back)
        pts = [back, seg[1]]
        on_map = lmap is not None and t._avoid_ahead(m, lmap, pts, params.clean_avoid_look_m, at=back) is not None
        on_seen = t._rejoin_seen(job, pts) is not None
    finally:
        t.params = params
    # 막힘과 짧음은 따로 센다(_rejoin_why는 짧으면 막힘을 보기 전에 돌려준다)
    return {"kind": kind, "line": t._avoid_line_no(job, k), "back": [round(v, 3) for v in back],
            "short": why.startswith("only "), "blocked": on_map or on_seen, "map": on_map, "seen": on_seen,
            "why": why}


def play(name: str, cell: str, until: float | None) -> dict:
    import replay as rp

    path = record(name)
    lines, (head, *rest), _ = rp._read(path)
    head = dict(head, params={**head["params"], **CELLS[cell]})
    now = [0.0]
    core = rp.start_core(head, lambda: now[0])
    produced = []
    core.record_to(produced.append)
    t = core.traffic
    sent, open_ = [], {}  # open_: 로봇 이름 -> (보낸 기록, goal id)
    real = t._clean_send

    def send(m, job, leg):
        kind = classify(t, job, leg) if m.name in t._cleaners else None
        row = probe(t, m, job, leg, kind) if kind else None
        before = job.goal_id
        real(m, job, leg)
        if row is not None and job.goal_id is not None and job.goal_id != before:
            row.update(t=now[0], robot=m.name, end=None)
            sent.append(row)
            if m.name in open_:  # 같은 입력에서 앞 goal을 거두고 새 goal을 보냈다
                open_[m.name][0]["end"] = now[0]
            open_[m.name] = (row, job.goal_id)

    t._clean_send = send
    for entry in rest:
        if "in" not in entry:
            continue
        if until is not None and entry["t"] > until:
            break
        now[0] = entry["t"]
        getattr(core, entry["in"])(*rp._arguments(entry))
        for robot, (row, gid) in list(open_.items()):
            if t._cleaners[robot].goal_id != gid:
                row["end"] = now[0]
                del open_[robot]
    for row, _ in open_.values():
        row["end"] = now[0]  # 재생 끝까지 끝나지 않은 다리
        row["open"] = True
    events = [e for e in map(json.loads, produced) if e.get("out") == "EventOut"
              and e.get("robot") in set(head.get("cleaners", ()))]
    skips = [e for e in events if e["code"] in ("CLEAN_AVOID_GAP", "CLEAN_SKIPPED")
             and any(r in e["detail"] for r in REASONS)]
    if cell != "끔":
        same = None
    elif until is None:
        same = lines[1:] == produced[1:]
    else:
        same = lines[1:len(produced)] == produced[1:]
    flagged = [r for r in sent if r["blocked"] or r["short"]]
    return {"run": name, "cell": cell, "until": until, "end_t": now[0],
            "sent": {k: sum(r["kind"] == k for r in sent) for k in KINDS},
            "blocked": sum(r["blocked"] for r in sent),
            "blocked_map": sum(r["blocked"] and r["map"] for r in sent),
            "blocked_seen_only": sum(r["blocked"] and r["seen"] and not r["map"] for r in sent),
            "short": sum(r["short"] for r in sent),
            "flagged": len(flagged),
            "flagged_s": round(sum(r["end"] - r["t"] for r in flagged), 1),
            "new_skips": len(skips),
            "skips_gap": sum(e["code"] == "CLEAN_AVOID_GAP" for e in skips),
            "skips_skipped": sum(e["code"] == "CLEAN_SKIPPED" for e in skips),
            "all_gaps": sum(e["code"] == "CLEAN_AVOID_GAP" for e in events),
            "all_skipped": sum(e["code"] == "CLEAN_SKIPPED" for e in events),
            "same_as_record": same, "legs": sent,
            "skip_events": [[e["t"], e["code"], e["detail"][:140]] for e in skips]}


def report(rows: list) -> str:
    by = {(r["run"], r["cell"]): r for r in rows}
    runs = [n for n in RUNS if any((n, c) in by for c in CELLS)]
    cells = [c for c in CELLS if any((n, c) in by for n in runs)]
    untils = sorted({r["until"] for r in rows if r["until"] is not None})
    out = ["헛걸음(F) 다시 넣기: 2b575a638의 판, 칸 " + " · ".join(cells)
           + (f", {untils} s까지만" if untils else ""), "",
           "| 잰 것 | " + " | ".join(f"{n} {c}" for n in runs for c in cells if (n, c) in by) + " |",
           "|---|" + "---|" * sum((n, c) in by for n in runs for c in cells)]

    def line(title, f):
        out.append(f"| {title} | " + " | ".join(f(by[n, c]) for n in runs for c in cells if (n, c) in by) + " |")

    for k in KINDS:
        line(f"(a) 보낸 {k}", lambda r, k=k: str(r["sent"][k]))
    line("(b) 복귀점 앞이 막힘(비용 지도 · 본 칸만)",
         lambda r: f"{r['blocked']}({r['blocked_map']} · {r['blocked_seen_only']})")
    line("(c) 남은 줄이 경계 이하", lambda r: str(r["short"]))
    line("헛걸음: (b) 또는 (c)인 다리", lambda r: str(r.get("flagged", "-")))
    line("(d) (b) · (c) 다리의 시간 합(s)", lambda r: f"{r['flagged_s']:.1f}")
    line("(e) 이 검사로 적힌 건너뜀(GAP · SKIPPED)",
         lambda r: f"{r['new_skips']}({r['skips_gap']} · {r['skips_skipped']})")
    line("모든 CLEAN_AVOID_GAP · CLEAN_SKIPPED", lambda r: f"{r['all_gaps']} · {r['all_skipped']}")
    line("(f) 기록과 같음(끔만)", lambda r: "-" if r["same_as_record"] is None else str(r["same_as_record"]))
    line("재생 끝 시각(s)", lambda r: f"{r['end_t']:.1f}")
    if not untils and all((n, c) in by for n in RUNS for c in CELLS):
        # README 3.2 R6: 켬에서 헛걸음 수와 그 시간의 네 판 합이 끔보다 줄어든다(끔은 기록과 같아야 한다)
        same = all(by[n, "끔"]["same_as_record"] for n in RUNS)
        total = {c: (sum(by[n, c]["flagged"] for n in RUNS), round(sum(by[n, c]["flagged_s"] for n in RUNS), 1))
                 for c in CELLS}
        ok = same and total["켬"][0] < total["끔"][0] and total["켬"][1] < total["끔"][1]
        out += ["", f"- 끔이 네 판 기록과 같음: {same}",
                f"- 헛걸음 네 판 합: 끔 {total['끔'][0]}번 {total['끔'][1]} s, 켬 {total['켬'][0]}번 {total['켬'][1]} s",
                f"- {'통과' if ok else '불합격'}: R6 켬에서 헛걸음 수와 시간이 끔보다 줄어듦"]
    return "\n".join(out)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="F")
    ap.add_argument("--runs", nargs="+", default=list(RUNS))
    ap.add_argument("--cells", nargs="+", default=list(CELLS))
    ap.add_argument("--until", type=float, default=None, help="이 시각(s)까지만 다시 넣는다")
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
            print(f"{row['run']} {row['cell']}: 보냄 {row['sent']}, 막힘 {row['blocked']}, 짧음 {row['short']}, "
                  f"{row['flagged_s']} s, 새 건너뜀 {row['new_skips']}, 기록과 같음 {row['same_as_record']}",
                  flush=True)
    text = report(rows)
    log.with_suffix(".md").write_text(text + "\n", encoding="utf-8")
    print(text)


if __name__ == "__main__":
    main()
