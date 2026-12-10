#!/usr/bin/env python3
"""H4 장면 판정(2026-12-11 좁은 틈 costmap 회귀). 기준 docs/cleaner_h4_real_path_criteria_2026-12-02.md 2절(H4 켬 합격 열).

    python3 h4_judge.py <판 폴더>... [--json out.jsonl]   # 판마다 JSON 한 줄과 종합 한 줄. 끝 코드 0 합격, 4 불합격, 3 판정 못 함
    python3 h4_judge.py --check <판 폴더>                 # 무효 판이면 까닭을 찍고 끝 코드 3

숫자는 원본 analyze_h4.py(results/2026-12-02/cleaner_h4/gz, 고치지 않고 그 자리에서 import)가 낸다. ROS와 설치본을 source하고 돌린다.
판정(끝까지 돌린 판 모두, 판정 대상은 H4 켬):
- 접촉: 만남이 생긴 판에서 Q2 주문 뒤 35 s 동안 pode1-pode3 발자국 변이 엇갈린 표본 0
- 만남의 최소 발자국 틈: 같은 구간 pode1-pode3 최소 틈 > 0.034 m
  두 만남 항목은 만남이 생긴 판이 3판 이상이고 모두 지키면 합격, 하나라도 어기면 불합격, 그 밖(만남 3판 미만)은 판정 못 함.
  기준은 만남 3판을 채울 때까지 짧은 판을 더 돌린다(조건마다 8판까지). 이 도구는 더 돌리지 않고 만남 판 수를 적는다.
- 출고: 판마다 8/8
- CLEAN_STUCK: 판 합 0
- 청소 로봇이 O_IN 앞에 선 초(시뮬 245 s까지, o_in_wait.py): 판 합 274.5 s 이하
- 벽 · 진열대 최소 틈: 판마다 0 초과
더해 G4 판정기(../g4/judge_gz.py)를 그 판 폴더에 돌려 세 항목을 판 전체에 대해 같이 낸다(코디네이터 12-11):
- 모든 로봇 IDLE: launch.log의 "all robots IDLE: ['pode1', 'pode2', 'pode3']"(시작 때 wait_ready가 찍음), 판마다
- pode_fsm 죽음 0: launch.log의 "[pode_fsm_node-N]: process has died" 줄 0, 판마다
- 접촉 0: safety.json near 0이고 min_gap_m이 있음, 판마다. safety.json은 scenario_monitor가 주문이 끝났을 때(_finish)
  쓴다. 그 전에 판을 멈추면(메모리 · 25분 한도 · 실행기 끝 규칙) 없으므로 그 판은 판정 못 함(None)으로 둔다
출고 수는 G4 항목(주문 8/8) 대신 위 H4 값(fleet_record의 SHIPPED 수)을 쓴다.
무효(--check): fleet_record.jsonl 없음, run_meta.txt에 MEMSTOP, fleet_check.json 실시간 비 없음 또는 < 0.9
(원본 판 도구에는 무효 규칙이 없다. 실시간 비 기준은 같은 gz_v7 장면의 G4 판정과 같게 했다).
"""
from __future__ import annotations

import argparse
import contextlib
import io
import json
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[4]
GAP_MIN_M = 0.034
O_IN_SUM_MAX_S = 274.5
SHIPS = 8
MEET_RUNS = 3
RTF_MIN = 0.9


def invalid(run: Path) -> list[str]:
    why = []
    if not (run / "fleet_record.jsonl").exists():
        why.append("no fleet_record.jsonl")
    meta = run / "run_meta.txt"
    if meta.exists() and "MEMSTOP" in meta.read_text(encoding="utf-8", errors="replace"):
        why.append("MEMSTOP")
    check = run / "fleet_check.json"
    rtf = json.loads(check.read_text()).get("real_time_factor") if check.exists() else None
    if rtf is None or rtf < RTF_MIN:
        why.append(f"real-time factor {rtf} (< {RTF_MIN} or missing)")
    return why


G4_ITEMS = {"all_robots_idle": "1 all robots IDLE", "pode_fsm_deaths_0": "4 pode_fsm deaths 0",
            "contact_0_safety": "6 contact 0 (safety.json near 0, min_gap_m observed)"}


def g4_items(run: Path) -> dict:
    """G4 판정기의 세 항목(True · False, 접촉은 safety.json이 없으면 None)과 safety 기록."""
    sys.path.insert(0, str(HERE.parent / "g4"))
    import judge_gz  # noqa: E402
    with tempfile.TemporaryDirectory() as tmp, contextlib.redirect_stdout(io.StringIO()):
        out = Path(tmp) / "g4_judge.json"  # 판 폴더에는 쓰지 않는다(결과는 judge.jsonl에 들어간다)
        judge_gz.main(run, out)
        j = json.loads(out.read_text(encoding="utf-8"))
    items = {k: j["items"][name] for k, name in G4_ITEMS.items()}
    if not (run / "safety.json").exists():
        items["contact_0_safety"] = None
    return {**items, "safety": j["record"]["safety"]}


def run_row(row: dict) -> dict:
    """analyze_h4.analyze() 한 판 -> 판정에 쓰는 값."""
    enc, win = row["encounter"], row.get("q2_window_gap") or {}
    gaps = row["truth_gaps"] or {}
    wall = min((gaps[k]["gap_m"] for k in ("wall", "shelf") if k in gaps and gaps[k]["gap_m"] is not None),
               default=None)
    fc = row.get("fleet_check") or {}
    return {"scene": "h4", "run": row["run"], "rtf": fc.get("real_time_factor"),
            "record_last_t": row["record_last_t"], "orders_shipped": row["orders_shipped"],
            "clean_stuck": len(row["clean_stuck"]), "met": bool(enc.get("met")), "q2_order_t": enc.get("order_t"),
            "q2_gap_m": win.get("gap_m"), "q2_touch_n": win.get("touch_n"),
            "cleaner_o_in_s": row["o_in_wait"]["cleaner_s"], "transport_o_in_s": row["o_in_wait"]["transport_s"],
            "wall_shelf_gap_m": wall, "o_in_stops_over_10s": len(row["o_in_stops_over_10s"]),
            "clean_yield": row["clean_yield"]["all"]}


def overall(rows: list[dict]) -> dict:
    """기준 2절 종합. 항목마다 True 합격 · False 불합격 · None 판정 못 함."""
    met = [r for r in rows if r["met"]]

    def meet_item(ok) -> bool | None:
        vals = [ok(r) for r in met]
        if any(v is False for v in vals):
            return False
        return True if len(met) >= MEET_RUNS and all(v is True for v in vals) else None

    def known(v, test):
        return None if v is None else test(v)

    o_in = [r["cleaner_o_in_s"] for r in rows]
    walls = [r["wall_shelf_gap_m"] for r in rows]
    items = {
        "contact_0_in_meetings": meet_item(lambda r: known(r["q2_touch_n"], lambda n: n == 0)),
        "meeting_gap_over_0.034": meet_item(lambda r: known(r["q2_gap_m"], lambda g: g > GAP_MIN_M)),
        "orders_8_of_8": bool(rows) and all(r["orders_shipped"] == SHIPS for r in rows),
        "clean_stuck_sum_0": bool(rows) and sum(r["clean_stuck"] for r in rows) == 0,
        "cleaner_o_in_sum_le_274.5": (None if not rows or any(v is None for v in o_in)
                                      else sum(o_in) <= O_IN_SUM_MAX_S),
        "wall_shelf_gap_over_0": (False if any(w is not None and w <= 0 for w in walls)
                                  else None if not rows or any(w is None for w in walls) else True),
    }
    for k in G4_ITEMS:  # 판마다 G4 세 항목: 하나라도 어기면 불합격, 모르는 판이 있으면 판정 못 함
        v = [r["g4"][k] for r in rows]
        items[k] = False if False in v else None if not rows or None in v else True
    vals = list(items.values())
    verdict = "fail" if False in vals else "pass" if all(v is True for v in vals) else "undetermined"
    return {"scene": "h4", "summary": True, "verdict": verdict, "items": items, "runs": len(rows),
            "met_runs": len(met), "cleaner_o_in_sum_s": None if None in o_in else round(sum(o_in), 1)}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("runs", nargs="+", type=Path)
    ap.add_argument("--json", type=Path)
    ap.add_argument("--check", action="store_true")
    a = ap.parse_args()
    if a.check:
        why = invalid(a.runs[0])
        print(json.dumps({"run": a.runs[0].name, "invalid": why}, ensure_ascii=False))
        sys.exit(3 if why else 0)
    sys.path.insert(0, str(REPO / "results" / "2026-12-02" / "cleaner_h4" / "gz"))
    import analyze_h4  # noqa: E402 - 원본 그대로(analyze_gz.py · o_in_wait.py도 원본 자리에서)
    rows = []
    for run in sorted(a.runs, key=lambda p: int(p.name.split("_")[0])):
        rows.append({**run_row(analyze_h4.analyze(run)), "g4": g4_items(run)})
        print(json.dumps(rows[-1], ensure_ascii=False))
    total = overall(rows)
    print(json.dumps(total, ensure_ascii=False))
    if a.json:
        a.json.write_text("".join(json.dumps(r, ensure_ascii=False) + "\n" for r in [*rows, total]),
                          encoding="utf-8")
    sys.exit({"pass": 0, "fail": 4}.get(total["verdict"], 3))


if __name__ == "__main__":
    main()
