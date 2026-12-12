#!/usr/bin/env python3
"""H4 장면 판정(2026-12-11 좁은 틈 costmap 회귀). 기준 docs/cleaner_h4_real_path_criteria_2026-12-02.md 2절(H4 켬 합격 열).

    python3 h4_judge.py <판 폴더>... [--json out.jsonl]   # 판마다 JSON 한 줄과 종합 한 줄. 끝 코드 0 합격, 4 불합격, 3 판정 못 함
    python3 h4_judge.py --check <판 폴더>                 # 무효 판이면 까닭을 찍고 끝 코드 3

숫자는 원본 analyze_h4.py(results/2026-12-02/cleaner_h4/gz, 고치지 않고 그 자리에서 import)가 낸다. ROS와 설치본을 source하고 돌린다.
판정(끝까지 돌린 판 모두, 판정 대상은 H4 켬):
- 접촉: 만남이 생긴 판에서 Q2 주문 뒤 35 s 동안 pode1-pode3 발자국 변이 엇갈린 표본 0
- 만남의 최소 발자국 틈: 같은 구간 pode1-pode3 최소 틈 > 0.034 m
  두 만남 항목은 만남이 생긴 판에만 걸린다(회귀 기준 criteria.md 1절): 만남 판이 하나라도 어기면 불합격, 아니면 합격이다.
  만남 판이 없으면 "해당 판 없음"(n/a)으로 적고 합격으로 센다. 원본 기준은 만남 3판을 채울 때까지 짧은 판을
  더 돈다(조건마다 8판까지). 이 회귀는 끝까지 도는 3판만 돌고, 로봇 사이 안전은 아래 판 전체 접촉으로 판정한다.
- 출고: 판마다 8/8
- CLEAN_STUCK: 판 합 0
- 청소 로봇이 O_IN 앞에 선 초(시뮬 245 s까지, o_in_wait.py): 판 합 274.5 s 이하
- 벽 · 진열대 최소 틈: 판마다 0 초과
- 판 전체 로봇 사이 접촉 0: 원본 analyze_h4가 내는 whole_run_touch(참 자세에 놓은 Nav2 발자국, 세 쌍
  pode1-pode3 · pode2-pode3 · pode1-pode2)의 엇갈린 표본 0, 판마다. 세 로봇 가운데 하나라도 bag에 참 자세
  표본이 없으면 판정 못 함(None). analyze_h4는 표본이 없는 쌍도 엇갈림 0으로 내므로 여기서 따로 센다
더해 G4 판정기(../g4/judge_gz.py)를 그 판 폴더에 돌려 두 항목을 판 전체에 대해 같이 낸다(회귀 기준 12-11):
- 모든 로봇 IDLE: launch.log의 "all robots IDLE: ['pode1', 'pode2', 'pode3']"(시작 때 wait_ready가 찍음), 판마다
- pode_fsm 죽음 0: launch.log의 "[pode_fsm_node-N]: process has died" 줄 0, 판마다
- G4의 접촉 항목(safety.json near 0)은 기록만 한다. near는 두 로봇 중심이 반지름 두 배(0.16 m)보다 가까워진
  횟수(서 있는 청소 로봇은 몸 폭 캡슐)라 실제 접촉이 아니고, 청소 로봇이 비켜 서는 H4 장면에서는 옛 코드에서도
  나온다(12-01 H4형 4_on: near 1, 중심 거리 0.134 m).
출고 수는 G4 항목(주문 8/8) 대신 위 H4 값(fleet_record의 SHIPPED 수)을 쓴다.
무효(--check): fleet_record.jsonl 없음, run_meta.txt에 MEMSTOP, fleet_check.json 실시간 비 없음 또는 < 0.9,
칸 가드 감시자(gz_guard.sh)가 판 중에 판을 멈춤(판 폴더 위 한두 단계의 guard/guard.log에 판 시작 ~ launch 끝 사이
"watch: low memory during a run" 줄, launch 끝 줄이 없으면 시작 뒤 모든 줄. 12-12 사용자 지시 B(2): 이 검사는
실행기가 쓴 MEMSTOP 줄만 보았고, 가드가 멈춘 판은 그 줄이 없어 유효로 셌다. clean_tuck 판(run_tuck.sh)도 같은 검사를 쓴다)
(원본 판 도구에는 무효 규칙이 없다. 실시간 비 기준은 같은 gz_v7 장면의 G4 판정과 같게 했다).
"""
from __future__ import annotations

import argparse
import contextlib
import io
import json
import re
import sys
import tempfile
from datetime import datetime, timedelta
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[4]
GAP_MIN_M = 0.034
O_IN_SUM_MAX_S = 274.5
SHIPS = 8
RTF_MIN = 0.9
GUARD_STOP = "watch: low memory during a run"  # gz_guard.sh 감시자가 판을 멈출 때 guard.log에 쓰는 말
GUARD_EXIT_SLACK_S = 10  # 감시자 줄은 launch 끝 줄보다 먼저 찍힌다. 시계 읽기 차이만 둔다


def guard_stops(run: Path) -> list[str]:
    """칸 가드 감시자가 이 판이 도는 동안 판을 멈춘 시각들(guard.log 줄 앞 19자).

    판 시작은 run_meta.txt의 "] start <ISO>" 줄, 끝은 마지막 "] launch exit <rc> after <N>s <ISO>" 줄이다.
    끝 줄이 없으면 시작 뒤의 모든 멈춤을 센다. 시작 줄이 없으면 판 시간을 몰라 run_meta 쪽 검사에 맡긴다(빈 목록).
    """
    meta = run / "run_meta.txt"
    text = meta.read_text(encoding="utf-8", errors="replace") if meta.exists() else ""
    m = re.search(r"\] start (\S+)", text)
    if not m:
        return []
    try:
        start = datetime.fromisoformat(m.group(1)).replace(tzinfo=None)
        ends = re.findall(r"\] launch exit \S+ after \d+s (\S+)", text)
        end = datetime.fromisoformat(ends[-1]).replace(tzinfo=None) if ends else None
    except ValueError:
        return []
    hits = []
    for log in (run.parent / "guard" / "guard.log", run.parent.parent / "guard" / "guard.log"):
        if not log.is_file():
            continue
        for line in log.read_text(encoding="utf-8", errors="replace").splitlines():
            if GUARD_STOP not in line:
                continue
            try:
                t = datetime.strptime(line[:19], "%Y-%m-%d %H:%M:%S")
            except ValueError:
                continue
            if t >= start and (end is None or t <= end + timedelta(seconds=GUARD_EXIT_SLACK_S)):
                hits.append(line[:19])
    return hits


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
    stops = guard_stops(run)
    if stops:
        why.append("guard watcher stopped the run at " + ", ".join(stops))
    return why


G4_ITEMS = {"all_robots_idle": "1 all robots IDLE", "pode_fsm_deaths_0": "4 pode_fsm deaths 0",
            "contact_0_safety": "6 contact 0 (safety.json near 0, min_gap_m observed)"}
G4_JUDGED = ("all_robots_idle", "pode_fsm_deaths_0")  # contact_0_safety(near)는 기록만
TOUCH_PAIRS = ("pode1-pode3", "pode2-pode3", "pode1-pode2")
ROBOTS = ("pode1", "pode2", "pode3")
TRUTH_SAMPLES: dict[str, dict[str, int]] = {}  # bag 경로 -> 로봇별 참 자세 표본 수(analyze_gz.truth를 감싸 센다)


def count_truth(gz) -> None:
    """analyze_gz.truth를 감싸 로봇마다 표본 수를 남긴다(값은 그대로 돌려준다)."""
    if getattr(gz.truth, "_counted", False):
        return
    orig = gz.truth

    def truth(path, *args, **kwargs):
        tr = orig(path, *args, **kwargs)
        TRUTH_SAMPLES[str(path)] = {k: len(v) for k, v in (tr or {}).items()}
        return tr
    truth._counted = True
    gz.truth = truth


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
    samples = row.get("truth_samples") or {}
    if {"pode1", "pode3"} & set(thin_truth(samples)):  # 참 자세가 없거나 짧으면 만남 구간 엇갈림 0은 셈이 아니다
        win = {**win, "touch_n": None, "gap_m": None}
    return {"scene": "h4", "run": row["run"], "rtf": fc.get("real_time_factor"),
            "record_last_t": row["record_last_t"], "orders_shipped": row["orders_shipped"],
            "clean_stuck": len(row["clean_stuck"]), "met": bool(enc.get("met")), "q2_order_t": enc.get("order_t"),
            "q2_gap_m": win.get("gap_m"), "q2_touch_n": win.get("touch_n"),
            "cleaner_o_in_s": row["o_in_wait"]["cleaner_s"], "transport_o_in_s": row["o_in_wait"]["transport_s"],
            "wall_shelf_gap_m": wall, "o_in_stops_over_10s": len(row["o_in_stops_over_10s"]),
            "whole_run_touch": whole_touch(row.get("whole_run_touch"), row.get("truth_samples") or {}),
            "clean_yield": row["clean_yield"]["all"]}


def thin_truth(samples: dict) -> list[str]:
    """참 자세 표본이 없거나 가장 많은 로봇의 절반에 못 미치는 로봇(판 전체를 보지 못한 로봇)."""
    best = max((samples.get(r) or 0 for r in ROBOTS), default=0)
    return [r for r in ROBOTS if not samples.get(r) or samples[r] < 0.5 * best]


def whole_touch(found, samples: dict) -> dict:
    """판 전체 세 쌍의 발자국 엇갈린 표본 수와 최소 틈. 참 자세가 빠진 로봇이 있거나 쌍 값이 없으면 touch_n은 None."""
    found = found or {}
    pairs = {k: found.get(k) or {} for k in TOUCH_PAIRS}
    ns = [p.get("touch_n") for p in pairs.values()]
    gaps = [p.get("gap_m") for p in pairs.values() if p.get("gap_m") is not None]
    missing = thin_truth(samples)
    return {"touch_n": None if missing or None in ns else sum(ns), "min_gap_m": min(gaps, default=None),
            "truth_missing": missing, "truth_samples": samples,
            "by_pair": {k: (p.get("touch_n"), p.get("gap_m")) for k, p in pairs.items()}}


def overall(rows: list[dict]) -> dict:
    """기준 2절 종합. 항목마다 True 합격 · False 불합격 · None 판정 못 함."""
    met = [r for r in rows if r["met"]]

    def meet_item(ok) -> bool | None:
        vals = [ok(r) for r in met]
        if any(v is False for v in vals):
            return False
        return True if all(v is True for v in vals) else None  # 만남 판 없음 = 해당 판 없음(합격으로 셈)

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
        "whole_run_touch_0": (False if any(r["whole_run_touch"]["touch_n"] for r in rows)
                              else None if not rows or any(r["whole_run_touch"]["touch_n"] is None for r in rows)
                              else True),
    }
    for k in G4_JUDGED:  # 판마다 G4 두 항목: 하나라도 어기면 불합격, 모르는 판이 있으면 판정 못 함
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
    count_truth(analyze_h4.gz)
    rows = []
    for run in sorted(a.runs, key=lambda p: int(p.name.split("_")[0])):
        found = analyze_h4.analyze(run)
        found["truth_samples"] = TRUTH_SAMPLES.get(str(run / "bag"), {})
        rows.append({**run_row(found), "g4": g4_items(run)})
        print(json.dumps(rows[-1], ensure_ascii=False))
    total = overall(rows)
    print(json.dumps(total, ensure_ascii=False))
    if a.json:
        a.json.write_text("".join(json.dumps(r, ensure_ascii=False) + "\n" for r in [*rows, total]),
                          encoding="utf-8")
    sys.exit({"pass": 0, "fail": 4}.get(total["verdict"], 3))


if __name__ == "__main__":
    main()
