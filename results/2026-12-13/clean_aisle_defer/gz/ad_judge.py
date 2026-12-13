#!/usr/bin/env python3
"""남쪽 통로 미루기(clean_aisle_defer) Gazebo 판정(사용자 12-13 16:15 지시 3, 기준은 README.md 2절).

  ad_judge.py run <off|on> <raw.json> <stand.json> <판 폴더>   한 판 → JSON(끝 코드 0, 입력 오류 2)
  ad_judge.py final <ROOT> [--json <파일>]                      끔 · 켬 판 전부 → 종합(끝 코드 0 합격, 4 불합격, 3 판정 못 함)

raw.json은 창 2 kit의 `rel_gz_judge.py run h4` 출력(h4_judge 기능 · 안전 여덟 항목 + dock_check D1 ~ D3),
stand.json은 aisle_stand.py --json 출력(그 판의 빌드 소스로 기록을 재생해 잰 값)이다.

한 판(off · on 같음):
  - 판정 못 함: raw가 판정 못 함, 재생이 기록과 다름(잘린 줄 포함), 파라미터 사본 검사 줄이 그 모드의 것이 아님,
    events.csv를 못 읽음, dock 기록에 no_source가 없음.
  - H4 항목: raw 까닭에서 h4:clean_stuck_sum_0을 뺀다(사용자 기준 "전체 STUCK 건수가 끔보다 늘지 않음"이 대신한다).
    dock:D1은 dock_front 끔이라 창 2 b_judge.py r5df0 규칙으로 바꾼다: dock_check no_source == 0,
    events.csv의 DOCK_FRONT 줄 0, 파라미터 사본이 그 모드의 차이만 가짐. 나머지 까닭은 그대로 불합격 까닭이다.
켬 판만 더 보는 것:
  - 남쪽 통로에서 집 다리 거절이 이어진 채 선 시간(aisle_stand max_stand_in_region_s) 5 s 이하
  - 첫 바퀴 끝(CLEAN_LAP_DONE)이 있음, 포기한 줄 0(CLEAN_LINE_SKIPPED 0, 첫 바퀴 skipped 빈 목록)
종합:
  - 끔 판: 판정 못 함이 아닌 판만 바탕으로 쓴다(그 판의 H4 항목 합격 여부는 기록만). 하나도 없으면 판정 못 함.
  - 켬 판마다: 첫 바퀴 시간 <= 끔 평균 + 60 s, 마지막 출고 시각 <= 끔 평균 + 30 s
  - 켬 판의 판당 CLEAN_STUCK 평균 <= 끔 판의 판당 평균
  - 켬 판 5판이 모두 판정됨(판정 못 함이 있으면 종합도 판정 못 함, 불합격 까닭이 있으면 불합격이 먼저)
"""
from __future__ import annotations

import csv
import json
import sys
from pathlib import Path

ON_RUNS, OFF_RUNS = 5, 3
STAND_MAX_S = 5.0
LAP_PLUS_S = 60.0
SHIP_PLUS_S = 30.0
DIFF_LINE = {
    "off": "params diff {'clean_max_laps': (0, 1), 'dock_front': (True, False)}",
    "on": "params diff {'clean_aisle_defer': (False, True), 'clean_max_laps': (0, 1), 'dock_front': (True, False)}",
}


def load(p: Path):
    try:
        return json.loads(p.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return None


def count_dock_front(events: Path):
    """events.csv의 DOCK_FRONT 줄 수(출처 있든 없든), 못 읽으면 None."""
    try:
        with events.open(encoding="utf-8", newline="") as f:
            return sum(1 for r in csv.DictReader(f) if (r.get("code") or "") == "DOCK_FRONT")
    except (OSError, csv.Error):
        return None


def judge_run(mode: str, raw: dict, stand: dict | None, run_dir: Path) -> dict:
    if mode not in DIFF_LINE:
        raise ValueError(f"mode must be off or on, got {mode!r}")
    out = {"mode": mode, "run": run_dir.name, "reasons": [], "undetermined": raw.get("undetermined"),
           "record": dict(raw.get("record") or {})}
    reasons = [r for r in (raw.get("reasons") or []) if r not in ("h4:clean_stuck_sum_0", "dock:D1")]
    out["record"]["h4_clean_stuck_sum_0_raw"] = "h4:clean_stuck_sum_0" not in (raw.get("reasons") or [])
    out["record"]["d1_raw"] = "dock:D1" not in (raw.get("reasons") or [])
    no_source = (out["record"].get("dock") or {}).get("no_source")
    if not isinstance(no_source, int) or isinstance(no_source, bool):
        out["undetermined"] = out["undetermined"] or "dock record has no no_source count"
    elif no_source > 0:
        reasons.append("df0:dock_event_without_source")
    fronts = count_dock_front(run_dir / "events.csv")
    out["record"]["dock_front_events"] = fronts
    if fronts is None:
        out["undetermined"] = out["undetermined"] or "no readable events.csv to count DOCK_FRONT"
    elif fronts > 0:
        reasons.append("df0:dock_front_event_seen")
    check = run_dir / "params_check.txt"
    text = check.read_text(encoding="utf-8", errors="replace") if check.is_file() else ""
    if DIFF_LINE[mode] not in text.splitlines():
        out["undetermined"] = out["undetermined"] or f"params_check.txt does not show the {mode} diff only"
    if not isinstance(stand, dict) or not stand.get("replay_same"):
        out["undetermined"] = out["undetermined"] or "aisle_stand replay missing or not the same as the record"
        stand = stand if isinstance(stand, dict) else {}
    lap = stand.get("first_lap_done") or {}
    out["record"].update({
        "max_stand_in_region_s": stand.get("max_stand_in_region_s"),
        "sum_stand_in_region_s": stand.get("sum_stand_in_region_s"),
        "clean_stuck": len(stand.get("clean_stuck") or []),
        "lap_s": lap.get("lap_s"), "lap_lines": [lap.get("lines_done"), lap.get("lines_total")],
        "lap_skipped": lap.get("skipped"), "line_skipped_count": stand.get("line_skipped_count"),
        "aisle_deferrals": stand.get("line_deferred_aisle_count"),
        "shipped": stand.get("shipped_count"), "last_shipped_t": stand.get("last_shipped_t"),
    })
    if mode == "on":
        m = stand.get("max_stand_in_region_s")
        if not isinstance(m, (int, float)):
            out["undetermined"] = out["undetermined"] or "no max_stand_in_region_s"
        elif m > STAND_MAX_S:
            reasons.append(f"aisle_stand_{m:.3f}s_over_{STAND_MAX_S:g}")
        if not lap:
            reasons.append("first_lap_not_done")
        elif lap.get("skipped") or stand.get("line_skipped_count"):
            reasons.append("lines_skipped")
        elif lap.get("skipped") is None:
            out["undetermined"] = out["undetermined"] or "first lap detail has no skipped list"
    out["reasons"] = reasons
    out["verdict"] = "UNDETERMINED" if out["undetermined"] else "FAIL" if reasons else "PASS"
    return out


def mean(xs):
    xs = [x for x in xs if isinstance(x, (int, float))]
    return sum(xs) / len(xs) if xs else None


def final(root: Path) -> dict:
    runs = {m: [load(p) for p in sorted(root.glob(f"{m}_run*.json"))] for m in ("off", "on")}
    off_ok = [r for r in runs["off"] if isinstance(r, dict) and r.get("verdict") != "UNDETERMINED"]
    on = [r for r in runs["on"] if isinstance(r, dict)]
    res = {"off_runs": len(runs["off"]), "off_used": len(off_ok), "on_runs": len(on), "reasons": [],
           "undetermined": None}
    lap_off = mean(r["record"].get("lap_s") for r in off_ok)
    ship_off = mean(r["record"].get("last_shipped_t") for r in off_ok)
    stuck_off = mean(r["record"].get("clean_stuck") for r in off_ok)
    res.update({"off_lap_mean_s": lap_off, "off_last_shipped_mean_t": ship_off, "off_stuck_per_run": stuck_off})
    if not off_ok or lap_off is None or ship_off is None or stuck_off is None:
        res["undetermined"] = "no usable off run for the baseline"
    if len(on) < ON_RUNS:
        res["undetermined"] = res["undetermined"] or f"{len(on)} on runs judged, {ON_RUNS} needed"
    per = []
    for r in on:
        rr = {"run": r.get("run"), "verdict": r.get("verdict"), "reasons": list(r.get("reasons") or []),
              "undetermined": r.get("undetermined")}
        rec = r.get("record") or {}
        if lap_off is not None:
            lap = rec.get("lap_s")
            if not isinstance(lap, (int, float)):
                if "first_lap_not_done" not in rr["reasons"]:
                    rr["reasons"].append("no_lap_time")
            elif lap > lap_off + LAP_PLUS_S:
                rr["reasons"].append(f"lap_{lap:.1f}s_over_off_mean_{lap_off:.1f}+{LAP_PLUS_S:g}")
        if ship_off is not None:
            ship = rec.get("last_shipped_t")
            if not isinstance(ship, (int, float)):
                rr["undetermined"] = rr["undetermined"] or "no last shipped time"
            elif ship > ship_off + SHIP_PLUS_S:
                rr["reasons"].append(f"orders_end_{ship:.1f}_over_off_mean_{ship_off:.1f}+{SHIP_PLUS_S:g}")
        rr["verdict"] = "UNDETERMINED" if rr["undetermined"] else "FAIL" if rr["reasons"] else "PASS"
        per.append(rr)
    res["on"] = per
    stuck_on = mean((r.get("record") or {}).get("clean_stuck") for r in on)
    res["on_stuck_per_run"] = stuck_on
    if stuck_on is not None and stuck_off is not None and stuck_on > stuck_off:
        res["reasons"].append(f"stuck_per_run_on_{stuck_on:.2f}_over_off_{stuck_off:.2f}")
    if any(p["verdict"] == "FAIL" for p in per) or res["reasons"]:
        res["verdict"] = "FAIL"
    elif res["undetermined"] or any(p["verdict"] != "PASS" for p in per):
        res["verdict"] = "UNDETERMINED"
    else:
        res["verdict"] = "PASS"
    return res


CODE = {"PASS": 0, "FAIL": 4, "UNDETERMINED": 3}


def main(argv: list) -> int:
    if len(argv) == 5 and argv[0] == "run":
        raw = load(Path(argv[2]))
        if not isinstance(raw, dict):
            print(f"cannot read {argv[2]}", file=sys.stderr)
            return 2
        try:
            out = judge_run(argv[1], raw, load(Path(argv[3])), Path(argv[4]))
        except ValueError as e:
            print(e, file=sys.stderr)
            return 2
        print(json.dumps(out, ensure_ascii=False))
        return 0
    if len(argv) in (2, 4) and argv[0] == "final":
        res = final(Path(argv[1]))
        if len(argv) == 4 and argv[2] == "--json":
            Path(argv[3]).write_text(json.dumps(res, ensure_ascii=False, indent=1) + "\n", encoding="utf-8")
        print(json.dumps({k: v for k, v in res.items() if k != "on"}, ensure_ascii=False))
        for p in res["on"]:
            print(p["run"], p["verdict"], p["reasons"] or "", p["undetermined"] or "")
        return CODE[res["verdict"]]
    print(__doc__, file=sys.stderr)
    return 2


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
