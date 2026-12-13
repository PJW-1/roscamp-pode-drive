#!/usr/bin/env python3
"""남쪽 통로 미루기(clean_aisle_defer) Gazebo 판정(사용자 12-13 16:15 지시 3, 기준은 README.md 2절).

  ad_judge.py run <off|on> <raw.json> <stand.json> <판 폴더>   한 판 → JSON(끝 코드 0, 입력 오류 2)
  ad_judge.py final <ROOT> [--json <파일>]                      끔 · 켬 판 전부 → 종합(끝 코드 0 합격, 4 불합격, 3 판정 못 함)

raw.json은 창 2 kit의 `rel_gz_judge.py run h4` 출력(h4_judge 기능 · 안전 여덟 항목 + dock_check D1 ~ D3),
stand.json은 aisle_stand.py --json 출력(그 판의 빌드 소스로 기록을 재생해 잰 값)이다.
값이 없거나, 모양이 다르거나, 수가 아닌(NaN · 무한 · bool) 값은 합격으로 치지 않고 판정 못 함으로 둔다.

한 판(off · on 같음):
  - H4 항목: raw 까닭에서 h4:clean_stuck_sum_0을 뺀다(사용자 기준 "전체 STUCK 건수가 끔보다 늘지 않음"이 대신한다).
    dock:D1은 dock_front 끔이라 창 2 b_judge.py r5df0 규칙으로 바꾼다: dock_check no_source == 0,
    events.csv의 DOCK_FRONT 줄 0, 파라미터 사본이 그 모드의 차이만 가짐. 나머지 까닭은 그대로 불합격 까닭이다.
  - 판정 못 함: raw가 판정 못 함 · 모양이 다름, 재생이 기록과 다름, 기록이 판 끝까지 없음, 파라미터 사본 검사 줄이
    그 모드의 것이 아님, events.csv를 못 읽음, dock 기록에 no_source가 없음, 필요한 기록 값이 없음.
  - 불합격 까닭이 하나라도 있으면 판정 못 함이 함께 있어도 불합격이다(판정 못 함 까닭은 기록에 남긴다).
켬 판만 더 보는 것:
  - S: 남쪽 통로에서 집 다리 거절이 이어진 채 선 시간(aisle_stand max_stand_in_region_s) 5 s 이하.
    재생이 다르거나 기록이 판 끝까지 없으면 S는 재지 않고 판정 못 함. 남쪽 통로 구간이 기록 끝에서 열린 채이고
    5 s 이하이면 실제 길이를 모르므로 판정 못 함.
  - L: 첫 바퀴 끝(CLEAN_LAP_DONE)이 있음. K: 포기한 줄 0(CLEAN_LINE_SKIPPED 0, 첫 바퀴 skipped 빈 목록)
종합:
  - 끔 바탕: 판정 못 함 까닭이 하나도 없고(불합격과 함께인 것 포함), 출고 8/8을 어기지 않았고, 첫 바퀴 시간 · 마지막 출고 시각 · CLEAN_STUCK 수가 모두 있는
    끔 판만 쓴다(세 평균 모두 같은 판 집합). 그런 판이 OFF_MIN(2)판보다 적으면 판정 못 함.
  - 켬 판마다: T1 첫 바퀴 시간 <= 끔 평균 + 60 s, T2 마지막 출고 시각 <= 끔 평균 + 30 s
  - G: 켬 판의 판당 CLEAN_STUCK 평균 <= 끔 바탕 판의 판당 평균
  - 켬 판이 정확히 5판, 끔 판이 정확히 3판 판정 파일이 있어야 한다.
  - 파라미터 사본: 끔 판 사본끼리 · 켬 판 사본끼리 같고, 끔과 켬은 clean_aisle_defer 줄 하나만 다르다. 아니면 판정 못 함
  - 불합격 까닭이 하나라도 있으면 불합격, 아니면 판정 못 함이 하나라도 있으면 판정 못 함, 아니면 합격
"""
from __future__ import annotations

import csv
import json
import math
import re
import sys
from pathlib import Path

ON_RUNS, OFF_RUNS, OFF_MIN = 5, 3, 2
STAND_MAX_S = 5.0
LAP_PLUS_S = 60.0
SHIP_PLUS_S = 30.0
DIFF_LINE = {
    "off": "params diff {'clean_max_laps': (0, 1), 'dock_front': (True, False)}",
    "on": "params diff {'clean_aisle_defer': (False, True), 'clean_max_laps': (0, 1), 'dock_front': (True, False)}",
}
VERDICTS = ("PASS", "FAIL", "UNDETERMINED")
RUN_FILE = re.compile(r"^(off|on)_run(\d+)\.json$")
SWITCH_LINE = re.compile(r"^clean_aisle_defer:")


def load(p: Path):
    try:
        return json.loads(p.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return None


def num(x):
    """유한한 실수면 float, 아니면(None · bool · 문자열 · NaN · 무한) None."""
    if isinstance(x, bool) or not isinstance(x, (int, float)):
        return None
    return float(x) if math.isfinite(x) else None


def count(x):
    """0 이상의 정수(bool 아님)면 그 값, 아니면 None."""
    return x if isinstance(x, int) and not isinstance(x, bool) and x >= 0 else None


def count_dock_front(events: Path):
    """events.csv의 DOCK_FRONT 줄 수(출처 있든 없든). 못 읽거나, code 열이 없거나, 줄이 하나도 없으면 None."""
    try:
        with events.open(encoding="utf-8", newline="") as f:
            rd = csv.DictReader(f)
            if not rd.fieldnames or "code" not in rd.fieldnames:
                return None
            rows = [(r.get("code") or "") for r in rd]
    except (OSError, csv.Error):
        return None
    return sum(1 for c in rows if c == "DOCK_FRONT") if rows else None


def judge_run(mode: str, raw, stand, run_dir: Path) -> dict:
    if mode not in DIFF_LINE:
        raise ValueError(f"mode must be off or on, got {mode!r}")
    und: list[str] = []
    reasons: list[str] = []
    out = {"mode": mode, "run": run_dir.name, "record": {}}
    ok_raw = (isinstance(raw, dict) and isinstance(raw.get("reasons"), list)
              and all(isinstance(r, str) for r in raw["reasons"]) and isinstance(raw.get("record"), dict)
              and (raw.get("undetermined") is None or isinstance(raw.get("undetermined"), str)))
    if not ok_raw:
        und.append("rel_gz_judge output missing or malformed")
        raw = {"reasons": [], "record": {}}
    elif raw.get("undetermined"):
        und.append(f"h4: {raw['undetermined']}")
    out["record"] = dict(raw["record"])
    raw_reasons = raw["reasons"]
    reasons += [r for r in raw_reasons if r not in ("h4:clean_stuck_sum_0", "dock:D1")]
    out["record"]["h4_clean_stuck_sum_0_raw"] = "h4:clean_stuck_sum_0" not in raw_reasons
    out["record"]["d1_raw"] = "dock:D1" not in raw_reasons
    # D1 r5df0: 출처 없는 도크 사건 0, events.csv의 DOCK_FRONT 0줄, 파라미터 사본이 그 모드의 차이만
    dock = out["record"].get("dock")
    no_source = count(dock.get("no_source")) if isinstance(dock, dict) else None
    if no_source is None:
        und.append("dock record has no no_source count")
    elif no_source > 0:
        reasons.append("df0:dock_event_without_source")
    fronts = count_dock_front(run_dir / "events.csv")
    out["record"]["dock_front_events"] = fronts
    if fronts is None:
        und.append("no readable events.csv with a code column and rows")
    elif fronts > 0:
        reasons.append("df0:dock_front_event_seen")
    check = run_dir / "params_check.txt"
    text = check.read_text(encoding="utf-8", errors="replace") if check.is_file() else ""
    if DIFF_LINE[mode] not in text.splitlines():
        und.append(f"params_check.txt does not show the {mode} diff only")
    # 기록 값(aisle_stand)
    st = stand if isinstance(stand, dict) else {}
    valid = st.get("replay_same") is True and st.get("record_complete") is True
    if not st:
        und.append("aisle_stand output missing")
    elif not valid:
        und.append("aisle_stand replay differs from the record or the record stops early")
    lap = st.get("first_lap_done")
    stuck = st.get("clean_stuck")
    rec = {
        "replay_valid": valid,
        "max_stand_in_region_s": num(st.get("max_stand_in_region_s")),
        "sum_stand_in_region_s": num(st.get("sum_stand_in_region_s")),
        "clean_stuck": len(stuck) if isinstance(stuck, list) else None,
        "lap_s": num(lap.get("lap_s")) if isinstance(lap, dict) else None,
        "lap_lines": [lap.get("lines_done"), lap.get("lines_total")] if isinstance(lap, dict) else None,
        "lap_skipped": lap.get("skipped") if isinstance(lap, dict) else None,
        "line_skipped_count": count(st.get("line_skipped_count")),
        "aisle_deferrals": count(st.get("line_deferred_aisle_count")),
        "shipped": count(st.get("shipped_count")),
        "last_shipped_t": num(st.get("last_shipped_t")),
    }
    out["record"].update(rec)
    if st and rec["clean_stuck"] is None:
        und.append("no CLEAN_STUCK list")
    if mode == "on" and st:
        m = rec["max_stand_in_region_s"]
        eps = st.get("episodes")
        if valid:
            if m is None or not isinstance(eps, list):
                und.append("no aisle stand measure")
            elif m > STAND_MAX_S:
                reasons.append(f"aisle_stand_{m:.3f}s_over_{STAND_MAX_S:g}")
            elif any(isinstance(e, dict) and e.get("in_region") and e.get("open") for e in eps):
                und.append("an aisle stand is still open at the end of the record")
        skipped_n = rec["line_skipped_count"]
        if "first_lap_done" in st and lap is None:
            # 기록이 판 끝까지 없거나 재생이 다르면 첫 바퀴가 없다는 것을 믿지 않는다
            if valid:
                reasons.append("first_lap_not_done")
            else:
                und.append("no first lap in an incomplete record")
        elif not isinstance(lap, dict) or not isinstance(lap.get("skipped"), list):
            und.append("first lap detail missing")
        elif lap["skipped"]:
            reasons.append("lines_skipped")
        if skipped_n is None:
            und.append("no CLEAN_LINE_SKIPPED count")
        elif skipped_n > 0 and "lines_skipped" not in reasons:
            reasons.append("lines_skipped")
    out["reasons"] = reasons
    out["undetermined"] = "; ".join(und) or None
    out["verdict"] = "FAIL" if reasons else "UNDETERMINED" if und else "PASS"
    return out


def mean(xs):
    return sum(xs) / len(xs) if xs else None


def _run_ok(r) -> bool:
    return (isinstance(r, dict) and r.get("verdict") in VERDICTS and isinstance(r.get("reasons"), list)
            and isinstance(r.get("record"), dict) and isinstance(r.get("run"), str)
            and "undetermined" in r and (r["undetermined"] is None or isinstance(r["undetermined"], str))
            and r["verdict"] == ("FAIL" if r["reasons"] else "UNDETERMINED" if r["undetermined"] else "PASS"))


def _params_check(root: Path, runs: dict) -> str | None:
    """끔 사본끼리 · 켬 사본끼리 같고 끔과 켬은 clean_aisle_defer 줄 하나만 다른지. 문제가 있으면 까닭."""
    texts = {}
    for mode, rs in runs.items():
        got = set()
        for r in rs:
            p = root / "h4" / r["run"] / "h4_fleet_params.yaml"
            try:
                got.add(p.read_text(encoding="utf-8"))
            except OSError:
                return f"no params copy {p}"
        if len(got) != 1:
            return f"{mode} runs used different params copies"
        texts[mode] = got.pop()
    a, b = texts["off"].splitlines(), texts["on"].splitlines()
    if len(a) != len(b):
        return "off and on params copies differ in line count"
    diff = [(x, y) for x, y in zip(a, b) if x != y]
    if len(diff) != 1 or not all(SWITCH_LINE.match(x) for x in diff[0]):
        return f"off and on params copies differ other than clean_aisle_defer: {diff[:3]}"
    return None


def final(root: Path) -> dict:
    runs = {"off": [], "on": []}
    bad = []
    for p in sorted(root.iterdir()) if root.is_dir() else []:
        m = RUN_FILE.match(p.name)
        if not m:
            continue
        r = load(p)
        if _run_ok(r):
            runs[m.group(1)].append(r)
        else:
            bad.append(p.name)
    res = {"off_runs": len(runs["off"]), "on_runs": len(runs["on"]), "reasons": [], "undetermined": []}
    if bad:
        res["undetermined"].append(f"malformed run judgements: {bad}")
    if len(runs["off"]) != OFF_RUNS or len(runs["on"]) != ON_RUNS:
        res["undetermined"].append(f"{len(runs['off'])} off and {len(runs['on'])} on runs judged, "
                                   f"{OFF_RUNS} and {ON_RUNS} needed")

    def base_ok(r):
        rec = r["record"]
        # 판정 못 함 까닭이 있는 판(불합격과 함께여도)은 바탕에 쓰지 않는다
        return (not r["undetermined"] and rec.get("replay_valid") is True and "h4:orders_8_of_8" not in r["reasons"]
                and num(rec.get("lap_s")) is not None and num(rec.get("last_shipped_t")) is not None
                and count(rec.get("clean_stuck")) is not None)

    base = [r for r in runs["off"] if base_ok(r)]
    res["off_used"] = [r["run"] for r in base]
    lap_off = mean([num(r["record"]["lap_s"]) for r in base])
    ship_off = mean([num(r["record"]["last_shipped_t"]) for r in base])
    stuck_off = mean([count(r["record"]["clean_stuck"]) for r in base])
    res.update({"off_lap_mean_s": lap_off, "off_last_shipped_mean_t": ship_off, "off_stuck_per_run": stuck_off})
    if len(base) < OFF_MIN:
        res["undetermined"].append(f"{len(base)} usable off runs for the baseline, {OFF_MIN} needed")
        lap_off = ship_off = stuck_off = None
    per = []
    for r in runs["on"]:
        rec = r["record"]
        rr = {"run": r["run"], "reasons": list(r["reasons"]),
              "undetermined": [r["undetermined"]] if r.get("undetermined") else []}
        # 판정 파일의 기록 값으로 S와 재생 유효성을 다시 본다(한 판 판정과 같은 규칙)
        if rec.get("replay_valid") is not True:
            rr["undetermined"].append("replay not valid")
        stand_s = num(rec.get("max_stand_in_region_s"))
        if stand_s is None:
            rr["undetermined"].append("no aisle stand measure")
        elif stand_s > STAND_MAX_S and not any(x.startswith("aisle_stand_") for x in rr["reasons"]):
            rr["reasons"].append(f"aisle_stand_{stand_s:.3f}s_over_{STAND_MAX_S:g}")
        lap = num(rec.get("lap_s"))
        if lap is None:
            if "first_lap_not_done" not in rr["reasons"]:
                rr["undetermined"].append("no lap time")
        elif lap_off is not None and lap > lap_off + LAP_PLUS_S:
            rr["reasons"].append(f"lap_{lap:.1f}s_over_off_mean_{lap_off:.1f}+{LAP_PLUS_S:g}")
        ship = num(rec.get("last_shipped_t"))
        if ship is None:
            rr["undetermined"].append("no last shipped time")
        elif ship_off is not None and ship > ship_off + SHIP_PLUS_S:
            rr["reasons"].append(f"orders_end_{ship:.1f}_over_off_mean_{ship_off:.1f}+{SHIP_PLUS_S:g}")
        if count(rec.get("clean_stuck")) is None:
            rr["undetermined"].append("no CLEAN_STUCK count")
        rr["verdict"] = "FAIL" if rr["reasons"] else "UNDETERMINED" if rr["undetermined"] else "PASS"
        per.append(rr)
    res["on"] = per
    stucks = [count(r["record"].get("clean_stuck")) for r in runs["on"]]
    stuck_on = mean(stucks) if stucks and None not in stucks else None
    res["on_stuck_per_run"] = stuck_on
    if stuck_on is not None and stuck_off is not None:
        if stuck_on > stuck_off:
            res["reasons"].append(f"stuck_per_run_on_{stuck_on:.2f}_over_off_{stuck_off:.2f}")
    else:
        res["undetermined"].append("CLEAN_STUCK means not available")
    if runs["off"] and runs["on"]:
        why = _params_check(root, runs)
        if why:
            res["undetermined"].append(why)
    else:
        res["undetermined"].append("params copies not compared (no off or no on run)")
    if res["reasons"] or any(p["verdict"] == "FAIL" for p in per):
        res["verdict"] = "FAIL"
    elif res["undetermined"] or any(p["verdict"] != "PASS" for p in per):
        res["verdict"] = "UNDETERMINED"
    else:
        res["verdict"] = "PASS"
    return res


CODE = {"PASS": 0, "FAIL": 4, "UNDETERMINED": 3}


def main(argv: list) -> int:
    if len(argv) == 5 and argv[0] == "run":
        try:
            out = judge_run(argv[1], load(Path(argv[2])), load(Path(argv[3])), Path(argv[4]))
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
