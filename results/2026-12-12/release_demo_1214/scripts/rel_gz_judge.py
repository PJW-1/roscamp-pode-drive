#!/usr/bin/env python3
"""release/demo-1214 Gazebo 판정(README 0절 R5 · R6 · R7). 원본 results/2026-12-11/team_dev_sync/g4/g4_judge.py의 run_g4 · run_h4를
바탕으로 했고, 바꾼 것은: 시간 항목(운반 왕복 duration_s, H4 청소 로봇 O_IN 앞 초와 그 합 항목)은 판정하지 않고 기록만 한다,
청소 칸(clean)을 더했다, 장면 판정(같은 실패 두 번 규칙)과 종합을 더했다.

  rel_gz_judge.py run g4 <판 폴더> <도메인>     R5 한 판: verdict.json(judge_gz 여섯 항목) · dock.json(D1 ~ D3) · 도메인
  rel_gz_judge.py run h4 <판 폴더> <도메인>     R6 한 판: judge_one.jsonl(h4_judge, 시간 합 항목 뺌) · dock.json · 도메인
  rel_gz_judge.py run clean <판 폴더> <도메인>  R7 한 판: cleaner.json(cleaner_judge) · 도메인
      → JSON {"reasons": [...], "undetermined": null 또는 까닭, "record": {...}}, 끝 코드 0(판정함), 2(도구 오류)
  rel_gz_judge.py scene <장면> <판 json 파일>...  → JSON {"decision": PASS | FAIL | INTERMITTENT | UNDETERMINED, ...}
      끝 코드 0 PASS, 4 FAIL(같은 항목 두 번), 5 INTERMITTENT(두 번째에 통과 등, 합격 아님), 3 UNDETERMINED
  rel_gz_judge.py final <R>                     → R/rel_gz_verdict.json, 끝 코드 0 · 4 · 5 · 3(위와 같은 뜻, 나쁜 쪽)

장면 판정: 판정 불가 판이 있으면 UNDETERMINED(단 같은 항목 두 번 실패가 이미 확인되면 FAIL). 판 하나뿐이고 실패 없으면 PASS.
판 둘이면 두 판에 같은 까닭이 있으면 FAIL, 두 판 모두 실패 없으면 PASS(R7), 그 밖(한 판만 실패, 또는 다른 까닭)은 INTERMITTENT.
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

SCENES = {"r5": "g4", "r6": "h4", "r7": "clean"}
H4_TIME_ITEMS = ("cleaner_o_in_sum_le_274.5",)
# h4_judge.py overall()의 기능 · 안전 항목(시간 합 항목을 뺀 여덟)
H4_ITEMS = ("contact_0_in_meetings", "meeting_gap_over_0.034", "orders_8_of_8", "clean_stuck_sum_0",
            "wall_shelf_gap_over_0", "whole_run_touch_0", "all_robots_idle", "pode_fsm_deaths_0")


# 동기화 없는 release(README 0.7): main fleet_core에는 dock_front도 DOCK_FRONT 사건도 없어 D1(DOCKED마다 앞 자리
# DOCK_FRONT)은 늘 거짓이다. 해당 없음으로 판정에서 빼고 값만 기록한다. D2 · D3은 그대로
DOCK_NOT_APPLICABLE = ("D1",)


def load(p: Path):
    try:
        return json.loads(p.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return None


def dock_reasons(d: Path, out: dict):
    j = load(d / "dock.json")
    if not isinstance(j, dict) or j.get("verdict") not in ("PASS", "FAIL"):
        out["undetermined"] = out["undetermined"] or "dock.json missing or not PASS/FAIL"
        return
    for k, v in (j.get("items") or {}).items():
        if k.split(" ")[0] in DOCK_NOT_APPLICABLE:
            out["record"]["dock_d1_not_applicable"] = v
            continue
        if v is False:
            out["reasons"].append("dock:" + k.split(" ")[0])
    out["record"]["dock"] = j.get("record")


def run_g4(d: Path, dom: str) -> dict:
    out = {"reasons": [], "undetermined": None, "record": {}}
    if not (d / "DONE").is_file():
        return {**out, "undetermined": "no DONE (invalid 3 times or stopped)"}
    env = (d / "env.txt").read_text(encoding="utf-8", errors="replace") if (d / "env.txt").is_file() else ""
    if f"ROS_DOMAIN_ID={dom}" not in env:
        return {**out, "undetermined": f"env.txt does not show ROS_DOMAIN_ID={dom}"}
    v = load(d / "verdict.json")
    if not isinstance(v, dict) or v.get("verdict") not in ("PASS", "FAIL"):
        return {**out, "undetermined": "verdict.json missing or not PASS/FAIL"}
    for k, ok in (v.get("items") or {}).items():
        if ok is False:
            out["reasons"].append("g4:" + k.split(" ")[0])
        elif ok is not True:
            out["undetermined"] = f"item {k} not judged"
    if len(v.get("items") or {}) != 6:   # judge_gz.py 여섯 항목
        out["undetermined"] = out["undetermined"] or "verdict.json does not have the six judge_gz items"
    if v["verdict"] == "FAIL" and not out["reasons"]:
        out["reasons"].append("g4:verdict_FAIL")
    rec = v.get("record") or {}
    out["record"].update({"duration_s": (rec.get("orders") or {}).get("duration_s"),   # 시간: 기록만
                          "rtf": rec.get("real_time_factor"), "safety": rec.get("safety")})
    dock_reasons(d, out)
    return out


def run_h4(d: Path, dom: str) -> dict:
    out = {"reasons": [], "undetermined": None, "record": {}}
    if not (d / "DONE").is_file():
        return {**out, "undetermined": "no DONE (invalid 3 times or stopped)"}
    meta = (d / "run_meta.txt").read_text(encoding="utf-8", errors="replace") if (d / "run_meta.txt").is_file() else ""
    if f"domain={dom} " not in meta:
        return {**out, "undetermined": f"run_meta.txt does not show domain={dom}"}
    try:
        lines = [json.loads(x) for x in (d / "judge_one.jsonl").read_text(encoding="utf-8").splitlines() if x.strip()]
    except (OSError, ValueError):
        lines = []
    if len(lines) < 2 or "invalid" in lines[0] or not lines[-1].get("summary"):
        return {**out, "undetermined": "judge_one.jsonl missing, invalid or without a summary line"}
    row, total = lines[0], lines[-1]
    # h4_judge의 종합 verdict는 시간 합 항목도 섞으므로 쓰지 않고, 시간 항목을 뺀 기능 항목만 본다
    items = {k: v for k, v in (total.get("items") or {}).items() if k not in H4_TIME_ITEMS}
    if set(items) != set(H4_ITEMS):
        out["undetermined"] = f"h4 summary items {sorted(items)} are not the eight functional items"
    out["reasons"] += ["h4:" + k for k, v in items.items() if v is False]
    unknown = [k for k, v in items.items() if v is not True and v is not False]
    if unknown:
        out["undetermined"] = out["undetermined"] or "h4 items not judged: " + ",".join(unknown)
    out["record"].update({"cleaner_o_in_s": row.get("cleaner_o_in_s"),   # 시간: 기록만
                          "o_in_sum_item": (total.get("items") or {}).get("cleaner_o_in_sum_le_274.5"),
                          "orders_shipped": row.get("orders_shipped"), "rtf": row.get("rtf"),
                          "wall_shelf_gap_m": row.get("wall_shelf_gap_m"), "met": row.get("met"),
                          "q2_gap_m": row.get("q2_gap_m"),
                          "whole_run_min_gap_m": (row.get("whole_run_touch") or {}).get("min_gap_m")})
    dock_reasons(d, out)
    return out


def run_clean(d: Path, dom: str) -> dict:
    out = {"reasons": [], "undetermined": None, "record": {}}
    if not (d / "DONE").is_file():
        return {**out, "undetermined": "no DONE (invalid 3 times or stopped)"}
    meta = (d / "run_meta.txt").read_text(encoding="utf-8", errors="replace") if (d / "run_meta.txt").is_file() else ""
    if f"domain={dom} " not in meta:
        return {**out, "undetermined": f"run_meta.txt does not show domain={dom}"}
    j = load(d / "cleaner.json")
    if not isinstance(j, dict) or j.get("verdict") not in ("PASS", "FAIL", "UNDETERMINED"):
        return {**out, "undetermined": "cleaner.json missing"}
    items = j.get("items") or {}
    out["reasons"] += ["clean:" + k for k, v in items.items() if v is False]
    unknown = [k for k, v in items.items() if v is not True and v is not False]
    if unknown or len(items) != 4:
        out["undetermined"] = "cleaner items not judged: " + ",".join(unknown or ["item count"])
    rec = j.get("record") or {}
    c = rec.get("contact") or {}
    out["record"].update({"min_gap_outer_wall_m": c.get("min_gap_outer_wall_m"), "min_gap_shelf_m": c.get("min_gap_shelf_m"),
                          "laps_end_after_s": rec.get("laps_end_after_s"), "wall_s": rec.get("wall_s"),
                          "rtf": rec.get("rtf"), "clean_edge_done": rec.get("clean_edge_done"),
                          "clean_laps_end": rec.get("clean_laps_end"), "clean_stuck": rec.get("clean_stuck")})
    return out


def scene(runs: list[dict]) -> dict:
    """같은 실패 두 번 규칙(README 0절)."""
    res = {"runs": len(runs), "decision": None, "same_twice": [], "note": ""}
    if len(runs) >= 2:
        same = sorted(set(runs[0]["reasons"]) & set(runs[1]["reasons"]))
        res["same_twice"] = same
        if same:
            res["decision"] = "FAIL"
            return res
    if any(r.get("undetermined") for r in runs) or not runs:
        res["decision"] = "UNDETERMINED"
    elif len(runs) == 1:
        res["decision"] = "PASS" if not runs[0]["reasons"] else "UNDETERMINED"
        if runs[0]["reasons"]:
            res["note"] = "first run failed and the second run is missing"
    elif not runs[0]["reasons"] and not runs[1]["reasons"]:
        res["decision"] = "PASS"
    else:
        res["decision"] = "INTERMITTENT"
    return res


CODE = {"PASS": 0, "FAIL": 4, "INTERMITTENT": 5, "UNDETERMINED": 3}
RANK = {"FAIL": 3, "UNDETERMINED": 2, "INTERMITTENT": 1, "PASS": 0}


def final(r: Path) -> dict:
    res = {"items": {}, "verdict": None}
    for item in ("r5", "r6", "r7"):
        s = load(r / f"{item}_scene.json")
        res["items"][item] = s if isinstance(s, dict) and s.get("decision") in CODE else \
            {"decision": "UNDETERMINED", "note": "not run or not judged"}
    worst = max((x["decision"] for x in res["items"].values()), key=RANK.get)
    res["verdict"] = worst
    (r / "rel_gz_verdict.json").write_text(json.dumps(res, indent=1, ensure_ascii=False), encoding="utf-8")
    return res


def main(argv: list[str]) -> int:
    try:
        if argv[0] == "run":
            fn = {"g4": run_g4, "h4": run_h4, "clean": run_clean}[argv[1]]
            print(json.dumps(fn(Path(argv[2]), argv[3]), ensure_ascii=False))
            return 0
        if argv[0] == "scene":
            runs = [json.loads(Path(p).read_text(encoding="utf-8")) for p in argv[2:]]
            s = {"scene": argv[1], **scene(runs), "run_results": runs}
            print(json.dumps(s, ensure_ascii=False))
            return CODE[s["decision"]]
        if argv[0] == "final":
            f = final(Path(argv[1]))
            print(json.dumps({"verdict": f["verdict"], **{k: v["decision"] for k, v in f["items"].items()}}))
            return CODE[f["verdict"]]
    except Exception as exc:  # 이 도구의 오류는 판정 불가로 멈추게 한다
        print(json.dumps({"tool_error": repr(exc)}))
        return 2
    print(__doc__)
    return 2


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
