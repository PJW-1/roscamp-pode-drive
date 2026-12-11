#!/usr/bin/env python3
"""G4 도크(dock_front) 확인: Gazebo 판 폴더의 events.csv로 앞 자리 도킹 흐름을 본다(0.6절).

사용: dock_check.py <판 폴더> [--json <파일>]   끝 코드 0 지킴, 1 못 지킴, 3 판정 불가(events.csv 없음)

D1 WORK · OUTBOUND의 DOCKED마다, 같은 로봇의 바로 앞 도크 사건(DOCK_FRONT · DOCK_QUEUED · DOCKED)이
   DOCK_FRONT이고 그 자리가 WORK면 W_F, OUTBOUND면 O_F이다(앞 자리에서 마커를 보고 들어감).
D2 DOCK_FAILED 0, ROBOT_ISOLATED 0(판 전체, 모든 출처).
D3 DOCKED at WORK ≥ 8, DOCKED at OUTBOUND ≥ 8(gz_v7 주문 8건).
기록만: DOCK_FRONT 자리별 수, DOCKED 자리별 수, DOCKED 설명의 x 어긋남(cm) 최대.
"""
import csv
import json
import re
import sys
from collections import Counter
from pathlib import Path

FRONT = {"WORK": "W_F", "OUTBOUND": "O_F"}
DOCK_CODES = ("DOCK_FRONT", "DOCK_QUEUED", "DOCKED")


def find_events(run: Path):
    for p in (run / "events.csv", run / "result" / "events.csv"):
        if p.is_file():
            return p
    hits = sorted(run.rglob("events.csv"))
    return hits[0] if len(hits) == 1 else None


def main(run: Path) -> dict:
    ev = find_events(run)
    if ev is None:
        return {"verdict": "UNDETERMINED", "why": "no single events.csv"}
    rows = list(csv.DictReader(ev.open(encoding="utf-8")))
    last = {}
    bad_d1, docked, fronts, xs = [], Counter(), Counter(), []
    failed = isolated = 0
    for i, r in enumerate(rows, start=2):
        code, src, det = r.get("code", ""), r.get("source", ""), r.get("detail", "") or ""
        if code == "DOCK_FAILED":
            failed += 1
        if code == "ROBOT_ISOLATED":
            isolated += 1
        if code not in DOCK_CODES:
            continue
        if code == "DOCK_FRONT":
            m = re.search(r"at (\S+?),", det + ",")
            fronts[m.group(1) if m else "?"] += 1
        if code == "DOCKED":
            m = re.match(r"at (\S+?):", det)
            where = m.group(1) if m else "?"
            docked[where] += 1
            mx = re.search(r"x (-?[0-9.]+) cm", det)
            if mx:
                xs.append(float(mx.group(1)))
            if where in FRONT:
                prev = last.get(src)
                want = f"faces the marker at {FRONT[where]}"
                if prev is None or prev[0] != "DOCK_FRONT" or not prev[1].startswith(want):
                    bad_d1.append({"row": i, "robot": src, "at": where, "prev": prev})
        last[src] = (code, det)
    items = {
        "D1 every WORK/OUTBOUND dock comes from its front spot": not bad_d1 and (docked["WORK"] + docked["OUTBOUND"]) > 0,
        "D2 DOCK_FAILED 0 and ROBOT_ISOLATED 0": failed == 0 and isolated == 0,
        "D3 DOCKED at WORK >= 8 and at OUTBOUND >= 8": docked["WORK"] >= 8 and docked["OUTBOUND"] >= 8,
    }
    return {"verdict": "PASS" if all(items.values()) else "FAIL", "items": items, "events": str(ev),
            "record": {"docked": dict(docked), "dock_front": dict(fronts), "dock_failed": failed,
                       "robot_isolated": isolated, "x_cm_max": max(xs) if xs else None, "d1_bad": bad_d1[:10]}}


if __name__ == "__main__":
    out = main(Path(sys.argv[1]).expanduser())
    if "--json" in sys.argv:
        Path(sys.argv[sys.argv.index("--json") + 1]).write_text(json.dumps(out, indent=1), encoding="utf-8")
    for k, v in out.get("items", {}).items():
        print(("PASS  " if v else "FAIL  ") + k)
    print("record:", json.dumps(out.get("record", out.get("why"))))
    print("DOCK", out["verdict"])
    sys.exit({"PASS": 0, "FAIL": 1}.get(out["verdict"], 3))
