#!/usr/bin/env python3
"""cleaner_1214b.md 0.2절 ev 함수 그대로: 청소 사건 수와 판정 줄."""
import collections, json, re, sys
rows = [json.loads(line) for line in open(sys.argv[1], encoding="utf-8") if '"EventOut"' in line]
t0 = rows[0]["t"] if rows else 0.0
n = collections.Counter(r["code"] for r in rows)
for code in ("CLEAN_LAP_START", "CLEAN_EDGE_LEG_DONE", "CLEAN_EDGE_DONE", "CLEAN_LAP_DONE", "CLEAN_LAPS_END",
             "CLEAN_STUCK", "CLEAN_HOME", "CLEAN_LINE_SKIPPED", "CLEAN_DETOUR_FAILED", "CLEAN_YIELD",
             "CLEAN_NOT_HOME", "CLEAN_HOME_TAKEN", "BLOCKED_WAIT", "NO_START", "GOAL_NOT_SENT",
             "CLEAN_AVOID_STOP", "CLEAN_AVOID_AROUND", "CLEAN_AVOID_GAP", "CLEAN_AVOID_RETRY", "CLEAN_SKIPPED"):
    print(f"{code:20s} {n.get(code, 0)}")
for r in rows:
    if r["code"] in ("CLEAN_EDGE_DONE", "CLEAN_LAP_DONE", "CLEAN_LAPS_END", "CLEAN_STUCK",
                     "CLEAN_NOT_HOME", "CLEAN_HOME_TAKEN", "CLEAN_AVOID_STOP", "CLEAN_AVOID_AROUND",
                     "CLEAN_AVOID_GAP", "CLEAN_AVOID_RETRY", "CLEAN_SKIPPED") or (
            r["code"] in ("CLEAN_SENT", "CLEAN_LINE_DONE")
            and int((re.match(r"line (\d+)", r["detail"]) or [0, -1])[1]) >= 14):
        print(f'{r["t"] - t0:8.1f} {r.get("robot", "")} {r["code"]}: {r["detail"]}')
