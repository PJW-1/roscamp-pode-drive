#!/usr/bin/env python3
"""dock_exit_replan Gazebo 판의 더한 항목(사용자 12-13 16:05 지시 3): DOCK_EXIT_PLAN_FAIL이 났으면 그 뒤 고정 길로 나갔는가.

  dx_judge.py <판 폴더>   → JSON {"reasons": [...], "undetermined": null 또는 까닭, "record": {...}}, 끝 코드 0(판정함), 2(도구 오류)

events.csv(time_s, level, source, code, detail)에서 DOCK_EXIT_PLAN_FAIL마다 같은 로봇의 다음 사건을 본다:
  - 다음 ZONE_GRANTED가 고정 출구 W -> W_X의 구역 J_E를 지난다(급행 쪽으로 나감)
  - 그 뒤 DOCK_EXIT_REOPENED "... left W"가 온다(도크 노드를 떠남)
  - 그 사이 그 로봇의 ZONE_MARKED_BLOCKED가 없다(둘레 이음을 표시하지 않음)
DOCK_EXIT_PLAN_FAIL이 없으면 이 항목은 해당 없음(기록에 not_triggered)이다.
"""
from __future__ import annotations

import csv
import json
import sys
from pathlib import Path


def judge(run: Path) -> dict:
    out = {"reasons": [], "undetermined": None, "record": {}}
    try:
        with (run / "events.csv").open(encoding="utf-8", newline="") as f:
            rows = list(csv.DictReader(f))
    except (OSError, csv.Error) as e:
        out["undetermined"] = f"no readable events.csv: {e}"
        return out
    fails = [i for i, r in enumerate(rows) if r.get("code") == "DOCK_EXIT_PLAN_FAIL"]
    rec = out["record"]
    rec["dock_exit_plan_fail"] = [{"t": rows[i]["time_s"], "robot": rows[i]["source"], "detail": rows[i]["detail"]}
                                  for i in fails]
    rec["not_triggered"] = not fails
    rec["fixed_exit_marked"] = sum(1 for r in rows if r.get("code") == "ZONE_MARKED_BLOCKED"
                                   and "W->W_X" in (r.get("detail") or ""))
    rec["dock_exit_reopened"] = [{"t": r["time_s"], "robot": r["source"], "detail": r["detail"]}
                                 for r in rows if r.get("code") == "DOCK_EXIT_REOPENED"]
    for n, i in enumerate(fails, 1):
        robot = rows[i]["source"]
        later = [r for r in rows[i + 1:] if r.get("source") == robot]
        grant = next((r for r in later if r.get("code") == "ZONE_GRANTED"), None)
        reopen = next((k for k, r in enumerate(later) if r.get("code") == "DOCK_EXIT_REOPENED"), None)
        if grant is None or "J_E" not in (grant.get("detail") or "").split(" to ")[0].split("+"):
            out["reasons"].append(f"dx:{n}:{robot}:next_grant_not_fixed_exit({grant and grant.get('detail')})")
        if reopen is None or not later[reopen]["detail"].endswith("left W"):
            out["reasons"].append(f"dx:{n}:{robot}:did_not_leave_W")
        upto = later[:reopen] if reopen is not None else later
        if any(r.get("code") == "ZONE_MARKED_BLOCKED" for r in upto):
            out["reasons"].append(f"dx:{n}:{robot}:marked_before_leaving")
    return out


if __name__ == "__main__":
    try:
        print(json.dumps(judge(Path(sys.argv[1])), ensure_ascii=False))
    except Exception as e:  # 도구 오류는 판정 불가로
        print(json.dumps({"error": repr(e)}))
        sys.exit(2)
