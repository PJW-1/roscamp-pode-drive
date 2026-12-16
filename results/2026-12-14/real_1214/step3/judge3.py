#!/usr/bin/env python3
"""3단계 관제 기록 집계: 통과 = 도킹 실패(GOAL_RETRY/GOAL_FAILED의 detail DOCK_FAILED) · ROBOT_ISOLATED 0, 끝 상태는 따로 본다.
관제는 도킹 실패를 code가 아니라 GOAL_RETRY · GOAL_FAILED의 detail("DOCK_FAILED, attempt n")로 남긴다(redock.py _dock_failed).
detail이 REJECTED인 재시도는 이동 · 도크 어느 쪽인지 detail만으로 모르므로 줄을 보고 손으로 가린다."""
import collections, json, sys

KEY = {"DOCKED", "DOCK_FAILED", "GOAL_RETRY", "GOAL_FAILED", "ROBOT_ISOLATED", "PARKED", "DOCK_QUEUED",
       "BLOCKED_WAIT", "NAV_CMD_LOST", "STALL", "RECOVERING"}
codes, status, lines = collections.Counter(), {}, []
for raw in open(sys.argv[1]):
    try:
        d = json.loads(raw)
    except ValueError:
        continue
    stack = [d]
    while stack:
        x = stack.pop()
        if isinstance(x, dict):
            c = x.get("code")
            if isinstance(c, str):
                codes[c] += 1
                if c in KEY or "FAIL" in c or "ISOLAT" in c:
                    lines.append((x.get("t") or x.get("stamp") or d.get("t") or d.get("time"), x.get("robot_id") or x.get("robot"),
                                  c, x.get("station_id") or x.get("dock_id") or "", x.get("detail") or ""))
            if "order_id" in x and isinstance(x.get("status"), str):
                status[x["order_id"]] = x["status"]
            stack.extend(x.values())
        elif isinstance(x, list):
            stack.extend(x)
print("code 수:", dict(sorted(codes.items())))
print("주문 마지막 상태:", status)
for l in lines:
    print(*l)
det = lambda c, w: sum(1 for l in lines if l[2] == c and w in str(l[4]))
print("도킹 실패: GOAL_RETRY(DOCK_FAILED)", det("GOAL_RETRY", "DOCK_FAILED"), "· GOAL_FAILED(DOCK_FAILED)", det("GOAL_FAILED", "DOCK_FAILED"),
      "· ROBOT_ISOLATED", codes.get("ROBOT_ISOLATED", 0))
print("재시도 전체: GOAL_RETRY", codes.get("GOAL_RETRY", 0), "(REJECTED", det("GOAL_RETRY", "REJECTED"), "는 줄을 보고 이동 · 도크를 가린다)",
      "· GOAL_FAILED", codes.get("GOAL_FAILED", 0))
print("DOCKED:", {w: det("DOCKED", "at " + w + ":") for w in ("WORK", "OUTBOUND", "P-1", "P-2", "P-3")})
