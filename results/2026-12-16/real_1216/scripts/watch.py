#!/usr/bin/env python3
"""관제 기록을 따라 읽으며 판 진행만 한 줄씩 낸다: 주문, 막힘 · 격리 · 통신 끊김, 10 s 정지, 배터리.

  watch.py <fleet_TAG.jsonl> [--orders 4]     # 주문이 다 끝나고 청소도 끝나면 멈춘다
"""
import argparse
import json
import math
import os
import time

BAD = {"ROBOT_ISOLATED", "COMM_LOST", "CLEAN_STUCK", "GOAL_FAILED", "ROBOT_NOT_REPORTING", "ZONE_MARKED_BLOCKED",
       "NO_ROBOT_AVAILABLE", "ROBOT_FAULT"}
GOOD = {"DOCKED", "CLEAN_LAP_DONE", "CLEAN_LAPS_END", "ORDER_BOUND", "COMM_BACK"}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("path")
    ap.add_argument("--orders", type=int, default=4)
    a = ap.parse_args()
    while not os.path.exists(a.path):
        time.sleep(0.5)
    say = lambda t, *x: print(time.strftime("%H:%M:%S", time.localtime(t)), *x, flush=True)  # noqa: E731
    done, laps_end, still, warned, batt = set(), False, {}, {}, {}
    f, buf = open(a.path), ""
    while True:
        line = f.readline()
        if not line:
            time.sleep(0.2)
            continue
        buf += line
        if not buf.endswith("\n"):
            continue
        r, buf = json.loads(buf), ""
        t = r.get("t", 0)
        if r.get("in") == "on_robot_state":
            n, x, y, yaw, st, pct = r["args"][:6]
            p = still.get(n)
            if p is None or p[3] != st or math.hypot(x - p[1], y - p[2]) > 0.02 or abs(yaw - p[4]) > 0.1:
                if warned.pop(n, None):
                    say(t, n, f"다시 움직임({t - p[0]:.0f} s 멈춤)")
                still[n] = (t, x, y, st, yaw)
            elif st not in ("IDLE", "DOCKED") and t - p[0] > 10 and n not in warned:
                warned[n] = 1
                say(t, n, f"10 s 정지: 상태 {st}, ({x:.2f}, {y:.2f})")
            b = int(pct // 20)
            if batt.get(n, 9) > b:
                batt[n] = b
                say(t, n, f"배터리 {pct:.0f} %")
        elif r.get("out") == "EventOut" and r["code"] in BAD | GOOD:
            say(t, "!!" if r["code"] in BAD else "  ", r["robot"], r["code"], str(r["detail"])[:90])
            laps_end |= r["code"] == "CLEAN_LAPS_END"
        elif r.get("out") == "ReportOrderCmd":
            if r["status"] != "HELD":
                done.add(r["order_id"])
            say(t, f"주문 {r['order_id']} {r['status']} ({len(done)}/{a.orders})")
        if len(done) >= a.orders and laps_end:
            say(t, "== 주문과 청소가 모두 끝남")
            return


main()
