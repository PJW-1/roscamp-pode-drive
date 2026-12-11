"""G5 판정: 수동 출고 헤드리스 판 하나의 결과 폴더를 읽고 0.5절의 G5-a ~ G5-f(b2 포함)를 본다.

    python3 g5_check.py <결과 폴더(g5/<경우>-<판>)> <경우>
판정 표를 stdout에 JSON으로 쓰고, 모두 지키면 종료 코드 0.
"""
import csv
import json
import math
import sys
from pathlib import Path

HOLD_TOL_M = 0.03  # 붙잡힌 동안 보고 위치가 움직여도 되는 거리(잡음 0 시나리오)
LEAVE_M = 0.10  # 풀린 뒤 이만큼 떠나면 자리를 뜬 것으로 본다
LEAVE_WITHIN_S = 60.0  # 시뮬 초
SUMMARY_KEYS = ("all_orders_finished", "order_results", "timed_out", "robots_isolated",
                "zone_holder_max", "released_without_position_check", "unheld_zone_pose")
RECORD_KEYS = ("unexpected_errors", "event_counts", "fifo_violations", "robot_idle",
               "hold_reasons", "events_include")


def rows(path: Path) -> list[dict]:
    with path.open(encoding="utf-8") as f:
        return list(csv.DictReader(f))


def main(folder: str, case: str) -> int:
    d = Path(folder)
    out: dict = {"case": case, "folder": str(d), "checks": {}, "record": {}}
    driver = [json.loads(line) for line in (d / "driver.jsonl").read_text("utf-8").splitlines()
              if line.strip()]
    summary_path = d / "result" / "summary.json"
    if not summary_path.exists():
        out["checks"]["summary_written"] = {"ok": False}
        print(json.dumps(out, ensure_ascii=False, indent=1))
        return 1
    summary = json.loads(summary_path.read_text("utf-8"))
    checks = summary.get("checks", {})
    events = rows(d / "result" / "events.csv")
    poses = rows(d / "result" / "robots.csv")

    answers = [r for r in driver if r["what"] == "manual_ship_answer"]
    calls = [r for r in driver if r["what"] == "call_manual_ship"]
    target = calls[0]["robot"] if calls else ""
    out["record"]["driver"] = [r for r in driver if r["what"] != "event"]
    # G5-a 운영자 입력을 받았다
    out["checks"]["a_accepted"] = {"ok": len(answers) == 1 and answers[0]["accepted"] is True,
                                   "value": answers}
    # G5-b MANUAL_SHIP_DONE이 그 Pode로 한 번
    done = [e for e in events if e["code"] == "MANUAL_SHIP_DONE"]
    bound = [e["detail"].split()[0] for e in events
             if e["code"] == "ORDER_BOUND" and e["source"] == target]
    want = {f"{bound[0]} SHIPPED"} if bound else set()
    if case == "put_empty":
        want |= {"no order"}
    out["checks"]["b_done_once"] = {
        "ok": len(done) == 1 and done[0]["source"] == target and done[0]["detail"] in want,
        "value": [(e["time_s"], e["source"], e["detail"]) for e in done], "expected": sorted(want)}
    # G5-b2 경우 확인: 실패 이유와 출고 사건의 순서
    # 순서는 events.csv의 행 순서(모니터가 받은 순서)로 본다. 시각은 같을 수 있다
    failed = [(i, e) for i, e in enumerate(events)
              if e["code"] == "SWAP_FAILED" and e["source"] == target]
    order = bound[0] if bound else ""
    shipped = [i for i, e in enumerate(events) if e["code"] == "ORDER_SHIPPED"
               and e["detail"].split()[:1] == [order]]
    if case == "lock":
        unlock = [r for r in driver if r["what"] == "set_lock_answer"]
        ok_b2 = len(unlock) == 1 and unlock[0]["accepted"] is True
        b2_value = unlock
    else:
        reason = {"take_full": "PICK_FAILED", "put_empty": "RECOGNITION_ERROR"}[case]
        before = bool(shipped and failed and shipped[0] < failed[0][0])
        ok_b2 = (len(failed) == 1 and reason in failed[0][1]["detail"] and len(shipped) == 1
                 and (before if case == "put_empty" else not before))
        b2_value = {"swap_failed": [(i, e["time_s"], e["detail"]) for i, e in failed],
                    "order": order,
                    "order_shipped": [(i, events[i]["time_s"]) for i in shipped]}
    out["checks"]["b2_case"] = {"ok": bool(ok_b2), "value": b2_value}
    # G5-c 붙잡힌 동안 제자리: 기준은 실패 사건(경우 1 · 3은 SWAP_FAILED, 경우 2는 첫 SWAP_RETRY나
    # 출고 DOCKED) 시각이나 그 앞의 마지막 보고 위치. 그때부터 MANUAL_SHIP_DONE까지(기준 포함 두 개 이상)
    first_code = {"take_full": ("SWAP_FAILED",), "put_empty": ("SWAP_FAILED",),
                  "lock": ("SWAP_RETRY", "DOCKED")}[case]
    starts = [float(e["time_s"]) for e in events if e["source"] == target
              and e["code"] in first_code
              and (e["code"] != "DOCKED" or e["detail"].startswith("at OUTBOUND"))]
    t0 = min(starts) if starts else math.nan
    t1 = float(done[0]["time_s"]) if done else math.nan
    mine = [(float(p["time_s"]), float(p["x"]), float(p["y"])) for p in poses
            if p["robot"] == target]
    ref = [p for p in mine if p[0] <= t0]
    held = ([ref[-1]] if ref else []) + [p for p in mine if t0 < p[0] <= t1]
    if held:
        x0, y0 = held[0][1], held[0][2]
        moved = max(math.hypot(x - x0, y - y0) for _, x, y in held)
    else:
        x0 = y0 = moved = math.nan
    out["checks"]["c_held_in_place"] = {"ok": bool(ref) and len(held) >= 2 and moved <= HOLD_TOL_M,
                                        "value_m": moved, "window_s": [t0, t1],
                                        "samples": len(held)}
    # G5-d 풀린 뒤 자리를 뜬다
    after = [p for p in mine if t1 < p[0] <= t1 + LEAVE_WITHIN_S]
    left = max((math.hypot(x - x0, y - y0) for _, x, y in after), default=0.0)
    out["checks"]["d_leaves_after_release"] = {"ok": bool(ref) and left >= LEAVE_M,
                                               "value_m": left}
    # G5-e · f 시나리오 판정의 건 결과 · 끝남 · 안전 칸
    for key in SUMMARY_KEYS:
        c = checks.get(key)
        out["checks"][f"ef_{key}"] = {"ok": bool(c and c.get("ok")), "value": c}
    for key in RECORD_KEYS:
        out["record"][key] = checks.get(key)
    out["record"]["summary_pass"] = summary.get("pass")
    out["record"]["violations"] = summary.get("violations")
    out["pass"] = all(c["ok"] for c in out["checks"].values())
    print(json.dumps(out, ensure_ascii=False, indent=1))
    return 0 if out["pass"] else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv[1], sys.argv[2]))
