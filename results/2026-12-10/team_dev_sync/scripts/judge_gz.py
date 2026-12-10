"""G4 판정: Gazebo 1판 폴더를 읽어 기준 6개(docs/merge_team_dev_sync_2026-12-08.md 0.5절 · 2026-12-10 0절)를 본다.

사용: python3 judge_gz.py <판 폴더>
"""
import json
import re
import sys
from pathlib import Path


def main(run: Path) -> int:
    log = (run / "launch.log").read_text(encoding="utf-8", errors="replace")
    summary = json.loads((run / "summary.json").read_text()) if (run / "summary.json").exists() else {}
    safety = json.loads((run / "safety.json").read_text()) if (run / "safety.json").exists() else {}
    check = json.loads((run / "fleet_check.json").read_text()) if (run / "fleet_check.json").exists() else {}
    checks = summary.get("checks", {})
    deaths = [ln for ln in log.splitlines()
              if re.search(r"\[pode_fsm_node-\d+\]: process has died", ln)]
    rows = [
        ("1 all robots IDLE", "all robots IDLE: ['pode1', 'pode2', 'pode3']" in log),
        ("2 START_POSE_SUSPECT 0", log.count("START_POSE_SUSPECT") == 0),
        ("3 Error loading XML 0", log.count("Error loading XML") == 0),
        ("4 pode_fsm deaths 0", not deaths),
        ("5 orders 8/8 (finished, shipped 8, partial 0, held 0)",
         checks.get("all_orders_finished", {}).get("value") is True
         and summary.get("orders_shipped") == 8 and summary.get("orders_partial") == 0
         and summary.get("orders_held") == 0),
        ("6 contact 0 (safety.json near 0, min_gap_m observed)",
         safety.get("near") == 0 and safety.get("min_gap_m") is not None),
    ]
    for name, ok in rows:
        print(f"{'PASS' if ok else 'FAIL'}  {name}")
    print("record:", json.dumps({
        "orders": {k: summary.get(k) for k in ("orders_total", "orders_shipped", "orders_partial",
                                                "orders_held", "orders_canceled", "duration_s",
                                                "timed_out", "pass")},
        "safety": {k: safety.get(k) for k in ("early", "near", "min_gap_m", "min_release_m")},
        "real_time_factor": check.get("real_time_factor"),
        "stops": check.get("stops"), "stops_while_moving": check.get("stops_while_moving"),
        "keepout_depth_m": check.get("keepout_depth_m"),
        "trusted_lines": log.count("start pose trusted"),
        "pode_fsm_finished_cleanly": len(re.findall(r"\[pode_fsm_node-\d+\]: process has finished cleanly", log)),
    }, ensure_ascii=False))
    rtf = check.get("real_time_factor")
    if rtf is None or rtf < 0.9:
        print(f"G4 INVALID: real_time_factor {rtf} (< 0.9 or missing), run again (doc 0.5)")
        return 2
    ok = all(ok for _, ok in rows)
    print("G4", "PASS" if ok else "FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main(Path(sys.argv[1])))
