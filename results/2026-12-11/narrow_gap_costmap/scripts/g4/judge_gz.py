"""G4 판정: Gazebo 1판 폴더를 읽어 기준 6개(docs/merge_team_dev_sync_2026-12-08.md 0.5절 · 2026-12-10 0절)를 본다.

사용: python3 judge_gz.py <판 폴더> [--json <파일>]
원본 results/2026-12-10/team_dev_sync/scripts/judge_gz.py. 기준 · 끝 코드는 그대로이고, --json을 주면 판정을 JSON 한 줄로
그 파일에 쓴다(2026-12-11 좁은 틈 costmap 회귀 판의 summary.py가 읽는다).
"""
import json
import re
import sys
from pathlib import Path


def main(run: Path, json_out: Path | None = None) -> int:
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
    record = {
        "orders": {k: summary.get(k) for k in ("orders_total", "orders_shipped", "orders_partial",
                                                "orders_held", "orders_canceled", "duration_s",
                                                "timed_out", "pass")},
        "safety": {k: safety.get(k) for k in ("early", "near", "min_gap_m", "min_release_m")},
        "real_time_factor": check.get("real_time_factor"),
        "stops": check.get("stops"), "stops_while_moving": check.get("stops_while_moving"),
        "keepout_depth_m": check.get("keepout_depth_m"),
        "trusted_lines": log.count("start pose trusted"),
        "pode_fsm_finished_cleanly": len(re.findall(r"\[pode_fsm_node-\d+\]: process has finished cleanly", log)),
    }
    print("record:", json.dumps(record, ensure_ascii=False))
    rtf = check.get("real_time_factor")
    ok = all(ok for _, ok in rows)
    verdict = "INVALID" if rtf is None or rtf < 0.9 else "PASS" if ok else "FAIL"
    if json_out is not None:
        json_out.write_text(json.dumps({"scene": "g4", "run": run.name, "verdict": verdict,
                                        "items": {name: ok for name, ok in rows}, "record": record},
                                       ensure_ascii=False) + "\n", encoding="utf-8")
    if verdict == "INVALID":
        print(f"G4 INVALID: real_time_factor {rtf} (< 0.9 or missing), run again (doc 0.5)")
        return 2
    print("G4", verdict)
    return 0 if ok else 1


if __name__ == "__main__":
    args = sys.argv[1:]
    out = None
    if "--json" in args:
        k = args.index("--json")
        out = Path(args[k + 1])
        del args[k:k + 2]
    sys.exit(main(Path(args[0]), out))
