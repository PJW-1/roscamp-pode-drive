"""계획서 5.1 헤드리스 합격 셈. python3 headless_check.py <판 폴더> <틈 m>  (끝 코드 0 = 합격)"""
import json
import sys
from pathlib import Path

from fleet_core.fleet_map import load_fleet_map

HALF = 0.056  # 몸 반폭(coverage.body_half_width)
TOL = 0.001


def check(rows, gap, bounds):
    ev = [r for r in rows if r.get("out") == "EventOut" and r.get("robot") == "pode3"]
    edge_done = next((r["detail"] for r in ev if r["code"] == "CLEAN_EDGE_DONE"), "")
    moves = [r for r in rows if r.get("out") == "MoveCmd" and r.get("robot") == "pode3"
             and str(r.get("target_id", "")).startswith("clean_edge_") and r["target_id"][11:].isdigit()]
    x0, y0, x1, y1 = bounds
    near = min((min(p[0] - x0, x1 - p[0], p[1] - y0, y1 - p[1]) for m in moves for p in m["path"]), default=None)
    out = {"edge_done": edge_done, "edge_done_skipped_none": edge_done.endswith("skipped []"),
           "edge_legs_sent": sorted({m["target_id"] for m in moves}),
           "laps_end": any(r["code"] == "CLEAN_LAPS_END" for r in ev),
           "edge_path_wall_min_m": near, "want_m": HALF + gap}
    out["pass"] = (out["edge_done_skipped_none"] and len(out["edge_legs_sent"]) == 4 and out["laps_end"]
                   and near is not None and abs(near - (HALF + gap)) <= TOL)
    return out


if __name__ == "__main__":
    run, gap = Path(sys.argv[1]), float(sys.argv[2])
    rows = [json.loads(ln) for ln in (run / "fleet_record.jsonl").read_text(encoding="utf-8").splitlines() if ln.strip()]
    res = check(rows, gap, load_fleet_map("v7").bounds())
    print(json.dumps(res, ensure_ascii=False))
    sys.exit(0 if res["pass"] else 1)
