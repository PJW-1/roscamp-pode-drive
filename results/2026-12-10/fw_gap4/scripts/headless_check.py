"""계획서 5.1 헤드리스 합격 셈(8.4절 모서리 원호 판 포함).
python3 headless_check.py <판 폴더> <틈 m> [<모서리 반지름 m>]  (끝 코드 0 = 합격)"""
import json
import math
import sys
from pathlib import Path

from fleet_core.fleet_map import load_fleet_map

HALF = 0.056  # 몸 반폭(coverage.body_half_width)
TOL = 0.001
CORNER_LEG = "clean_edge_2"  # v7에서 벽-벽 안쪽 모서리(남동쪽)를 지나는 가장자리 다리(계획서 8.2)
ARC_MIN_POINTS = 3  # 반지름 원호 위 점(간격 ARC_STEP_M 0.01 m)이 이만큼은 있어야 원호로 본다


def corner_of(bounds, gap):
    """남쪽 · 동쪽 벽의 가장자리 선이 만나는 점(v7 목표 4 cm면 (1.884, 0.096))."""
    x0, y0, x1, y1 = bounds
    return (x1 - (HALF + gap), y0 + (HALF + gap))


def corner_points(moves, bounds, gap, radius):
    """CORNER_LEG 경로의 (모서리 점이 있는가, 반지름 radius 원호 위 점 수).
    원호 중심은 두 가장자리 선에서 radius 안쪽이고, 원호는 그 중심의 남동쪽 사분면이다."""
    cx, cy = corner_of(bounds, gap)
    pts = [p for m in moves if m["target_id"] == CORNER_LEG for p in m["path"]]
    has_corner = any(math.dist(p[:2], (cx, cy)) <= TOL for p in pts)
    if radius <= 0:
        return has_corner, 0
    centre = (cx - radius, cy + radius)
    on_arc = sum(1 for p in pts if abs(math.dist(p[:2], centre) - radius) <= TOL
                 and p[0] >= centre[0] - TOL and p[1] <= centre[1] + TOL)
    return has_corner, on_arc


def check(rows, gap, bounds, radius=0.0):
    ev = [r for r in rows if r.get("out") == "EventOut" and r.get("robot") == "pode3"]
    edge_done = next((r["detail"] for r in ev if r["code"] == "CLEAN_EDGE_DONE"), "")
    moves = [r for r in rows if r.get("out") == "MoveCmd" and r.get("robot") == "pode3"
             and str(r.get("target_id", "")).startswith("clean_edge_") and r["target_id"][11:].isdigit()]
    x0, y0, x1, y1 = bounds
    near = min((min(p[0] - x0, x1 - p[0], p[1] - y0, y1 - p[1]) for m in moves for p in m["path"]), default=None)
    has_corner, on_arc = corner_points(moves, bounds, gap, radius)
    out = {"edge_done": edge_done, "edge_done_skipped_none": edge_done.endswith("skipped []"),
           "edge_legs_sent": sorted({m["target_id"] for m in moves}),
           "laps_end": any(r["code"] == "CLEAN_LAPS_END" for r in ev),
           "edge_path_wall_min_m": near, "want_m": HALF + gap,
           "corner_radius_m": radius, "corner_point": list(corner_of(bounds, gap)),
           "corner_point_sent": has_corner, "corner_arc_points": on_arc}
    out["pass"] = (out["edge_done_skipped_none"] and len(out["edge_legs_sent"]) == 4 and out["laps_end"]
                   and near is not None and abs(near - (HALF + gap)) <= TOL)
    if radius > 0:
        # 8.4절: 보낸 2번 다리 경로가 원호 점을 담고 모서리 점은 없다
        out["pass"] = out["pass"] and not has_corner and on_arc >= ARC_MIN_POINTS
    return out


if __name__ == "__main__":
    run, gap = Path(sys.argv[1]), float(sys.argv[2])
    radius = float(sys.argv[3]) if len(sys.argv) > 3 else 0.0
    rows = [json.loads(ln) for ln in (run / "fleet_record.jsonl").read_text(encoding="utf-8").splitlines() if ln.strip()]
    res = check(rows, gap, load_fleet_map("v7").bounds(), radius)
    print(json.dumps(res, ensure_ascii=False))
    sys.exit(0 if res["pass"] else 1)
