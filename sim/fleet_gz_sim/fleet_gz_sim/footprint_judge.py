"""발자국 막힘 판정(block_footprint) Gazebo 칸의 판정 도구. ROS 없이 돈다.
칸 A(선 옆 상자): drive_check --raw JSON의 상자 옆 다리에서
  몸-상자 틈, 상자 옆 상태, 상자 옆 실패를 본다.
칸 B(v7 회귀): 시나리오 모니터 events.csv에서 LOCAL_YIELD 일화 수와 BLOCKED_WAIT 수를 센다.
  python3 -m fleet_gz_sim.footprint_judge side_box run1_off.json run2_on.json ...
  python3 -m fleet_gz_sim.footprint_judge events <결과>/events.csv ...
절차와 판정 줄은 results/2026-12-06/obstacle_footprint_v2/README.md.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
from pathlib import Path

NEAR_M = 0.20  # 몸-상자 틈이 이만큼 안이면 "상자 옆"(RPP 충돌 앞보기 0.6 s x 0.12 m/s보다 넉넉히)
MIN_RTF = 0.9
BOX = "obstacle_1"
STOP_STATES = ("RECOVERING", "BLOCKED")


# ---- 다각형 틈 ----
def _segment_gap(p, a, b) -> float:
    (px, py), (ax, ay), (bx, by) = p, a, b
    dx, dy = bx - ax, by - ay
    length2 = dx * dx + dy * dy
    t = 0.0 if length2 == 0 else max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / length2))
    return math.hypot(px - ax - t * dx, py - ay - t * dy)


def _cross(o, a, b) -> float:
    return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])


def _segments_cross(a, b, c, d) -> bool:
    """두 선분이 엇갈리거나 닿는가(닿음도 겹침으로 본다)."""
    d1, d2, d3, d4 = _cross(c, d, a), _cross(c, d, b), _cross(a, b, c), _cross(a, b, d)
    if d1 * d2 < 0 and d3 * d4 < 0:
        return True
    return min(_segment_gap(a, c, d), _segment_gap(b, c, d),
               _segment_gap(c, a, b), _segment_gap(d, a, b)) <= 1e-12


def _inside(polygon, x: float, y: float) -> bool:
    inside = False
    for (ax, ay), (bx, by) in zip(polygon, polygon[1:] + polygon[:1], strict=False):
        if (ay > y) != (by > y) and x < ax + (y - ay) * (bx - ax) / (by - ay):
            inside = not inside
    return inside


def _edges(polygon):
    polygon = list(polygon)
    return list(zip(polygon, polygon[1:] + polygon[:1], strict=False))


def polygon_gap(a, b) -> float:
    """두 단순 다각형(오목 가능) 사이 가장 짧은 거리. 겹치거나 한쪽이 다른 쪽 안이면 0."""
    a, b = list(a), list(b)
    ea, eb = _edges(a), _edges(b)
    if any(_segments_cross(p, q, r, s) for p, q in ea for r, s in eb):
        return 0.0
    if _inside(a, *b[0]) or _inside(b, *a[0]):
        return 0.0
    return min(min(_segment_gap(p, *e) for p in a for e in eb),
               min(_segment_gap(p, *e) for p in b for e in ea))


def box_polygon(box: dict) -> list[tuple[float, float]]:
    c, s = math.cos(box["yaw"]), math.sin(box["yaw"])
    hx, hy = box["sx"] / 2, box["sy"] / 2
    return [(box["x"] + c * u - s * v, box["y"] + s * u + c * v)
            for u, v in ((hx, hy), (-hx, hy), (-hx, -hy), (hx, -hy))]


def body_polygon(pose, footprint) -> list[tuple[float, float]]:
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return [(x + c * u - s * v, y + s * u + c * v) for u, v in footprint]


def body_box_gap(pose, footprint, box: dict) -> float:
    return polygon_gap(body_polygon(pose, footprint), box_polygon(box))


# ---- 칸 A: 상자 옆 다리 ----
class _Timeline:
    """drive_check --raw의 상자 기록 [[t, {이름: [x, y, yaw, sx, sy]}], ...]."""

    def __init__(self, entries):
        self.entries = sorted(([float(t), dict(boxes)] for t, boxes in entries),
                              key=lambda e: e[0])

    def first(self, name: str) -> dict | None:
        for _, boxes in self.entries:
            if name in boxes:
                x, y, yaw, sx, sy = boxes[name]
                return {"x": x, "y": y, "yaw": yaw, "sx": sx, "sy": sy}
        return None

    def present(self, name: str, t: float) -> bool:
        now = None
        for at, boxes in self.entries:
            if at > t:
                break
            now = boxes
        return now is not None and name in now


def judge_leg(record: dict, footprint, box_name: str = BOX, near_m: float = NEAR_M) -> dict:
    """상자 옆 다리 하나. valid가 거짓이면 invalid에 까닭(그 판은 버리고 같은 쪽을 하나 더 돈다)."""
    raw = record["raw"]
    out = {"result": record["result"], "valid": True, "invalid": [], "box_at_approach": None,
           "min_gap_present_m": None, "near_states": [], "near_failure": None}

    def bad(reason):
        out["valid"] = False
        out["invalid"].append(reason)

    wall = record.get("wall_s") or 0.0
    if not wall or (record.get("sim_s") or 0.0) / wall < MIN_RTF:
        bad(f"real time factor below {MIN_RTF}")
    boxes = _Timeline(raw.get("boxes") or [])
    box = boxes.first(box_name)
    truth = [tuple(p) for p in raw.get("truth") or []]
    if box is None:
        bad("no box during the leg")
        return out
    gaps = [(t, body_box_gap((x, y, yaw), footprint, box)) for t, x, y, yaw in truth]
    near = next((t for t, g in gaps if g <= near_m), None)
    if near is None:
        bad("never near the box")
        return out
    out["box_at_approach"] = boxes.present(box_name, near)
    if not out["box_at_approach"]:
        bad("box gone before the robot came near")
    present = [g for t, g in gaps if boxes.present(box_name, t)]
    out["min_gap_present_m"] = round(min(present), 4) if present else None
    for t, state, x, y, yaw in raw.get("states") or []:
        if state in STOP_STATES and boxes.present(box_name, t) \
                and body_box_gap((x, y, yaw), footprint, box) <= near_m:
            out["near_states"].append({"t": t, "state": state, "xy": [x, y]})
    if record["result"] == "success":
        out["near_failure"] = False
    else:
        end_t = raw.get("end_t", truth[-1][0] if truth else 0.0)
        end = truth[-1] if truth else None
        out["near_failure"] = bool(end is not None and boxes.present(box_name, end_t)
                                   and body_box_gap(end[1:4], footprint, box) <= near_m)
        if not out["near_failure"]:
            bad("failure away from the box or after it was gone")
    return out


def judge_side_box_run(summary: dict, footprint) -> dict:
    """drive_check --raw 요약 하나. 상자 옆 다리는 results[0]."""
    results = summary.get("results") or []
    if not results:
        return {"valid": False, "invalid": ["no leg ran"]}
    leg = judge_leg(results[0], footprint)
    leg["succeeded"] = summary.get("succeeded")
    leg["steps"] = summary.get("steps")
    return leg


# ---- 칸 B: 사건 수 ----
def count_events(rows) -> dict[str, int]:
    """(time_s, level, source, code, detail) 줄들. LOCAL_YIELD는 로봇마다 일화 시작만 센다:
    관제는 단계가 바뀔 때마다 한 줄, 끝날 때 "ends ..." 한 줄을 낸다(traffic/zone/blocked.py)."""
    counts = {"LOCAL_YIELD": 0, "BLOCKED_WAIT": 0}
    open_ = set()
    for _, _, source, code, detail in rows:
        if code == "BLOCKED_WAIT":
            counts["BLOCKED_WAIT"] += 1
        elif code == "LOCAL_YIELD":
            if str(detail).startswith("ends "):
                open_.discard(source)
            elif source not in open_:
                open_.add(source)
                counts["LOCAL_YIELD"] += 1
    return counts


def count_events_csv(path) -> dict[str, int]:
    with open(path, encoding="utf-8", newline="") as f:
        rows = list(csv.reader(f))
    return count_events(tuple(r) for r in rows[1:] if len(r) == 5)


def main(argv=None) -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("kind", choices=("side_box", "events"))
    parser.add_argument("files", nargs="+")
    parser.add_argument("--nav2-params", default=None,
                        help="발자국을 읽을 nav2_params.yaml. 비면 설치된 pode_nav_config")
    args = parser.parse_args(argv)
    if args.kind == "events":
        for path in args.files:
            print(json.dumps({"file": path, **count_events_csv(path)}))
        return
    from fleet_gz_sim.drive_check import load_footprint
    footprint = load_footprint(args.nav2_params)
    if footprint is None:
        raise SystemExit("cannot read the footprint (give --nav2-params)")
    for path in args.files:
        summary = json.loads(Path(path).read_text(encoding="utf-8"))
        print(json.dumps({"file": path, **judge_side_box_run(summary, footprint)},
                         ensure_ascii=False))


if __name__ == "__main__":
    main()
