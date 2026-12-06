"""발자국 막힘 판정(block_footprint) Gazebo 칸의 판정 도구. ROS 없이 돈다.
칸 A(선 옆 상자): drive_check --raw JSON의 상자 옆 다리에서
  몸-상자 틈, 상자 때문에 기다림, 상자 때문에 실패를 본다.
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

# 몸-상자 틈이 이만큼 안이면 "상자 옆". pode_fsm 앞 판정은 앞 경로 block_lookahead_m(0.5 m)의 자세에
# 몸(앞 끝 0.04 m)을 놓아 보므로 0.54 m 안의 물체에 설 수 있다. 0.01 m를 더한다
NEAR_M = 0.55
# 상자를 "앞"으로 보는 경로 길이: pode_fsm block_lookahead_m(상자 중심의 경로 위 자리 - 로봇의 자리)
LOOKAHEAD_M = 0.5
# 섬: pode_fsm stopped_speed_mps · stopped_turn_rps와 같은 값, STAND_WINDOW_S 동안의 평균으로 본다
STAND_SPEED_MPS = 0.02
STAND_TURN_RPS = 0.1
STAND_WINDOW_S = 0.5
BLOCK_MIN_S = 1.0  # 막힌 구간: pode_fsm block_report_s(1 s 넘게 서면 앞을 본다)
WAIT_MIN_S = 5.0  # 상자 때문에 기다림: 섬 1 s + LOCAL_YIELD 기다림 2 s를 넉넉히 넘는 길이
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
    """drive_check --raw의 상자 기록 [[t, {이름: [x, y, yaw, sx, sy]}], ...](t는 표시의 시각).
    바뀐 시각과 같은 시각은 상자가 있는 쪽으로 본다(놓은 시각 · 치운 시각 모두, 보수적인 쪽)."""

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
        before = at_or_before = None
        for at, boxes in self.entries:
            if at > t:
                break
            if at < t:
                before = boxes
            at_or_before = boxes
        return any(b is not None and name in b for b in (before, at_or_before))


def _state_at(states, t: float) -> str | None:
    """[[t, 상태], ...]에서 t에 걸려 있던 상태(바뀐 시각이 t 이하인 마지막)."""
    now = None
    for at, state in states:
        if at > t:
            break
        now = state
    return now


def _standing(truth, i: int) -> bool:
    t = truth[i][0]
    start = t - STAND_WINDOW_S
    j = i
    while j > 0 and truth[j][0] > start:
        j -= 1
    if truth[j][0] > start:
        return False  # 창을 채울 표본이 없다
    # 창 안 이동 거리 · 회전의 합 / 창 길이(앞뒤로 움직여 제자리로 와도 선 것이 아니다).
    # 창 시작을 걸치는 구간은 창 안에 든 시간 비율만큼만 더한다
    moved = turn = 0.0
    for a, b in zip(truth[j:i], truth[j + 1:i + 1], strict=True):
        frac = (b[0] - max(a[0], start)) / (b[0] - a[0]) if b[0] > a[0] else 0.0
        moved += math.dist(a[1:3], b[1:3]) * frac
        turn += abs(math.remainder(b[3] - a[3], math.tau)) * frac
    return moved / STAND_WINDOW_S < STAND_SPEED_MPS and turn / STAND_WINDOW_S < STAND_TURN_RPS


def _along(path, point) -> float:
    """꺾은선 path 위에서 point에 가장 가까운 자리까지의 길이."""
    best, best_s, s = math.inf, 0.0, 0.0
    for a, b in zip(path, path[1:], strict=False):
        dx, dy = b[0] - a[0], b[1] - a[1]
        length = math.hypot(dx, dy)
        u = 0.0 if length == 0 else max(0.0, min(1.0, ((point[0] - a[0]) * dx
                                                       + (point[1] - a[1]) * dy) / length ** 2))
        d = math.hypot(point[0] - a[0] - u * dx, point[1] - a[1] - u * dy)
        if d < best:
            best, best_s = d, s + u * length
        s += length
    return best_s


def judge_leg(record: dict, footprint, box_name: str = BOX, near_m: float = NEAR_M) -> dict:
    """상자 옆 다리 하나. valid가 거짓이면 invalid에 까닭(그 판은 버리고 같은 쪽을 하나 더 돈다).
    waits: 상자가 놓여 있고 상자 옆이며 (상태 RECOVERING/BLOCKED 또는 섬)인 표본이 이어진 구간."""
    raw = record["raw"]
    out = {"result": record["result"], "valid": True, "invalid": [], "box_at_approach": None,
           "min_gap_present_m": None, "passed_while_present": None, "waits": [],
           "blocked": False, "box_wait": False, "box_failure": None}

    def bad(reason):
        out["valid"] = False
        out["invalid"].append(reason)

    wall = record.get("wall_s") or 0.0
    if not wall or (record.get("sim_s") or 0.0) / wall < MIN_RTF:
        bad(f"real time factor below {MIN_RTF}")
    boxes = _Timeline(raw.get("boxes") or [])
    box = boxes.first(box_name)
    truth = [tuple(p) for p in raw.get("truth") or []]
    path = raw.get("path")
    if box is None:
        bad("no box during the leg")
        return out
    if not path or len(path) < 2:
        bad("no path in the record")
        return out
    end_t = raw.get("end_t", truth[-1][0] if truth else 0.0)
    # 결과 뒤 표본(drive_check가 0.3 s 더 받는다)은 기다림 · 지남 판단에만 쓰지 않는다.
    # 틈 · 상자 옆 진입은 전체 표본으로 본다(결과 직후의 닿음도 센다)
    upto = sum(1 for p in truth if p[0] <= end_t)
    gaps = [body_box_gap(p[1:4], footprint, box) for p in truth]
    present = [boxes.present(box_name, p[0]) for p in truth]
    near = [g <= near_m for g in gaps]
    first = next((i for i, n in enumerate(near) if n), None)
    if first is None:
        bad("never near the box")
        return out
    out["box_at_approach"] = present[first]
    if not present[first]:
        bad("box gone before the robot came near")
    held = [g for g, on in zip(gaps, present, strict=True) if on]
    out["min_gap_present_m"] = round(min(held), 4) if held else None
    s_box = _along(path, (box["x"], box["y"]))
    out["passed_while_present"] = any(on and _along(path, p[1:3]) >= s_box
                                      for p, on in zip(truth[:upto], present[:upto], strict=True))
    states = sorted(((float(t), str(state)) for t, state, *_ in raw.get("states") or []),
                    key=lambda e: e[0])  # 같은 시각은 받은 순서를 지킨다
    wait = None
    for i, p in enumerate(truth[:upto]):
        state = _state_at(states, p[0])
        stopped = state in STOP_STATES or _standing(truth, i)
        ahead = 0.0 <= s_box - _along(path, p[1:3]) <= LOOKAHEAD_M  # 경로를 따라 앞 0.5 m 안
        if present[i] and near[i] and ahead and stopped:
            if wait is None:
                wait = {"t0": p[0], "t1": p[0], "xy0": [p[1], p[2]], "states": set()}
            wait["t1"] = p[0]
            if state in STOP_STATES:
                wait["states"].add(state)
        elif wait is not None:
            out["waits"].append(wait)
            wait = None
    if wait is not None:
        out["waits"].append(wait)
    for w in out["waits"]:
        w["s"] = round(w["t1"] - w["t0"], 3)
        w["states"] = sorted(w["states"])
    out["blocked"] = any(w["s"] >= BLOCK_MIN_S for w in out["waits"])
    out["box_wait"] = (any(w["s"] >= WAIT_MIN_S for w in out["waits"])
                       and not out["passed_while_present"])
    if record["result"] == "success":
        out["box_failure"] = False
        return out
    near_end = upto > 0 and near[upto - 1] and boxes.present(box_name, end_t)
    # 막힌 구간 뒤의 실패는 상자가 그 사이 치워졌어도 상자 때문인 실패로 센다
    out["box_failure"] = out["blocked"] or near_end
    if not out["box_failure"]:
        bad("failure away from the box with no blocked wait before it")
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
