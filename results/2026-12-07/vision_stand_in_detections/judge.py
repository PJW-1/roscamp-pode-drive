#!/usr/bin/env python3
"""비전 대역 판단 결과(vision/detections) → pode_fsm obstacle_kind Gazebo 판의 판정.

  judge.py judge --bag RAW/bag --case object|person|off|stop [--kill-t RAW/kill_t.txt] [--out RAW/verdict.json]
  judge.py wait --robot pode1 --until idle|blocked --count N --timeout S
기준은 criteria.md. 판정 함수(judge)는 ROS 없이 기록(dict)만 받는다. 녹화 읽기와 wait만 ROS를 쓴다.
끝 줄: "VERDICT <칸> PASS|FAIL|INVALID ...". 종료 코드 0 통과, 1 불합격, 3 무효(RTF 미달), 2 사용 오류.
"""
from __future__ import annotations

import argparse
import json
import math
import sys
import time

# ---- 기준(criteria.md와 같은 값) ----
RTF_MIN = 0.9
MIN_BLOCKED = 25  # BLOCKED(막은 점 있음) RobotState 개수 하한: 5 Hz로 5 s
MIN_AFTER = 10  # 4번: 대역 종료 뒤 BLOCKED 개수 하한
KIND_RATIO = 0.95  # 1 · 2 · 4번(종료 전): 기대 종류 비율 하한
STALE_S = 0.5  # pode_fsm vision_stale_s
STATE_PERIOD_S = 0.2  # pode_fsm state_rate_hz 5
SLACK_S = 0.1  # 녹화 수신 · kill 명령 지연 여유
LATE_DETECTION_S = 0.1  # 종료 뒤 이만큼 안의 detection은 날아오던 것으로 본다
DETECTION_HZ_MIN = 8.0  # 10 Hz × RTF 0.9 = 9에서 여유 1
DETECTION_MAX_GAP_S = 0.3  # 이웃한 detection 사이 최대 간격(주기 0.1 s의 세 배, stale 0.5 s보다 짧게)
CONTACT_M = 0.005  # 몸과 장애물 면 사이 거리 하한(nav_bench collision_m과 같음)
EXPECT = {"object": "object", "person": "person", "off": "unknown", "stop": "object"}
DETECTING = ("object", "person", "stop")
# 몸 발자국(base_footprint, pode_peer_obstacles.body.FOOTPRINT = nav2 local costmap footprint)
FOOTPRINT = ((0.040, 0.021), (0.036, 0.031), (0.029, 0.056), (-0.029, 0.056), (-0.049, 0.049),
             (-0.071, 0.042), (-0.076, 0.037), (-0.076, -0.037), (-0.071, -0.042),
             (-0.049, -0.049), (-0.029, -0.056), (0.029, -0.056), (0.036, -0.031),
             (0.040, -0.021))


# ---- 기하: 몸 다각형과 상자 · 원기둥 사이 거리 ----
def _world(points, x, y, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return [(x + c * px - s * py, y + s * px + c * py) for px, py in points]


def _seg_dist(p, a, b) -> float:
    ax, ay = b[0] - a[0], b[1] - a[1]
    n = ax * ax + ay * ay
    t = 0.0 if n == 0 else max(0.0, min(1.0, ((p[0] - a[0]) * ax + (p[1] - a[1]) * ay) / n))
    return math.dist(p, (a[0] + t * ax, a[1] + t * ay))


def _edges(poly):
    return list(zip(poly, poly[1:] + poly[:1], strict=True))


def _inside(p, poly) -> bool:
    inside = False
    for a, b in _edges(poly):
        if (a[1] > p[1]) != (b[1] > p[1]) and p[0] < a[0] + (p[1] - a[1]) * (b[0] - a[0]) / (b[1] - a[1]):
            inside = not inside
    return inside


def _cross(o, a, b) -> float:
    return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])


def poly_gap(p1, p2) -> float:
    if any(_inside(p, p2) for p in p1) or any(_inside(p, p1) for p in p2):
        return 0.0
    for a, b in _edges(p1):
        for c, d in _edges(p2):
            if _cross(a, b, c) * _cross(a, b, d) < 0 and _cross(c, d, a) * _cross(c, d, b) < 0:
                return 0.0
    return min(min(_seg_dist(p, a, b) for a, b in _edges(p2) for p in p1),
               min(_seg_dist(p, a, b) for a, b in _edges(p1) for p in p2))


def shape_gap(body, shape) -> float:
    if shape["type"] == "cylinder":
        centre = (shape["x"], shape["y"])
        if _inside(centre, body):
            return 0.0
        return max(0.0, min(_seg_dist(centre, a, b) for a, b in _edges(body)) - shape["r"])
    hx, hy = shape["sx"] / 2.0, shape["sy"] / 2.0
    box = _world([(-hx, -hy), (hx, -hy), (hx, hy), (-hx, hy)], shape["x"], shape["y"], shape["yaw"])
    return poly_gap(body, box)


def min_gap(truth, shapes) -> float | None:
    if not truth or not shapes:
        return None
    gaps = [shape_gap(_world(FOOTPRINT, p["x"], p["y"], p["yaw"]), s)
            for s in shapes for p in truth if p["t"] >= s.get("since", -math.inf)]
    return min(gaps) if gaps else None


# ---- 판정 ----
def _seen_blocked(states):
    return [s for s in states if s["state"] == "BLOCKED" and s["seen"]]


def rtf_of(states) -> float | None:
    stamped = [s for s in states if s.get("stamp") is not None]
    if len(stamped) < 2 or stamped[-1]["t"] <= stamped[0]["t"]:
        return None
    return (stamped[-1]["stamp"] - stamped[0]["stamp"]) / (stamped[-1]["t"] - stamped[0]["t"])


def _rate(times) -> float:
    if len(times) < 2 or times[-1] <= times[0]:
        return 0.0
    return (len(times) - 1) / (times[-1] - times[0])


def _check(out, name, value, bar, ok):
    out.append({"name": name, "value": value, "bar": bar, "ok": bool(ok)})


def judge(rec: dict, case: str) -> dict:
    """rec: states [{t, stamp, state, kind, seen}], detections [{t, kinds}], truth [{t, x, y, yaw}],
    shapes [{type: box, x, y, yaw, sx, sy} | {type: cylinder, x, y, r}], kill_t (4번만). t는 수신 벽시계 초."""
    if case not in EXPECT:
        raise ValueError(f"case must be one of {sorted(EXPECT)}, got {case!r}")
    expect = EXPECT[case]
    checks: list = []
    rtf = rtf_of(rec["states"])
    kill_t = rec.get("kill_t")
    if case == "stop" and kill_t is None:
        raise ValueError("case stop needs kill_t")
    states = rec["states"]
    before = [s for s in states if kill_t is None or s["t"] <= kill_t]
    blocked = _seen_blocked(before)
    kinds = [s["kind"] for s in blocked]
    _check(checks, "rtf", None if rtf is None else round(rtf, 3), f">= {RTF_MIN}",
           rtf is not None and rtf >= RTF_MIN)
    _check(checks, "blocked_with_point" + ("_before_stop" if kill_t else ""), len(blocked),
           f">= {MIN_BLOCKED}", len(blocked) >= MIN_BLOCKED)
    ratio = kinds.count(expect) / len(kinds) if kinds else 0.0
    bar = 1.0 if case == "off" else KIND_RATIO
    _check(checks, f"ratio_{expect}", round(ratio, 3), f">= {bar}", kinds and ratio >= bar)
    wrong = [k for k in kinds if k not in (expect, "unknown")]
    _check(checks, "wrong_kind", len(wrong), "== 0", not wrong)
    gap = min_gap(rec["truth"], rec["shapes"])
    _check(checks, "contact_gap_m", None if gap is None else round(gap, 4), f">= {CONTACT_M}",
           gap is not None and gap >= CONTACT_M)
    det_times = [d["t"] for d in rec["detections"]]
    if case in DETECTING:
        live = [t for t in det_times if kill_t is None or t <= kill_t]
        hz = _rate(live)
        _check(checks, "detection_hz", round(hz, 2), f">= {DETECTION_HZ_MIN}", hz >= DETECTION_HZ_MIN)
        # 첫 detection부터 BLOCKED(막은 점 있음) 끝(4번은 종료 시각)까지, 그 구간 양 끝 끊김도 센다
        gap = math.inf
        if blocked:
            w0, w1 = blocked[0]["t"], kill_t if kill_t is not None else blocked[-1]["t"]
            edges = sorted([*(t for t in live if t <= w1), w0, w1])
            gap = max(b - a for a, b in zip(edges, edges[1:], strict=False))
        _check(checks, "detection_max_gap_s", round(gap, 3), f"<= {DETECTION_MAX_GAP_S}",
               gap <= DETECTION_MAX_GAP_S)
    else:
        _check(checks, "detection_messages", len(det_times), "== 0", not det_times)
    if case == "stop":
        after = _seen_blocked([s for s in states if s["t"] > kill_t])
        _check(checks, "blocked_with_point_after_stop", len(after), f">= {MIN_AFTER}",
               len(after) >= MIN_AFTER)
        first = next((s for s in after if s["kind"] == "unknown"), None)
        # 상태 타이머는 steady clock. stale는 어느 시계인지 몰라 벽시계 · 시뮬 시계 중 긴 쪽
        limit = (None if rtf is None or rtf <= 0
                 else STALE_S / min(rtf, 1.0) + STATE_PERIOD_S + SLACK_S)
        delay = None if first is None else first["t"] - kill_t
        _check(checks, "unknown_delay_s", None if delay is None else round(delay, 3),
               None if limit is None else f"<= {limit:.3f}",
               delay is not None and limit is not None and delay <= limit)
        rest = [s for s in after if first is not None and s["t"] >= first["t"]]
        back = [s["kind"] for s in rest if s["kind"] != "unknown"]
        _check(checks, "not_unknown_after_first_unknown", len(back), "== 0",
               first is not None and not back)
        late = [t for t in det_times if t > kill_t + LATE_DETECTION_S]
        _check(checks, "detections_after_stop", len(late), "== 0", not late)
    if rtf is None or rtf < RTF_MIN:
        verdict = "INVALID"
    else:
        verdict = "PASS" if all(c["ok"] for c in checks) else "FAIL"
    return {"case": case, "verdict": verdict, "checks": checks}


def summary_line(result: dict) -> str:
    failed = [c["name"] for c in result["checks"] if not c["ok"]]
    values = " ".join(f"{c['name']}={c['value']}" for c in result["checks"])
    return (f"VERDICT {result['case']} {result['verdict']} {values}"
            + (f" failed={','.join(failed)}" if failed else ""))


# ---- 녹화 읽기(ROS) ----
def _yaw(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def _apply_markers(store: dict, msg, t: float) -> None:
    from visualization_msgs.msg import Marker
    for m in msg.markers:
        if m.action == Marker.DELETEALL:
            continue  # 접촉 검사는 한 번이라도 놓인 것을 모두 본다
        if m.action != Marker.ADD or m.type not in (Marker.CUBE, Marker.CYLINDER):
            continue
        p = m.pose.position
        if m.type == Marker.CUBE:
            shape = {"type": "box", "x": p.x, "y": p.y, "yaw": _yaw(m.pose.orientation),
                     "sx": m.scale.x, "sy": m.scale.y}
        else:
            shape = {"type": "cylinder", "x": p.x, "y": p.y, "r": m.scale.x / 2.0}
        # 자리 · 모양마다 처음 받은 시각부터의 자세만 접촉으로 본다(옮겨진 앞 자리도 남김)
        key = (m.ns, m.id, *(round(v, 4) for k, v in sorted(shape.items()) if k != "type"))
        store.setdefault(key, {**shape, "since": t})


def load_bag(path: str, robot: str = "pode1") -> dict:
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=path, storage_id=""),
                rosbag2_py.ConverterOptions("cdr", "cdr"))
    types = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types()}
    rec = {"states": [], "detections": [], "truth": [], "shapes": [], "kill_t": None}
    shapes: dict = {}
    while reader.has_next():
        topic, data, t_ns = reader.read_next()
        msg = deserialize_message(data, types[topic])
        t = t_ns * 1e-9
        if topic == f"/{robot}/state":
            stamp = msg.stamp.sec + msg.stamp.nanosec * 1e-9
            rec["states"].append({"t": t, "stamp": stamp if stamp > 0 else None,
                                  "state": msg.state, "kind": msg.obstacle_kind,
                                  "seen": math.isfinite(msg.obstacle_x)})
        elif topic == f"/{robot}/vision/detections":
            rec["detections"].append({"t": t, "kinds": [d.results[0].hypothesis.class_id
                                                        for d in msg.detections if d.results]})
        elif topic == f"/{robot}/sim/truth":
            p = msg.pose.pose
            rec["truth"].append({"t": t, "x": p.position.x, "y": p.position.y,
                                 "yaw": _yaw(p.orientation)})
        elif topic in ("/sim/obstacle_markers", "/sim/person_markers"):
            _apply_markers(shapes, msg, t)
    rec["shapes"] = list(shapes.values())
    return rec


# ---- 기다리기(ROS): run_gz.sh가 IDLE · BLOCKED를 기다린다 ----
def wait(robot: str, until: str, count: int, timeout_s: float) -> int:
    import rclpy
    from fleet_interfaces.msg import RobotState
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    rclpy.init()
    node = rclpy.create_node("vision_judge_wait")
    run = {"n": 0}

    def on_state(msg):
        hit = (msg.state == "IDLE" if until == "idle"
               else msg.state == "BLOCKED" and math.isfinite(msg.obstacle_x))
        run["n"] = run["n"] + 1 if hit else 0

    node.create_subscription(RobotState, f"/{robot}/state", on_state,
                             QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT))
    end = time.monotonic() + timeout_s
    try:
        while time.monotonic() < end and run["n"] < count:
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    ok = run["n"] >= count
    print(f"wait {until} x{count}: {'ok' if ok else 'timeout'}", flush=True)
    return 0 if ok else 1


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    j = sub.add_parser("judge")
    j.add_argument("--bag", required=True)
    j.add_argument("--case", required=True, choices=sorted(EXPECT))
    j.add_argument("--robot", default="pode1")
    j.add_argument("--kill-t", default=None, help="대역을 끝낸 벽시계 초가 든 파일(4번)")
    j.add_argument("--out", default=None)
    w = sub.add_parser("wait")
    w.add_argument("--robot", default="pode1")
    w.add_argument("--until", required=True, choices=("idle", "blocked"))
    w.add_argument("--count", type=int, default=1)
    w.add_argument("--timeout", type=float, default=300.0)
    args = ap.parse_args(argv)
    if args.cmd == "wait":
        return wait(args.robot, args.until, args.count, args.timeout)
    rec = load_bag(args.bag, args.robot)
    if args.kill_t:
        with open(args.kill_t, encoding="utf-8") as f:
            rec["kill_t"] = float(f.read().strip())
    result = judge(rec, args.case)
    if args.out:
        with open(args.out, "w", encoding="utf-8") as f:
            json.dump(result, f, ensure_ascii=False, indent=1)
    print(summary_line(result), flush=True)
    return {"PASS": 0, "FAIL": 1, "INVALID": 3}[result["verdict"]]


if __name__ == "__main__":
    sys.exit(main())
