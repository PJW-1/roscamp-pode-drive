#!/usr/bin/env python3
"""D2 헤드리스 길 재기: 떠 있는 planner_server에 다리마다 ComputePathToPose를 되풀이한다.

results/2026-12-11/narrow_gap_costmap/headless/plan_compare.py를 옮겨 셋을 바꿨다.
- 노드: 관제 지도를 fleet_core FleetMap으로 읽어 dock_markers가 만드는 도크 노드(W 등)를 더한다.
- goal 방향: --heading g0(원래) | g2(E-1 · E-2 · E-3만 원래, 그 밖은 출발 → 도착 방향). README 1.1.
- 길 기록: 자세마다 (x, y, yaw)와 보낸 goal 방향, 원래 goal 방향.
--scene map이면 nav: 다리 전부, cart_side · cart_aisle이면 E-3->Q2만(지도는 launch가 정한다).

  python3 plan_lattice.py --heading g2 --scene map --repeat 3 --label L1 --out X.csv --paths X.jsonl
"""
import argparse
import csv
import json
import math
import statistics
import sys
import time
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
V7_MAP = REPO / "pc" / "fleet_core" / "fleet_core" / "data" / "fleet_map_v7.yaml"
sys.path.insert(0, str(REPO / "pc" / "fleet_core"))
FIELDS = ("label", "scene", "leg", "start", "goal", "i", "ok", "error_code", "error_msg",
          "plan_ms", "wall_ms", "length_m", "poses", "goal_yaw_sent_deg", "goal_yaw_deg")
KEEP_HEADING = ("E-1", "E-2", "E-3")  # G2에서 원래 방향으로 계획하는 goal
CART_LEG = "E-3->Q2"
SCENES = ("map", "cart_side", "cart_aisle")


def nodes_of(text: str) -> dict:
    """노드 이름 -> {x, y, yaw_deg|None}. 도크 노드도 든다."""
    from fleet_core.fleet_map.fleet_map import fleet_map_from_text
    fm = fleet_map_from_text(text)
    return {n: {"x": v.x, "y": v.y, "yaw_deg": None if v.yaw is None else math.degrees(v.yaw)}
            for n, v in fm.nodes.items()}


def _yaw(node, fallback):
    deg = node.get("yaw_deg")
    return math.radians(deg) if deg is not None else fallback


def legs(fleet_map: dict, nodes: dict) -> list[dict]:
    """nav: 이음을 (출발, 도착, 자세) 다리 목록으로 푼다(plan_compare.legs()와 같은 규칙)."""
    out = []
    for link in fleet_map.get("nav", []):
        names = link["nodes"]
        for a, b in zip(names, names[1:]):
            pairs = [(a, b)] if link.get("leave_dock") else [(a, b), (b, a)]
            for s, g in pairs:
                sx, sy, gx, gy = nodes[s]["x"], nodes[s]["y"], nodes[g]["x"], nodes[g]["y"]
                heading = math.atan2(gy - sy, gx - sx)
                out.append({"leg": f"{s}->{g}", "start": s, "goal": g,
                            "sx": sx, "sy": sy, "syaw": _yaw(nodes[s], heading),
                            "gx": gx, "gy": gy, "gyaw": _yaw(nodes[g], heading),
                            "bearing": heading})
    return out


def sent_yaw(leg: dict, heading: str) -> float:
    if heading == "g0" or leg["goal"] in KEEP_HEADING:
        return leg["gyaw"]
    if heading == "g2":
        return leg["bearing"]
    raise ValueError(heading)


def scene_legs(scene: str) -> list[dict]:
    text = V7_MAP.read_text(encoding="utf-8")
    all_legs = legs(yaml.safe_load(text), nodes_of(text))
    if scene == "map":
        return all_legs
    return [leg for leg in all_legs if leg["leg"] == CART_LEG]


def percentile(values: list[float], q: float) -> float:
    if not values:
        return float("nan")
    v = sorted(values)
    k = (len(v) - 1) * q / 100.0
    lo, hi = math.floor(k), math.ceil(k)
    return v[lo] + (v[hi] - v[lo]) * (k - lo)


def path_length(points) -> float:
    return sum(math.dist(p[:2], q[:2]) for p, q in zip(points, points[1:]))


def stop_leg(leg_rows: list[dict], same: int = 2) -> bool:
    if len(leg_rows) != same:
        return False
    codes = {(r["error_code"], r["error_msg"]) for r in leg_rows}
    return all(not r["ok"] for r in leg_rows) and len(codes) == 1


def _pose(msg_type, x, y, yaw):
    pose = msg_type()
    pose.header.frame_id = "map"
    pose.pose.position.x, pose.pose.position.y = float(x), float(y)
    pose.pose.orientation.z, pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    return pose


def _yaw_of(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def measure(ns, heading, scene, repeat, timeout_s, label, paths_out) -> list[dict]:
    import rclpy
    from geometry_msgs.msg import PoseStamped
    from nav2_msgs.action import ComputePathToPose
    from rclpy.action import ActionClient

    rclpy.init()
    node = rclpy.create_node("plan_lattice")
    client = ActionClient(node, ComputePathToPose, f"/{ns}/compute_path_to_pose")
    if not client.wait_for_server(timeout_sec=30.0):
        node.get_logger().error(f"/{ns}/compute_path_to_pose not up")
        rclpy.shutdown()
        sys.exit(2)
    rows = []
    for leg in scene_legs(scene):
        gyaw_sent = sent_yaw(leg, heading)
        leg_rows = []
        for i in range(repeat):
            if stop_leg(leg_rows):
                break
            goal = ComputePathToPose.Goal()
            goal.start = _pose(PoseStamped, leg["sx"], leg["sy"], leg["syaw"])
            goal.goal = _pose(PoseStamped, leg["gx"], leg["gy"], gyaw_sent)
            goal.planner_id, goal.use_start = "GridBased", True
            t0 = time.monotonic()
            row = {"label": label, "scene": scene, "leg": leg["leg"], "start": leg["start"],
                   "goal": leg["goal"], "i": i, "ok": False, "error_code": -1, "error_msg": "",
                   "plan_ms": "", "wall_ms": "", "length_m": "", "poses": 0,
                   "goal_yaw_sent_deg": round(math.degrees(gyaw_sent), 3),
                   "goal_yaw_deg": round(math.degrees(leg["gyaw"]), 3)}
            sent = client.send_goal_async(goal)
            rclpy.spin_until_future_complete(node, sent, timeout_sec=timeout_s)
            if not sent.done():
                row["error_msg"] = "send timeout (stopped)"
                rows.append(row)
                return _close(node, rows, stuck=True)
            handle = sent.result()
            if not handle.accepted:
                row["error_msg"] = "not accepted"
                rows.append(row)
                leg_rows.append(row)
                continue
            done = handle.get_result_async()
            rclpy.spin_until_future_complete(node, done, timeout_sec=timeout_s)
            row["wall_ms"] = round((time.monotonic() - t0) * 1000.0, 2)
            if not done.done():
                cancel = handle.cancel_goal_async()
                rclpy.spin_until_future_complete(node, cancel, timeout_sec=timeout_s)
                rclpy.spin_until_future_complete(node, done, timeout_sec=timeout_s)
                if not done.done():
                    row["error_msg"] = "result timeout, cancel not confirmed (stopped)"
                    rows.append(row)
                    return _close(node, rows, stuck=True)
                row["error_msg"] = "result timeout (canceled)"
                rows.append(row)
                leg_rows.append(row)
                continue
            res = done.result().result
            poses = [(p.pose.position.x, p.pose.position.y, _yaw_of(p.pose.orientation))
                     for p in res.path.poses]
            row.update(error_code=res.error_code, error_msg=getattr(res, "error_msg", ""),
                       plan_ms=round(res.planning_time.sec * 1000.0 + res.planning_time.nanosec / 1e6, 3),
                       length_m=round(path_length(poses), 4), poses=len(poses))
            row["ok"] = res.error_code == 0 and len(poses) > 1
            paths_out.write(json.dumps({
                "label": label, "scene": scene, "leg": leg["leg"], "i": i, "ok": row["ok"],
                "start": [leg["sx"], leg["sy"], leg["syaw"]],
                "goal": [leg["gx"], leg["gy"], leg["gyaw"]], "goal_yaw_sent": gyaw_sent,
                "poses": [[round(x, 4), round(y, 4), round(t, 4)] for x, y, t in poses]}) + "\n")
            rows.append(row)
            leg_rows.append(row)
    return _close(node, rows)


def _close(node, rows, stuck=False):
    import rclpy
    if stuck:
        node.get_logger().error("a call did not finish: measurement stopped, later calls not run")
    node.destroy_node()
    rclpy.shutdown()
    return rows


def report(rows: list[dict]) -> str:
    lines = ["| 다리 | 호출 | 실패 | p50 ms | p95 ms | 길이 m |", "|---|---|---|---|---|---|"]
    for leg in dict.fromkeys(r["leg"] for r in rows):
        rr = [r for r in rows if r["leg"] == leg]
        ok = [r for r in rr if r["ok"]]
        ms = [float(r["plan_ms"]) for r in ok]
        ln = statistics.median([float(r["length_m"]) for r in ok]) if ok else float("nan")
        lines.append(f"| {leg} | {len(rr)} | {len(rr) - len(ok)} | {percentile(ms, 50):.1f} | "
                     f"{percentile(ms, 95):.1f} | {ln:.3f} |")
    return "\n".join(lines)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--ns", default="pode1")
    ap.add_argument("--heading", choices=("g0", "g2"), required=True)
    ap.add_argument("--scene", choices=SCENES, required=True)
    ap.add_argument("--repeat", type=int, default=3)
    ap.add_argument("--timeout", type=float, default=15.0)
    ap.add_argument("--label", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--paths", required=True)
    args = ap.parse_args(argv)
    with open(args.paths, "w", encoding="utf-8") as paths_out:
        rows = measure(args.ns, args.heading, args.scene, args.repeat, args.timeout, args.label,
                       paths_out)
    with open(args.out, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=FIELDS)
        w.writeheader()
        w.writerows(rows)
    print(report(rows))
    if any(str(r["error_msg"]).endswith("(stopped)") for r in rows):
        sys.exit(3)


if __name__ == "__main__":
    main()
