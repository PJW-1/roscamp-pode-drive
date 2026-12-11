#!/usr/bin/env python3
"""Smac 2D 헤드리스 비교(12-10): tools/real_pode/plan_time.py(라티스 브랜치 2a79cfc2) 사본에 길 모양 기록을 더했다.

v7 HALL 노드 쌍마다 ComputePathToPose를 되풀이해 계획 시간 p50 · p95와 실패 수를 낸다.
호출마다 길 점을 --paths(JSON 줄)에 남긴다. 길 모양 값(장애물까지 최소 거리, 꺾임)은 summarize.py가 계산한다.

쌍은 관제 지도의 `nav:` 이음(Nav2 goal로 가는 HALL 다리)이다. 사슬 [a, b, c]는 a-b, b-c,
양쪽 방향으로 잰다. `leave_dock`은 한 방향만이다. 자세 방향은 노드 yaw_deg, 없으면 다리 방향.
계획 시간은 planner_server가 돌려준 planning_time(서버 쪽, 망 시간 빠짐)이다.
한 다리의 첫 두 호출이 같은 코드로 실패하면 그 다리는 멈추고 기록한다(계획기는 입력이 같으면 답도 같다).

  python3 plan_time.py --ns pode1 --repeat 20 --label navfn --out /tmp/navfn.csv
  (같은 도메인에서 /<ns>/compute_path_to_pose가 떠 있어야 한다)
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

REPO = Path(__file__).resolve().parents[4]
V7_MAP = REPO / "pc" / "fleet_core" / "fleet_core" / "data" / "fleet_map_v7.yaml"
FIELDS = ("label", "leg", "start", "goal", "i", "ok", "error_code", "error_msg",
          "plan_ms", "wall_ms", "length_m", "poses")


# ---- 다리 만들기와 통계(ROS 없이 시험한다) ----
def _yaw(node, fallback):
    deg = node.get("yaw_deg")
    return math.radians(deg) if deg is not None else fallback


def legs(fleet_map: dict) -> list[dict]:
    """nav: 이음을 (출발, 도착, 자세) 다리 목록으로 푼다."""
    nodes = fleet_map["nodes"]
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
                            "gx": gx, "gy": gy, "gyaw": _yaw(nodes[g], heading)})
    return out


def percentile(values: list[float], q: float) -> float:
    """선형 보간 백분위(q 0 ~ 100). 빈 목록이면 nan."""
    if not values:
        return float("nan")
    v = sorted(values)
    k = (len(v) - 1) * q / 100.0
    lo, hi = math.floor(k), math.ceil(k)
    return v[lo] + (v[hi] - v[lo]) * (k - lo)


def path_length(points: list[tuple[float, float]]) -> float:
    return sum(math.dist(p, q) for p, q in zip(points, points[1:]))


def summarize(rows: list[dict]) -> dict:
    """성공한 호출의 plan_ms p50 · p95, 실패 수, 길이 중앙값."""
    ok = [r for r in rows if r["ok"]]
    ms = [float(r["plan_ms"]) for r in ok]
    lengths = [float(r["length_m"]) for r in ok]
    return {"calls": len(rows), "fail": len(rows) - len(ok),
            "p50_ms": percentile(ms, 50), "p95_ms": percentile(ms, 95),
            "length_m": statistics.median(lengths) if lengths else float("nan")}


# ---- ROS 쪽: ComputePathToPose 부르기 ----
def _pose(msg_type, x, y, yaw):
    pose = msg_type()
    pose.header.frame_id = "map"
    pose.pose.position.x, pose.pose.position.y = float(x), float(y)
    pose.pose.orientation.z, pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    return pose


def stop_leg(leg_rows: list[dict], same: int = 2) -> bool:
    """첫 same번이 모두 같은 코드로 실패했으면 True(그 다리 반복을 멈춘다)."""
    if len(leg_rows) != same:
        return False
    codes = {(r["error_code"], r["error_msg"]) for r in leg_rows}
    return all(not r["ok"] for r in leg_rows) and len(codes) == 1


def measure(ns: str, planner_id: str, repeat: int, timeout_s: float, label: str,
            only: list[str], paths_out=None) -> list[dict]:
    import rclpy
    from geometry_msgs.msg import PoseStamped
    from nav2_msgs.action import ComputePathToPose
    from rclpy.action import ActionClient

    rclpy.init()
    node = rclpy.create_node("plan_time")
    client = ActionClient(node, ComputePathToPose, f"/{ns}/compute_path_to_pose")
    if not client.wait_for_server(timeout_sec=30.0):
        node.get_logger().error(f"/{ns}/compute_path_to_pose not up")
        rclpy.shutdown()
        sys.exit(2)
    fleet_map = yaml.safe_load(V7_MAP.read_text(encoding="utf-8"))
    rows = []
    for leg in legs(fleet_map):
        if only and leg["leg"] not in only:
            continue
        leg_rows = []
        for i in range(repeat):
            if stop_leg(leg_rows):
                break
            goal = ComputePathToPose.Goal()
            goal.start = _pose(PoseStamped, leg["sx"], leg["sy"], leg["syaw"])
            goal.goal = _pose(PoseStamped, leg["gx"], leg["gy"], leg["gyaw"])
            goal.planner_id, goal.use_start = planner_id, True
            t0 = time.monotonic()
            row = {"label": label, "leg": leg["leg"], "start": leg["start"], "goal": leg["goal"],
                   "i": i, "ok": False, "error_code": -1, "error_msg": "", "plan_ms": "",
                   "wall_ms": "", "length_m": "", "poses": 0}
            sent = client.send_goal_async(goal)
            rclpy.spin_until_future_complete(node, sent, timeout_sec=timeout_s)
            if not sent.done():
                # 수락 여부를 모르면 서버에 계산이 남았을 수 있어 뒤 호출이 섞인다: 여기서 그친다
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
                # 시간을 넘긴 계획은 취소하고, 끝난 것을 본 뒤에만 다음 호출로 간다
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
            answer = done.result()
            res = answer.result
            pts = [(p.pose.position.x, p.pose.position.y) for p in res.path.poses]
            row.update(error_code=res.error_code, error_msg=getattr(res, "error_msg", ""),
                       plan_ms=round(res.planning_time.sec * 1000.0
                                     + res.planning_time.nanosec / 1e6, 3),
                       length_m=round(path_length(pts), 4), poses=len(pts))
            row["ok"] = res.error_code == 0 and len(pts) > 1
            if paths_out is not None:
                paths_out.write(json.dumps({"leg": leg["leg"], "i": i, "ok": row["ok"],
                                            "points": [[round(x, 4), round(y, 4)] for x, y in pts]}) + "\n")
            rows.append(row)
            leg_rows.append(row)
    return _close(node, rows)


def _close(node, rows: list[dict], stuck: bool = False) -> list[dict]:
    import rclpy
    if stuck:
        node.get_logger().error("a call did not finish: measurement stopped, later calls not run")
    node.destroy_node()
    rclpy.shutdown()
    return rows


def report(rows: list[dict]) -> str:
    lines = ["| 다리 | 호출 | 실패 | p50 ms | p95 ms | 길이 m |", "|---|---|---|---|---|---|"]
    for leg in dict.fromkeys(r["leg"] for r in rows):
        s = summarize([r for r in rows if r["leg"] == leg])
        lines.append(f"| {leg} | {s['calls']} | {s['fail']} | {s['p50_ms']:.1f} | "
                     f"{s['p95_ms']:.1f} | {s['length_m']:.3f} |")
    s = summarize(rows)
    lines.append(f"| 전체 | {s['calls']} | {s['fail']} | {s['p50_ms']:.1f} | {s['p95_ms']:.1f} | - |")
    return "\n".join(lines)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--ns", default="pode1", help="planner_server namespace")
    ap.add_argument("--planner-id", default="GridBased")
    ap.add_argument("--repeat", type=int, default=20)
    ap.add_argument("--timeout", type=float, default=15.0, help="호출 하나의 기다림 s")
    ap.add_argument("--label", default="", help="CSV label 칸(예: navfn, lattice_pad0)")
    ap.add_argument("--only", default="", help="쉼표 목록의 다리만(예: E-1->E-2)")
    ap.add_argument("--out", required=True, help="호출마다 한 줄 CSV")
    ap.add_argument("--paths", required=True, help="호출마다 길 점 한 줄(JSON 줄)")
    args = ap.parse_args(argv)
    if args.repeat < 1:
        ap.error("--repeat must be >= 1")
    only = [x for x in args.only.split(",") if x]
    with open(args.paths, "w", encoding="utf-8") as paths_out:
        rows = measure(args.ns, args.planner_id, args.repeat, args.timeout, args.label, only, paths_out)
    with open(args.out, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=FIELDS)
        w.writeheader()
        w.writerows(rows)
    print(report(rows))
    if any(str(r["error_msg"]).endswith("(stopped)") for r in rows):
        sys.exit(3)


if __name__ == "__main__":
    main()
