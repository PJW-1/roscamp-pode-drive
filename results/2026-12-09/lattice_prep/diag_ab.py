#!/usr/bin/env python3
"""진단(기준 밖): 한 판 안에서 rotation_penalty 5.0과 0.5를 다리마다 바꿔 가며 재서 같은 부하 아래 계획 시간을 비교한다.

Lattice 계획기 하나의 값을 실행 중에 바꾼다(한 프로세스에 Lattice를 둘 올리면 값이 섞인다).
다리마다 앞에 재는 값을 뒤집어 부하가 천천히 바뀌는 영향을 나눈다.

  python3 diag_ab.py OUT.csv [--repeat 5]   (diag_detour.py params로 띄운 판이 떠 있을 때)
"""
import argparse
import csv
import math
import sys
from pathlib import Path

import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "tools" / "real_pode"))
import plan_time as pt  # noqa: E402

VALUES = (5.0, 0.5)


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("out")
    ap.add_argument("--repeat", type=int, default=5)
    a = ap.parse_args()
    import rclpy
    from geometry_msgs.msg import PoseStamped
    from nav2_msgs.action import ComputePathToPose
    from rclpy.action import ActionClient

    from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
    from rcl_interfaces.srv import SetParameters

    rclpy.init()
    node = rclpy.create_node("diag_ab")
    setp = node.create_client(SetParameters, "/pode1/planner_server/set_parameters")
    setp.wait_for_service(timeout_sec=10)

    def set_rot(v):
        p = Parameter(name="GridBased.rotation_penalty",
                      value=ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=v))
        f = setp.call_async(SetParameters.Request(parameters=[p]))
        rclpy.spin_until_future_complete(node, f, timeout_sec=120)
        assert f.done() and f.result().results[0].successful, v
    client = ActionClient(node, ComputePathToPose, "/pode1/compute_path_to_pose")
    client.wait_for_server(timeout_sec=20)

    rows = []
    for n, leg in enumerate(pt.legs(yaml.safe_load(pt.V7_MAP.read_text(encoding="utf-8")))):
        for v in (VALUES if n % 2 == 0 else VALUES[::-1]):
            set_rot(v)
            for i in range(a.repeat):
                g = ComputePathToPose.Goal()
                g.start = pt._pose(PoseStamped, leg["sx"], leg["sy"], leg["syaw"])
                g.goal = pt._pose(PoseStamped, leg["gx"], leg["gy"], leg["gyaw"])
                g.planner_id, g.use_start = "GridBased", True
                f = client.send_goal_async(g)
                rclpy.spin_until_future_complete(node, f, timeout_sec=60)
                r = f.result().get_result_async()
                rclpy.spin_until_future_complete(node, r, timeout_sec=60)
                res = r.result().result
                pts = [(p.pose.position.x, p.pose.position.y) for p in res.path.poses]
                rows.append({"leg": leg["leg"], "rotation_penalty": v, "i": i, "ok": res.error_code == 0,
                             "plan_ms": res.planning_time.sec * 1e3 + res.planning_time.nanosec / 1e6,
                             "length_m": pt.path_length(pts)})
    set_rot(0.5)
    with open(a.out, "w", newline="", encoding="utf-8") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    for v in VALUES:
        sel = [r for r in rows if r["rotation_penalty"] == v]
        s = pt.summarize(sel)
        legs = list(dict.fromkeys(r["leg"] for r in sel))
        total = sum(pt.summarize([r for r in sel if r["leg"] == leg])["length_m"] for leg in legs)
        print(f"rotation_penalty {v}: calls {s['calls']} fail {s['fail']} p50 {s['p50_ms']:.1f} "
              f"p95 {s['p95_ms']:.1f} max {max(r['plan_ms'] for r in sel):.1f} ms, length sum {total:.3f} m")
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
