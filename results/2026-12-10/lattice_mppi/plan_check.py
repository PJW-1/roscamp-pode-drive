#!/usr/bin/env python3
"""MPPI A3f + 라티스 판 전 확인: 첫 계획이 라티스 4차와 같은지 헤드리스로 본다(사용자 12-10 저녁).

계획기 설정은 4차 B(`lattice_r005_noae_pad001`)와 같다. 이 작업 트리 코드(bench_params)로 헤드리스 계획기 판을 띄워
두 다리의 첫 계획을 하나씩 받는다. controller는 계획에 끼지 않으므로 헤드리스로 본다.
- me_q2(M_E -> Q2, 지도 그대로): S자인지 본다. 4차 Gazebo 첫 계획 다섯은 모두 출발보다 동쪽으로 나갔다가
  도착보다 서쪽으로 돌아 들어왔다(동쪽 끝 x 1.684 ~ 1.698, 서쪽 끝 x 1.585 ~ 1.593).
  S자 = 가장 동쪽 점이 출발 x + 0.02 m 이상, 가장 서쪽 점이 도착 x - 0.04 m 이하, 동쪽 끝이 서쪽 끝보다 앞.
- e3q2_cart_side(E-3 -> Q2, 옆면 카트를 칠한 지도): 4차 판 전 확인과 같은 규칙(beside)으로 카트 남쪽을 지나는지 본다.
둘 다 맞으면 통과다. 4차 첫 계획과의 거리(하우스도르프, m)는 기록만 한다.
  python3 plan_check.py make OUT           # 지도 사본과 OUT/<장면>.params.yaml
  python3 plan_check.py call OUT SCENE     # 떠 있는 planner_server에 한 번 묻고 OUT/<장면>.path.json
  python3 plan_check.py judge OUT          # 장면마다 판단을 찍고, 하나라도 어긋나면 끝 코드 1
"""
import importlib.util
import json
import math
import sys
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
GZ4 = HERE.parent / "lattice_gz4"


def _load(name: str, path: Path):
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


gz4pc = _load("gz4_plan_check", GZ4 / "plan_check.py")  # 카트 칠하기 · beside 규칙(4차와 같음)
bench_params = gz4pc.bench_params
plan_time = gz4pc.plan_time

VAR = "lattice_r005_noae_pad001"  # 4차 B와 같은 계획기
LEGS = {"me_q2": "M_E->Q2", "e3q2_cart_side": "E-3->Q2"}
EAST_M, WEST_M = 0.02, 0.04
# 4차 첫 계획(기록 비교용): me_q2는 Gazebo 다섯 판 첫 계획, e3q2_cart_side는 4차 판 전 확인 계획
REF4_ME_Q2 = GZ4 / "runs" / "me_q2__lattice_r005_noae_pad001" / "legs"
REF4_E3Q2 = GZ4 / "runs" / "plan_check" / f"{VAR}.path.json"


def leg(scene: str) -> dict:
    fleet_map = yaml.safe_load(plan_time.V7_MAP.read_text(encoding="utf-8"))
    return next(x for x in plan_time.legs(fleet_map) if x["leg"] == LEGS[scene])


def make(out: Path):
    out.mkdir(parents=True, exist_ok=True)
    gz4pc.make(out)  # map_cart_side.{pgm,yaml}와 카트 지도 params(navfn · VAR)
    (out / "e3q2_cart_side.params.yaml").write_text((out / f"{VAR}.params.yaml").read_text(encoding="utf-8"),
                                                    encoding="utf-8")
    data = bench_params.build(VAR)  # 지도 그대로(arena_v7_a)
    (out / "me_q2.params.yaml").write_text(yaml.safe_dump(data, sort_keys=False), encoding="utf-8")
    block = data["pode1"]["planner_server"]["ros__parameters"]["GridBased"]
    print("planner", block["plugin"], Path(block["lattice_filepath"]).name,
          "analytic", block.get("analytic_expansion_max_length"),
          "padding", data["pode1"]["global_costmap"]["global_costmap"]["ros__parameters"]["footprint_padding"])


def call(out: Path, scene: str):
    import rclpy
    from geometry_msgs.msg import PoseStamped
    from nav2_msgs.action import ComputePathToPose
    from rclpy.action import ActionClient
    lg = leg(scene)
    rclpy.init()
    node = rclpy.create_node("plan_check")
    client = ActionClient(node, ComputePathToPose, "/pode1/compute_path_to_pose")
    if not client.wait_for_server(timeout_sec=30.0):
        sys.exit("compute_path_to_pose not up")
    goal = ComputePathToPose.Goal()
    goal.start = plan_time._pose(PoseStamped, lg["sx"], lg["sy"], lg["syaw"])
    goal.goal = plan_time._pose(PoseStamped, lg["gx"], lg["gy"], lg["gyaw"])
    goal.planner_id, goal.use_start = "GridBased", True
    sent = client.send_goal_async(goal)
    rclpy.spin_until_future_complete(node, sent, timeout_sec=15.0)
    done = sent.result().get_result_async()
    rclpy.spin_until_future_complete(node, done, timeout_sec=15.0)
    res = done.result().result
    pts = [[p.pose.position.x, p.pose.position.y] for p in res.path.poses]
    (out / f"{scene}.path.json").write_text(json.dumps({"scene": scene, "leg": LEGS[scene],
                                                        "error_code": res.error_code, "points": pts}),
                                            encoding="utf-8")
    print(scene, "error", res.error_code, "points", len(pts))
    rclpy.shutdown()


def s_curve(points, sx: float, gx: float) -> tuple[bool, str]:
    if not points:
        return False, "계획 없음"
    xs = [p[0] for p in points]
    ie, iw = xs.index(max(xs)), xs.index(min(xs))
    note = f"동쪽 끝 x {xs[ie]:.3f}(출발 x {sx:.3f}), 서쪽 끝 x {xs[iw]:.3f}(도착 x {gx:.3f})"
    return xs[ie] >= sx + EAST_M and xs[iw] <= gx - WEST_M and ie < iw, note


def hausdorff(a, b) -> float:
    return max(max(min(math.dist(p, q) for q in b) for p in a),
               max(min(math.dist(p, q) for q in a) for p in b))


def ref4(scene: str) -> list:
    if scene == "me_q2":
        out = []
        for f in sorted(REF4_ME_Q2.glob("*.json")):
            rec = json.loads(f.read_text(encoding="utf-8"))
            plans = [p for p in rec["plans"] if rec["t_start"] <= p[0] <= rec["t_end"]]
            if plans:
                out.append(plans[0][1])
        return out
    return [json.loads(REF4_E3Q2.read_text(encoding="utf-8"))["points"]] if REF4_E3Q2.exists() else []


def judge(out: Path) -> int:
    rc = 0
    for scene in LEGS:
        f = out / f"{scene}.path.json"
        pts = json.loads(f.read_text(encoding="utf-8"))["points"] if f.exists() else []
        if scene == "me_q2":
            lg = leg(scene)
            ok, note = s_curve(pts, lg["sx"], lg["gx"])
            word = "S자" if ok else "S자 아님"
        else:
            ok, note = gz4pc.beside(pts)
            word = "카트 남쪽 통과" if ok else "돌아감 또는 계획 없음"
        refs = ref4(scene)
        far = f"{min(hausdorff(pts, r) for r in refs):.3f} m" if pts and refs else "-"
        print(f"{scene}: {word} ({note}; 4차 첫 계획과 거리 {far}, 기록만)")
        rc |= 0 if ok else 1
    return rc


if __name__ == "__main__":
    cmd, out = sys.argv[1], Path(sys.argv[2])
    if cmd == "make":
        make(out)
    elif cmd == "call":
        call(out, sys.argv[3])
    elif cmd == "judge":
        sys.exit(judge(out))
