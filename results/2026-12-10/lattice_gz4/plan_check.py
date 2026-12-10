#!/usr/bin/env python3
"""4차 판 전 확인: E-3 -> Q2 첫 계획이 옆면 카트 옆(남쪽)을 지나는지 헤드리스로 본다(사용자 12-10).

헤드리스 계획기 판(../../2026-12-09/lattice_prep/bench.launch.py)에 지도 사본을 준다. 사본은 실물 키트 지도
arena_v7_a에 옆면 카트(x 0.799 ~ 0.919, y 0.264 ~ 0.364)가 걸친 칸을 막힌 칸으로 칠한 것이다. Gazebo에서는
라이다(장애물 층)가 카트를 찍지만, 헤드리스에는 라이다가 없어서 지도에 칠해 같은 자리를 막는다.
  python3 plan_check.py make OUT              # OUT/map_cart_side.{pgm,yaml}, OUT/<설정>.params.yaml
  python3 plan_check.py call OUT VARIANT      # 떠 있는 planner_server에 한 번 묻고 OUT/<설정>.path.json
  python3 plan_check.py judge OUT             # 설정마다 판단을 찍고, 하나라도 돌아가면 끝 코드 1
판단(카트 옆을 지남): 계획 점 가운데 x가 카트 범위 안인 점이 있고 그 점이 모두 카트 아래 면(y 0.264)보다 남쪽이며,
계획 전체가 남쪽 진열대 아래 면(y 0.364)보다 남쪽이다(가운데 통로로 돌아가지 않음).
"""
import json
import math
import sys
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
PREP = ROOT / "results" / "2026-12-09" / "lattice_prep"
sys.path.insert(0, str(PREP))
sys.path.insert(0, str(ROOT / "tools" / "real_pode"))
import bench_params  # noqa: E402
import plan_time  # noqa: E402

VARIANTS = ("navfn", "lattice_r005_noae_pad001")
LEG = "E-3->Q2"
CART = (0.799, 0.264, 0.919, 0.364)   # x0, y0, x1, y1 (make_scenes.SIDE_CART와 같은 자리)
SHELF_BOTTOM = 0.364                  # 남쪽 진열대(서) 아래 면


def read_pgm(path: Path):
    raw = path.read_bytes()
    parts, i = [], 0
    while len(parts) < 4:  # P5, 가로, 세로, 최댓값(주석 줄은 없는 파일)
        while raw[i:i + 1].isspace():
            i += 1
        j = i
        while not raw[j:j + 1].isspace():
            j += 1
        parts.append(raw[i:j].decode())
        i = j
    i += 1
    w, h = int(parts[1]), int(parts[2])
    assert parts[0] == "P5" and int(parts[3]) == 255
    return w, h, bytearray(raw[i:i + w * h])


def cart_cells(meta: dict, w: int, h: int):
    """카트와 겹치는 칸(열, 이미지 행)."""
    res, (ox, oy) = meta["resolution"], meta["origin"][:2]
    x0, y0, x1, y1 = CART
    c0, c1 = math.floor((x0 - ox) / res), math.ceil((x1 - ox) / res) - 1
    r0, r1 = math.floor((y0 - oy) / res), math.ceil((y1 - oy) / res) - 1
    return [(c, h - 1 - r) for c in range(c0, c1 + 1) for r in range(r0, r1 + 1)
            if 0 <= c < w and 0 <= r < h]


def make(out: Path):
    out.mkdir(parents=True, exist_ok=True)
    src = bench_params.MAPS / "arena_v7_a.yaml"
    meta = yaml.safe_load(src.read_text(encoding="utf-8"))
    w, h, px = read_pgm(src.parent / meta["image"])
    cells = cart_cells(meta, w, h)
    for c, r in cells:
        px[r * w + c] = 0  # 검정 = 막힘(negate 0)
    (out / "map_cart_side.pgm").write_bytes(f"P5\n{w} {h}\n255\n".encode() + bytes(px))
    meta["image"] = "map_cart_side.pgm"
    (out / "map_cart_side.yaml").write_text(yaml.safe_dump(meta, sort_keys=False), encoding="utf-8")
    for v in VARIANTS:
        data = bench_params.build(v)
        data["pode1"]["map_server"]["ros__parameters"]["yaml_filename"] = str(out / "map_cart_side.yaml")
        (out / f"{v}.params.yaml").write_text(yaml.safe_dump(data, sort_keys=False), encoding="utf-8")
    print(f"map {w}x{h}, cart cells {len(cells)}")


def call(out: Path, variant: str):
    import rclpy
    from geometry_msgs.msg import PoseStamped
    from nav2_msgs.action import ComputePathToPose
    from rclpy.action import ActionClient
    leg = next(x for x in plan_time.legs(yaml.safe_load(plan_time.V7_MAP.read_text(encoding="utf-8")))
               if x["leg"] == LEG)
    rclpy.init()
    node = rclpy.create_node("plan_check")
    client = ActionClient(node, ComputePathToPose, "/pode1/compute_path_to_pose")
    if not client.wait_for_server(timeout_sec=30.0):
        sys.exit("compute_path_to_pose not up")
    goal = ComputePathToPose.Goal()
    goal.start = plan_time._pose(PoseStamped, leg["sx"], leg["sy"], leg["syaw"])
    goal.goal = plan_time._pose(PoseStamped, leg["gx"], leg["gy"], leg["gyaw"])
    goal.planner_id, goal.use_start = "GridBased", True
    sent = client.send_goal_async(goal)
    rclpy.spin_until_future_complete(node, sent, timeout_sec=15.0)
    done = sent.result().get_result_async()
    rclpy.spin_until_future_complete(node, done, timeout_sec=15.0)
    res = done.result().result
    pts = [[p.pose.position.x, p.pose.position.y] for p in res.path.poses]
    (out / f"{variant}.path.json").write_text(json.dumps({"variant": variant, "leg": LEG, "error_code": res.error_code,
                                                           "points": pts}), encoding="utf-8")
    print(variant, "error", res.error_code, "points", len(pts))
    rclpy.shutdown()


def beside(points) -> tuple[bool, str]:
    x0, y0, x1, _ = CART
    if not points:
        return False, "계획 없음"
    under = [p for p in points if x0 <= p[0] <= x1]
    top = max(p[1] for p in points)
    length = sum(math.dist(a, b) for a, b in zip(points, points[1:]))
    note = (f"길이 {length:.3f} m, 카트 x 범위 안 점 {len(under)}개"
            + (f"(y {min(p[1] for p in under):.3f} ~ {max(p[1] for p in under):.3f})" if under else "")
            + f", 가장 북쪽 y {top:.3f}")
    return bool(under) and all(p[1] < y0 for p in under) and top < SHELF_BOTTOM, note


def judge(out: Path) -> int:
    rc = 0
    for v in VARIANTS:
        f = out / f"{v}.path.json"
        pts = json.loads(f.read_text(encoding="utf-8"))["points"] if f.exists() else []
        ok, note = beside(pts)
        print(f"{v}: {'카트 옆을 지남' if ok else '돌아감 또는 계획 없음'} ({note})")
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
