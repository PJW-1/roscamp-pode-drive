#!/usr/bin/env python3
"""옆면 카트 판 전 확인(헤드리스): E-3 -> Q2 NavFn 첫 계획이 옆면 카트 옆(남쪽)을 지나는지 본다.

원본 origin/feat/lattice-hall-2026-12-09 results/2026-12-10/lattice_gz4/plan_check.py. 바꾼 것(2026-12-11):
- 지도: arena_v7_a(2.5 cm) 대신 arena_v7_a1(1 cm, 설치본 fleet_gz_sim/maps, 시뮬 nav_map_variant:=a1 지도).
  카트(x 0.799 ~ 0.919, y 0.264 ~ 0.364)가 걸친 칸을 1 cm 칸 단위로 넓혀 막힌 칸으로 칠한다(칸 고르기 셈은 원본 그대로).
- 설정: NavFn 하나. 파라미터는 설치본(BUILD_DIR) pode_nav_config의 nav2_params.yaml + keepout.yaml을 설치본
  pode_nav_params.merge로 합치고, global_costmap에서 obstacle_layer만 뺀다(원본 bench_params.build와 같은 셈).
  원본이 부르던 with_planner · with_global_footprint(Lattice 브랜치에만 있음)는 쓰지 않는다: 계획기와 전역 몸은 파일 값
  그대로(main 파일은 GridBased = NavFn, 0.12 m 사각형 + padding 0.01이고, 시험 빌드 값은 make가 찍는다).
- 출발 · 도착 자세는 같은 폴더 위 scenes/e3q2_cart_side.yaml(원본 make_scenes.py가 plan_time.legs()에서 만든 값).
판단은 원본 그대로: 계획 점 가운데 x가 카트 범위 안인 점이 있고 그 점이 모두 y < 0.264, 계획 전체가 y < 0.364.
  python3 plan_check.py make OUT      # OUT/map_cart_side.{pgm,yaml}, OUT/navfn.params.yaml (BUILD_DIR 필요)
  python3 plan_check.py call OUT      # 떠 있는 planner_server에 한 번 묻고 OUT/navfn.path.json
  python3 plan_check.py judge OUT     # 판단을 찍고 OUT/verdict.json. 카트 옆을 지나지 않거나 결과가 없으면 끝 코드 1
"""
import importlib.util
import json
import math
import os
import sys
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
SCENE = HERE.parent / "scenes" / "e3q2_cart_side.yaml"
VARIANT = "navfn"
CART = (0.799, 0.264, 0.919, 0.364)   # x0, y0, x1, y1 (원본과 같은 자리)
SHELF_BOTTOM = 0.364                  # 남쪽 진열대(서) 아래 면
NODES = ("map_server", "keepout_mask_server", "costmap_filter_info_server", "planner_server", "global_costmap")
NS = "pode1"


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


def build_dir() -> Path:
    b = os.environ.get("BUILD_DIR")
    if not b:
        sys.exit("BUILD_DIR is not set")
    return Path(b)


def params(maps: Path, map_yaml: Path) -> dict:
    pkg = build_dir() / "pode_nav_config" / "share" / "pode_nav_config"
    spec = importlib.util.spec_from_file_location("pode_nav_params", pkg / "launch" / "pode_nav_params.py")
    owners = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(owners)
    data = yaml.safe_load((pkg / "params" / "nav2_params.yaml").read_text(encoding="utf-8"))
    owners.merge(data, yaml.safe_load((pkg / "params" / "keepout.yaml").read_text(encoding="utf-8")))
    glob = data["global_costmap"]["global_costmap"]["ros__parameters"]
    glob["plugins"] = [p for p in glob["plugins"] if p != "obstacle_layer"]
    glob.pop("obstacle_layer", None)
    data["map_server"]["ros__parameters"]["yaml_filename"] = str(map_yaml)
    data["keepout_mask_server"]["ros__parameters"]["yaml_filename"] = str(maps / "arena_v7_keepout.yaml")
    text = yaml.safe_dump({k: data[k] for k in NODES}, sort_keys=False)
    return {NS: yaml.safe_load(text.replace("<robot_namespace>", f"/{NS}"))}


def make(out: Path):
    out.mkdir(parents=True, exist_ok=True)
    maps = build_dir() / "fleet_gz_sim" / "share" / "fleet_gz_sim" / "maps"
    src = maps / "arena_v7_a1.yaml"
    meta = yaml.safe_load(src.read_text(encoding="utf-8"))
    w, h, px = read_pgm(src.parent / meta["image"])
    cells = cart_cells(meta, w, h)
    for c, r in cells:
        px[r * w + c] = 0  # 검정 = 막힘(negate 0)
    (out / "map_cart_side.pgm").write_bytes(f"P5\n{w} {h}\n255\n".encode() + bytes(px))
    meta["image"] = "map_cart_side.pgm"
    (out / "map_cart_side.yaml").write_text(yaml.safe_dump(meta, sort_keys=False), encoding="utf-8")
    data = params(maps, out / "map_cart_side.yaml")
    (out / f"{VARIANT}.params.yaml").write_text(yaml.safe_dump(data, sort_keys=False), encoding="utf-8")
    ps = data[NS]["planner_server"]["ros__parameters"]
    gc = data[NS]["global_costmap"]["global_costmap"]["ros__parameters"]
    print(f"map {src} {w}x{h} res {meta['resolution']}, cart cells {len(cells)}; planner "
          f"{[ps[i]['plugin'] for i in ps.get('planner_plugins', [])]}; global costmap res {gc.get('resolution')} "
          f"footprint {gc.get('footprint')} padding {gc.get('footprint_padding')} "
          f"inflation {gc.get('inflation_layer', {}).get('inflation_radius')}")


def _pose(msg_type, x, y, yaw):
    p = msg_type()
    p.header.frame_id = "map"
    p.pose.position.x, p.pose.position.y = float(x), float(y)
    p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    return p


def call(out: Path):
    import rclpy
    from geometry_msgs.msg import PoseStamped
    from nav2_msgs.action import ComputePathToPose
    from rclpy.action import ActionClient
    scene = yaml.safe_load(SCENE.read_text(encoding="utf-8"))
    s, g = scene["start"], scene["goal"]
    rclpy.init()
    node = rclpy.create_node("plan_check")
    client = ActionClient(node, ComputePathToPose, f"/{NS}/compute_path_to_pose")
    if not client.wait_for_server(timeout_sec=30.0):
        sys.exit("compute_path_to_pose not up")
    goal = ComputePathToPose.Goal()
    goal.start = _pose(PoseStamped, s["x"], s["y"], math.radians(s["yaw_deg"]))
    goal.goal = _pose(PoseStamped, g["x"], g["y"], math.radians(g["yaw_deg"]))
    goal.planner_id, goal.use_start = "GridBased", True
    sent = client.send_goal_async(goal)
    rclpy.spin_until_future_complete(node, sent, timeout_sec=15.0)
    done = sent.result().get_result_async()
    rclpy.spin_until_future_complete(node, done, timeout_sec=15.0)
    res = done.result().result
    pts = [[p.pose.position.x, p.pose.position.y] for p in res.path.poses]
    (out / f"{VARIANT}.path.json").write_text(json.dumps({"variant": VARIANT, "leg": "E-3->Q2", "start": s, "goal": g,
                                                           "error_code": res.error_code, "points": pts}),
                                              encoding="utf-8")
    print(VARIANT, "error", res.error_code, "points", len(pts))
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
    f = out / f"{VARIANT}.path.json"
    pts = json.loads(f.read_text(encoding="utf-8"))["points"] if f.exists() else []
    ok, note = beside(pts)
    print(f"{VARIANT}: {'카트 옆을 지남' if ok else '돌아감 또는 계획 없음'} ({note})")
    (out / "verdict.json").write_text(json.dumps({"variant": VARIANT, "beside": ok, "note": note}, ensure_ascii=False)
                                      + "\n", encoding="utf-8")
    return 0 if ok else 1


if __name__ == "__main__":
    cmd, out = sys.argv[1], Path(sys.argv[2])
    if cmd == "make":
        make(out)
    elif cmd == "call":
        call(out)
    elif cmd == "judge":
        sys.exit(judge(out))
