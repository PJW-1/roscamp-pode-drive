#!/usr/bin/env python3
"""A3 실물 판 전 확인: 시뮬 Nav2와 같은 global costmap · NavFn으로 전역 계획만 뽑는다(Gazebo 없음).

  python3 precheck.py prep            # gen/에 지도 사본 세 개와 파라미터 파일 세 개
  python3 precheck.py query <갈래>    # bench.launch.py가 떠 있을 때: costmap 받고 계획 하나
갈래: s0 s1 s1r m1. run.sh가 차례로 부른다.
"""
import json
import math
import sys
import time
from pathlib import Path

import numpy as np
import yaml

HERE = Path(__file__).resolve().parent
GEN = HERE / "gen"
INSTALL = Path("/home/ane/gg_build/mppi-v2/install")
NAV = INSTALL / "pode_nav_config" / "share" / "pode_nav_config"
GZ = INSTALL / "fleet_gz_sim" / "share" / "fleet_gz_sim"
MAP = GZ / "maps" / "arena_v7_a.yaml"  # v7 기본 갈래 a(fleet_setup.DEFAULT_NAV_VARIANT)
KEEPOUT = GZ / "maps" / "arena_v7_keepout.yaml"
NS = "pode1"
NODES = ("map_server", "keepout_mask_server", "costmap_filter_info_server", "planner_server",
         "global_costmap")

# 장면(각도 도, 좌표 map 틀 m). cart_ref = 거리 · 틈 잴 때 쓰는 카트 자리(s0은 카트 없이 s1 자리를 잼)
BANDS = {"middle": (0.404, 0.754), "south": (0.0, 0.364), "north": (0.794, 0.98)}
S1_CART = (0.799, 0.264, 0.919, 0.364)
M1_CART = (0.79, 0.654, 0.91, 0.754)
E3 = (0.64, 0.24, 90.0)
Q2 = (1.66, 0.15, 0.0)
Q2R = (1.66, 0.15, 180.0)
CASES = {
    "s0": {"start": E3, "goal": Q2, "carts": [], "cart_ref": S1_CART},
    "s1": {"start": E3, "goal": Q2, "carts": [S1_CART], "cart_ref": S1_CART},
    "s1r": {"start": Q2R, "goal": E3, "carts": [S1_CART], "cart_ref": S1_CART},
    "m1": {"start": (0.18, 0.62, 0.0), "goal": (1.645, 0.55, 0.0), "carts": [M1_CART],
           "cart_ref": M1_CART},
}
# 틈: 카트 옆을 지나는 칸들(x0, x1, y0, y1). s*: 카트 남쪽 = 남쪽 벽까지(북쪽은 진열대 W에 붙어 틈 없음).
# m1: 카트 남쪽 = 진열대 W 북쪽 면까지(북쪽은 진열대 A에 붙어 틈 없음).
GAPS = {"s0": {"cart_south(남쪽 벽까지)": (0.799, 0.919, 0.0, 0.264)},
        "s1": {"cart_south(남쪽 벽까지)": (0.799, 0.919, 0.0, 0.264)},
        "s1r": {"cart_south(남쪽 벽까지)": (0.799, 0.919, 0.0, 0.264)},
        "m1": {"cart_south(진열대W 북쪽 면까지)": (0.79, 0.91, 0.404, 0.654)}}


# ---- 준비: 지도 사본과 파라미터 ----
def paint(img: np.ndarray, meta: dict, rect) -> int:
    """rect와 넓이가 겹치는 칸을 점유(0)로. 칠한 칸 수를 돌려준다."""
    res, (ox, oy, _) = meta["resolution"], meta["origin"]
    h = img.shape[0]
    x0, y0, x1, y1 = rect
    eps = 1e-9
    i0, i1 = math.floor((x0 - ox) / res + eps), math.ceil((x1 - ox) / res - eps) - 1
    j0, j1 = math.floor((y0 - oy) / res + eps), math.ceil((y1 - oy) / res - eps) - 1
    for j in range(j0, j1 + 1):
        img[h - 1 - j, i0:i1 + 1] = 0  # 그림 줄은 위가 y 최대
    return (i1 - i0 + 1) * (j1 - j0 + 1)


def prep():
    from PIL import Image
    GEN.mkdir(exist_ok=True)
    meta = yaml.safe_load(MAP.read_text())
    base = np.array(Image.open(MAP.parent / meta["image"]))
    sys.path.insert(0, str(NAV / "launch"))
    import pode_nav_params as owners
    for case, c in CASES.items():
        carts = c["carts"]
        img = base.copy()
        cells = [paint(img, meta, r) for r in carts]
        Image.fromarray(img).save(GEN / f"map_{case}.pgm")
        (GEN / f"map_{case}.yaml").write_text(yaml.safe_dump({**meta, "image": f"map_{case}.pgm"}))
        # 시뮬과 같게: nav2_params.yaml + keepout.yaml(launch keepout_mask가 있을 때 덧붙음)
        data = yaml.safe_load((NAV / "params" / "nav2_params.yaml").read_text())
        owners.merge(data, yaml.safe_load((NAV / "params" / "keepout.yaml").read_text()))
        glob = data["global_costmap"]["global_costmap"]["ros__parameters"]
        # 라이다 없음: obstacle_layer만 빼고 카트는 지도 사본에 그렸다
        glob["plugins"] = [p for p in glob["plugins"] if p != "obstacle_layer"]
        glob.pop("obstacle_layer", None)
        data["map_server"] = {"ros__parameters": {"yaml_filename": str(GEN / f"map_{case}.yaml")}}
        data["keepout_mask_server"]["ros__parameters"]["yaml_filename"] = str(KEEPOUT)
        text = yaml.safe_dump({k: data[k] for k in NODES}, sort_keys=False)
        out = {NS: yaml.safe_load(text.replace("<robot_namespace>", f"/{NS}"))}
        (GEN / f"params_{case}.yaml").write_text(yaml.safe_dump(out, sort_keys=False))
        print(f"prep {case}: carts {len(carts)} painted cells {cells}")


# ---- 잴 것 ----
def rect_dist(px, py, r):
    dx = max(r[0] - px, 0.0, px - r[2])
    dy = max(r[1] - py, 0.0, py - r[3])
    return math.hypot(dx, dy)


def band_of(y):
    for name, (lo, hi) in BANDS.items():
        if lo <= y <= hi:
            return name
    return "other"


def gap_costs(cost: np.ndarray, meta: dict, box) -> dict:
    """칸 중심이 box 안인 칸들. 열(x)마다 최소 비용, 그 가운데 가장 큰 값이 지나갈 때 넘어야 할 병목."""
    res, ox, oy = meta["resolution"], meta["ox"], meta["oy"]
    x0, x1, y0, y1 = box
    cols = []
    for i in range(cost.shape[1]):
        cx = ox + (i + 0.5) * res
        if not x0 <= cx <= x1:
            continue
        js = [j for j in range(cost.shape[0]) if y0 < oy + (j + 0.5) * res < y1]
        if not js:
            return {"cells_across": 0}
        col = [int(cost[j, i]) for j in js]
        cols.append({"x": round(cx, 4), "min": min(col), "costs_south_to_north": col})
    mins = [c["min"] for c in cols]
    return {"cells_across": len(cols[0]["costs_south_to_north"]) if cols else 0,
            "column_mins": mins, "bottleneck": max(mins) if mins else None,
            "blocked_ge253": any(m >= 253 for m in mins),
            "center_column": cols[len(cols) // 2] if cols else None}


def query(case: str):
    import rclpy
    from geometry_msgs.msg import PoseStamped
    from nav2_msgs.action import ComputePathToPose
    from lifecycle_msgs.srv import GetState
    from nav2_msgs.srv import GetCostmap
    from rclpy.action import ActionClient

    def pose(x, y, yaw_deg):
        p = PoseStamped()
        p.header.frame_id = "map"
        p.pose.position.x, p.pose.position.y = x, y
        p.pose.orientation.z = math.sin(math.radians(yaw_deg) / 2)
        p.pose.orientation.w = math.cos(math.radians(yaw_deg) / 2)
        return p

    rclpy.init()
    node = rclpy.create_node("v4s_two_precheck")
    cli = node.create_client(GetCostmap, f"/{NS}/global_costmap/get_costmap")
    act = ActionClient(node, ComputePathToPose, f"/{NS}/compute_path_to_pose")
    assert cli.wait_for_service(timeout_sec=30), "get_costmap 없음"
    assert act.wait_for_server(timeout_sec=30), "compute_path_to_pose 없음"
    # planner_server가 active가 될 때까지(서비스는 configure 전에도 보인다)
    st = node.create_client(GetState, f"/{NS}/planner_server/get_state")
    assert st.wait_for_service(timeout_sec=30), "get_state 없음"
    for _ in range(60):
        f = st.call_async(GetState.Request())
        rclpy.spin_until_future_complete(node, f, timeout_sec=5)
        if f.result() is not None and f.result().current_state.label == "active":
            break
        time.sleep(0.5)
    else:
        sys.exit("planner_server가 active가 되지 않음")
    time.sleep(3.0)  # costmap update_frequency 1 Hz: 지도 · keepout이 한 번 이상 반영되게
    # 지도 · keepout이 costmap에 들어올 때까지(진열대 칸 비용 254, keepout 칸 254가 생길 때)
    cost = meta = None
    for tries in range(40):
        f = cli.call_async(GetCostmap.Request())
        rclpy.spin_until_future_complete(node, f, timeout_sec=5)
        m = f.result().map
        md = m.metadata
        cost = np.array(m.data, dtype=np.uint8).reshape(md.size_y, md.size_x)
        meta = {"resolution": md.resolution, "ox": md.origin.position.x, "oy": md.origin.position.y,
                "size_x": md.size_x, "size_y": md.size_y}
        # 북쪽 급행 차선 가운데(1.0, 0.88)는 keepout으로 막혀야 한다
        i = int((1.0 - meta["ox"]) / meta["resolution"])
        j = int((0.88 - meta["oy"]) / meta["resolution"])
        if (cost == 254).sum() > 200 and (cost == 255).sum() < 100 and cost[j, i] >= 253:
            break
        time.sleep(0.5)
    else:
        sys.exit(f"costmap이 채워지지 않음: 254 {(cost == 254).sum()} 255 {(cost == 255).sum()}")
    print(f"costmap ok after {tries + 1} tries: 254 cells {(cost == 254).sum()}, "
          f"253 {(cost == 253).sum()}, 255 {(cost == 255).sum()}")
    keepout_on = bool(cost[j, i] >= 253)
    START, GOAL = CASES[case]["start"], CASES[case]["goal"]
    g = ComputePathToPose.Goal()
    g.start, g.goal = pose(*START), pose(*GOAL)
    g.planner_id, g.use_start = "GridBased", True
    f = act.send_goal_async(g)
    rclpy.spin_until_future_complete(node, f, timeout_sec=10)
    r = f.result().get_result_async()
    rclpy.spin_until_future_complete(node, r, timeout_sec=10)
    res = r.result().result
    pts = [(p.pose.position.x, p.pose.position.y) for p in res.path.poses]
    node.destroy_node()
    rclpy.shutdown()

    c = CASES[case]
    carts, START, GOAL, ref = c["carts"], c["start"], c["goal"], c["cart_ref"]
    X_BAND = (ref[0], ref[2])
    length = sum(math.dist(a, b) for a, b in zip(pts, pts[1:]))
    seg = [(x, y) for x, y in pts if X_BAND[0] <= x <= X_BAND[1]]
    bands = sorted({band_of(y) for _, y in seg})
    out = {
        "case": case, "carts": carts, "start": START, "goal": GOAL,
        "error_code": int(res.error_code), "planned": len(pts) > 1, "n_points": len(pts),
        "length_m": round(length, 4), "keepout_on": keepout_on,
        "lane_x_band": X_BAND, "lane": bands,
        "lane_y_range": [round(min(y for _, y in seg), 4), round(max(y for _, y in seg), 4)] if seg else None,
        "cart_ref": ref,
        "min_dist_to_cart": round(min(rect_dist(x, y, ref) for x, y in pts), 4) if pts else None,
        "gaps": {k: gap_costs(cost, meta, v) for k, v in GAPS[case].items()},
        "costmap_meta": meta,
    }
    (HERE / f"plan_{case}.json").write_text(json.dumps(out, ensure_ascii=False, indent=1))
    (HERE / f"plan_{case}_path.csv").write_text(
        "x,y\n" + "".join(f"{x:.4f},{y:.4f}\n" for x, y in pts))
    np.save(GEN / f"costmap_{case}.npy", cost)
    gs = {k.split("(")[0]: (v["bottleneck"], v["blocked_ge253"]) for k, v in out["gaps"].items()}
    print(f"case {case}: code {out['error_code']} planned {out['planned']} n {len(pts)} "
          f"len {out['length_m']} lane {bands} y {out['lane_y_range']} "
          f"dist {out['min_dist_to_cart']} keepout {keepout_on} gaps(bottleneck, blocked) {gs}")


if __name__ == "__main__":
    if sys.argv[1:] == ["prep"]:
        prep()
    elif len(sys.argv) == 3 and sys.argv[1] == "query" and sys.argv[2] in CASES:
        query(sys.argv[2])
    else:
        sys.exit(__doc__)
