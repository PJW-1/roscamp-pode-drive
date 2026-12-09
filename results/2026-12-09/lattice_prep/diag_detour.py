#!/usr/bin/env python3
"""진단(기준 밖): 0.5로도 남는 우회 다리를 본다 (criteria_v2.md 진단 절).

  python3 diag_detour.py params OUT.yaml [--variant lattice_pad0]  # 판 파라미터(Lattice GridBased + NavFn 둘)
  python3 diag_detour.py run [--variant lattice_pad0] 'O_OUT->O_IN' 'M_E->Q2'   # 판이 떠 있을 때

1. costmap_raw를 받아 짧은 후보 길(NavFn 경로, 제자리 회전 → 직진 → 제자리 회전)을 Smac 충돌 규칙으로 검사한다.
   규칙(nav2_smac_planner GridCollisionChecker::inCollision): 중심 칸 >= 253이면 충돌,
   아니면 다각형 외곽선이 지나는 칸(LineIterator) 중 254가 있으면 충돌. 지도 밖도 충돌.
2. Lattice 값을 하나씩 바꿔(cost_penalty 0, non_straight_penalty 1.0, change_penalty 0, 그리고 덧붙인
   analytic_expansion_max_length 0.05) 다시 계획하고 되돌린다.
   조각 파일(lattice_filepath)은 실행 중에 바꾸지 않는다. Smac은 static 조각 목록을 비우지 않고 뒤에 덧붙여
   옛 조각을 계속 쓴다(jazzy node_lattice.cpp initMotionModel). 반지름을 바꾼 조각은 판을 따로 띄워 잰다.
   Lattice 계획기는 하나만 둔다. 한 프로세스에 둘 이상 올리면 값이 섞인다(12-09 진단에서 5.0과 0.5가 같은 경로).
   값을 바꿀 때마다 Smac이 휴리스틱 표를 다시 계산하므로(PC 5 s, 부하가 크면 더) 기다림을 길게 둔다.
"""
import argparse
import importlib.util
import math
import sys
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
sys.path.insert(0, str(REPO / "tools" / "real_pode"))
import plan_time as pt  # noqa: E402

INSCRIBED, LETHAL = 253, 254
# (이름, 바꿀 값, 되돌릴 값). None이면 지금 값을 읽어 되돌린다
SWEEP = [("rotation_penalty", 5.0), ("cost_penalty", 0.0), ("non_straight_penalty", 1.0),
         ("change_penalty", 0.0), ("analytic_expansion_max_length", 0.05)]


def _bench_params():
    spec = importlib.util.spec_from_file_location("bench_params", HERE / "bench_params.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def build_params(variant: str) -> dict:
    data = _bench_params().build(variant)
    server = data["pode1"]["planner_server"]["ros__parameters"]
    server["NavFn"] = {"plugin": "nav2_navfn_planner::NavfnPlanner", "tolerance": 0.05,
                       "use_astar": False, "allow_unknown": True}
    server["planner_plugins"] = ["GridBased", "NavFn"]
    return data


# ---- 충돌 검사(ROS 없이 시험할 수 있게 순수 함수) ----
def padded(points, padding):
    """nav2_costmap_2d padFootprint: 점마다 바깥쪽(부호 방향)으로 padding."""
    return [(x + math.copysign(padding, x) if x else x, y + math.copysign(padding, y) if y else y)
            for x, y in points]


def transform(points, x, y, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return [(x + c * px - s * py, y + s * px + c * py) for px, py in points]


def line_cells(x0, y0, x1, y1):
    """Bresenham(nav2 LineIterator와 같은 칸들)."""
    cells = []
    dx, dy = abs(x1 - x0), abs(y1 - y0)
    sx, sy = (1 if x1 >= x0 else -1), (1 if y1 >= y0 else -1)
    err = dx - dy
    x, y = x0, y0
    while True:
        cells.append((x, y))
        if x == x1 and y == y1:
            return cells
        e2 = 2 * err
        if e2 > -dy:
            err -= dy
            x += sx
        if e2 < dx:
            err += dx
            y += sy


class Grid:
    def __init__(self, size_x, size_y, res, ox, oy, data):
        self.nx, self.ny, self.res, self.ox, self.oy, self.data = size_x, size_y, res, ox, oy, data

    def cell(self, wx, wy):
        mx, my = math.floor((wx - self.ox) / self.res), math.floor((wy - self.oy) / self.res)
        return (mx, my) if 0 <= mx < self.nx and 0 <= my < self.ny else None

    def cost(self, mx, my):
        return self.data[my * self.nx + mx]


def check_pose(grid, footprint, x, y, yaw):
    """충돌이면 (까닭, 칸 세계 좌표, 값), 아니면 None."""
    center = grid.cell(x, y)
    if center is None:
        return ("center outside map", (x, y), None)
    c = grid.cost(*center)
    if c >= INSCRIBED and c != 255:
        return ("center cost", (x, y), c)
    pts = transform(footprint, x, y, yaw)
    cells = [grid.cell(px, py) for px, py in pts]
    if any(p is None for p in cells):
        return ("footprint outside map", (x, y), None)
    for a, b in zip(cells, cells[1:] + cells[:1]):
        for mx, my in line_cells(*a, *b):
            v = grid.cost(mx, my)
            if v == LETHAL:
                return ("outline lethal", (grid.ox + (mx + 0.5) * grid.res, grid.oy + (my + 0.5) * grid.res), v)
    return None


def rotate_straight_rotate(sx, sy, syaw, gx, gy, gyaw, step=0.0125, bins=16):
    """RotationShim처럼: 출발점에서 제자리 회전, 곧게, 도착점에서 제자리 회전(회전은 16방향 칸마다)."""
    heading = math.atan2(gy - sy, gx - sx)
    poses = []

    def turn(x, y, a, b):
        d = math.atan2(math.sin(b - a), math.cos(b - a))
        n = max(1, math.ceil(abs(d) / (2 * math.pi / bins)))
        return [(x, y, a + d * k / n) for k in range(n + 1)]

    poses += turn(sx, sy, syaw, heading)
    dist = math.hypot(gx - sx, gy - sy)
    n = max(1, math.ceil(dist / step))
    poses += [(sx + (gx - sx) * k / n, sy + (gy - sy) * k / n, heading) for k in range(n + 1)]
    poses += turn(gx, gy, heading, gyaw)
    return poses


def path_poses(points):
    """경로 점에 방향을 붙인다(다음 점 쪽, 마지막은 앞 방향)."""
    out = []
    for i, (x, y) in enumerate(points):
        j = min(i + 1, len(points) - 1)
        k = i if j != i else i - 1
        a, b = points[k], points[j] if j != i else points[i]
        out.append((x, y, math.atan2(b[1] - a[1], b[0] - a[0])))
    return out


def scan(grid, footprint, poses):
    hits = [(p, check_pose(grid, footprint, *p)) for p in poses]
    return [(p, h) for p, h in hits if h]


def sweep_one(set_param, plan, name, value, base):
    """값 하나를 바꿔 한 번 계획하고 되돌린다. 계획이 멈춰도 되돌리고, 바꾸기 · 되돌리기가 실패하면 진단을 멈춘다."""
    if not set_param(name, value):
        raise SystemExit(f"{name}={value}: set failed")
    try:
        result = plan()
    finally:
        if not set_param(name, base):
            raise SystemExit(f"{name}: restore to {base} failed, later results would be wrong")
    return result


# ---- ROS 쪽 ----
def run(variant, legs):
    import rclpy
    from action_msgs.msg import GoalStatus
    from geometry_msgs.msg import PoseStamped
    from nav2_msgs.action import ComputePathToPose
    from nav2_msgs.msg import Costmap
    from rclpy.action import ActionClient
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

    params = build_params(variant)["pode1"]
    glob = params["global_costmap"]["global_costmap"]["ros__parameters"]
    footprint = padded(yaml.safe_load(glob["footprint"]), float(glob["footprint_padding"]))
    rclpy.init()
    node = rclpy.create_node("diag_detour")
    got = {}
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(Costmap, "/pode1/global_costmap/costmap_raw", lambda m: got.setdefault("m", m), qos)
    for _ in range(100):
        rclpy.spin_once(node, timeout_sec=0.1)
        if "m" in got:
            break
    m = got["m"]
    md = m.metadata
    grid = Grid(md.size_x, md.size_y, md.resolution, md.origin.position.x, md.origin.position.y, list(m.data))
    print(f"costmap {md.size_x}x{md.size_y} res {md.resolution} origin ({md.origin.position.x}, {md.origin.position.y})"
          f" lethal {sum(1 for v in grid.data if v == LETHAL)} inscribed {sum(1 for v in grid.data if v == INSCRIBED)}")
    client = ActionClient(node, ComputePathToPose, "/pode1/compute_path_to_pose")
    client.wait_for_server(timeout_sec=20)
    from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
    from rcl_interfaces.srv import GetParameters, SetParameters
    setp = node.create_client(SetParameters, "/pode1/planner_server/set_parameters")
    getp = node.create_client(GetParameters, "/pode1/planner_server/get_parameters")
    setp.wait_for_service(timeout_sec=10)
    getp.wait_for_service(timeout_sec=10)

    def set_param(name, value):
        if isinstance(value, str):
            v = ParameterValue(type=ParameterType.PARAMETER_STRING, string_value=value)
        else:
            v = ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=float(value))
        f = setp.call_async(SetParameters.Request(parameters=[Parameter(name=f"GridBased.{name}", value=v)]))
        rclpy.spin_until_future_complete(node, f, timeout_sec=120)
        return f.done() and f.result().results[0].successful

    def get_param(name):
        f = getp.call_async(GetParameters.Request(names=[f"GridBased.{name}"]))
        rclpy.spin_until_future_complete(node, f, timeout_sec=60)
        v = f.result().values[0]
        return v.string_value if v.type == ParameterType.PARAMETER_STRING else v.double_value

    base = {name: get_param(name) for name, _ in SWEEP}
    print("lattice params now:", base)
    by = {x["leg"]: x for x in pt.legs(yaml.safe_load(pt.V7_MAP.read_text(encoding="utf-8")))}

    def plan(leg, planner_id):
        g = ComputePathToPose.Goal()
        g.start = pt._pose(PoseStamped, leg["sx"], leg["sy"], leg["syaw"])
        g.goal = pt._pose(PoseStamped, leg["gx"], leg["gy"], leg["gyaw"])
        g.planner_id, g.use_start = planner_id, True
        f = client.send_goal_async(g)
        rclpy.spin_until_future_complete(node, f, timeout_sec=60)
        # 받지 않았거나 성공이 아니면 진단을 멈춘다(빈 경로를 길이 0으로 적지 않게)
        if not f.done() or f.result() is None or not f.result().accepted:
            raise SystemExit(f"{planner_id}: goal not accepted (planner_server down?)")
        r = f.result().get_result_async()
        rclpy.spin_until_future_complete(node, r, timeout_sec=60)
        if not r.done() or r.result() is None:
            raise SystemExit(f"{planner_id}: no result in 60 s")
        if r.result().status != GoalStatus.STATUS_SUCCEEDED or not r.result().result.path.poses:
            raise SystemExit(f"{planner_id}: status {r.result().status}, code {r.result().result.error_code},"
                             f" {len(r.result().result.path.poses)} poses")
        res = r.result().result
        pts = [(p.pose.position.x, p.pose.position.y) for p in res.path.poses]
        yaws = [2 * math.atan2(p.pose.orientation.z, p.pose.orientation.w) for p in res.path.poses]
        ms = res.planning_time.sec * 1e3 + res.planning_time.nanosec / 1e6
        return res.error_code, pts, yaws, ms

    for name in legs:
        leg = by[name]
        print(f"\n=== {name}  start ({leg['sx']}, {leg['sy']}, {math.degrees(leg['syaw']):.0f}°)"
              f" goal ({leg['gx']}, {leg['gy']}, {math.degrees(leg['gyaw']):.0f}°)")
        code, lat, lyaw, ms = plan(leg, "GridBased")
        print(f"lattice: code {code} len {pt.path_length(lat):.3f} m, {ms:.1f} ms")
        lat_hits = scan(grid, footprint, list(zip([p[0] for p in lat], [p[1] for p in lat], lyaw)))
        print(f"  lattice path collisions (sanity, expect 0): {len(lat_hits)}")
        code, nav, _, ms = plan(leg, "NavFn")
        print(f"navfn: code {code} len {pt.path_length(nav):.3f} m")
        for label, poses in (("navfn path", path_poses(nav)),
                             ("rotate-straight-rotate", rotate_straight_rotate(
                                 leg["sx"], leg["sy"], leg["syaw"], leg["gx"], leg["gy"], leg["gyaw"]))):
            hits = scan(grid, footprint, poses)
            print(f"  {label}: {len(poses)} poses, {len(hits)} in collision")
            for (x, y, a), (why, where, v) in hits[:6]:
                print(f"    pose ({x:.3f}, {y:.3f}, {math.degrees(a):.0f}°): {why} at ({where[0]:.3f}, {where[1]:.3f}) cost {v}")
        for pname, value in SWEEP:
            code, pts, _, ms = sweep_one(set_param, lambda: plan(leg, "GridBased"), pname, value, base[pname])
            print(f"  {pname}={value} (set True, restored True): code {code} len {pt.path_length(pts):.3f} m,"
                  f" {ms:.1f} ms")
        code, pts, _, ms = plan(leg, "GridBased")
        print(f"  after restore: code {code} len {pt.path_length(pts):.3f} m")
    node.destroy_node()
    rclpy.shutdown()


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("mode", choices=("params", "run"))
    ap.add_argument("rest", nargs="*")
    ap.add_argument("--variant", default="lattice_pad0")
    a = ap.parse_intermixed_args()
    if a.mode == "params":
        Path(a.rest[0]).write_text(yaml.safe_dump(build_params(a.variant), sort_keys=False), encoding="utf-8")
    else:
        run(a.variant, a.rest or ["O_OUT->O_IN", "M_E->Q2"])


if __name__ == "__main__":
    main()
