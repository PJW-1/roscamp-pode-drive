#!/usr/bin/env python3
"""로봇을 움직이지 않고 Nav2 planner의 계획 시간 · CPU · 경로 길이를 잰다(NavFn과 Smac State Lattice 비교).

map_server + planner_server + lifecycle_manager + 고정 TF(map -> base_footprint)만 이 프로세스가 띄우고,
자주 가는 구간 쌍마다 compute_path_to_pose를 N번 부른다. controller · 바퀴 · scan은 쓰지 않는다.
    python3 plan_bench.py --planner navfn --out logs/plan_bench/navfn
    python3 plan_bench.py --planner smac_lattice --scene f_cart --n 30 --out logs/plan_bench/smac_fcart
    python3 plan_bench.py --planner smac_lattice --rate 1 --duration 300 --out ...  (1 Hz로 계속, 동시 측정용)
ROS_DOMAIN_ID는 부르는 쪽이 정한다(로봇 도메인 6 · 12는 거절한다). 노드는 namespace 없이 뜬다.

설정: pode_nav_config의 nav2_params.yaml(로봇이 쓰는 값)에서 map_server · planner_server · global_costmap만 쓴다.
global costmap은 static_layer + inflation_layer만 둔다(scan이 없어 obstacle_layer를 빼고, keepout 필터도 없다).
장면(--scene)의 상자는 지도 사본에 칠한다(정적 장애물로 본다. 라이다 장애물 층과 같지는 않다).
smac_lattice는 nav2.launch.py smac_lattice:=true와 같은 함수(with_smac_lattice)로 덮는다.

결과(--out): plans.csv(부를 때마다, kind = startup_fail(시작 첫 성공 전에 실패한 호출, 1 s 간격 최대 60번) ·
startup(시작 첫 성공) · first(새 goal 첫 호출) · replan(같은 goal 재계획), t_wall = 부른 시각 epoch),
summary.csv · summary.json(쌍마다 · 전체. plans · ok · plan_p95 · plan_max는 startup · first · replan을 넣고,
startup_fail은 startup_fails로 따로 센다), paths.json(쌍마다 첫 경로), params.yaml(띄운 설정), sysinfo.txt,
ready("<이 프로세스 pid> <시작 첫 계획이 성공한 epoch>", 60번 안에 성공하지 못하면 만들지 않고 종료 코드 1),
서버 로그 *.log. 버리는 호출(warmup)은 없다. 출력 폴더가 이미 있으면 시작하지 않는다.
"""
import argparse
import csv
import importlib.util
import json
import math
import os
import platform
import signal
import statistics
import subprocess
import sys
import time
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
PLANNER = "GridBased"
ROBOT_DOMAINS = ("6", "12")
# 자주 가는 구간 쌍(관제 지도 fleet_map_v7의 지점 이름). 방향은 지점의 yaw_deg, 없으면 출발 -> 도착 방향
# 로봇에는 fleet_core가 없어 쓰는 지점만 베껴 둔다(시험이 fleet_map_v7.yaml과 같은지 본다)
NODES = {
    "O_IN": {"x": 0.49, "y": 0.625, "yaw_deg": 110},
    "O_OUT": {"x": 0.18, "y": 0.62},
    "M_E": {"x": 1.645, "y": 0.55},
    "Q2": {"x": 1.66, "y": 0.15, "yaw_deg": 0},
    "E-1": {"x": 0.12, "y": 0.24, "yaw_deg": 90},
    "E-3": {"x": 0.64, "y": 0.24, "yaw_deg": 90},
}
PAIRS = ["O_OUT:E-3", "E-3:O_OUT", "E-1:Q2", "Q2:E-1", "E-3:Q2", "O_IN:M_E", "M_E:Q2", "O_OUT:O_IN"]
# 정적 장면: 상자 [x0, y0, x1, y1](map 틀). Gazebo 장면의 장애물과 같은 자리 · 크기
# f_cart: 통로 안 카트(gz_demo demo_cart, 0.14 x 0.09, (0.85, 0.689)), hall_cart: 넓은 곳 카트(demo_cart_hall,
# (0.60, 0.44)), e3_posts: E-3 근처 기둥 둘(e3_box의 post_sw 반지름 0.02 (0.50, 0.09), post_ne 0.015 (0.685, 0.345))
SCENES = {
    "empty": [],
    "f_cart": [[0.78, 0.6445, 0.92, 0.7335]],
    "hall_cart": [[0.53, 0.395, 0.67, 0.485]],
    "e3_posts": [[0.48, 0.07, 0.52, 0.11], [0.67, 0.33, 0.70, 0.36]],
}


# ---- 순수 함수(시험이 부른다) ----
def path_length(points) -> float:
    return sum(math.dist(a, b) for a, b in zip(points, points[1:], strict=False))


def percentile(values, q):
    """가장 가까운 순위(nearest rank) 백분위. 빈 목록이면 None."""
    if not values:
        return None
    ordered = sorted(values)
    rank = max(1, math.ceil(q / 100.0 * len(ordered)))
    return ordered[rank - 1]


def pair_poses(nodes: dict, pair: str):
    """'A:B' -> ((x, y, yaw), (x, y, yaw)). yaw_deg가 없는 지점은 A -> B 방향을 쓴다."""
    a, b = pair.split(":")
    if a not in nodes or b not in nodes:
        raise ValueError(f"unknown node in pair {pair!r}")
    pa, pb = nodes[a], nodes[b]
    heading = math.atan2(pb["y"] - pa["y"], pb["x"] - pa["x"])

    def yaw(node):
        return math.radians(node["yaw_deg"]) if "yaw_deg" in node else heading
    return (pa["x"], pa["y"], yaw(pa)), (pb["x"], pb["y"], yaw(pb))


def bench_params(nav2: dict, planner: str, owners=None, smac_overlay=None, smac_dir=None,
                 lattice_file: str | None = None, extra: dict | None = None) -> dict:
    """nav2_params에서 이 측정이 띄우는 노드의 설정만 골라 namespace 없이 고친다."""
    import copy
    data = copy.deepcopy(nav2)
    if planner == "smac_lattice":
        overlay = copy.deepcopy(smac_overlay)
        if lattice_file:
            overlay["planner_server"]["ros__parameters"][PLANNER]["lattice_file"] = lattice_file
        owners.with_smac_lattice(data, overlay, smac_dir)
    elif planner != "navfn":
        raise ValueError(f"planner must be navfn or smac_lattice, got {planner!r}")
    data["planner_server"]["ros__parameters"][PLANNER].update(extra or {})
    gc = data["global_costmap"]["global_costmap"]["ros__parameters"]
    gc["plugins"] = [p for p in gc["plugins"] if p in ("static_layer", "inflation_layer")]
    gc.pop("obstacle_layer", None)
    gc.pop("keepout_filter", None)
    gc.pop("filters", None)
    gc["static_layer"]["map_topic"] = "/map"
    out = {"planner_server": data["planner_server"], "global_costmap": data["global_costmap"]}
    out["map_server"] = {"ros__parameters": {"topic_name": "map", "frame_id": "map"}}
    return out


def parse_sets(items) -> dict:
    """['rotation_penalty=1.0', ...] -> {'rotation_penalty': 1.0}."""
    out = {}
    for item in items:
        key, sep, value = item.partition("=")
        if not sep or not key:
            raise ValueError(f"--set needs KEY=VALUE, got {item!r}")
        out[key] = yaml.safe_load(value)
    return out


def paint_boxes(pgm: bytes, meta: dict, boxes) -> bytes:
    """P5 지도의 상자에 걸친 칸을 점유(0)로 칠한 사본."""
    parts = pgm.split(maxsplit=4)
    if parts[0] != b"P5":
        raise ValueError("map must be a binary P5 pgm")
    width, height, top = int(parts[1]), int(parts[2]), int(parts[3])
    pixels = bytearray(parts[4][:width * height])
    if len(pixels) != width * height or top > 255:
        raise ValueError("unsupported pgm")
    res = float(meta["resolution"])
    ox, oy = float(meta["origin"][0]), float(meta["origin"][1])
    for x0, y0, x1, y1 in boxes:
        for col in range(width):
            cx0, cx1 = ox + col * res, ox + (col + 1) * res
            if cx1 <= x0 or cx0 >= x1:
                continue
            for row in range(height):
                cy1 = oy + (height - row) * res
                cy0 = cy1 - res
                if cy1 <= y0 or cy0 >= y1:
                    continue
                pixels[row * width + col] = 0
    return b"P5\n%d %d\n%d\n" % (width, height, top) + bytes(pixels)


def kinds(n):
    """쌍 하나를 n번 부를 때 각 호출의 종류: 새 goal의 첫 호출, 그 뒤 같은 goal 재계획."""
    return ["first"] + ["replan"] * (n - 1) if n > 0 else []


def duration_step(k, n_pairs, replans):
    """계속 판의 k번째 호출 -> (쌍 번호, 종류). 한 쌍에 replans번 머문다(행동 트리의 같은 goal 재계획)."""
    return (k // replans) % n_pairs, ("first" if k % replans == 0 else "replan")


STARTUP_FAIL = "startup_fail"


def _judged(rows):
    """판정에 넣는 호출(startup · first · replan). startup_fail은 기록만 하고 따로 센다."""
    return [r for r in rows if r["kind"] != STARTUP_FAIL]


def _ms(rows, kind=None):
    return [r["planning_ms"] for r in rows if r["ok"] and (kind is None or r["kind"] == kind)]


def totals(rows):
    """판 전체 요약. plans · ok · plan_p95 · plan_max는 시작 첫 계획 · 첫 호출 · 재계획을
    모두 넣는다(기준 P1 · P2). 시작 첫 성공 전 실패(startup_fail)는 startup_fails로 따로 센다."""
    fails = len(rows) - len(_judged(rows))
    rows = _judged(rows)
    allms, first, replan, start = _ms(rows), _ms(rows, "first"), _ms(rows, "replan"), \
        _ms(rows, "startup")
    return {
        "plans": len(rows), "ok": sum(bool(r["ok"]) for r in rows), "startup_fails": fails,
        "plan_p50_ms": percentile(allms, 50), "plan_p95_ms": percentile(allms, 95),
        "plan_max_ms": max(allms) if allms else None,
        "startup_ms": start[0] if start else None,
        "first_p95_ms": percentile(first, 95), "first_max_ms": max(first) if first else None,
        "replan_p95_ms": percentile(replan, 95), "replan_max_ms": max(replan) if replan else None,
    }


def totals_pass(total) -> bool:
    """기준 P1: 시작 첫 계획이 성공했고 판정 호출이 모두 성공."""
    return total["startup_ms"] is not None and total["plans"] > 0 and total["ok"] == total["plans"]


def ready_line(pid, t) -> str:
    """ready 파일 내용: 이 프로세스와 시작 첫 계획 성공 시각을 묶는다
    (이전 판의 파일과 헷갈리지 않게)."""
    return f"{pid} {t:.3f}\n"


def ready_matches(text, pid, since) -> bool:
    """ready 파일이 pid 프로세스가 since(epoch) 뒤에 쓴 것인가."""
    parts = text.split()
    try:
        return len(parts) == 2 and int(parts[0]) == pid and float(parts[1]) >= since
    except ValueError:
        return False


def summarize(rows):
    """plans.csv 줄 -> 쌍마다 요약(성공한 계획만 시간 · 길이 통계, startup_fail은 넣지 않는다).
    first_ms는 첫 호출의 최대."""
    by_pair = {}
    for r in _judged(rows):
        by_pair.setdefault(r["pair"], []).append(r)
    out = []
    for pair, items in by_pair.items():
        ok = [r for r in items if r["ok"]]
        ms = _ms(items)
        first, replan = _ms(items, "first"), _ms(items, "replan")
        wall = [r["wall_ms"] for r in ok]
        cpu = [r.get("cpu_ms_per_plan") for r in items if r.get("cpu_ms_per_plan") is not None]
        out.append({
            "pair": pair, "n": len(items), "ok": len(ok),
            "plan_p50_ms": percentile(ms, 50), "plan_p95_ms": percentile(ms, 95),
            "plan_max_ms": max(ms) if ms else None,
            "first_ms": max(first) if first else None,
            "replan_p95_ms": percentile(replan, 95),
            "replan_max_ms": max(replan) if replan else None,
            "wall_p95_ms": percentile(wall, 95),
            "length_m": statistics.median([r["length_m"] for r in ok]) if ok else None,
            "poses": statistics.median([r["poses"] for r in ok]) if ok else None,
            "cpu_ms_per_plan": cpu[0] if cpu else None,
        })
    return out


# ---- 프로세스 ----
def _owners():
    share = _share("pode_nav_config")
    spec = importlib.util.spec_from_file_location("pode_nav_params",
                                                  share / "launch" / "pode_nav_params.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module, share


def _share(package) -> Path:
    from ament_index_python.packages import get_package_share_directory
    return Path(get_package_share_directory(package))


def _exe(package, name) -> str:
    from ament_index_python.packages import get_package_prefix
    return str(Path(get_package_prefix(package)) / "lib" / package / name)


def _ticks(pid) -> int:
    fields = Path(f"/proc/{pid}/stat").read_text().rsplit(")", 1)[1].split()
    return int(fields[11]) + int(fields[12])


def _hwm_kb(pid):
    for line in Path(f"/proc/{pid}/status").read_text().splitlines():
        if line.startswith("VmHWM:"):
            return int(line.split()[1])
    return None


def _start(out: Path, params_file: Path, map_yaml: Path):
    ros = ["--ros-args", "--params-file", str(params_file), "--log-level", "warn"]
    specs = {
        "map_server": [_exe("nav2_map_server", "map_server"), *ros,
                       "-p", f"yaml_filename:={map_yaml}"],
        "planner_server": [_exe("nav2_planner", "planner_server"), *ros],
        "lifecycle_manager": [_exe("nav2_lifecycle_manager", "lifecycle_manager"), "--ros-args",
                              "-r", "__node:=lifecycle_manager_plan_bench",
                              "-p", "autostart:=true",
                              "-p", "node_names:=['map_server', 'planner_server']"],
        "tf": [_exe("tf2_ros", "static_transform_publisher"), "--frame-id", "map",
               "--child-frame-id", "base_footprint"],
    }
    procs = {}
    for name, cmd in specs.items():
        log = open(out / f"{name}.log", "w")  # noqa: SIM115 (끝날 때 닫는다)
        procs[name] = (subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT,
                                        start_new_session=True), log)
    return procs


def _stop(procs):
    for proc, _ in procs.values():
        if proc.poll() is None:
            os.killpg(proc.pid, signal.SIGINT)
    deadline = time.monotonic() + 10
    for proc, log in procs.values():
        try:
            proc.wait(timeout=max(0.1, deadline - time.monotonic()))
        except subprocess.TimeoutExpired:
            os.killpg(proc.pid, signal.SIGKILL)
            proc.wait()
        log.close()


def _pose(node, xyt):
    from geometry_msgs.msg import PoseStamped
    p = PoseStamped()
    p.header.frame_id = "map"
    p.header.stamp = node.get_clock().now().to_msg()
    p.pose.position.x, p.pose.position.y = float(xyt[0]), float(xyt[1])
    p.pose.orientation.z, p.pose.orientation.w = math.sin(xyt[2] / 2), math.cos(xyt[2] / 2)
    return p


def _plan(node, client, start, goal, timeout_s=5.0):
    import rclpy
    from nav2_msgs.action import ComputePathToPose
    req = ComputePathToPose.Goal()
    req.start, req.goal = _pose(node, start), _pose(node, goal)
    req.planner_id, req.use_start = PLANNER, True
    t0 = time.perf_counter()
    sent = client.send_goal_async(req)
    rclpy.spin_until_future_complete(node, sent, timeout_sec=timeout_s)
    handle = sent.result()
    if handle is None or not handle.accepted:
        return None, (time.perf_counter() - t0) * 1000
    done = handle.get_result_async()
    rclpy.spin_until_future_complete(node, done, timeout_sec=timeout_s)
    wall_ms = (time.perf_counter() - t0) * 1000
    return (done.result().result if done.result() else None), wall_ms


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--planner", choices=["navfn", "smac_lattice"], required=True)
    ap.add_argument("--lattice", help="smac_lattice: params/smac_lattice 안 동작 조각 파일 이름"
                                      "(비면 smac_lattice.yaml의 값)")
    ap.add_argument("--set", action="append", default=[], metavar="KEY=VALUE",
                    help="planner GridBased 값 덮기(비교용, 여러 번). 값은 yaml로 읽는다")
    ap.add_argument("--map", default=str(HERE / "maps" / "arena_v7_a.yaml"))
    ap.add_argument("--fleet-map", help="지점을 읽을 관제 지도 yaml(비면 이 파일의 NODES)")
    ap.add_argument("--pairs", default=",".join(PAIRS))
    ap.add_argument("--scene", choices=sorted(SCENES), default="empty")
    ap.add_argument("--n", type=int, default=20, help="쌍마다 잴 횟수")
    ap.add_argument("--replans", type=int, default=5,
                    help="--duration 판에서 한 쌍(같은 goal)에 머무는 호출 수(첫 호출 포함)")
    ap.add_argument("--rate", type=float, default=0.0,
                    help="부르는 주기(Hz). 0이면 끝나는 대로 바로 다음(가장 무거운 부하)")
    ap.add_argument("--duration", type=float, default=0.0,
                    help="0보다 크면 이 초 동안 계속 부른다(--n 대신). 쌍마다 --replans번")
    ap.add_argument("--out", required=True)
    args = ap.parse_args(argv)
    if os.environ.get("ROS_DOMAIN_ID", "0") in ROBOT_DOMAINS:
        sys.exit(f"ROS_DOMAIN_ID={os.environ['ROS_DOMAIN_ID']} is a robot domain; use another")

    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=False)
    owners, share = _owners()
    nav2 = yaml.safe_load((share / "params" / "nav2_params.yaml").read_text(encoding="utf-8"))
    smac_dir = share / "params" / "smac_lattice"
    overlay = yaml.safe_load((smac_dir / "smac_lattice.yaml").read_text(encoding="utf-8"))
    extra = parse_sets(args.set)
    params = bench_params(nav2, args.planner, owners, overlay, smac_dir, args.lattice, extra)
    params_file = out / "params.yaml"
    params_file.write_text(yaml.safe_dump(params, sort_keys=False), encoding="utf-8")

    map_yaml = Path(args.map)
    if SCENES[args.scene]:
        meta = yaml.safe_load(map_yaml.read_text(encoding="utf-8"))
        image = (map_yaml.parent / meta["image"]).read_bytes()
        (out / "scene_map.pgm").write_bytes(paint_boxes(image, meta, SCENES[args.scene]))
        meta["image"] = "scene_map.pgm"
        map_yaml = out / "scene_map.yaml"
        map_yaml.write_text(yaml.safe_dump(meta, sort_keys=False), encoding="utf-8")

    nodes = (yaml.safe_load(Path(args.fleet_map).read_text(encoding="utf-8"))["nodes"]
             if args.fleet_map else NODES)
    pairs = [(p, *pair_poses(nodes, p)) for p in args.pairs.split(",") if p]

    with open(out / "sysinfo.txt", "w") as f:
        f.write(f"host {platform.node()} {platform.machine()} date {time.strftime('%F %T')}\n")
        f.write(f"planner {args.planner} lattice {args.lattice or '(yaml)'} set {extra} "
                f"scene {args.scene} "
                f"n {args.n} replans {args.replans} rate {args.rate} "
                f"duration {args.duration}\n")
        f.write(f"map {args.map} domain {os.environ.get('ROS_DOMAIN_ID', '0')} "
                f"nproc {os.cpu_count()} loadavg {os.getloadavg()}\n")

    import rclpy
    from nav2_msgs.action import ComputePathToPose
    from rclpy.action import ActionClient
    procs = _start(out, params_file, map_yaml)
    rclpy.init()
    node = rclpy.create_node("plan_bench_client")
    rows, paths = [], {}
    try:
        client = ActionClient(node, ComputePathToPose, "compute_path_to_pose")
        if not client.wait_for_server(timeout_sec=60.0):
            raise RuntimeError("compute_path_to_pose did not come up (see planner_server.log)")
        pid = procs["planner_server"][0].pid
        hz = os.sysconf("SC_CLK_TCK")  # /proc stat의 utime · stime 단위(틱/초)
        def call(pair, start, goal, i, kind):
            t_wall = time.time()
            result, wall_ms = _plan(node, client, start, goal)
            ok = result is not None and len(result.path.poses) > 1
            pts = [(p.pose.position.x, p.pose.position.y) for p in result.path.poses] if ok else []
            planning = result.planning_time if result is not None else None
            row = {"pair": pair, "i": i, "kind": kind, "t_wall": round(t_wall, 3), "ok": ok,
                   "error_code": getattr(result, "error_code", None) if result else None,
                   "planning_ms": (planning.sec * 1000 + planning.nanosec / 1e6)
                   if planning is not None else None,
                   "wall_ms": wall_ms, "length_m": path_length(pts), "poses": len(pts)}
            if ok and pair not in paths:
                paths[pair] = [[round(x, 4), round(y, 4)] for x, y in pts]
            return row

        def paced(t_start, k):
            if args.rate > 0:
                wait = t_start + k / args.rate - time.monotonic()
                if wait > 0:
                    time.sleep(wait)

        # 시작 첫 계획: 첫 성공은 startup(판정에 넣는다), 그 전 실패는 startup_fail(따로 센다)
        first, started = pairs[0], False
        for _ in range(60):
            row = call(first[0], first[1], first[2], -1, "startup")
            started = row["ok"]
            if not started:
                row["kind"] = STARTUP_FAIL
            rows.append(row)
            if started:
                break
            time.sleep(1.0)
        if started:  # 다른 측정이 이 파일을 기다린다(이름을 바꿔 한 번에 나타나게)
            (out / "ready.tmp").write_text(ready_line(os.getpid(), time.time()))
            (out / "ready.tmp").rename(out / "ready")
        else:
            print("no successful plan within 60 tries", file=sys.stderr)

        if started and args.duration > 0:
            t0, k, c0, mine = time.monotonic(), 0, _ticks(pid), []
            while time.monotonic() - t0 < args.duration:
                index, kind = duration_step(k, len(pairs), max(1, args.replans))
                pair, start, goal = pairs[index]
                paced(t0, k)
                mine.append(call(pair, start, goal, k, kind))
                k += 1
            cpu = (_ticks(pid) - c0) / hz * 1000 / max(1, k)
            for r in mine:
                r["cpu_ms_per_plan"] = cpu
            rows += mine
        elif started:
            for pair, start, goal in pairs:
                t0, c0, mine = time.monotonic(), _ticks(pid), []
                for i, kind in enumerate(kinds(args.n)):
                    paced(t0, i)
                    mine.append(call(pair, start, goal, i, kind))
                cpu = (_ticks(pid) - c0) / hz * 1000 / max(1, args.n)
                for r in mine:
                    r["cpu_ms_per_plan"] = cpu
                rows += mine
        hwm = _hwm_kb(pid)
    finally:
        node.destroy_node()
        rclpy.shutdown()
        _stop(procs)

    fields = ["pair", "i", "kind", "t_wall", "ok", "error_code", "planning_ms", "wall_ms", "length_m", "poses",
              "cpu_ms_per_plan"]
    with open(out / "plans.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=fields)
        w.writeheader()
        w.writerows(rows)
    summary = summarize(rows)
    with open(out / "summary.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(summary[0]) if summary else ["pair"])
        w.writeheader()
        w.writerows(summary)
    total = {"planner": args.planner, "lattice": args.lattice, "set": extra,
             "scene": args.scene, **totals(rows), "planner_vm_hwm_kb": hwm, "pairs": summary}
    (out / "summary.json").write_text(json.dumps(total, indent=1), encoding="utf-8")
    (out / "paths.json").write_text(json.dumps(paths), encoding="utf-8")
    for s in summary:
        print(f"{s['pair']:12s} ok {s['ok']}/{s['n']} p50 {s['plan_p50_ms']} p95 "
              f"{s['plan_p95_ms']} max {s['plan_max_ms']} len {s['length_m']}")
    print(f"all: ok {total['ok']}/{total['plans']} startup_fails {total['startup_fails']} "
          f"p95 {total['plan_p95_ms']} "
          f"max {total['plan_max_ms']} ms (startup {total['startup_ms']}, first max "
          f"{total['first_max_ms']}, replan max {total['replan_max_ms']}), "
          f"planner VmHWM {hwm} kB -> {out}")
    return 0 if totals_pass(total) else 1


if __name__ == "__main__":
    sys.exit(main())
