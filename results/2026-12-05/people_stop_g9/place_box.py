"""G9 관제 판의 상자 놓기: v7_corridor_box.yaml의 상자(같은 자리 · 크기 · 방향)를 Gazebo에 놓고, 놓은 시뮬 시각을 적는다.
  python3 place_box.py --out RUN/box_placed.json [--when start|entry]
start(기본): pode1 실제 위치(/pode1/sim/truth)가 처음 들어오고 START_WAIT_S(시뮬 1 s) 뒤에 놓는다. 관제가 뜨기 전이라 로봇은 O_IN에 서 있다.
entry: pode1 중심이 가운데 통로에 들어서(x >= ENTRY_X, y가 통로 띠 안) 상자 중심에서 CLEARANCE_M보다 멀 때 놓는다.
일정 노드(sim_obstacles)를 쓰지 않는 까닭은 같은 폴더 README.md 1절. 시각은 truth 머리글의 시뮬 시각이다.
"""
from __future__ import annotations

import argparse
import json
import math
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
SCHEDULE = ROOT / "sim" / "fleet_gz_sim" / "obstacles" / "v7_corridor_box.yaml"
NAME = "g9_box"
ROBOT = "pode1"
ENTRY_X = 0.55  # 상자 중심 x 0.952에서 0.40 m 앞(일정 노드의 놓기 거리 0.35보다 멀다)
CORRIDOR_Y = (0.404, 0.754)  # 가운데 통로 띠(tools/nav_bench/people_stop.yaml corridor_band)
CLEARANCE_M = 0.35  # sim_obstacles의 clearance_m 기본값과 같다
TRIES = 20
CALL_LIMIT_S = 5.0
START_WAIT_S = 1.0  # start: 첫 truth 뒤 이만큼(시뮬 s) 기다려 bag이 truth를 받기 시작한 뒤에 놓는다(판정 창 시작 공백 0.1 s)
AFTER_WAIT_S = 2.0  # 놓였다는 답 뒤 새 truth를 기다리는 상한(벽시계 s)


def box_of(schedule=SCHEDULE, layout="v7"):
    """일정 파일의 첫 상자(Obstacle)와 크기(m). 일정 노드와 같은 계산(fleet_gz_sim.obstacles)을 쓴다."""
    from fleet_core.traffic.site import load_site
    from fleet_gz_sim.obstacles import load_schedule
    plan = load_schedule(schedule, load_site(layout))
    return plan.obstacles[0], tuple(plan.size_m)


def ready(when: str, x: float, y: float, box, since_first_s: float = 0.0) -> bool:
    """지금 놓아도 되는가. start는 첫 truth 뒤 START_WAIT_S가 지났을 때, entry는 통로에 들어서고 상자에서 CLEARANCE_M보다 멀 때."""
    if when == "start":
        return since_first_s >= START_WAIT_S
    inside = ENTRY_X <= x < box.x and CORRIDOR_Y[0] <= y <= CORRIDOR_Y[1]
    return inside and math.dist((x, y), (box.x, box.y)) > CLEARANCE_M


def record(when, box, size, call_t, ok_t, robot_xy, tries, after_xy=None, fresh=True) -> dict:
    """sim_t_call: 첫 생성 호출 직전 시각(접촉 창의 시작), sim_t: 놓였다는 답 뒤 처음 받은 truth 시각.
    robot_box_m_call/after: 호출 직전 · 놓인 직후 로봇 중심과 상자 중심 거리(entry의 0.35 m는 호출 직전에만 본다).
    after_truth: 답 뒤 AFTER_WAIT_S 안에 새 truth를 받았는가(거짓이면 sim_t · after는 호출 직전 값이다)."""
    after_xy = robot_xy if after_xy is None else after_xy
    return {"mode": when, "name": NAME, "x": box.x, "y": box.y, "yaw": box.yaw,
            "size_m": list(size), "sim_t_call": call_t, "sim_t": ok_t, "after_truth": fresh,
            "robot_xy": list(robot_xy), "robot_xy_after": list(after_xy),
            "robot_box_m_call": round(math.dist(robot_xy, (box.x, box.y)), 4),
            "robot_box_m_after": round(math.dist(after_xy, (box.x, box.y)), 4), "tries": tries}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--out", required=True)
    parser.add_argument("--when", choices=("start", "entry"), default="start")
    args = parser.parse_args(argv)
    import rclpy
    from fleet_gz_sim.arena import WORLD
    from fleet_gz_sim.obstacles import reply_ok, spawn_argv
    from nav_msgs.msg import Odometry
    from rclpy.qos import qos_profile_sensor_data

    box, size = box_of()
    rclpy.init()
    node = rclpy.create_node("g9_place_box")
    last = {"n": 0}

    def on_truth(msg):
        p = msg.pose.pose.position
        last["t"] = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        last["xy"] = (p.x, p.y)
        last.setdefault("first_t", last["t"])
        last["n"] += 1

    node.create_subscription(Odometry, f"/{ROBOT}/sim/truth", on_truth, qos_profile_sensor_data)
    argv_spawn = spawn_argv(WORLD, NAME, box, size)
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
            if "xy" in last and ready(args.when, *last["xy"], box, last["t"] - last["first_t"]):
                break
        call_t, robot_xy = last["t"], last["xy"]
        for tries in range(1, TRIES + 1):
            done = subprocess.run(argv_spawn, capture_output=True, text=True, timeout=CALL_LIMIT_S)
            if done.returncode == 0 and reply_ok(done.stdout):
                break
            print(f"spawn try {tries} failed: {(done.stdout + done.stderr).strip()}", flush=True)
            time.sleep(1.0)
        else:
            print("box not placed", flush=True)
            return 1
        # 호출하는 동안 쌓인 truth를 비우고, 그 뒤 새로 온 truth(호출 직전보다 새것)로 놓인 직후를 적는다
        seen = -1
        while seen != last["n"]:
            seen = last["n"]
            rclpy.spin_once(node, timeout_sec=0.0)
        deadline = time.monotonic() + AFTER_WAIT_S
        while time.monotonic() < deadline and (last["n"] == seen or last["t"] <= call_t):
            rclpy.spin_once(node, timeout_sec=0.05)
        fresh = last["n"] != seen and last["t"] > call_t
        ok_t, after_xy = (last["t"], last["xy"]) if fresh else (call_t, robot_xy)
        if not fresh:
            print(f"no new truth within {AFTER_WAIT_S:g} s after the box landed", flush=True)
        out = record(args.when, box, size, call_t, ok_t, robot_xy, tries, after_xy, fresh)
        Path(args.out).write_text(json.dumps(out, indent=2) + "\n", encoding="utf-8")
        print(f"{NAME} placed at ({box.x:.3f}, {box.y:.3f}) sim {out['sim_t']:.2f} s, "
              f"robot at ({robot_xy[0]:.3f}, {robot_xy[1]:.3f})", flush=True)
        return 0
    except KeyboardInterrupt:
        print("stopped before placing", flush=True)
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    sys.exit(main())
