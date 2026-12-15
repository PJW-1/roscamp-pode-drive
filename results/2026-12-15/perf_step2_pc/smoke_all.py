#!/usr/bin/env python3
"""실물 판에서 켤 묶음(FSM_LEAN은 뺌)이 PC에서 함께 뜨는지 본다(Nav2 컨테이너 + 자세 중계 + aisle_first + pode_fsm, 가짜 입력).

    ROS_DOMAIN_ID=75 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST python3 smoke_all.py <결과 csv>

끔 → 켬 한 번씩. FSM이 IDLE인지, 상태 간격, 자세 중계 횟수와 가장 긴 간격을 적는다. 움직임은 없다.
"""
import csv
import os
import signal
import subprocess
import sys
import tempfile
import threading
import time
from pathlib import Path

import rclpy
from fleet_interfaces.msg import RobotState
from pode_pose_relay.msg import PoseRelay
from rclpy.qos import QoSProfile, qos_profile_sensor_data

from bench import KIT, NS, stop
from nav_bond_bench import NavInputs

SETTLE_S, WINDOW_S = 40.0, 30.0


class Watch:
    """토픽이 온 시각을 모은다."""

    def __init__(self, node, kind, topic, qos):
        self.times, self.last = [], None
        node.create_subscription(kind, topic, self.on_msg, qos)

    def on_msg(self, msg):
        self.times.append(time.monotonic())
        self.last = msg

    def rate(self, start):
        t = [x for x in self.times if x >= start]
        if len(t) < 2:
            return 0.0, 0.0
        gaps = [b - a for a, b in zip(t, t[1:])]
        return round((len(t) - 1) / (t[-1] - t[0]), 2), round(1000 * max(gaps), 1)


def run_cell(on, params, inputs, watch, rows):
    flag, maps, env = str(on).lower(), f"{KIT}/maps", {**os.environ}
    name = "all" if on else "off"
    log = open(f"raw/smoke_{name}.log", "w")
    nav = ["ros2", "launch", "pode_nav_config", "nav2.launch.py", f"namespace:={NS[1:]}",
           "use_composition:=true", f"map:={maps}/arena_v7_a1.yaml",
           f"map_fine:={maps}/arena_v7_fine.yaml", f"keepout_mask:={maps}/arena_v7_keepout.yaml",
           f"params_file:={params}/nav2_params.yaml", "initial_x:=0.64", "initial_y:=0.10",
           "initial_yaw:=1.5708", "log_level:=warn", "aisle_first:=true",
           f"nav_lean:={flag}", f"pose_relay:={flag}"]
    fsm = ["ros2", "launch", "pode_fsm", "pode_fsm.launch.py", f"namespace:={NS[1:]}",
           "loc_trust:=false", "initial_x:=0.64", "initial_y:=0.10", "lean_timers:=false",
           *(["pose_relay_topic:=pose_relay"] if on else [])]
    group = [subprocess.Popen(c, env=env, start_new_session=True, stdout=log, stderr=log)
             for c in (nav, fsm)]
    try:
        time.sleep(SETTLE_S)
        start = time.monotonic()
        time.sleep(WINDOW_S)
        state_hz, state_gap = watch["state"].rate(start)
        relay_hz, relay_gap = watch["relay"].rate(start)
        last = watch["state"].last
        row = [name, last.state if last else "none", state_hz, state_gap, relay_hz, relay_gap,
               "/".join(inputs.states())]
        rows.writerow(row)
        print(time.strftime("%T"), row, flush=True)
    finally:
        for sig in (signal.SIGINT, signal.SIGKILL):
            for p in group:
                stop(p.pid, sig)
                try:
                    p.wait(15)
                except subprocess.TimeoutExpired:
                    pass
        watch["state"].last = None
        time.sleep(2)


def main():
    sys.path.insert(0, KIT)
    import make_params
    rclpy.init()
    inputs = NavInputs()
    watch = {"state": Watch(inputs.node, RobotState, "state", qos_profile_sensor_data),
             "relay": Watch(inputs.node, PoseRelay, "pose_relay", QoSProfile(depth=10))}
    threading.Thread(target=rclpy.spin, args=(inputs.node,), daemon=True).start()
    with tempfile.TemporaryDirectory() as tmp, open(sys.argv[1], "w", newline="") as out:
        make_params.write_params(0.12, Path(tmp) / "params")
        rows = csv.writer(out, lineterminator="\n")
        rows.writerow(["cell", "fsm_state", "state_hz", "state_max_gap_ms", "relay_hz",
                       "relay_max_gap_ms", "nav2_states"])
        for on in (False, True):
            run_cell(on, f"{tmp}/params", inputs, watch, rows)
            out.flush()


if __name__ == "__main__":
    main()
