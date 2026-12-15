#!/usr/bin/env python3
"""서 있는 Nav2 컨테이너의 CPU를 bond 설정별로 잰다(PC, 가짜 tf · odom · scan. 비율만 본다).

    ROS_DOMAIN_ID=75 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST python3 nav_bond_bench.py <결과 csv> <칸...>

칸: default(Nav2 기본), node_1s(노드 박동만 1 s), off(bond 끔), lean(nav_lean:=true).
node_1s와 off는 launch 사본을 임시 폴더에 만들어 bond 값만 바꾼다.
"""
import csv
import math
import os
import shutil
import signal
import subprocess
import sys
import tempfile
import threading
import time
from pathlib import Path

import rclpy
from bond.msg import Status
from geometry_msgs.msg import TransformStamped
from lifecycle_msgs.srv import GetState
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage

from bench import KIT, NS, Inputs, cpu_s, stop

SETTLE_S, WINDOW_S = 25.0, 30.0
CELLS = {"default": "", "node_1s": "1.0", "off": "off", "lean": ""}
PATCH = [
    ("import sys\n", 'import os\nimport sys\n_b = os.environ.get("BOND", "")\n'
     'BOND_M = {"bond_timeout": 0.0} if _b == "off" else {}\n'
     'BOND_N = [{"bond_heartbeat_period": 0.0 if _b == "off" else float(_b)}] if _b else []\n'),
    ('"node_names": nodes}', '"node_names": nodes, **BOND_M}'),
    ('return [{"bond_heartbeat_period": BOND_PERIOD_S}] if lean else []',
     'return BOND_N + ([{"bond_heartbeat_period": BOND_PERIOD_S}] if lean else [])')]


class NavInputs(Inputs):
    """map -> odom은 AMCL이 낸다. 사방 1 m인 스캔을 10 Hz로 더한다."""

    def __init__(self):
        super().__init__()
        self.empty = False
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.static = self.node.create_publisher(TFMessage, "tf_static", latched)
        t = TransformStamped()
        t.header.frame_id, t.child_frame_id = "base_footprint", "rplidar_link"
        t.transform.translation.z, t.transform.rotation.w = 0.1, 1.0
        self.static.publish(TFMessage(transforms=[t]))
        self.scan = self.node.create_publisher(LaserScan, "scan", qos_profile_sensor_data)
        self.node.create_timer(0.1, self.send_scan)
        self.bonds = 0
        self.clients = [self.node.create_client(GetState, f"{n}/get_state")
                        for n in ("amcl", "controller_server", "bt_navigator")]

    def send(self, parent, child, ahead=0.0):
        if parent != "map":
            super().send(parent, child, ahead)

    def send_scan(self):
        m = LaserScan(angle_min=-math.pi, angle_max=math.pi, angle_increment=2 * math.pi / 720,
                      range_min=0.05, range_max=12.0, ranges=[1.0] * 720)
        m.header.frame_id = "rplidar_link"
        m.header.stamp = self.node.get_clock().now().to_msg()
        self.scan.publish(m)

    def states(self):
        out = []
        for c in self.clients:
            if not c.wait_for_service(5):
                out.append("none")
                continue
            f, end = c.call_async(GetState.Request()), time.monotonic() + 5
            while not f.done() and time.monotonic() < end:
                time.sleep(0.02)
            out.append(f.result().current_state.label if f.done() else "timeout")
        return out

    def bond_hz(self, seconds=5.0):
        self.bonds = 0

        def count(_):
            self.bonds += 1
        sub = self.node.create_subscription(Status, "bond", count, 500)
        time.sleep(seconds)
        self.node.destroy_subscription(sub)
        return self.bonds / seconds


def patched_launch(tmp):
    from ament_index_python.packages import get_package_share_directory
    folder = Path(tmp) / "launch"
    shutil.copytree(Path(get_package_share_directory("pode_nav_config")) / "launch", folder)
    path = folder / "nav2.launch.py"
    text = path.resolve().read_text(encoding="utf-8")
    for old, new in PATCH:
        assert text.count(old) == 1, (text.count(old), old)
        text = text.replace(old, new)
    path.unlink()
    path.write_text(text, encoding="utf-8")
    return path


def container(group):
    rows = subprocess.run(["ps", "-o", "pid=,args=", "-s", str(group)], capture_output=True,
                          text=True).stdout.splitlines()
    return [int(r.split()[0]) for r in rows if "component_container_isolated" in r]


def run_cell(name, turn, launch, params, inputs, rows):
    maps = f"{KIT}/maps"
    log = open(f"raw/nav_{name}_{turn}.log", "w")
    p = subprocess.Popen(
        ["ros2", "launch", str(launch), f"namespace:={NS[1:]}", "use_composition:=true",
         f"map:={maps}/arena_v7_a1.yaml", f"map_fine:={maps}/arena_v7_fine.yaml",
         f"keepout_mask:={maps}/arena_v7_keepout.yaml", f"params_file:={params}/nav2_params.yaml",
         "initial_x:=0.64", "initial_y:=0.10", "initial_yaw:=1.5708", "log_level:=warn",
         f"nav_lean:={str(name == 'lean').lower()}"],
        env={**os.environ, "BOND": CELLS[name]}, start_new_session=True, stdout=log, stderr=log)
    try:
        time.sleep(SETTLE_S)
        states, pids = inputs.states(), container(p.pid)
        assert len(pids) == 1, pids
        start, t0 = cpu_s(pids), time.monotonic()
        time.sleep(WINDOW_S)
        cpu = 100 * (cpu_s(pids) - start) / (time.monotonic() - t0)
        rows.writerow([name, turn, round(cpu, 2), round(inputs.bond_hz(), 1), "/".join(states)])
        print(time.strftime("%T"), name, turn, round(cpu, 2), states, flush=True)
    finally:
        stop(p.pid, signal.SIGINT)
        try:
            p.wait(15)
        except subprocess.TimeoutExpired:
            pass
        stop(p.pid, signal.SIGKILL)
        time.sleep(2)


def main():
    sys.path.insert(0, KIT)
    import make_params
    rclpy.init()
    inputs = NavInputs()
    threading.Thread(target=rclpy.spin, args=(inputs.node,), daemon=True).start()
    with tempfile.TemporaryDirectory() as tmp, open(sys.argv[1], "w", newline="") as out:
        make_params.write_params(0.12, Path(tmp) / "params")
        launch = patched_launch(tmp)
        rows = csv.writer(out, lineterminator="\n")
        rows.writerow(["cell", "turn", "container_cpu_percent", "bond_hz", "states"])
        cells = sys.argv[2:]
        for turn, order in enumerate((cells, cells[::-1]), 1):
            for name in order:
                run_cell(name, turn, launch, f"{tmp}/params", inputs, rows)
                out.flush()


if __name__ == "__main__":
    main()
