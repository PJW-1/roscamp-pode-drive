#!/usr/bin/env python3
"""서 있는 pode3의 입력(1단계에서 잰 횟수)을 PC에서 흉내 내고 스위치별 프로세스 CPU를 잰다.

    ROS_DOMAIN_ID=75 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST python3 bench.py raw/bench.csv

절대값은 로봇(Pi 4)과 다르다. 끔과 켬의 비율만 본다. Nav2와 관제는 없다.
"""
import csv
import os
import signal
import subprocess
import sys
import threading
import time

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from tf2_msgs.msg import TFMessage

NS, SETTLE_S, WINDOW_S = "/pode3", 12.0, 25.0
TF = ["-r", f"__ns:={NS}", "-r", "/tf:=tf", "-r", "/tf_static:=tf_static"]
KIT = subprocess.run(["git", "rev-parse", "--show-toplevel"], capture_output=True, text=True,
                     cwd=os.path.dirname(os.path.abspath(__file__))).stdout.strip() + "/tools/real_pode"
# 이름: (빈 tf 여부, 중계, 타이머 묶기, C++ 감시)
CELLS = {"off": (True, False, False, False), "no_empty_tf": (False, False, False, False),
         "relay": (False, True, False, False), "all": (False, True, True, True)}
TICK = os.sysconf("SC_CLK_TCK")


class Inputs:
    def __init__(self):
        self.node = rclpy.create_node("inputs", namespace=NS)
        self.empty = True
        self.tf = self.node.create_publisher(TFMessage, "tf", 100)
        self.odom = self.node.create_publisher(Odometry, "odom", qos_profile_sensor_data)
        self.node.create_timer(1 / 30, self.send_odom)
        self.node.create_timer(1 / 10, lambda: self.send("map", "odom", 1.0))  # AMCL은 1.0 s 앞 시각
        self.node.create_timer(1 / 15, lambda: self.empty and self.tf.publish(TFMessage()))

    def send(self, parent, child, ahead=0.0):
        t = TransformStamped()
        now = self.node.get_clock().now().nanoseconds
        t.header.stamp = Time(nanoseconds=now + int(ahead * 1e9)).to_msg()
        t.header.frame_id, t.child_frame_id = parent, child
        t.transform.rotation.w = 1.0
        self.tf.publish(TFMessage(transforms=[t]))

    def send_odom(self):
        self.send("odom", "base_footprint")
        msg = Odometry()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.header.frame_id, msg.child_frame_id = "odom", "base_footprint"
        self.odom.publish(msg)


def commands(relay, lean, cpp):
    cmds = {
        "pode_fsm": ["ros2", "launch", "pode_fsm", "pode_fsm.launch.py", "namespace:=pode3",
                     "loc_trust:=false", f"lean_timers:={str(lean).lower()}"]
        + (["pose_relay_topic:=pose_relay"] if relay else []),
        "aisle_first": ["ros2", "run", "pode_aisle_first", "aisle_first", "--ros-args", *TF]
        + (["-p", "pose_relay_topic:=pose_relay_slow"] if relay else []),
        "cmd_watchdog": ["ros2", "run", "pode_cmd_watchdog", "cmd_watchdog", f"{NS}/cmd_vel"]
        if cpp else ["python3", f"{KIT}/cmd_watchdog.py", f"{NS}/cmd_vel"]}
    if relay:
        cmds["pose_relay"] = ["ros2", "run", "pode_pose_relay", "pose_relay", "--ros-args", *TF]
    return cmds


def worker(root, name):
    """root가 띄운 것 가운데 실제 노드 프로세스(ros2 run · launch 겉껍질은 뺀다)."""
    rows = subprocess.run(["ps", "-o", "pid=,args=", "-s", str(root)], capture_output=True,
                          text=True).stdout.splitlines()
    hits = [r.split(None, 1) for r in rows if "ros2 " not in r.replace("/bin/ros2", "ros2 ")]
    return [int(pid) for pid, args in hits if name in args]


def cpu_s(pids):
    total = 0
    for pid in pids:
        with open(f"/proc/{pid}/stat") as f:
            fields = f.read().rsplit(")", 1)[1].split()
        total += int(fields[11]) + int(fields[12])
    return total / TICK


def stop(group, sig):
    try:
        os.killpg(group, sig)
    except ProcessLookupError:
        pass


def run_cell(name, inputs, turn, out):
    inputs.empty, *switches = CELLS[name]
    procs = {k: subprocess.Popen(c, start_new_session=True, stdout=subprocess.DEVNULL,
                                 stderr=open(f"{os.path.dirname(out.name)}/{name}_{turn}_{k}.log", "w"))
             for k, c in commands(*switches).items()}
    try:
        time.sleep(SETTLE_S)
        pids = {k: worker(p.pid, k) for k, p in procs.items()}
        assert all(len(v) == 1 for v in pids.values()), pids
        start, t0 = {k: cpu_s(v) for k, v in pids.items()}, time.monotonic()
        time.sleep(WINDOW_S)
        took = time.monotonic() - t0
        for k, v in pids.items():
            csv.writer(out).writerow([name, turn, k, round(100 * (cpu_s(v) - start[k]) / took, 2)])
        out.flush()
    finally:
        for p in procs.values():  # 내가 띄운 세션만 끝낸다
            stop(p.pid, signal.SIGINT)
        for p in procs.values():
            try:
                p.wait(8)
            except subprocess.TimeoutExpired:
                pass
            stop(p.pid, signal.SIGKILL)  # 겉껍질이 먼저 끝나고 남은 자식까지
        time.sleep(2)


def main():
    rclpy.init()
    inputs = Inputs()
    threading.Thread(target=rclpy.spin, args=(inputs.node,), daemon=True).start()
    with open(sys.argv[1], "w") as out:
        out.write("cell,turn,process,cpu_percent\n")
        for turn, order in enumerate((list(CELLS), list(reversed(CELLS))), 1):
            for name in order:
                run_cell(name, inputs, turn, out)
                print(time.strftime("%T"), turn, name, flush=True)


if __name__ == "__main__":
    main()
