#!/usr/bin/env python3
"""nav_lean을 켜도 노드가 멈춘 것을 알아채는지 본다(PC, 노드마다 프로세스).

    ROS_DOMAIN_ID=75 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST python3 bond_watch_check.py <결과 csv>

planner_server를 SIGSTOP으로 멈추고, lifecycle manager가 "SERVER planner_server IS DOWN"을 적을 때까지의 초를 잰다.
(manager는 그 뒤 얼어붙은 노드를 먼저 내리려다 막힌다. 이것은 두 설정이 같아 재지 않는다)
"""
import csv
import os
import re
import signal
import subprocess
import sys
import tempfile
import threading
import time
from pathlib import Path

import rclpy

from bench import KIT, NS, stop
from nav_bond_bench import NavInputs

LIMIT_S = 20.0


DOWN = re.compile(r"\[(\d+\.\d+)\] \[\S+lifecycle_manager_navigation\]: CRITICAL FAILURE: SERVER planner_server")


def run(lean, turn, params, inputs):
    maps = f"{KIT}/maps"
    log = open(f"raw/watch_{lean}_{turn}.log", "w")
    p = subprocess.Popen(
        ["ros2", "launch", "pode_nav_config", "nav2.launch.py", f"namespace:={NS[1:]}",
         "use_composition:=false", f"map:={maps}/arena_v7_a1.yaml",
         f"map_fine:={maps}/arena_v7_fine.yaml", f"keepout_mask:={maps}/arena_v7_keepout.yaml",
         f"params_file:={params}/nav2_params.yaml", "initial_x:=0.64", "initial_y:=0.10",
         "initial_yaw:=1.5708", "log_level:=warn", f"nav_lean:={lean}"],
        start_new_session=True, stdout=log, stderr=log)
    try:
        time.sleep(25)
        before = inputs.states()
        rows = subprocess.run(["ps", "-o", "pid=,args=", "-s", str(p.pid)], capture_output=True,
                              text=True).stdout.splitlines()
        [pid] = [int(r.split()[0]) for r in rows if "/planner_server " in r]
        os.kill(pid, signal.SIGSTOP)
        start, hit = time.time(), None
        while hit is None and time.time() - start < LIMIT_S:
            time.sleep(0.1)
            hit = DOWN.search(Path(log.name).read_text(errors="replace"))
        return [lean, turn, "/".join(before),
                round(float(hit.group(1)) - start, 2) if hit else "not noticed"]
    finally:
        stop(p.pid, signal.SIGCONT)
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
        rows = csv.writer(out, lineterminator="\n")
        rows.writerow(["nav_lean", "turn", "states_before", "seconds_to_notice"])
        for turn in (1, 2, 3):
            for lean in ("false", "true"):
                rows.writerow(row := run(lean, turn, f"{tmp}/params", inputs))
                out.flush()
                print(time.strftime("%T"), row, flush=True)


if __name__ == "__main__":
    main()
