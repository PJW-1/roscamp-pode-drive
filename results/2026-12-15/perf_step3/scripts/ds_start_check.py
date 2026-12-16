#!/usr/bin/env python3
"""디스커버리 서버를 쓰는 망에서 Nav2 launch가 노드를 싣는지 끔 · 켬을 번갈아 되풀이해 본다(PC, 가짜 입력).

    ROS_DOMAIN_ID=75 ROS_DISCOVERY_SERVER=127.0.0.1:11899 python3 ds_start_check.py <결과 csv> off:0 off:0 on:30 ...

칸은 <스위치>:<앞 스택을 내린 뒤 쉬는 초>다.
12-15 실물 켬 칸에서 launch가 컨테이너를 찾지 못해 노드가 하나도 실리지 않았다. 스위치 때문인지,
바로 앞 스택을 내린 직후라서인지 가린다.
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

PC = Path(__file__).resolve().parents[2] / "perf_step2_pc"
sys.path.insert(0, str(PC))
import rclpy  # noqa: E402
from bench import KIT, NS, stop  # noqa: E402
from nav_bond_bench import NavInputs  # noqa: E402

LIMIT_S = 30.0


def run(on, params, log_path):
    flag, maps = str(on).lower(), f"{KIT}/maps"
    with open(log_path, "w") as log:
        p = subprocess.Popen(
            ["ros2", "launch", "pode_nav_config", "nav2.launch.py", f"namespace:={NS[1:]}",
             "use_composition:=true", f"map:={maps}/arena_v7_a1.yaml",
             f"map_fine:={maps}/arena_v7_fine.yaml", f"keepout_mask:={maps}/arena_v7_keepout.yaml",
             f"params_file:={params}/nav2_params.yaml", "initial_x:=0.64", "initial_y:=0.10",
             "initial_yaw:=1.5708", "log_level:=warn", "aisle_first:=true",
             f"nav_lean:={flag}", f"pose_relay:={flag}"],
            env={**os.environ}, start_new_session=True, stdout=log, stderr=log)
        start, took = time.monotonic(), None
        while took is None and time.monotonic() - start < LIMIT_S:
            time.sleep(0.5)
            if "lifecycle_manager_navigation startup succeeded" in Path(log_path).read_text(
                    errors="replace"):
                took = round(time.monotonic() - start, 1)
        loaded = Path(log_path).read_text(errors="replace").count("Loaded node")
        for sig in (signal.SIGTERM, signal.SIGKILL):
            stop(p.pid, sig)
            try:
                p.wait(15)
            except subprocess.TimeoutExpired:
                pass
    return took, loaded


def main():
    sys.path.insert(0, KIT)
    import make_params
    rclpy.init()
    inputs = NavInputs()
    threading.Thread(target=rclpy.spin, args=(inputs.node,), daemon=True).start()
    with tempfile.TemporaryDirectory() as tmp, open(sys.argv[1], "w", newline="") as out:
        make_params.write_params(0.12, Path(tmp) / "params")
        rows = csv.writer(out, lineterminator="\n")
        rows.writerow(["turn", "switches", "rest_s", "seconds_to_active", "loaded_nodes"])
        for turn, cell in enumerate(sys.argv[2:], 1):
            name, rest = cell.split(":")
            time.sleep(float(rest))
            row = [turn, name, rest, *run(name == "on", f"{tmp}/params", f"{tmp}/log")]
            rows.writerow(row)
            out.flush()
            print(time.strftime("%T"), row, flush=True)


if __name__ == "__main__":
    main()
