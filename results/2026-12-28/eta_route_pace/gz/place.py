#!/usr/bin/env python3
"""판 폴더의 obstacles.yaml 상자를 Gazebo에 놓는다. 세계가 뜰 때까지 기다린다. place.py <판 폴더> <제한 초>"""
import subprocess
import sys
import time
from pathlib import Path

import yaml
from fleet_gz_sim.launch_parts import WORLD
from fleet_gz_sim.obstacles import Obstacle, reply_ok, spawn_argv

data = yaml.safe_load((Path(sys.argv[1]) / "obstacles.yaml").read_text(encoding="utf-8"))
end = time.monotonic() + float(sys.argv[2])
for name, (x, y) in data["boxes"].items():
    box = Obstacle(0.0, (name, name), 0.5, 1.0, x, y, 0.0)
    while not reply_ok(subprocess.run(spawn_argv(WORLD, f"box_{name}", box, tuple(data["size_m"])),
                                      capture_output=True, text=True).stdout):
        if time.monotonic() > end:
            sys.exit(f"could not place {name}")
        time.sleep(1.0)
    print(f"placed {name} at ({x}, {y}) t {time.time():.3f}", flush=True)
