#!/usr/bin/env python3
"""까닭 분석: 장면이 시작된 뒤 local costmap의 막힌 칸이 몸과 앞길(곧게 0.10 m)에 얼마나 들어오나. walls.py <회차 폴더>
odom 틀의 칸을 참 자세로 옮긴다: 막힌 칸 구름을 급행의 두 벽면(y 0.794 · 0.98)에 가장 잘 맞는 y로 맞춰 odom 오차를 지운다."""
import json
import math
import sys
from pathlib import Path

import numpy as np

SPAWN = (1.8028, 0.8446)  # W_X, yaw 0: odom 원점
for d in sorted(Path(sys.argv[1]).glob("*_t*")):
    if not (d / "local_costmap.json").exists():
        continue
    rec = json.loads((d / "judge.json").read_text())
    if "start" not in rec:
        continue
    out = []
    for m in json.loads((d / "local_costmap.json").read_text()):
        if not m["truth"] or math.dist(m["truth"][:2], rec["start"][:2]) > 0.55 or not m["lethal"]:
            continue
        x, y, yaw = m["truth"]
        if abs(math.remainder(yaw - math.pi, 2 * math.pi)) > 0.2:
            continue
        i = np.array(m["lethal"])
        px = m["ox"] + (i % m["w"] + 0.5) * m["res"] + SPAWN[0]
        py = m["oy"] + (i // m["w"] + 0.5) * m["res"] + SPAWN[1]
        near = (px > x - 0.15) & (px < x + 0.08) & (abs(py - 0.887) < 0.12)
        north, south = py[near & (py > y)], py[near & (py < y)]
        if len(north) and len(south):
            out.append((m["t"], x, y, south.max() - y, north.min() - y))
    print(d.name, rec["verdict"], rec["result"])
    for t, x, y, s, n in out[-14:]:
        print(f"  {t:7.2f} x {x:.3f} y {y:.3f}  south {s * 1000:6.1f} mm  north {n * 1000:6.1f} mm (body +-56)")
