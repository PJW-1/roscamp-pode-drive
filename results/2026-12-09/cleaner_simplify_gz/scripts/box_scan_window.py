"""G-B 원자료 조사(2026-12-09): 시각 구간 안에서 라이다가 상자 쪽으로 쏜 빔 거리.

    python3 box_scan_window.py <판 폴더> <시작 s> <끝 s>
"""
import json, math, sys
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parent))
import gz_common as gc
from box_probe import st, yaw, interp
R = "pode3"
d = Path(sys.argv[1]); t0, t1 = float(sys.argv[2]), float(sys.argv[3])
box = next((e["x"], e["y"]) for e in map(json.loads, open(d/"board_mover.jsonl")) if e.get("ev") == "place")
bag = gc.read_bag(d/"bag", [f"/{R}/sim/truth", f"/{R}/scan"])
truth = [(st(m.header.stamp), m.pose.pose.position.x, m.pose.pose.position.y, yaw(m.pose.pose.orientation)) for _, m in bag[f"/{R}/sim/truth"]]
lx = -0.017
m0 = bag[f"/{R}/scan"][0][1]
print("scan range_min", m0.range_min, "range_max", m0.range_max, "n", len(m0.ranges), "angle", round(m0.angle_min,3), round(m0.angle_max,3), "frame", m0.header.frame_id)
for _, m in bag[f"/{R}/scan"]:
    t = st(m.header.stamp)
    if not t0 <= t <= t1: continue
    _, x, y, th = interp(truth, t)
    r = np.asarray(m.ranges); a = m.angle_min + np.arange(len(r))*m.angle_increment
    # 상자 쪽 방향의 빔
    cx, cy = x + lx*math.cos(th), y + lx*math.sin(th)
    bear = math.atan2(box[1]-cy, box[0]-cx) - th - math.pi
    bear = (bear + math.pi) % (2*math.pi) - math.pi
    dist = math.hypot(box[0]-cx, box[1]-cy)
    k = int(round((bear - m.angle_min)/m.angle_increment)) % len(r)
    win = np.take(r, range(k-4, k+5), mode="wrap")
    print(f"{t:6.2f} lidar->box center {dist:.3f} m bearing {math.degrees(bear):+5.1f} deg | beams near: {np.round(win,3).tolist()}")
