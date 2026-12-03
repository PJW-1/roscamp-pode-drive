"""Gazebo 켬 8판 청소 로봇-진열대 접촉 경위: python3 shelf_touch_8on.py <8_on 판 폴더>   (ROS를 source하고 PYTHONPATH=pc/fleet_core:$PYTHONPATH)

221.5~227.5 s의 pode3 참 자세(yaw)와 진열대 최소 틈, 같은 구간에 관제가 보낸 다리의 첫 경로 방향을 찍는다.
"""
import json
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "2026-12-02" / "cleaner_v7_stuck" / "gz"))
import analyze_gz as gz  # noqa: E402

run = Path(sys.argv[1])
for line in open(run / "fleet_record.jsonl"):
    r = json.loads(line)
    if r.get("out") == "MoveCmd" and r.get("robot") == "pode3" and 215 <= r.get("t", 0) <= 240:
        p = r.get("path") or []
        head = f"{p[0][2]:.3f} rad" if p else "없음"
        print(f"{r['t']:7.2f} {r['target_id']} 첫 경로 방향 {head}, 점 {len(p)}")
tr = gz.truth(run / "bag")["pode3"]
shelves = [gz.rect(r) for r in gz.SITE.shelves]
last = -1.0
for t, x, y, yaw in tr:
    if not 221.5 <= t <= 227.5 or t - last < 0.1:
        continue
    last = t
    g = min(gz.poly_gap(gz.body(x, y, yaw), s) for s in shelves)
    print(f"{t:7.2f} ({x:.3f}, {y:.3f}) yaw {math.degrees(yaw):7.1f}  진열대 틈 {g * 100:5.2f} cm")
