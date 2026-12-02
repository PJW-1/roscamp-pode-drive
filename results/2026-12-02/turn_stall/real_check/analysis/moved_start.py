#!/usr/bin/env python3
"""nav2_direct 다리의 시작을 첫 cmd_vel 움직임 0.5 s 앞으로 옮긴 재생 입력을 만든다.
laps.sh 다리의 시작 시각은 `ros2 action send_goal` CLI를 띄운 때라, 로봇이 goal을 받기 전 2~4 s가 "서 있음"으로 들어가
재생에서 출발 직후 LOCAL_YIELD · BLOCKED가 생긴다(실제 pode_fsm은 이 시간에 goal을 갖고 있지 않다). 그 몫을 뺀다.
  python3 analysis/moved_start.py <입력 json.gz> <출력 폴더>
"""
import gzip
import json
import sys
from pathlib import Path

src, out = Path(sys.argv[1]), Path(sys.argv[2])
out.mkdir(parents=True, exist_ok=True)
d = json.load(gzip.open(src))
for lg in d["legs"]:
    if lg["mode"] != "nav2_direct":
        continue
    first = next((t for t, v, w in d["cmd_vel"] if t >= lg["t_start"] and (abs(v) > 0.005 or abs(w) > 0.05)), None)
    if first is not None and first < lg["t_end"]:
        print(f"{d['run']} {lg['target_id']}: 시작 +{first - 0.5 - lg['t_start']:.2f} s")
        lg["t_start"] = round(first - 0.5, 3)
with gzip.open(out / src.name, "wt") as f:
    json.dump(d, f, ensure_ascii=False, separators=(",", ":"))
