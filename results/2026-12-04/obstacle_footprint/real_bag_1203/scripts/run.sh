#!/usr/bin/env bash
# E1 분석을 다시 돌린다(WSL, ROS 2 Jazzy 환경과 rosbag2_py가 있어야 한다).
# 쓰는 법: run.sh <풀어 둔 bag 폴더> <관제 jsonl> <출력 폴더>
# bag과 관제 기록은 exp/mppi-0b6-2026-12-03의 results/2026-12-03/mppi_0b6/real_plan/ 아래에 있다(bag은 .mcap.zst, README 참고).
set -eu
here=$(cd "$(dirname "$0")" && pwd)
repo=$(cd "$here/../../../../.." && pwd)
map="$repo/tools/real_pode/maps/arena_v7_fine.yaml"
python3 "$here/e1_analyze.py" "$1" "$map" "$2" "$3"
python3 "$here/e1_more.py" "$1" "$map" "$3"
python3 "$here/e1_fix.py" "$1" "$map" "$3"
