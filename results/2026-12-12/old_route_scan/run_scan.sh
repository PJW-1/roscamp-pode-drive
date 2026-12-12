#!/usr/bin/env bash
# kept 줄이 하나라도 있는 로그만 골라 scan_kept.py로 사건 표를 만든다(읽기만, bag 읽기는 nice 19 · ionice idle).
# 쓰는 법(WSL): bash run_scan.sh [count_logs.sh 출력, 기본 /tmp/oldroute_counts.csv] [출력 CSV, 기본 /tmp/oldroute_events.csv]
# 접촉 판정은 창 2의 cleaner_judge.py를 쓴다: JUDGE_DIR로 그 폴더를 준다(기본은 12-12 집 PC의 위치).
set -eo pipefail
counts=${1:-/tmp/oldroute_counts.csv}
out=${2:-/tmp/oldroute_events.csv}
here=$(cd "$(dirname "$0")" && pwd)
repo=$(cd "$here/../../.." && pwd)
judge=${JUDGE_DIR:-/mnt/c/Users/pjw/ros2camp/wt/relkit-1214/results/2026-12-12/release_demo_1214/scripts}
set +u
source /opt/ros/jazzy/setup.bash
export PYTHONPATH=$repo/pc/fleet_core:$PYTHONPATH
mapfile -t logs < <(awk -F, 'NR>1 && $4>0 {print $1"/"$2}' "$counts" | sed "s#^\./#$HOME/gz_runs/#")
echo "logs: ${#logs[@]}"
cd "$here"
nice -n 19 ionice -c3 python3 scan_kept.py --out "$out" --judge-dir "$judge" "${logs[@]}" 2>&1 \
  | grep -v "fleet map arena_v7" || true
