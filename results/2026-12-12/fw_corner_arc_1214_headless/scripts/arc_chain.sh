#!/bin/bash
# 칸 2(빌드 · 헤드리스): 잠금 → 빌드 → 헤드리스 2판(A 원호 0.12, O 기본 0)
T=/mnt/c/Users/pjw/AppData/Local/Temp/claude/95f025f67f393570/55caa273-adb9-4120-9690-692caf9abd99/scratchpad/arc_tools
export W=/mnt/c/Users/pjw/ros2camp/wt/fw-arc-1214 B=$HOME/gg_build/arc1214 R=$HOME/gz_runs/arc1214_headless DOMAIN=38
mkdir -p $B
exec 9>$HOME/ros2camp/.heavy_run.lock2
echo "$(date '+%F %T') waiting slot 2"
flock 9
echo "$(date '+%F %T') slot 2 taken"
taskset -c 0-3 nice -n 19 bash $T/build_gap4.sh || { echo "$(date '+%F %T') build failed"; exit 1; }
echo "$(date '+%F %T') build ok $(cat $B/built_commit.txt) dirty=$(wc -c < $B/built_dirty.txt)"
taskset -c 0-3 nice -n 19 bash $T/headless_arc.sh; rc=$?
echo "$(date '+%F %T') headless rc=$rc"
echo "$(date '+%F %T') SLOT2 RELEASED"
