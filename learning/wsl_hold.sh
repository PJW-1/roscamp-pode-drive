#!/bin/bash
# WSL에서 돈다(gpu_run.sh가 부른다). Gazebo 판과 같은 무거운 작업 잠금 둘(flock)을 쥐고, 깃발 파일이 있는 동안 기다린다.
# 쥐면 <깃발>.held를 쓴다. 깃발이 지워지면 잠금을 놓고 끝난다.
# 사용: bash wsl_hold.sh <깃발 파일(WSL 경로)>
FLAG=$1
exec 7>>/mnt/c/Users/pjw/ros2camp/.heavy_run.lock 6>>/mnt/c/Users/pjw/ros2camp/.heavy_run.lock2
flock 7 && flock 6 || exit 1
date -Iseconds > "$FLAG.held"
while [ -e "$FLAG" ]; do sleep 2; done
rm -f "$FLAG.held"
