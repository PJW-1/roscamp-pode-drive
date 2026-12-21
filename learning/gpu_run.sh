#!/bin/bash
# Git Bash에서 Isaac(Windows) GPU 작업을 무거운 작업 잠금 아래에서 돌린다.
# 사용: bash learning/gpu_run.sh <소유자 글> <명령...>
#
# 12-14부터 C:/Users/pjw/ros2camp/.heavy_run.lock은 WSL Gazebo 판이 flock으로 쥐는 빈 파일이라, run_train.sh의
# `mkdir $LOCK` 잠금은 영영 잡히지 않는다(같은 이름의 파일이 있어 mkdir가 늘 실패). 그래서 WSL 프로세스 하나가
# Gazebo와 같은 잠금 둘(.heavy_run.lock, .heavy_run.lock2)을 flock으로 쥐고 있는 동안에만 명령을 돌린다.
OWNER=$1
shift
HERE=$(cd "$(dirname "$0")" && pwd)
FLAG=/c/Users/pjw/ros2camp/.gpu_hold.$$
echo "$OWNER $(date -Iseconds)" > "$FLAG"
MSYS_NO_PATHCONV=1 wsl -e bash "/mnt/c${HERE#/c}/wsl_hold.sh" "/mnt/c${FLAG#/c}" &
HOLD=$!
trap 'rm -f "$FLAG"; wait $HOLD 2>/dev/null' EXIT
until [ -e "$FLAG.held" ]; do
  kill -0 $HOLD 2>/dev/null || { echo "gpu_run: lock holder ended before holding"; exit 1; }
  sleep 5
done
echo "gpu_run: holding the heavy-run locks for: $OWNER"
"$@"
