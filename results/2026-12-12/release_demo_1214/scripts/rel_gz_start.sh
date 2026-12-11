#!/usr/bin/env bash
# rel_gz.sh를 Gazebo 칸 잠금 안에서 띄운다(Git Bash에서 wsl 명령 줄에 변수를 쓰지 않게, 메모 "WSL 명령 따옴표 함정").
#   MSYS_NO_PATHCONV=1 wsl -e bash <이 스크립트> <REL 커밋> <판 폴더 이름(~/gz_runs/r1214/<이름>, 새 이름)>
# 칸은 SLOT=1(기본, ~/ros2camp/.heavy_run.lock) 또는 SLOT=2(~/ros2camp/.heavy_run.lock2). 칸이 차 있으면 기다리지 않고 1로 끝난다.
# 아래 한 줄과 같다:
#   flock -n ~/ros2camp/.heavy_run.lock env HEAVY_LOCK=$HOME/ros2camp/.heavy_run.lock HEAVY_LOCK_HELD=1 \
#     REL=<커밋> R=$HOME/gz_runs/r1214/<이름> bash rel_gz.sh
S=$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)
REL=$1 NAME=$2
[ -n "$REL" ] && [[ $NAME =~ ^[A-Za-z0-9_.-]+$ ]] || { echo "usage: rel_gz_start.sh <release commit> <run folder name>"; exit 1; }
case ${SLOT:-1} in
  1) L=$HOME/ros2camp/.heavy_run.lock ;;
  2) L=$HOME/ros2camp/.heavy_run.lock2 ;;
  *) echo "SLOT must be 1 or 2"; exit 1 ;;
esac
mkdir -p "$HOME/gz_runs/r1214"
exec flock -n "$L" env HEAVY_LOCK="$L" HEAVY_LOCK_HELD=1 REL="$REL" R="$HOME/gz_runs/r1214/$NAME" bash "$S/rel_gz.sh"
