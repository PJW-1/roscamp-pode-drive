#!/usr/bin/env bash
# G4: 합친 트리 빌드로 Gazebo 1판. v7 3대 cold start, gz_v7(주문 8건), sim_dock_stub:=true, 나머지 기본값.
# 도메인 72 LOCALHOST, 고유 GZ_PARTITION, GALLIUM_DRIVER=d3d12(집 PC GPU). 무거운 실행 잠금 안에서 메모리 안전장치(12-07 gz_guard.sh)를 켠다.
SRC=$HOME/gg_build/s1208/merged/src
RUN=$HOME/gg_build/s1208/gz/run${1:-1}
GUARD_SRC=/mnt/c/Users/pjw/ros2camp/wt/w5-report/results/2026-12-07/gz_guard/gz_guard.sh
case $RUN in "$HOME"/gg_build/s1208/gz/run*) rm -rf "$RUN" ;; *) exit 2 ;; esac
mkdir -p "$RUN"
LOCKD=/mnt/c/Users/pjw/ros2camp/.heavy_run.lock
until mkdir "$LOCKD" 2>/dev/null; do echo "lock held by $(cat "$LOCKD/owner" 2>/dev/null), waiting $(date +%T)"; sleep 60; done
echo "s1208 gz1 $$ $(date -Is)" > "$LOCKD/owner"
export GZ_CHAIN=s1208gz_$$ GZ_GUARD_DIR=$HOME/gg_build/s1208/gz/guard
mkdir -p "$GZ_GUARD_DIR"
cp "$GUARD_SRC" "$GZ_GUARD_DIR/gz_guard_run.sh"
# shellcheck disable=SC1091
. "$GZ_GUARD_DIR/gz_guard_run.sh"
on_exit() { gz_guard_post > /dev/null 2>&1; rm -rf "$LOCKD"; }
trap on_exit EXIT
trap 'exit 130' INT TERM HUP
# shellcheck disable=SC1091
source /mnt/c/Users/pjw/ros2camp/wt/w6_env.sh
# shellcheck disable=SC1090
source "$SRC/install/setup.bash"
export ROS_DOMAIN_ID=72 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST GALLIUM_DRIVER=d3d12 GZ_PARTITION=s1208_$$
{
  date -Is
  echo "precheck topics:"; timeout 20 ros2 topic list 2>&1
  nvidia-smi --query-gpu=name,driver_version --format=csv 2>&1
  env | grep -E "GALLIUM|LIBGL|MESA|__GLX|DISPLAY|GZ_PARTITION|ROS_DOMAIN|ROS_AUTOMATIC|ROS_LOCALHOST" | sort
  free -m
} > "$RUN/env.txt" 2>&1
extra=$(sed -n '/^precheck topics:/,/^name, driver/p' "$RUN/env.txt" | grep '^/' | grep -vx '/parameter_events' | grep -vx '/rosout')
[ -z "$extra" ] || { echo "precheck: domain 72 not empty: $extra" | tee -a "$RUN/env.txt"; exit 5; }
gz_guard_pre || { echo "guard pre failed rc=$?" | tee -a "$RUN/env.txt"; exit 75; }
date +%s > "$RUN/start"
setsid timeout -s INT -k 60 25m ros2 launch fleet_gz_sim gz.launch.py layout:=v7 scenario:=gz_v7 sim_dock_stub:=true \
  gui:=false rviz:=none result_dir:="$RUN" > "$RUN/launch.log" 2>&1
echo "launch rc=$?" > "$RUN/rc"
date +%s >> "$RUN/start"
gz_guard_post || echo "guard post rc=$?" >> "$RUN/rc"
python3 /mnt/c/Users/pjw/ros2camp/wt/sync-1208/results/2026-12-08/team_dev_sync/scripts/judge_gz.py "$RUN" | tee "$RUN/verdict.txt"
exit "${PIPESTATUS[0]}"
