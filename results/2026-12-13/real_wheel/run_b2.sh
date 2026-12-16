#!/usr/bin/env bash
# B2 바퀴 모양 Gazebo 확인(사용자 12-13 18:30): one_pode(v7, O_OUT, 화면 없음, pode_fsm 없음)를 바퀴 모양마다 띄우고
# wheel_probe.py로 직진 · 회전 · 원호를 잰다. 칸 1을 판 묶음 내내 쥔다(heavy_slot.sh HEAVY_SLOT_ONLY=1).
#   B2_BUILD=~/gg_build/realwheel bash run_b2.sh real disc real disc
# 결과: ~/gz_runs/real_wheel_1213/<시각>_<모양>/{probe.json, probe.txt, launch.log}
set -u
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
B=${B2_BUILD:-$HOME/gg_build/realwheel}
ROOT=$HOME/gz_runs/real_wheel_1213
DOMAIN=${B2_DOMAIN:-154}
mkdir -p "$ROOT"
[ $# -gt 0 ] || set -- real disc real disc
if [ -z "${HEAVY_LOCK:-}" ]; then
  exec env HEAVY_SLOT_ONLY=1 bash "$HOME/ros2camp/heavy_slot.sh" bash "$0" "$@"
fi
set +u; source /mnt/c/Users/pjw/ros2camp/wt/w6_env.sh; source "$B/install/local_setup.bash"; set -u
export ROS_DOMAIN_ID=$DOMAIN ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST GZ_PARTITION=w3_b2_$DOMAIN GZ_IP=127.0.0.1
ours() {  # 이 판 묶음(같은 GZ_PARTITION)의 프로세스
  local p; for p in $(pgrep -f "gz sim|ros2|nav2|parameter_bridge|robot_state_publisher|python3" 2>/dev/null); do
    tr '\0' '\n' < /proc/$p/environ 2>/dev/null | grep -qx "GZ_PARTITION=$GZ_PARTITION" && echo -n "$p "
  done
}
[ -z "$(ours)" ] || { echo "leftover processes on $GZ_PARTITION: $(ours) - stop"; exit 1; }
for shape in "$@"; do
  RUN=$ROOT/$(date +%m%d_%H%M%S)_$shape; mkdir -p "$RUN"; cd "$RUN"
  echo "== $shape $(date +%T) $RUN"
  setsid ros2 launch fleet_gz_sim one_pode.launch.py layout:=v7 start:=O_OUT gui:=false rviz:=false fsm:=false \
    wheel_shape:=$shape > launch.log 2>&1 &
  lp=$!
  timeout 400 python3 "$HERE/wheel_probe.py" --ns pode1 --out probe.json > probe.txt 2>&1; rc=$?
  echo "probe rc $rc: $(tail -1 probe.txt | cut -c1-400)"
  kill -INT -- -$lp 2>/dev/null; sleep 8; kill -9 -- -$lp 2>/dev/null; wait $lp 2>/dev/null
  for p in $(ours); do kill -9 $p 2>/dev/null; done; sleep 2
  [ -z "$(ours)" ] || { echo "cannot stop $(ours): stop"; exit 1; }
done
ros2 daemon stop > /dev/null 2>&1
echo "== end $(date +%T)"
