#!/usr/bin/env bash
# batch.sh <회차 이름> [장면:판 ...]   README 1절의 장면 다섯 × 3판. 판마다 시뮬을 새로 띄운다. 무효 판은 두 번까지 다시 돈다
# 무거운 작업 잠금 둘을 쥐고 돈다(Gazebo는 한 번에 하나)
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
export SRC=$HOME/gg_build/agentguard/src
OUT=$HOME/gz_runs/agentguard/$1; shift || exit 2
[ ! -e "$OUT" ] || { echo "$OUT already there"; exit 2; }
exec 7>>"$HOME/ros2camp/.heavy_run.lock" 6>>"$HOME/ros2camp/.heavy_run.lock2"
echo "waiting for the heavy locks $(date +%T)"; flock 7; flock 6; echo "locks taken $(date +%T)"
if pgrep -f "gz sim|ros2 launch" > /dev/null; then echo "another Gazebo is running without the lock"; pgrep -af "gz sim|ros2 launch" | cut -c1-160; exit 3; fi
source /mnt/c/Users/pjw/ros2camp/wt/w6_env.sh; source "$SRC/install/local_setup.bash" || exit 1
unset ROS_LOCALHOST_ONLY ROS_STATIC_PEERS ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT FASTRTPS_DEFAULT_PROFILES_FILE RMW_IMPLEMENTATION
export ROS_DOMAIN_ID=63 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST GALLIUM_DRIVER=d3d12 GZ_PARTITION=agentguard_$$
mkdir -p "$OUT" && python3 "$HERE/nav.py" "$OUT/nav.yaml" || exit 1
echo "built $(cat "$SRC/install/.built_head") scripts $(cat "$HERE"/*.py "$HERE"/*.sh | sha1sum | cut -c1-10) start $(date -Is)" | tee "$OUT/meta.txt"
lau=
stop_group() { [ -n "$1" ] || return 0; kill -INT -- "-$1" 2>/dev/null; for _ in $(seq 25); do kill -0 -- "-$1" 2>/dev/null || return 0; sleep 1; done
               kill -TERM -- "-$1" 2>/dev/null; sleep 5; kill -KILL -- "-$1" 2>/dev/null; }
trap 'echo "signal: stopping"; stop_group "$lau"; exit 130' INT TERM HUP
exec > >(tee -a "$OUT/summary.txt") 2>&1
runs=("$@"); [ $# -gt 0 ] || for i in 1 2 3; do for s in drop clear back_box back_clear control; do runs+=("$s:$i"); done; done
for r in "${runs[@]}"; do
  for try in 1 2 3; do
    D=$OUT/${r/:/_}_t$try; mkdir -p "$D"; cd "$D" || exit 1
    # agent_guard · keepout_escape · guarded_controller_id는 one_pode의 인자가 아니지만 안쪽 launch까지 이어진다(뜬 값은 scene.py가 확인)
    setsid ros2 launch fleet_gz_sim one_pode.launch.py layout:=v7 start:=W_X gui:=false rviz:=false scan_filter:=false lidar_noise:=${LIDAR_NOISE-0.003} \
      rpp_center:=true keepout_escape:=true agent_guard:=true guarded_controller_id:=FollowPathGuarded nav_log_level:=info \
      nav_overrides:="$OUT/nav.yaml" > launch.log 2>&1 7>&- 6>&- & lau=$!
    timeout 420 python3 "$HERE/scene.py" "${r%:*}" "$D" > scene.log 2>&1 7>&- 6>&-
    stop_group "$lau"; lau=; sleep 3
    echo "$r t$try $(tail -n 1 scene.log | cut -c1-700)"
    [ ! -e judge.json ] || grep -q "\"verdict\": \"INVALID\"" judge.json || break
    [ -e judge.json ] || echo "$r t$try no judge"
  done
done
echo "guard batch done $(date -Is)"
