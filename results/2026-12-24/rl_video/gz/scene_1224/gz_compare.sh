#!/usr/bin/env bash
# 12-24의 옛 장면(출발 0.49, 0.625, 110도)을 설정 두 가지로 5판씩(headless, 도메인 72, localhost). 결과는 $RLV_TMP/gz
G=$(dirname "$(readlink -f "$0")"); source "$G/../../rehearsal/env.sh"; O=$RLV_TMP/gz
unset ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT ROS_STATIC_PEERS ROS_LOCALHOST_ONLY
source /opt/ros/jazzy/setup.bash; source "$RLV_BUILD/install/setup.bash"; cd "$REPO"
export BENCH_LOCK= BENCH_DOMAIN=72 BENCH_REPEATS=5 BENCH_CONFIG=$G/scene.yaml
export BENCH_OVERRIDES=$REPO/sim/fleet_gz_sim/nav_overrides/follow_path_rl_demohistsym.yaml BENCH_CONTROLLERS=FollowPathRL
run() { mkdir -p "$O/$1"; BENCH_LAUNCH_ARGS="$2 nav_log_level:=info" nice -n 5 bash tools/nav_bench/run_bench.sh "$O/$1" video; echo "$1 rc $?"
  python3 tools/nav_bench/report.py --config "$BENCH_CONFIG" --legs "$O/$1/legs" --out "$O/$1/report"; python3 "$G/closest.py" "$O/$1"; }
run a_aisle "aisle_first:=true plan_keep:=false"; sleep 5
run b_1202 "aisle_first:=false plan_keep:=true"
