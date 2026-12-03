#!/usr/bin/env bash
# PC만 미리 돌리기: 가짜 pode2 하나(P-1), 가짜 central 없음, 판 스위치로 RUN → STOP → RUN. 격리 도메인 63
set -o pipefail
D=$(dirname "$(readlink -f "$0")")
REPO=$(git -C "$D" rev-parse --show-toplevel)
source /opt/ros/jazzy/setup.bash
source "$HOME/gg_build/clean-solo/install/setup.bash"
unset ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT ROS_STATIC_PEERS
export ROS_DOMAIN_ID=63 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST RMW_IMPLEMENTATION=rmw_fastrtps_cpp
src="$REPO/pc/fleet_core/fleet_core/data/fleet_params.yaml"
sed -E -e 's/^clean_max_laps: 0( |$)/clean_max_laps: 1\1/' \
  -e 's/^clean_wait_run_mode: false( |$)/clean_wait_run_mode: true\1/' "$src" > "$D/params.yaml"
mkfifo "$D/board.fifo"
# 입력은 따로 세션에 두고 끝에 그룹째 내린다(sleep이 FIFO를 붙잡아 판 스위치가 남지 않게)
setsid bash -c 'sleep 25; echo r; sleep 9; echo s; sleep 6; echo r; sleep 400; echo q' > "$D/board.fifo" &
feeder=$!
python3 "$REPO/results/2026-12-03/cleaner_solo/scripts/board.py" "$D/board.log" < "$D/board.fifo" > "$D/board.out" 2>&1 &
board=$!
# 실물 순서처럼 판 스위치를 먼저 띄우고 관문을 지난 뒤 관제를 띄운다
sleep 5
source "$REPO/results/2026-12-03/cleaner_solo/scripts/gate.sh"
if ! board_is_stop > "$D/gate.out" 2>&1; then
  echo "gate failed: $(cat "$D/gate.out")"; kill -- "-$feeder" 2>/dev/null; kill "$board" 2>/dev/null; rm -f "$D/board.fifo"; exit 1
fi
echo "gate ok" > "$D/gate.out"
setsid ros2 launch iponic_bringup pc.launch.py use_fake:=true use_sim_clock:=false fake_central:=false \
  fake_robots:=pode2 fake_arms:=none robots:=pode2 cleaners:=pode2 map_file:=v7 monitor:=false \
  scenario:="$REPO/results/2026-11-26/scenario/real_one_order_pode2.yaml" \
  params_file:="$D/params.yaml" record:="$D/fleet.jsonl" result_dir:="$D/result" > "$D/launch.log" 2>&1 &
lp=$!
for i in $(seq 1 90); do
  sleep 5
  grep -q CLEAN_LAPS_END "$D/launch.log" "$D/fleet.jsonl" 2>/dev/null && { sleep 5; break; }
done
kill -INT -- "-$lp" 2>/dev/null; sleep 5; kill -TERM -- "-$lp" 2>/dev/null
kill -- "-$feeder" 2>/dev/null; kill "$board" 2>/dev/null; wait 2>/dev/null
rm -f "$D/board.fifo"
echo "done after ~$((i*5)) s"
