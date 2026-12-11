#!/bin/bash
# One headless restart-recovery run on test/it-1212 (criteria.md). No Gazebo, no team-code change.
# Usage (WSL): bash run.sh <test/it-1212 build, e.g. ~/gg_build/it1212/src> <out dir name, e.g. run1>
here=$(cd "$(dirname "$0")" && pwd)
repo=${1:?give the built test/it-1212 checkout}
out=$here/${2:?give an output dir name}
mkdir -p "$out"; rm -f "$out"/*.jsonl "$out"/*.log "$out"/fleet_params.yaml
source /mnt/c/Users/pjw/ros2camp/wt/w6_env.sh
cd "$repo" || exit 9
FLEET_DOMAIN_ID=43 FLEET_LOCAL=1 source tools/net/net_ds.sh >/dev/null 2>&1 || exit 9
source install/setup.bash
export ROS_DOMAIN_ID=43 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
t0=$(date +%s)
log() { echo "$(date +%s.%3N) +$(( $(date +%s) - t0 ))s $*" | tee -a "$out/run.log"; }
until_t() { while [ $(( $(date +%s) - t0 )) -lt "$1" ]; do sleep 1; done; }
pgids=()
start() {  # <log> <cmd...>: own process group, nice 10. Sets LAST to the group id
  local f=$1; shift
  setsid nice -n 10 "$@" > "$out/$f" 2>&1 &
  LAST=$!
  pgids+=($LAST)
}
stop_group() { kill -INT -- -"$1" 2>/dev/null; for _ in $(seq 10); do kill -0 -- -"$1" 2>/dev/null || return 0; sleep 1; done; kill -KILL -- -"$1" 2>/dev/null; }
cleanup() { for g in "${pgids[@]}"; do stop_group "$g"; done; }
trap 'cleanup; exit 130' INT TERM

log "repo $(git log --format='%h %s' -1) domain $ROS_DOMAIN_ID"
log "phase A: stub with --list-no-reply, recorder, launch"
start stub_a.log python3 -m service_bridge.tools.board_trips_stub --list-no-reply; stub_a=$LAST
start recorder.log python3 "$here/recorder.py" "$out"; rec=$LAST
start launch.log ros2 launch iponic_bringup pc.launch.py use_fake:=true fake_bridge:=false \
  bridge_stub:=false scenario:="$here/restart_recovery.yaml" result_dir:="$out/result"; launch=$LAST
until_t 25
ros2 param dump /fleet_manager > "$out/fleet_params_dump.yaml" 2>>"$out/run.log"  # record only
# The new fleet takes the values pc.launch.py gave the launched one, written out here (run1: a dumped
# 'null' killed fleet B; run2: the dump found no node and fleet B ran on its default map). Values from the
# run1 dump of the launched node: robots pode1..3, map_file d2 (the scenario map), use_sim_time true,
# the rest empty strings; lookahead_s and use_order_model were not set.
cat > "$out/fleet_params.yaml" <<'YAML'
/fleet_manager:
  ros__parameters:
    robots: [pode1, pode2, pode3]
    map_file: d2
    params_file: ''
    contract_file: ''
    cleaners: ''
    use_sim_time: true
YAML
log "fleet_params.yaml written ($(wc -l < "$out/fleet_params.yaml") lines); dump of fleet A: $(wc -l < "$out/fleet_params_dump.yaml") lines"
fm_a=$(pgrep -g "$launch" -f "fleet_manager_node" | head -1)
log "phase A fleet_manager pid ${fm_a:-none}; stopping it (SIGINT) and stub A"
[ -n "$fm_a" ] && kill -INT "$fm_a"
for _ in $(seq 10); do [ -n "$fm_a" ] && kill -0 "$fm_a" 2>/dev/null || break; sleep 1; done
if [ -n "$fm_a" ] && kill -0 "$fm_a" 2>/dev/null; then log "fleet A still alive after 10 s, SIGKILL"; kill -KILL "$fm_a"; fi
stop_group "$stub_a"
log "fleet A gone: $(kill -0 "$fm_a" 2>/dev/null && echo NO || echo yes)"
log "phase B: stub with --open-trips, new fleet_manager with the same parameters"
start stub_b.log python3 -m service_bridge.tools.board_trips_stub --open-trips "$here/open_trips.json"; stub_b=$LAST
sleep 2
start fleet_b.log ros2 run fleet_manager fleet_manager_node --ros-args -r __node:=fleet_manager \
  --params-file "$out/fleet_params.yaml"; fm_b=$LAST
log "fleet B group $fm_b"
until_t 100
log "operator: reinstate pode1 EMPTY"
nice -n 10 python3 "$here/operator.py" "$out" pode1 EMPTY >> "$out/run.log" 2>&1
log "operator: reinstate pode3 EMPTY"
nice -n 10 python3 "$here/operator.py" "$out" pode3 EMPTY >> "$out/run.log" 2>&1
until_t 330
if kill -0 -- -"$fm_b" 2>/dev/null && pgrep -g "$fm_b" -f fleet_manager_node >/dev/null; then
  log "C9: fleet B alive at the end"
else
  log "C9: fleet B NOT alive at the end"
fi
log "stopping everything"
cleanup
sleep 1
left=0
for g in "${pgids[@]}"; do n=$(pgrep -g "$g" | wc -l); left=$((left + n)); done
log "processes left in the groups this run started: $left"
