#!/usr/bin/env bash
# 12-10 계획서 5.1 헤드리스: 가짜 로봇 pode3 혼자(주문 없음), 관제 설정 clean_edge_gap_m 0.04 · 0.03 각 1판.
# 사용: headless_gap4.sh   (빌드 B를 source, 도메인 63 + localhost. 판마다 CLEAN_LAPS_END나 10분에 끝)
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
W=$(cd "$HERE/../../../.." && pwd)
R=${R:-$HOME/gz_runs/fw_gap4_1210_headless}
B=${B:-$HOME/gg_build/fw-gap4-1210}
DOMAIN=${DOMAIN:-63}
SCEN=$HERE/gz_v7_cleaner_solo.yaml
[ ! -e "$R" ] || { echo "folder exists, not overwriting: $R"; exit 2; }
set +u
source /opt/ros/jazzy/setup.bash
source "$HOME/pinky_pro/install/local_setup.bash"
source "$HOME/ros2_ws/install/local_setup.bash"
source "$B/install/local_setup.bash"
export ROS_DOMAIN_ID=$DOMAIN ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_STATIC_PEERS RMW_IMPLEMENTATION ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT FASTRTPS_DEFAULT_PROFILES_FILE \
      FASTDDS_DEFAULT_PROFILES_FILE FASTDDS_ENVIRONMENT_FILE FASTDDS_BUILTIN_TRANSPORTS
[ "$(cat "$B/built_commit.txt")" = "$(git -C "$W" rev-parse HEAD)" ] && [ ! -s "$B/built_dirty.txt" ] \
  || { echo "build $B is not HEAD (or was dirty); rebuild first"; exit 1; }
mkdir -p "$R"
git -C "$W" rev-parse HEAD > "$R/code.txt"
rc_all=0
for gap in 0.04 0.03; do
  out=$R/gap_$gap
  mkdir -p "$out"
  sed -e 's/^clean_edge_every: 0 /clean_edge_every: 1 /' -e 's/^clean_max_laps: 0 /clean_max_laps: 1 /' \
      -e "s/^clean_edge_gap_m: 0.03 /clean_edge_gap_m: $gap /" \
      "$W/pc/fleet_core/fleet_core/data/fleet_params.yaml" > "$out/fleet_params.yaml"
  grep -q "^clean_edge_gap_m: $gap " "$out/fleet_params.yaml" && grep -q '^clean_max_laps: 1 ' "$out/fleet_params.yaml" \
    || { echo "params copy failed"; exit 1; }
  echo "[gap $gap] start $(date -Is)" | tee "$out/run_meta.txt"
  setsid timeout -s INT -k 30 10m ros2 launch iponic_bringup pc.launch.py use_fake:=true scenario:="$SCEN" \
      robots:=pode3 fake_robots:=pode3 cleaners:=pode3 params_file:="$out/fleet_params.yaml" monitor:=false \
      record:="$out/fleet_record.jsonl" result_dir:="$out" > "$out/launch.log" 2>&1 &
  lpid=$!
  t0=$(date +%s)
  while kill -0 $lpid 2>/dev/null; do
    grep -q '"CLEAN_LAPS_END"' "$out/fleet_record.jsonl" 2>/dev/null && break
    [ $(( $(date +%s) - t0 )) -lt 600 ] || break
    sleep 2
  done
  echo "[gap $gap] end $(( $(date +%s) - t0 ))s $(date -Is)" | tee -a "$out/run_meta.txt"
  kill -INT -- "-$lpid" 2>/dev/null
  for i in $(seq 1 20); do kill -0 -- "-$lpid" 2>/dev/null || break; sleep 1; done
  kill -KILL -- "-$lpid" 2>/dev/null
  python3 "$HERE/headless_check.py" "$out" "$gap" > "$out/check.json"; crc=$?
  cat "$out/check.json"
  [ $crc = 0 ] || rc_all=1
done
exit $rc_all
