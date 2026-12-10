#!/usr/bin/env bash
# 12-10 계획서 5.1 헤드리스: 가짜 로봇 pode3 혼자(주문 없음), 관제 설정 clean_edge_gap_m 0.04 · 0.03 각 1판.
# --corner: 8.4절 헤드리스. N2 설정(틈 0.04, 모서리 원호 0.12)과 O 설정(틈 0.03, 모서리 0) 각 1판.
#   N2 판은 5.1 합격 조건에 더해 보낸 2번 다리 경로가 원호 점을 담고 모서리 점 (1.884, 0.096)이 없어야 한다.
# 사용: headless_gap4.sh [--corner]  (빌드 B를 source, 도메인 38 + localhost. 판마다 CLEAN_LAPS_END나 10분에 끝)
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
W=$(cd "$HERE/../../../.." && pwd)
B=${B:-$HOME/gg_build/fw-gap4-1210}
# 도메인 38: pc/central 시험의 57 ~ 66, 다른 창의 31 ~ 36 · 39 · 41 · 43 · 100 ~ 125, 메인 Gazebo 85 · 86 · 94 · 95 밖
DOMAIN=${DOMAIN:-38}
SCEN=$HERE/gz_v7_cleaner_solo.yaml
# 설정: <폴더 이름>:<틈 m>:<모서리 반지름 m>
if [ "$1" = --corner ]; then
  R=${R:-$HOME/gz_runs/fw_gap4_corner_1211_headless}
  SETTINGS=(N2:0.04:0.12 O:0.03:0)
else
  R=${R:-$HOME/gz_runs/fw_gap4_1210_headless}
  SETTINGS=(gap_0.04:0.04:0 gap_0.03:0.03:0)
fi
[ ! -e "$R" ] || { echo "folder exists, not overwriting: $R"; exit 2; }
# shellcheck source=env_gap4.sh
source "$HERE/env_gap4.sh"
set +u
source_deps || { echo "cannot source the ROS environment"; exit 1; }
source "$B/install/local_setup.bash"
export ROS_DOMAIN_ID=$DOMAIN ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_STATIC_PEERS RMW_IMPLEMENTATION ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT FASTRTPS_DEFAULT_PROFILES_FILE \
      FASTDDS_DEFAULT_PROFILES_FILE FASTDDS_ENVIRONMENT_FILE FASTDDS_BUILTIN_TRANSPORTS
[ "$(cat "$B/built_commit.txt")" = "$(rgit "$W" rev-parse HEAD)" ] && [ ! -s "$B/built_dirty.txt" ] \
  || { echo "build $B is not HEAD (or was dirty); rebuild first"; exit 1; }
mkdir -p "$R"
rgit "$W" rev-parse HEAD > "$R/code.txt"
rc_all=0
for setting in "${SETTINGS[@]}"; do
  IFS=: read -r name gap corner <<< "$setting"
  out=$R/$name
  mkdir -p "$out"
  sed -e 's/^clean_edge_every: 0 /clean_edge_every: 1 /' -e 's/^clean_max_laps: 0 /clean_max_laps: 1 /' \
      -e "s/^clean_edge_gap_m: 0.03 /clean_edge_gap_m: $gap /" \
      -e "s/^clean_edge_corner_radius_m: 0 /clean_edge_corner_radius_m: $corner /" \
      "$W/pc/fleet_core/fleet_core/data/fleet_params.yaml" > "$out/fleet_params.yaml"
  grep -q "^clean_edge_gap_m: $gap " "$out/fleet_params.yaml" && grep -q '^clean_max_laps: 1 ' "$out/fleet_params.yaml" \
    && grep -qF "clean_edge_corner_radius_m: $corner " "$out/fleet_params.yaml" \
    || { echo "params copy failed"; exit 1; }
  echo "[$name gap $gap corner $corner] start $(date -Is) domain $DOMAIN" | tee "$out/run_meta.txt"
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
  echo "[$name] end $(( $(date +%s) - t0 ))s $(date -Is)" | tee -a "$out/run_meta.txt"
  kill -INT -- "-$lpid" 2>/dev/null
  for i in $(seq 1 20); do kill -0 -- "-$lpid" 2>/dev/null || break; sleep 1; done
  kill -KILL -- "-$lpid" 2>/dev/null
  python3 "$HERE/headless_check.py" "$out" "$gap" "$corner" > "$out/check.json"; crc=$?
  cat "$out/check.json"
  [ $crc = 0 ] || rc_all=1
done
exit $rc_all
