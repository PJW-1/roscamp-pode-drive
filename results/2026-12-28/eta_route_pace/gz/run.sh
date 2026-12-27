#!/usr/bin/env bash
# 세 스위치 비교 주문 판 한 판: [RUN_NAME=이름] [SCAN_FILTER=1] [DRY=1] run.sh off|on 1|2|3 [view]
# - off는 merge_slowdown · outbound_express · return_aisle · pode_fsm fleet_speed_limit을 모두 끄고, on은 모두 켠다. 나머지는 같다
# - 1|2|3은 상자 자리 번호(obstacles.yaml). 판 이름은 <칸>_<번호>, 다시 돌 때만 RUN_NAME으로 바꾼다. view면 Gazebo 창과 rviz
# - DRY=1은 잠금 · Gazebo 없이 프로필 · 파라미터 · 상자 · launch 인자까지 만들고 명령만 찍는다
# 바탕은 results/2026-12-24/person_order/run.sh(feat/person-dodge-2026-12-24). 사람 · 검출 대역은 뺐다
# 프로필 real_1217.conf 그대로를 시뮬 인자로 옮긴다. 시뮬이 따라 하지 못하는 실물 스위치: 카메라(fsm_vision_link false: 시뮬에는
#   카메라가 없어 사람 앞 기다림이 빠진다), CPU 줄이기 스위치(보드용), 도킹(시뮬 대역), 비상정지(estop_stub)
# 실물 키트에는 스캔 거르개가 없어 scan_filter:=false로 돈다. SCAN_FILTER=1이면 시뮬 전용 거르개를 켠다
# 환경 값: SRC(기본 ~/gg_build/erp_1228/src), GZ_OUT(기본 ~/gz_runs/eta_route_pace_1228), ERP_DOMAIN(76), ERP_WALL_LIMIT_S(2400)
# 무거운 작업 잠금 둘(.heavy_run.lock, .heavy_run.lock2)을 함께 쥔다: Gazebo는 한 번에 하나
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
export SRC=${SRC:-$HOME/gg_build/erp_1228/src}
ROOT=${GZ_OUT:-$HOME/gz_runs/eta_route_pace_1228}; CELL=${1:-}; LAYOUT=${2:-}; NAME=${RUN_NAME:-${CELL}_$LAYOUT}; DRY=${DRY:-0}
SCAN_FILTER=${SCAN_FILTER:-0}; GUI=false; RVIZ=none
[ "${3:-}" = view ] && GUI=true RVIZ=fleet
[[ $CELL =~ ^(off|on)$ && $LAYOUT =~ ^[1-3]$ && $SCAN_FILTER$DRY =~ ^[01][01]$ ]] ||
  { echo "usage: [RUN_NAME=..] [SCAN_FILTER=0|1] [DRY=0|1] run.sh off|on 1|2|3 [view]"; exit 2; }
[ "$DRY" = 1 ] && NAME=dry_$NAME && rm -rf "${ROOT:?}/$NAME"
OUT=$ROOT/$NAME
[ ! -e "$OUT" ] || { echo "$OUT already there"; exit 2; }
[ -f "$SRC/install/local_setup.bash" ] || { echo "no build at $SRC"; exit 1; }
mkdir -p "$ROOT"
if [ "$DRY" = 0 ]; then
  exec 7>>"$HOME/ros2camp/.heavy_run.lock" 6>>"$HOME/ros2camp/.heavy_run.lock2"
  echo "waiting for the heavy locks $(date +%T)"
  flock -w "${LOCK_WAIT_S:-86400}" 7 && flock -w "${LOCK_WAIT_S:-86400}" 6 || { echo "no heavy lock, stop"; exit 3; }
  echo "locks taken $(date +%T)"
  if pgrep -f "gz sim|ros2 launch" > /dev/null; then echo "another Gazebo is running without the lock:"; pgrep -af "gz sim|ros2 launch" | cut -c1-160; exit 3; fi
fi
source /mnt/c/Users/pjw/ros2camp/wt/w6_env.sh; source "$SRC/install/local_setup.bash" || exit 1
unset ROS_LOCALHOST_ONLY ROS_STATIC_PEERS ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT FASTRTPS_DEFAULT_PROFILES_FILE RMW_IMPLEMENTATION
export ROS_DOMAIN_ID=${ERP_DOMAIN:-76} ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST GALLIUM_DRIVER=d3d12 GZ_PARTITION=eta_route_pace_$$
# 실물 키트와 같은 차례로 읽는다: 설정 파일(청소 2바퀴) 다음에 프로필
KIT=$SRC/tools/real_pode/transport_cleaner
export CONF=$HERE/hosts.conf PROFILE=$KIT/real_1217.conf
source "$KIT/conf.sh" || exit 1; source "$KIT/fleet_params.sh" || exit 1
# 프로필의 로봇 쪽 스위치가 아래 시뮬 인자와 같은지 본다(바뀌면 시뮬 인자를 고친 뒤 이 글을 고친다)
got="$NAV_CTL/${NAV_PLANNER:-}/${LOCAL_INFLATION:-}/$AISLE_FIRST$KEEP_TIMED$PLAN_FAIL_RETRY$RPP_CENTER$KEEPOUT_ESCAPE$CLEANER_NAV$POSE_HOLD$EKF$SCAN_DESKEW/$AMCL_ALPHA/${CLEANER_PLAN_KEEP:-}/$CLEAN_MAX_LAPS/${NAV_PROGRESS_S:-}/${MPPI_REGEN:-}/${EARLY_YIELD:-}${AMCL_REFRESH:-}${VISION_LINK:-}/${KEEP_NEAR_M:-}"
[ "$got" = "a3g/smac2d//011111100/0.05//2/3.0/0/111/" ] || { echo "real profile changed: $got"; exit 1; }
[ "$CELL" = on ] && SW=true || SW=false
[ "$SCAN_FILTER" = 1 ] && FILTER=true || FILTER=false
# 운반 로봇: A3g · Smac 2D · 진행 검사 3 s · 길 유지 시간 조건 · 길 실패 재시도 · 통로 가운데 · 금지 구역 탈출.
# 청소 로봇: A3g(CLEANER_NAV=1), 길 유지 끔, NavFn. 모든 로봇: 마지막 자세 보내기 · 닿기 전 양보 · 서 있는 동안 AMCL 다시 맞추기
ARGS=(layout:=v7 "scenario:=$HERE/gz_v7_6.yaml" sim_dock_stub:=true estop_stub:=true cleaners:=pode3
  gui:=$GUI rviz:=$RVIZ monitor:=false fleet_record:=true nav_log_level:=info "fleet_params_file:=$OUT/fleet_params.yaml"
  "nav_overrides:=$OUT/nav.yaml" "transport_nav_after:=$OUT/after.yaml" "result_dir:=$OUT"
  goal_controller:=FollowPathMPPI_G_settle_A3_e_f_g cleaner_goal_controller:=true plan_keep_timed:=true cleaner_plan_keep:=false
  fsm_plan_fail_retry:=true rpp_center:=true keepout_escape:=true fsm_hold_last_pose:=true fsm_early_yield:=true fsm_amcl_refresh:=true
  fsm_vision_link:=false scan_filter:=$FILTER fsm_fleet_speed_limit:=$SW)
# 있어야 할 스위치가 이 빌드에 없으면 조용히 기본값으로 돌지 않게 여기서 멈춘다
LAUNCH=$SRC/install/fleet_gz_sim/share/fleet_gz_sim/launch/gz.launch.py; BASE=$SRC/pc/fleet_core/fleet_core/data/fleet_params.yaml
missing=
for a in "${ARGS[@]}"; do grep -q "^    \"${a%%:=*}\": (" "$LAUNCH" || missing+=" launch:${a%%:=*}"; done
for k in merge_slowdown outbound_express return_aisle; do grep -Eq "^$k: *(true|false)( |\$)" "$BASE" || missing+=" yaml:$k"; done
[ -z "$missing" ] || { echo "this build misses:$missing ($LAUNCH, $BASE), stop"; exit 1; }
mkdir -p "$OUT" && cd "$OUT" || exit 1
python3 "$HERE/layout.py" "$LAYOUT" > obstacles.yaml && python3 "$HERE/nav_values.py" "$AMCL_ALPHA" nav.yaml &&
  python3 "$HERE/nav_after.py" "${NAV_PROGRESS_S:-}" "${MPPI_REGEN:-}" "${NAV_PLANNER:-}" after.yaml > after.txt &&
  make_params "$BASE" fleet_params.yaml 2> params.txt || { cat params.txt; echo "could not make the parameter files"; exit 1; }
sed -i -E "s/^(merge_slowdown|outbound_express|return_aisle): *(true|false)( |\$)/\\1: $SW\\3/" fleet_params.yaml
echo "$PARAM_KEYS merge_slowdown=$SW outbound_express=$SW return_aisle=$SW" | tr ' ' '\n' >> params.txt
python3 -c 'import sys; from fleet_core.common.params import load_params as f; p = f(sys.argv[1]); sys.exit({p.merge_slowdown, p.outbound_express, p.return_aisle} != {sys.argv[2] == "true"})' \
  "$OUT/fleet_params.yaml" $SW || { echo "fleet_params.yaml was refused or has other switch values"; exit 1; }
echo "$NAME cell $CELL layout $LAYOUT scan_filter $SCAN_FILTER vision_link 0 domain $ROS_DOMAIN_ID gui $GUI built $(cat "$SRC/install/.built_head" 2>/dev/null) script $(cat "$HERE"/*.sh "$HERE"/*.py "$HERE"/*.yaml | sha1sum | cut -c1-10) start $(date -Is)" | tee meta.txt
if [ "$DRY" = 1 ]; then echo "profile $got"; cat params.txt obstacles.yaml; echo; echo "ros2 launch fleet_gz_sim gz.launch.py ${ARGS[*]}"; exit 0; fi
cat meta.txt >> "$ROOT/runs.txt"
setsid ros2 bag record -s mcap -o "$OUT/bag" --compression-mode file --compression-format zstd \
  -e '^/pode[123]/(plan|plan_kept|move_plan|cmd_vel|amcl_pose|state|sim/truth|global_costmap/costmap|fleet_speed_limit|speed_limit)$|^/central/events$' > bag.log 2>&1 7>&- 6>&- & bag=$!
PATH="$HERE/capped:$PATH" setsid ros2 launch fleet_gz_sim gz.launch.py "${ARGS[@]}" > launch.log 2>&1 7>&- 6>&- & lau=$!
mon=; echo "launch $lau bag $bag" > pids.txt
stop_group() { [ -n "$1" ] || return 0; kill -INT -- "-$1" 2>/dev/null; for _ in $(seq 25); do kill -0 "$1" 2>/dev/null || return 0; sleep 1; done
               kill -TERM -- "-$1" 2>/dev/null; sleep 5; kill -KILL -- "-$1" 2>/dev/null; }
trap 'echo "signal: stopping"; stop_group "$mon"; stop_group $lau; stop_group $bag; exit 130' INT TERM HUP
# 상자를 놓는 동안(Gazebo가 뜨는 동안)에도 메모리 안전장치를 본다
python3 "$HERE/place.py" "$OUT" 90 > place.txt 2>&1 7>&- 6>&- & pl=$!
while kill -0 $pl 2>/dev/null; do
  avail=$(awk '/MemAvailable/ {print int($2/1024)}' /proc/meminfo)
  [ "$avail" -lt 1800 ] && { echo "end: MEMSTOP $avail MB while placing $(date -Is)" | tee -a meta.txt "$ROOT/runs.txt"; kill $pl; stop_group $lau; stop_group $bag; exit 4; }
  sleep 1
done
wait $pl || { echo "no obstacles"; cat place.txt; stop_group $lau; stop_group $bag; exit 1; }
t0=$(date +%s); end=""; done_at=; limit=${ERP_WALL_LIMIT_S:-2400}
while kill -0 $lau 2>/dev/null; do
  now=$(date +%s); avail=$(awk '/MemAvailable/ {print int($2/1024)}' /proc/meminfo); swap=$(awk '/SwapFree/ {print int($2/1024)}' /proc/meminfo)
  echo "$((now - t0)) $avail $swap" >> mem.txt
  if [ -z "$mon" ] && grep -q "fleet_manager_node-[0-9]*\]: process started" launch.log; then
    setsid python3 "$HERE/monitor_laps.py" --ros-args -r __node:=scenario_monitor -p use_sim_time:=true -p map_file:=v7 \
      -p scenario_file:="$HERE/gz_v7_6.yaml" -p params_file:="$OUT/fleet_params.yaml" -p result_dir:="$OUT" > monitor.log 2>&1 7>&- 6>&- & mon=$!
    echo "monitor $mon" >> pids.txt; echo "fleet started at $((now - t0)) s"
    # 로봇마다 실제로 뜬 값(유효 판 조건, judge.py live_problems). 20 s 뒤 묻고 못 찾으면 네 번까지 다시
    ( sleep 20; for r in pode1 pode2 pode3; do
        for k in pode_fsm:fleet_speed_limit pode_fsm:early_yield pode_fsm:amcl_refresh controller_server:progress_checker.plugin \
            controller_server:progress_checker.movement_time_allowance planner_server:GridBased.plugin; do
          for try in 1 2 3 4; do got=$(timeout 20 ros2 param get /$r/${k%%:*} ${k#*:} 2>&1 | tr '\n' ' ')
            [[ -z $got || $got == *"Node not found"* || $got == *"timed out"* ]] || break; sleep 3; done
          echo "$r $k $got"; done; done > live_params.txt 7>&- 6>&- ) &
  fi
  [ "$avail" -lt 1800 ] && { end="MEMSTOP $avail MB"; break; }
  [ "$swap" -lt 200 ] && { end="MEMSTOP $swap MB swap"; break; }  # 스왑이 차면 상한에 걸린 Gazebo가 느려진다
  # 주문이 남았는데 운반 로봇 명령이 180 s 없으면 더 볼 것이 없다: 유효한 판으로 끝낸다(README 5절, 두 칸 같음)
  if [ $(((now - t0) % 10)) = 0 ] && [ -f fleet_record.jsonl ]; then
    since=$(python3 "$HERE/judge.py" --stalled "$OUT" 2>/dev/null); [ -n "$since" ] && { end="STALLED no transport command since $since s"; break; }
  fi
  # 운반 로봇이 도킹 실패로 격리되면 도크를 쥔 채라 주문이 더 나가지 않는다. 바로 끝낸다(README 5절, 두 칸 같음)
  who=$(grep -hE '"code": "ROBOT_ISOLATED", "detail": "DOCK_FAILED' fleet_record.jsonl 2>/dev/null | grep -oE '"robot": "pode[12]"' | head -1 | grep -oE 'pode[12]')
  [ -n "$who" ] && { end="DOCKSTOP $who"; break; }
  [ $((now - t0)) -ge "$limit" ] && { end="$limit s limit"; break; }
  [ -z "$mon" ] && [ $((now - t0)) -ge 240 ] && { end="fleet did not start in 240 s"; break; }
  if [ -n "$mon" ] && ! kill -0 "$mon" 2>/dev/null; then
    [ -n "$done_at" ] || { done_at=$now; echo "monitor ended at $((now - t0)) s: $(grep -oE 'scenario (PASS|FAIL).*' monitor.log | cut -c1-120)"; }
    [ $((now - done_at)) -ge $([ $GUI = true ] && echo 40 || echo 3) ] && { end="finished"; break; }
  fi
  sleep 1
done
[ -n "$end" ] || end="launch died"
echo "end: $end $(date -Is)" | tee -a meta.txt "$ROOT/runs.txt"
stop_group "$mon"; stop_group $lau
# 녹화기는 부하가 있으면 끝맺기(요약 · zstd 압축 · metadata.yaml)에 25 s보다 오래 걸린다(mppi_stuck p_2d 180 s 넘게)
kill -INT -- "-$bag" 2>/dev/null; for _ in $(seq 300); do kill -0 $bag 2>/dev/null || break; sleep 1; done; stop_group $bag; sleep 5
pgrep -af "gz sim|parameter_bridge|ros2 bag" | cut -c1-140
python3 "$HERE/judge.py" "$OUT" > judge.txt 2>&1; tail -n 1 judge.txt
