#!/usr/bin/env bash
# 사람 비키기(person_dodge) 주문 판 한 판: run.sh <판 이름> [view]   둘째 인자 view면 Gazebo 창과 rviz
# 바탕은 results/2026-12-23/closing_guard/gz/order/run.sh. 다른 점
# - 로봇 셋에 fsm_vision_link · fsm_person_dodge를 켠다. PERSON_DODGE=0이면 vision_link만 켠다(기본 1)
# - PERSON_MOVERS=1(기본)이면 fsm_person_dodge_movers도 켠다: 카메라가 못 봐도 라이다에서 움직이면 사람처럼 피한다. 스캔도 녹화한다
# - LOC_WATCH=1이면 달리는 중 위치 잃음 확인(fsm_loc_watch)을, PASS_MARGIN_M이 0보다 크면 청소 로봇의 계획에 선 로봇 둘레 여유를 켠다(둘 다 기본 끔)
# - PERSON_DODGE=1이면 관제 파라미터에 yield_takes_nodes: true가 있어야 시작한다(fleet_params.sh의 make_params가 쓴다)
# - 사람 모형(person.py, 0.06 m/s)이 /sim/person_markers를 내고, 로봇마다 검출 대역(tools/vision_stand_in)을 하나씩 띄운다
# - 프로필 real_1217.conf 그대로를 시뮬 인자로 옮긴다. 시뮬이 따라 하지 못하는 실물 스위치: 카메라 · 검출 노드(대역으로 바꿈),
#   IMU_REC(녹화만), CPU 줄이기 스위치(보드용), 도킹(시뮬 대역), 비상정지(estop_stub: 관제는 이 값을 받아야 지시를 낸다)
# 환경 값: SRC, GZ_OUT(기본 ~/gz_runs/person_dodge_1224/order), PD_DOMAIN(기본 75), PD_WALL_LIMIT_S(기본 2400), PERSON_DODGE · PERSON_MOVERS · LOC_WATCH(0|1), PASS_MARGIN_M(m, 기본 0),
#   LAYOUT(상자 자리 1 ~ 5, 기본 1)
# 무거운 작업 잠금 둘(.heavy_run.lock, .heavy_run.lock2)을 함께 쥔다: Gazebo는 한 번에 하나
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
STAND=$(cd "$HERE/../../../tools/vision_stand_in" && pwd) || exit 1
export SRC=${SRC:-$HOME/gg_build/person_dodge_1224/src}
export PERSON_DODGE=${PERSON_DODGE:-1}; export PERSON_MOVERS=${PERSON_MOVERS:-$PERSON_DODGE}  # conf.sh · fleet_params.sh보다 먼저(환경 값이 프로필보다 앞선다)
ROOT=${GZ_OUT:-$HOME/gz_runs/person_dodge_1224/order}; NAME=$1; LAYOUT=${LAYOUT:-1}; LOC_WATCH=${LOC_WATCH:-0}; PASS_MARGIN_M=${PASS_MARGIN_M:-0}; GUI=false; RVIZ=none
[ "${2:-}" = view ] && GUI=true RVIZ=fleet
OUT=$ROOT/$NAME
[ -n "$NAME" ] && [[ $LAYOUT =~ ^[1-5]$ ]] && [[ $PERSON_DODGE$PERSON_MOVERS =~ ^(00|10|11)$ ]] && [[ $LOC_WATCH =~ ^[01]$ ]] && [[ $PASS_MARGIN_M =~ ^0(\.0[0-9]+)?$ ]] ||
  { echo "usage: [PERSON_DODGE=0|1] [PERSON_MOVERS=0|1, 1 needs PERSON_DODGE=1] [LOC_WATCH=0|1] [PASS_MARGIN_M=0|0.0N] [LAYOUT=1..5] run.sh <name> [view]"; exit 2; }
[ ! -e "$OUT" ] || { echo "$OUT already there"; exit 2; }
mkdir -p "$ROOT"
exec 7>>"$HOME/ros2camp/.heavy_run.lock" 6>>"$HOME/ros2camp/.heavy_run.lock2"
echo "waiting for the heavy locks $(date +%T)"
flock -w "${LOCK_WAIT_S:-86400}" 7 && flock -w "${LOCK_WAIT_S:-86400}" 6 || { echo "no heavy lock, stop"; exit 3; }
echo "locks taken $(date +%T)"
if pgrep -f "gz sim|ros2 launch" > /dev/null; then echo "another Gazebo is running without the lock:"; pgrep -af "gz sim|ros2 launch" | cut -c1-160; exit 3; fi
source /mnt/c/Users/pjw/ros2camp/wt/w6_env.sh; source "$SRC/install/local_setup.bash" || exit 1
unset ROS_LOCALHOST_ONLY ROS_STATIC_PEERS ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT FASTRTPS_DEFAULT_PROFILES_FILE RMW_IMPLEMENTATION
export ROS_DOMAIN_ID=${PD_DOMAIN:-75} ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST GALLIUM_DRIVER=d3d12 GZ_PARTITION=person_dodge_$$
# 실물 키트와 같은 차례로 읽는다: 설정 파일(청소 2바퀴) 다음에 프로필
KIT=$SRC/tools/real_pode/transport_cleaner
export CONF=$SRC/results/2026-12-17/real_3robot/hosts.conf PROFILE=$KIT/real_1217.conf
source "$KIT/conf.sh" || exit 1; source "$KIT/fleet_params.sh" || exit 1
# 프로필의 로봇 쪽 스위치가 아래 시뮬 인자와 같은지 본다(바뀌면 시뮬 인자를 고친 뒤 이 글을 고친다)
got="$NAV_CTL/${NAV_PLANNER:-}/${LOCAL_INFLATION:-}/$AISLE_FIRST$KEEP_TIMED$PLAN_FAIL_RETRY$RPP_CENTER$KEEPOUT_ESCAPE$CLEANER_NAV$POSE_HOLD$EKF$SCAN_DESKEW/$AMCL_ALPHA/${CLEANER_PLAN_KEEP:-}/$CLEAN_MAX_LAPS/${NAV_PROGRESS_S:-}/${MPPI_REGEN:-}/${EARLY_YIELD:-}${AMCL_REFRESH:-}${VISION_LINK:-}/${KEEP_NEAR_M:-}"
[ "$got" = "a3g/smac2d//011111100/0.05//2/3.0/0/111/" ] || { echo "real profile changed: $got"; exit 1; }
# 운반 로봇: A3g · Smac 2D · 진행 검사 3 s · 길 유지 시간 조건 · 길 실패 재시도 · 통로 가운데 · 금지 구역 탈출.
# 청소 로봇: A3g(CLEANER_NAV=1), 길 유지 끔, NavFn. 모든 로봇: 마지막 자세 보내기 · 닿기 전 양보 · 서 있는 동안 AMCL 다시 맞추기
DRIVE="goal_controller:=FollowPathMPPI_G_settle_A3_e_f_g cleaner_goal_controller:=true plan_keep_timed:=true cleaner_plan_keep:=false
  fsm_plan_fail_retry:=true rpp_center:=true keepout_escape:=true fsm_hold_last_pose:=true fsm_early_yield:=true fsm_amcl_refresh:=true
  fsm_vision_link:=true fsm_person_dodge:=$([ "$PERSON_DODGE" = 1 ] && echo true || echo false)
  fsm_person_dodge_movers:=$([ "$PERSON_MOVERS" = 1 ] && echo true || echo false)
  fsm_loc_watch:=$([ "$LOC_WATCH" = 1 ] && echo true || echo false) peer_pass_margin_m:=$PASS_MARGIN_M"
mkdir -p "$OUT" && cd "$OUT" || exit 1
python3 "$HERE/layout.py" "$LAYOUT" > obstacles.yaml && python3 "$HERE/nav_values.py" "$AMCL_ALPHA" nav.yaml &&
  python3 "$HERE/nav_after.py" "${NAV_PROGRESS_S:-}" "${MPPI_REGEN:-}" "${NAV_PLANNER:-}" after.yaml > after.txt &&
  make_params "$SRC/pc/fleet_core/fleet_core/data/fleet_params.yaml" "$OUT/fleet_params.yaml" 2> params.txt || { cat params.txt; exit 1; }
echo "$PARAM_KEYS" | tr ' ' '\n' >> params.txt
if [ "$PERSON_DODGE" = 1 ] && ! grep -Eq '^yield_takes_nodes: *true( |$)' fleet_params.yaml; then
  echo "PERSON_DODGE=1 but fleet_params.yaml has no yield_takes_nodes: true, stop"; exit 1; fi
echo "$NAME layout $LAYOUT person_dodge $PERSON_DODGE movers $PERSON_MOVERS loc_watch $LOC_WATCH pass_margin $PASS_MARGIN_M gui $GUI built $(cat "$SRC/install/.built_head" 2>/dev/null) script $(cat "$HERE"/*.sh "$HERE"/*.py "$HERE"/*.yaml "$STAND"/*.py | sha1sum | cut -c1-10) start $(date -Is)" | tee -a "$ROOT/runs.txt" meta.txt
setsid ros2 bag record -s mcap -o "$OUT/bag" --compression-mode file --compression-format zstd \
  -e '^/pode[123]/(plan|plan_kept|move_plan|cmd_vel|amcl_pose|state|scan|sim/truth|global_costmap/costmap|vision/detections)$|^/central/events$|^/sim/person_markers$' > bag.log 2>&1 7>&- 6>&- & bag=$!
setsid ros2 launch fleet_gz_sim gz.launch.py layout:=v7 scenario:="$HERE/gz_v7_6.yaml" sim_dock_stub:=true estop_stub:=true cleaners:=pode3 \
  gui:=$GUI rviz:=$RVIZ monitor:=false fleet_record:=true nav_log_level:=info fleet_params_file:="$OUT/fleet_params.yaml" \
  nav_overrides:="$OUT/nav.yaml" transport_nav_after:="$OUT/after.yaml" result_dir:="$OUT" $DRIVE > launch.log 2>&1 7>&- 6>&- & lau=$!
mon=; per=; eyes=(); echo "launch $lau bag $bag" > pids.txt
stop_group() { [ -n "$1" ] || return 0; kill -INT -- "-$1" 2>/dev/null; for _ in $(seq 25); do kill -0 "$1" 2>/dev/null || return 0; sleep 1; done
               kill -TERM -- "-$1" 2>/dev/null; sleep 5; kill -KILL -- "-$1" 2>/dev/null; }
trap 'echo "signal: stopping"; stop_group "$per"; for e in "${eyes[@]}"; do stop_group "$e"; done; stop_group "$mon"; stop_group $lau; stop_group $bag; exit 130' INT TERM HUP
# 상자를 놓는 동안(Gazebo가 뜨는 동안)에도 메모리 안전장치를 본다
python3 "$HERE/place.py" "$OUT" 90 > place.txt 2>&1 7>&- 6>&- & pl=$!
while kill -0 $pl 2>/dev/null; do
  avail=$(awk '/MemAvailable/ {print int($2/1024)}' /proc/meminfo)
  [ "$avail" -lt 1800 ] && { echo "end: MEMSTOP $avail MB while placing $(date -Is)" | tee -a meta.txt "$ROOT/runs.txt"; kill $pl; stop_group $lau; stop_group $bag; exit 4; }
  sleep 1
done
wait $pl || { echo "no obstacles"; cat place.txt; stop_group $lau; stop_group $bag; exit 1; }
setsid python3 "$HERE/person.py" "$OUT" 90 > person.log 2>&1 7>&- 6>&- & per=$!
for k in 1 2 3; do  # 놓침 · 잡음이 로봇마다 다르게 seed를 나눈다
  setsid python3 "$STAND/person_detections.py" --ros-args -r __ns:=/pode$k -p use_sim_time:=true -p seed:=$k > eyes_pode$k.log 2>&1 7>&- 6>&- & eyes+=($!)
done
echo "person $per eyes ${eyes[*]}" >> pids.txt
t0=$(date +%s); end=""; done_at=; limit=${PD_WALL_LIMIT_S:-2400}
while kill -0 $lau 2>/dev/null; do
  now=$(date +%s); avail=$(awk '/MemAvailable/ {print int($2/1024)}' /proc/meminfo); echo "$((now - t0)) $avail" >> mem.txt
  if [ -z "$mon" ] && grep -q "fleet_manager_node-[0-9]*\]: process started" launch.log; then
    setsid python3 "$HERE/monitor_laps.py" --ros-args -r __node:=scenario_monitor -p use_sim_time:=true -p map_file:=v7 \
      -p scenario_file:="$HERE/gz_v7_6.yaml" -p params_file:="$OUT/fleet_params.yaml" -p result_dir:="$OUT" > monitor.log 2>&1 7>&- 6>&- & mon=$!
    echo "monitor $mon" >> pids.txt; echo "fleet started at $((now - t0)) s"
    # 로봇마다 실제로 뜬 값(유효 판 조건, person_sums.py live_problems): 비전 연결 · 사람 비키기 · 진행 검사 · 계획기. 20 s 뒤 묻고 못 찾으면 세 번까지 다시
    ( sleep 20; for r in pode1 pode2 pode3; do
        for k in pode_fsm:vision_link pode_fsm:person_dodge pode_fsm:person_dodge_movers pode_fsm:loc_watch peer_obstacles:pass_margin_m controller_server:progress_checker.plugin \
            controller_server:progress_checker.movement_time_allowance planner_server:GridBased.plugin; do
          for try in 1 2 3 4; do got=$(timeout 20 ros2 param get /$r/${k%%:*} ${k#*:} 2>&1 | tr '\n' ' ')
            [[ -z $got || $got == *"Node not found"* || $got == *"timed out"* ]] || break; sleep 3; done
          echo "$r $k $got"; done; done > live_params.txt 7>&- 6>&- ) &
  fi
  [ "$avail" -lt 1800 ] && { end="MEMSTOP $avail MB"; break; }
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
stop_group "$per"; for e in "${eyes[@]}"; do stop_group "$e"; done; stop_group "$mon"; stop_group $lau
# 녹화기는 부하가 있으면 끝맺기(요약 · zstd 압축 · metadata.yaml)에 25 s보다 오래 걸린다(mppi_stuck p_2d 180 s 넘게)
kill -INT -- "-$bag" 2>/dev/null; for _ in $(seq 300); do kill -0 $bag 2>/dev/null || break; sleep 1; done; stop_group $bag; sleep 5
pgrep -af "gz sim|parameter_bridge|ros2 bag" | cut -c1-140
python3 "$HERE/judge.py" "$OUT" > judge.txt 2>&1; tail -n 14 judge.txt
for tool in items waste pose_alarms; do python3 "$HERE/$tool.py" "$OUT" > "$tool.txt" 2>&1 || { echo "$tool failed:"; tail -3 "$tool.txt"; }; done
