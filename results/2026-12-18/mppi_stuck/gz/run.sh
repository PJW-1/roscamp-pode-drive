#!/usr/bin/env bash
# 한 판: run.sh <판 이름> <자리 번호 1~3> <묶음 p|r> [보기]   넷째 인자 view면 Gazebo 창과 rviz를 띄운다
# 묶음 p: NAV_PROGRESS_S=3.0, r: MPPI_REGEN=1(운반 로봇만, results/2026-12-18/mppi_stuck/plan.md)
# 코드는 SRC(fix/mppi-stuck-2026-12-18 + sim_wiring.patch + sim_mppi.patch를 푼 폴더의 빌드). 설정은 키트(conf.sh · fleet_params.sh)가 real_1217.conf · hosts.conf에서 만든다.
# 무거운 작업 잠금 둘(.heavy_run.lock, .heavy_run.lock2)을 판마다 함께 쥔다: Gazebo는 한 번에 하나
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
export SRC=${SRC:-$HOME/gg_build/mppi1218/src}
ROOT=${GZ_OUT:-$HOME/gz_runs/mppi1218}; NAME=$1; LAYOUT=$2; SET=$3; GUI=false; RVIZ=none
[ "${4:-}" = view ] && GUI=true RVIZ=fleet
OUT=$ROOT/$NAME
[ -n "$NAME" ] && [[ $LAYOUT =~ ^[1-5]$ ]] && [[ $SET =~ ^[pr]$ ]] || { echo "usage: run.sh <name> <layout 1..5> <set p|r> [view]"; exit 2; }
# 묶음의 스위치는 실물처럼 명령행 환경으로 준다(conf.sh가 프로필보다 앞세운다)
unset NAV_PROGRESS_S MPPI_REGEN
case $SET in p) export NAV_PROGRESS_S=3.0 ;; r) export MPPI_REGEN=1 ;; esac
[ ! -e "$OUT" ] || { echo "$OUT already there"; exit 2; }
exec 7>>"$HOME/ros2camp/.heavy_run.lock" 6>>"$HOME/ros2camp/.heavy_run.lock2"
echo "waiting for the heavy locks $(date +%T)"; flock 7; flock 6; echo "locks taken $(date +%T)"
if pgrep -f "gz sim|ros2 launch" > /dev/null; then echo "another Gazebo is running without the lock:"; pgrep -af "gz sim|ros2 launch" | cut -c1-160; exit 3; fi
source /mnt/c/Users/pjw/ros2camp/wt/w6_env.sh; source "$SRC/install/local_setup.bash" || exit 1
unset ROS_LOCALHOST_ONLY ROS_STATIC_PEERS ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT FASTRTPS_DEFAULT_PROFILES_FILE RMW_IMPLEMENTATION
export ROS_DOMAIN_ID=62 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST GALLIUM_DRIVER=d3d12 GZ_PARTITION=real1217_$$
# 실물 키트와 같은 차례로 읽는다: 설정 파일(청소 2바퀴) 다음에 프로필
KIT=$SRC/tools/real_pode/transport_cleaner
export CONF=$SRC/results/2026-12-17/real_3robot/hosts.conf PROFILE=$KIT/real_1217.conf
source "$KIT/conf.sh" || exit 1; source "$KIT/fleet_params.sh" || exit 1
# 프로필의 로봇 쪽 스위치가 아래 시뮬 인자와 같은지 본다
got="$NAV_CTL/${NAV_PLANNER:-}/${LOCAL_INFLATION:-}/$AISLE_FIRST$KEEP_TIMED$PLAN_FAIL_RETRY$RPP_CENTER$KEEPOUT_ESCAPE$CLEANER_NAV$POSE_HOLD$EKF$SCAN_DESKEW/$AMCL_ALPHA/${CLEANER_PLAN_KEEP:-}/$CLEAN_MAX_LAPS/${NAV_PROGRESS_S:-}/${MPPI_REGEN:-}"
want="a3g///011111100/0.05//2/$([ $SET = p ] && echo 3.0)/$([ $SET = r ] && echo 1)"
[ "$got" = "$want" ] || { echo "real profile changed: $got (want $want)"; exit 1; }
DRIVE="goal_controller:=FollowPathMPPI_G_settle_A3_e_f_g cleaner_goal_controller:=true plan_keep_timed:=true cleaner_plan_keep:=false
  fsm_plan_fail_retry:=true rpp_center:=true keepout_escape:=true fsm_hold_last_pose:=true"
mkdir -p "$OUT" && cd "$OUT" || exit 1
python3 "$HERE/layout.py" "$LAYOUT" > obstacles.yaml && python3 "$HERE/nav_values.py" "$AMCL_ALPHA" nav.yaml &&
  python3 "$HERE/nav_after.py" "${NAV_PROGRESS_S:-}" "${MPPI_REGEN:-}" after.yaml > after.txt &&
  make_params "$SRC/pc/fleet_core/fleet_core/data/fleet_params.yaml" "$OUT/fleet_params.yaml" 2> params.txt || { cat params.txt; exit 1; }
echo "$PARAM_KEYS" | tr ' ' '\n' >> params.txt
echo "$NAME layout $LAYOUT set $SET gui $GUI built $(cat "$SRC/install/.built_head") script $(git -C "$HERE" rev-parse --short HEAD 2>/dev/null) start $(date -Is)" | tee -a "$ROOT/runs.txt" meta.txt
setsid ros2 bag record -s mcap -o "$OUT/bag" --compression-mode file --compression-format zstd \
  -e '^/pode[123]/(plan|plan_kept|move_plan|cmd_vel|amcl_pose|state|sim/truth|global_costmap/costmap)$|^/central/events$' > bag.log 2>&1 7>&- 6>&- & bag=$!
setsid ros2 launch fleet_gz_sim gz.launch.py layout:=v7 scenario:="$HERE/gz_v7_6.yaml" sim_dock_stub:=true cleaners:=pode3 \
  gui:=$GUI rviz:=$RVIZ monitor:=false fleet_record:=true nav_log_level:=info fleet_params_file:="$OUT/fleet_params.yaml" \
  nav_overrides:="$OUT/nav.yaml" transport_nav_after:="$OUT/after.yaml" result_dir:="$OUT" $DRIVE > launch.log 2>&1 7>&- 6>&- & lau=$!
mon=; echo "launch $lau bag $bag" > pids.txt
stop_group() { [ -n "$1" ] || return 0; kill -INT -- "-$1" 2>/dev/null; for _ in $(seq 25); do kill -0 "$1" 2>/dev/null || return 0; sleep 1; done
               kill -TERM -- "-$1" 2>/dev/null; sleep 5; kill -KILL -- "-$1" 2>/dev/null; }
trap 'echo "signal: stopping"; stop_group "$mon"; stop_group $lau; stop_group $bag; exit 130' INT TERM HUP
python3 "$HERE/place.py" "$OUT" 90 > place.txt 2>&1 || { echo "no obstacles"; cat place.txt; stop_group $lau; stop_group $bag; exit 1; }
t0=$(date +%s); end=""; done_at=
while kill -0 $lau 2>/dev/null; do
  now=$(date +%s); avail=$(awk '/MemAvailable/ {print int($2/1024)}' /proc/meminfo); echo "$((now - t0)) $avail" >> mem.txt
  if [ -z "$mon" ] && grep -q "fleet_manager_node-[0-9]*\]: process started" launch.log; then
    setsid python3 "$HERE/monitor_laps.py" --ros-args -r __node:=scenario_monitor -p use_sim_time:=true -p map_file:=v7 \
      -p scenario_file:="$HERE/gz_v7_6.yaml" -p params_file:="$OUT/fleet_params.yaml" -p result_dir:="$OUT" > monitor.log 2>&1 7>&- 6>&- & mon=$!
    echo "monitor $mon" >> pids.txt; echo "fleet started at $((now - t0)) s"
    # 로봇마다 실제로 뜬 진행 검사 · MPPI 잡음 값(유효 판 조건, plan.md 3절). 관제가 뜨자마자 물으면 노드가 아직 없을 수 있어
    # (p_1 pode1 "Node not found") 20 s 기다린 뒤 묻고, 못 찾으면 3 s 간격으로 세 번까지 다시 묻는다
    ( sleep 20; for r in pode1 pode2 pode3; do for k in progress_checker.plugin progress_checker.movement_time_allowance \
        progress_checker.required_movement_angle FollowPathMPPI_G_settle_A3_e_f_g.regenerate_noises; do
        for try in 1 2 3 4; do got=$(timeout 20 ros2 param get /$r/controller_server $k 2>&1 | tr '\n' ' ')
          [[ -z $got || $got == *"Node not found"* ]] || break; sleep 3; done
        echo "$r $k $got"; done; done > live_params.txt 7>&- 6>&- ) &
  fi
  [ "$avail" -lt 1800 ] && { end="MEMSTOP $avail MB"; break; }
  [ $((now - t0)) -ge 2400 ] && { end="2400 s limit"; break; }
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
# 녹화기는 부하가 있으면 끝맺기(요약 · zstd 압축 · metadata.yaml)에 25 s보다 오래 걸린다(p_2d 180 s 넘게). 끊기면 메타데이터를 잃는다(p_1)
kill -INT -- "-$bag" 2>/dev/null; for _ in $(seq 300); do kill -0 $bag 2>/dev/null || break; sleep 1; done; stop_group $bag; sleep 5
pgrep -af "gz sim|parameter_bridge|ros2 bag" | cut -c1-140
python3 "$HERE/judge.py" "$OUT" > judge.txt 2>&1; tail -n 12 judge.txt
