#!/usr/bin/env bash
# Gazebo 주문 판: 계획기 주문 판(results/2026-12-17/planner/orders)과 같은 시나리오 · 상자 넷 · 실물 프로필 · NavFn에서 clean_no_prewait만 끔/켬.
#   run.sh <판 수> [첫 판=1]        # 판마다 off · on 차례. 같은 판 번호는 상자 자리가 같다. 같은 실패 두 번이면 그 칸을 멈춘다
#   run.sh one <off|on> <이름> [판 번호]   # 한 판만(도구 확인용, 세지 않음)
# 무거운 작업 잠금 둘은 판마다 쥐었다 놓는다(다른 세션과 번갈아). 남은 메모리가 1800 MB 아래면 그 판을 멈춘다(무효).
# 환경 변수: GZ_INSTALL, GZ_OUT, GZ_ENV(먼저 읽을 의존 환경 파일. 집 PC는 /mnt/c/Users/pjw/ros2camp/wt/w6_env.sh)
set -u
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd); REPO=$(cd "$HERE/../../../.." && pwd); ORDERS=$REPO/results/2026-12-17/planner/orders
GZ_INSTALL=${GZ_INSTALL:-$REPO/install}; GZ_OUT=${GZ_OUT:-$HOME/gz_runs/clean_no_prewait2_1218}
LOCK=$HOME/ros2camp/.heavy_run.lock
set +u; [ -z "${GZ_ENV:-}" ] || source "$GZ_ENV"; source "$GZ_INSTALL/local_setup.bash"
unset ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT FASTRTPS_DEFAULT_PROFILES_FILE
export ROS_DOMAIN_ID=61 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST RMW_IMPLEMENTATION=rmw_fastrtps_cpp GALLIUM_DRIVER=${GALLIUM_DRIVER:-d3d12}
set -a; source "$REPO/tools/real_pode/transport_cleaner/real_1217.conf"
KEEPOUT_ESCAPE=1 CLEAN_PRIVATE_LEAVE=true CLEAN_PRIVATE_GOAL_M=0.25 CLEAN_SHARE=true; set +a   # 실물 프로필에 더하는 넷(계획기 주문 판과 같음)
source "$REPO/tools/real_pode/transport_cleaner/fleet_params.sh"; set -u
[ "$NAV_CTL/$AISLE_FIRST$KEEP_TIMED$PLAN_FAIL_RETRY$RPP_CENTER$CLEANER_NAV$POSE_HOLD$EKF$SCAN_DESKEW/$AMCL_ALPHA/${CLEANER_PLAN_KEEP:-}" = a3g/01111100/0.05/ ] ||
  { echo "real profile changed"; exit 1; }
DRIVE="goal_controller:=FollowPathMPPI_G_settle_A3_e_f_g cleaner_goal_controller:=true plan_keep_timed:=true cleaner_plan_keep:=false
  fsm_plan_fail_retry:=true rpp_center:=true keepout_escape:=true fsm_hold_last_pose:=true"
got=$(readlink -f "$GZ_INSTALL/fleet_gz_sim/share/fleet_gz_sim/launch/gz.launch.py")
[ "$got" = "$REPO/sim/fleet_gz_sim/launch/gz.launch.py" ] || { echo "installed launch is $got, not this tree"; exit 1; }

one() {  # 칸, 판 폴더, 판 번호
  local cell=$1 out=$2 bag lau free
  [ ! -e "$out" ] || { echo "$out already there"; return 1; }
  for _ in $(seq 30); do pgrep -f "^gz sim |bin/ros2 launch" > /dev/null || break; sleep 2; done  # 앞 판이 다 내려올 때까지
  if pgrep -f "^gz sim |bin/ros2 launch" > /dev/null; then echo "another Gazebo is running without the lock"; return 1; fi
  case $cell in off) export CLEAN_NO_PREWAIT=false ;; on) export CLEAN_NO_PREWAIT=true ;; *) echo "bad cell $cell"; return 1 ;; esac
  mkdir -p "$out"; export GZ_PARTITION=prewait2_$$
  python3 "$ORDERS/layout.py" "$3" > "$out/obstacles.yaml" && python3 "$ORDERS/nav_values.py" "$AMCL_ALPHA" "$out/nav.yaml" &&
    make_params "$REPO/pc/fleet_core/fleet_core/data/fleet_params.yaml" "$out/fleet_params.yaml" 2> "$out/params.txt" || return 1
  grep -q "^clean_no_prewait: $CLEAN_NO_PREWAIT" "$out/fleet_params.yaml" || { echo "clean_no_prewait not set"; return 1; }
  echo "$cell $(basename "$out") layout $3 commit $(git -C "$REPO" rev-parse --short HEAD) $(date -Is)" | tee -a "$GZ_OUT/runs.txt"
  ros2 bag record -s mcap -o "$out/bag" --compression-mode file --compression-format zstd \
    -e '^/pode[123]/(plan|plan_kept|cmd_vel|amcl_pose|sim/truth|global_costmap/costmap)$|^/central/events$' > "$out/bag.log" 2>&1 & bag=$!
  setsid timeout -s INT -k 60 25m ros2 launch fleet_gz_sim gz.launch.py layout:=v7 scenario:="$ORDERS/gz_v7_6.yaml" sim_dock_stub:=true \
    cleaners:=pode3 gui:=false rviz:=none nav_log_level:=info fleet_params_file:="$out/fleet_params.yaml" nav_overrides:="$out/nav.yaml" \
    result_dir:="$out" $DRIVE > "$out/launch.log" 2>&1 & lau=$!
  python3 "$ORDERS/place.py" "$out" 60 > "$out/place.txt" 2>&1 || { echo "no obstacles"; kill -INT -- -$lau; }
  while kill -0 $lau 2>/dev/null; do
    free=$(awk '/MemAvailable/ {print int($2/1024)}' /proc/meminfo)
    [ "$free" -ge 1800 ] || { echo "MEMSTOP $free MB $(date -Is)" | tee -a "$out/place.txt"; kill -INT -- -$lau; break; }
    sleep 2
  done
  wait $lau; echo "rc $? $(date -Is)" >> "$out/place.txt"
  kill -TERM $bag; wait $bag
  sleep 10
}
locked() { flock "$LOCK" flock "${LOCK}2" bash "$HERE/run.sh" __one "$@"; }
score() { nice -n 19 python3 "$HERE/judge.py" "$1" > "$1/judge.txt" 2>&1; tail -n 1 "$1/judge.txt"; }  # 잠금을 놓은 뒤 센다

if [ "${1:-}" = __one ]; then one "$2" "$3" "$4"; exit; fi
mkdir -p "$GZ_OUT"
if [ "${1:-}" = one ]; then locked "$2" "$GZ_OUT/$3" "${4:-0}" && score "$GZ_OUT/$3"; exit; fi
for k in $(seq "${2:-1}" $(( ${2:-1} + $1 - 1 ))); do
  for cell in off on; do
    python3 "$HERE/judge.py" --stopped "$GZ_OUT" $cell && { echo "$cell stopped: same failure twice" | tee -a "$GZ_OUT/runs.txt"; continue; }
    for try in "" _b _c; do  # 실시간 비 < 0.9 또는 시작 실패(무효)면 두 번까지 다시
      out=$GZ_OUT/${cell}_$k$try
      [ -e "$out/verdict.json" ] || { locked $cell "$out" "$k" || { echo "$out did not start: stopped" | tee -a "$GZ_OUT/runs.txt"; exit 1; }; score "$out"; }
      python3 "$HERE/judge.py" --valid "$out" && break
    done
  done
done
python3 "$HERE/judge.py" --table "$GZ_OUT" | tee "$GZ_OUT/table.md"
