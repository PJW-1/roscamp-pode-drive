#!/usr/bin/env bash
# 주문 판(기준 ../README.md 6절): gz_v7의 앞 주문 6건(gz_v7_6.yaml), 운반 pode1 · pode2 + 청소 pode3, 실물 설정 real_1217.conf, 상자 넷(obstacles.yaml).
#   run.sh <판 수> [첫 판=1]          # 판마다 navfn · smac4 · lattice 차례. 칸마다 같은 실패 두 번이면 그 칸을 멈춘다.
#                                     화면은 띄우지 않는다(사용자 12-17 19:40). 주문 8건으로 돌린 무효 판 둘만 띄웠다
#   run.sh one <칸> <이름> [판 번호]   # 한 판만(도구 확인용, 세지 않음). WINDOWS=1이면 화면을 띄운다
# 무거운 작업 잠금은 판마다 쥐었다 놓는다(다른 세션과 번갈아). 환경 변수: GZ_INSTALL, GZ_OUT
set -u
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd); REPO=$(cd "$HERE/../../../.." && pwd)
GZ_INSTALL=${GZ_INSTALL:-$HOME/ros2camp/build_planner_order1217/install}; GZ_OUT=${GZ_OUT:-$HOME/gz_runs/planner_order_1217}
LOCK=$HOME/ros2camp/.heavy_run.lock
set +u; source "$GZ_INSTALL/setup.bash"
unset ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT FASTRTPS_DEFAULT_PROFILES_FILE
export ROS_DOMAIN_ID=61 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST RMW_IMPLEMENTATION=rmw_fastrtps_cpp
set -a; source "$REPO/tools/real_pode/transport_cleaner/real_1217.conf"
KEEPOUT_ESCAPE=1 CLEAN_PRIVATE_LEAVE=true CLEAN_PRIVATE_GOAL_M=0.25 CLEAN_SHARE=true; set +a   # 실물 프로필에 더하는 넷
source "$REPO/tools/real_pode/transport_cleaner/fleet_params.sh"; set -u
# 프로필의 주행 스위치를 시뮬 인자로 옮긴다. 이 판이 기대하는 값이 아니면 멈춘다
[ "$NAV_CTL/$AISLE_FIRST$KEEP_TIMED$PLAN_FAIL_RETRY$RPP_CENTER$CLEANER_NAV$POSE_HOLD$EKF$SCAN_DESKEW/$AMCL_ALPHA/${CLEANER_PLAN_KEEP:-}" = a3g/01111100/0.05/ ] ||
  { echo "real profile changed"; exit 1; }
DRIVE="goal_controller:=FollowPathMPPI_G_settle_A3_e_f_g cleaner_goal_controller:=true plan_keep_timed:=true cleaner_plan_keep:=false
  fsm_plan_fail_retry:=true rpp_center:=true keepout_escape:=true fsm_hold_last_pose:=true"
got=$(readlink -f "$GZ_INSTALL/fleet_gz_sim/share/fleet_gz_sim/launch/gz.launch.py")
[ "$got" = "$REPO/sim/fleet_gz_sim/launch/gz.launch.py" ] || { echo "installed launch is $got, not this tree"; exit 1; }

one() {  # 칸, 판 폴더, 판 번호
  local cell=$1 out=$2 extra="" smac="" bag lau gui=false rviz=none
  [ ! -e "$out" ] || { echo "$out already there"; return 1; }
  case $cell in navfn) ;; lattice) extra=lattice_on_block:=true ;; smac4) smac=4 ;; *) echo "bad cell $cell"; return 1 ;; esac
  [ "${WINDOWS:-0}" = 1 ] && gui=true rviz=fleet
  mkdir -p "$out"; export GZ_PARTITION=orders_$$
  python3 "$HERE/layout.py" "$3" > "$out/obstacles.yaml" && python3 "$HERE/nav_values.py" "$AMCL_ALPHA" "$out/nav.yaml" $smac &&
    make_params "$REPO/pc/fleet_core/fleet_core/data/fleet_params.yaml" "$out/fleet_params.yaml" 2> "$out/params.txt" || return 1
  echo "$cell $(basename "$out") layout $3 commit $(git -C "$REPO" rev-parse --short HEAD) $(date -Is)" | tee -a "$GZ_OUT/runs.txt"
  ros2 bag record -s mcap -o "$out/bag" --compression-mode file --compression-format zstd \
    -e '^/pode[123]/(plan|plan_kept|cmd_vel|amcl_pose|sim/truth|global_costmap/costmap)$|^/central/events$' > "$out/bag.log" 2>&1 & bag=$!
  setsid timeout -s INT -k 60 25m ros2 launch fleet_gz_sim gz.launch.py layout:=v7 scenario:="$HERE/gz_v7_6.yaml" sim_dock_stub:=true \
    cleaners:=pode3 gui:=$gui rviz:=$rviz nav_log_level:=info fleet_params_file:="$out/fleet_params.yaml" nav_overrides:="$out/nav.yaml" \
    result_dir:="$out" $DRIVE $extra > "$out/launch.log" 2>&1 & lau=$!
  python3 "$HERE/place.py" "$out" 60 > "$out/place.txt" 2>&1 || { echo "no obstacles"; kill -INT -- -$lau; }
  wait $lau; echo "rc $? $(date -Is)" >> "$out/place.txt"
  kill -TERM $bag; wait $bag
  sleep 10
  python3 "$HERE/judge.py" "$out" > "$out/judge.txt" 2>&1; tail -n 3 "$out/judge.txt"
}

if [ "${1:-}" = __one ]; then one "$2" "$3" "$4"; exit; fi
mkdir -p "$GZ_OUT"
if [ "${1:-}" = one ]; then exec flock "$LOCK" bash "$0" __one "$2" "$GZ_OUT/$3" "${4:-0}"; fi
for k in $(seq "${2:-1}" $(( ${2:-1} + $1 - 1 ))); do
  for cell in navfn smac4 lattice; do
    python3 "$HERE/judge.py" --stopped "$GZ_OUT" $cell && { echo "$cell stopped: 3 runs done or same failure twice" | tee -a "$GZ_OUT/runs.txt"; continue; }
    for try in "" _b _c; do  # 실시간 비 < 0.9 또는 시작 실패(무효)면 두 번까지 다시
      out=$GZ_OUT/${cell}_$k$try
      [ -e "$out/verdict.json" ] || flock "$LOCK" bash "$0" __one $cell "$out" "$k"
      python3 "$HERE/judge.py" --valid "$out" && break
    done
  done
done
