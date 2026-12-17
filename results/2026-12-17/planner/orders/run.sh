#!/usr/bin/env bash
# 주문 판(기준 ../README.md 6절): gz_v7 주문 8건, 운반 pode1 · pode2 + 청소 pode3, demo_1214.conf 설정, 상자 다섯(obstacles.yaml).
#   run.sh <판 수> [첫 판=1]     # 판마다 navfn · smac4 · lattice 차례. 칸마다 같은 실패 두 번이면 그 칸을 멈춘다.
#                                세 칸 모두 첫 판은 Gazebo · RViz 화면을 띄운다(사용자 요청)
#   run.sh one <칸> <이름>       # 한 판만(도구 확인용). GUI=1이면 화면을 띄운다
# 무거운 작업 잠금은 판마다 쥐었다 놓는다(다른 세션과 번갈아). 환경 변수: GZ_INSTALL, GZ_OUT
set -u
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd); REPO=$(cd "$HERE/../../../.." && pwd)
GZ_INSTALL=${GZ_INSTALL:-$HOME/ros2camp/build_planner1217/install}; GZ_OUT=${GZ_OUT:-$HOME/gz_runs/planner_1217/orders}
LOCK=$HOME/ros2camp/.heavy_run.lock
set +u; source "$GZ_INSTALL/setup.bash"
unset ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT FASTRTPS_DEFAULT_PROFILES_FILE
export ROS_DOMAIN_ID=61 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST RMW_IMPLEMENTATION=rmw_fastrtps_cpp
set -a; source "$REPO/tools/real_pode/transport_cleaner/demo_1214.conf"; set +a
source "$REPO/tools/real_pode/transport_cleaner/fleet_params.sh"; set -u
# 프로필의 주행 스위치를 시뮬 인자로 옮긴다. 이 판이 기대하는 값이 아니면 멈춘다
[ "$NAV_CTL$AISLE_FIRST$KEEP_TIMED$PLAN_FAIL_RETRY$RPP_CENTER" = a3g0111 ] || { echo "demo profile changed"; exit 1; }
DRIVE="goal_controller:=FollowPathMPPI_G_settle_A3_e_f_g plan_keep_timed:=true fsm_plan_fail_retry:=true rpp_center:=true"
got=$(readlink -f "$GZ_INSTALL/fleet_gz_sim/share/fleet_gz_sim/launch/gz.launch.py")
[ "$got" = "$REPO/sim/fleet_gz_sim/launch/gz.launch.py" ] || { echo "installed launch is $got, not this tree"; exit 1; }

one() {  # 칸, 판 폴더
  local cell=$1 out=$2 extra="" bag lau gui=false rviz=none
  [ ! -e "$out" ] || { echo "$out already there"; return 1; }
  case $cell in navfn) ;; lattice) extra=lattice_on_block:=true ;;
    smac4) extra="nav_overrides:=$GZ_OUT/smac4.yaml cleaner_nav_overrides:=false" ;; *) echo "bad cell $cell"; return 1 ;; esac
  [ "${GUI:-0}" = 1 ] && gui=true rviz=fleet
  mkdir -p "$out"; cp "$HERE/obstacles.yaml" "$out/"; export GZ_PARTITION=orders_$$
  python3 "$HERE/../gz/smac_override.py" 4 "$GZ_OUT/smac4.yaml"
  make_params "$REPO/pc/fleet_core/fleet_core/data/fleet_params.yaml" "$out/fleet_params.yaml" 2> "$out/params.txt" || return 1
  echo "$cell $(basename "$out") commit $(git -C "$REPO" rev-parse --short HEAD) $(date -Is)" | tee -a "$GZ_OUT/runs.txt"
  ros2 bag record -s mcap -o "$out/bag" --compression-mode file --compression-format zstd \
    -e '^/pode[123]/(plan|plan_kept|cmd_vel|amcl_pose|sim/truth|global_costmap/costmap)$|^/central/events$' > "$out/bag.log" 2>&1 & bag=$!
  setsid timeout -s INT -k 60 25m ros2 launch fleet_gz_sim gz.launch.py layout:=v7 scenario:=gz_v7 sim_dock_stub:=true \
    cleaners:=pode3 gui:=$gui rviz:=$rviz nav_log_level:=info fleet_params_file:="$out/fleet_params.yaml" \
    result_dir:="$out" $DRIVE $extra > "$out/launch.log" 2>&1 & lau=$!
  python3 "$HERE/place.py" 60 > "$out/place.txt" 2>&1 || { echo "no obstacles"; kill -INT -- -$lau; }
  wait $lau; echo "rc $? $(date -Is)" >> "$out/place.txt"
  kill -TERM $bag; wait $bag
  sleep 10
  python3 "$HERE/judge.py" "$out" > "$out/judge.txt" 2>&1; tail -n 3 "$out/judge.txt"
}

if [ "${1:-}" = __one ]; then one "$2" "$3"; exit; fi
mkdir -p "$GZ_OUT"
if [ "${1:-}" = one ]; then exec flock "$LOCK" bash "$0" __one "$2" "$GZ_OUT/$3"; fi
for k in $(seq "${2:-1}" $(( ${2:-1} + $1 - 1 ))); do
  for cell in navfn smac4 lattice; do
    python3 "$HERE/judge.py" --stopped "$GZ_OUT" $cell && { echo "$cell stopped: same failure twice" | tee -a "$GZ_OUT/runs.txt"; continue; }
    for try in "" _b _c; do  # 실시간 비 < 0.9 또는 시작 실패(무효)면 두 번까지 다시
      out=$GZ_OUT/${cell}_$k$try
      [ -e "$out/verdict.json" ] || GUI=$(( k == 1 )) flock "$LOCK" bash "$0" __one $cell "$out"
      python3 "$HERE/judge.py" --valid "$out" && break
    done
  done
done
