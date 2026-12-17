#!/usr/bin/env bash
# Gazebo 판(기준 ../README.md). 시연 프로필 설정(A3g, 길 유지 시간 조건 켬, 통로 먼저 끔), 실시간, localhost, 도메인 61.
#   run.sh b [판 수]          # 주머니 장면, LATTICE_ON_BLOCK 켬
#   run.sh a <벌점> [판 수]   # 장면 둘 × NavFn · Smac 2D(벌점)
# 바깥에서 무거운 잠금을 쥔다: flock ~/ros2camp/.heavy_run.lock bash run.sh ...
# 환경 변수: GZ_INSTALL(~/ros2camp/build_planner1217/install) GZ_OUT(~/gz_runs/planner_1217)
set -u
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd); REPO=$(cd "$HERE/../../../.." && pwd)
GZ_INSTALL=${GZ_INSTALL:-$HOME/ros2camp/build_planner1217/install}; GZ_OUT=${GZ_OUT:-$HOME/gz_runs/planner_1217}
A3G=FollowPathMPPI_G_settle_A3_e_f_g
set +u; source "$GZ_INSTALL/setup.bash"; set -u
unset ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT FASTRTPS_DEFAULT_PROFILES_FILE
export ROS_DOMAIN_ID=61 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST RMW_IMPLEMENTATION=rmw_fastrtps_cpp
for pair in pode_nav_config:pode/pode_nav_config/launch/nav2.launch.py fleet_gz_sim:sim/fleet_gz_sim/launch/one_pode.launch.py; do
  got=$(readlink -f "$GZ_INSTALL/${pair%%:*}/share/${pair%%:*}/launch/$(basename "${pair#*:}")")
  [ "$got" = "$REPO/${pair#*:}" ] || { echo "installed launch is $got, not this tree"; exit 1; }
done

cell() {  # 이름, 장면, 더할 launch 인자, 덮어쓰기 yaml, 판 수, 멈출 실패 수
  local out=$GZ_OUT/$1 cfg=$HERE/scenes/$2.yaml bag bench
  [ ! -e "$out" ] || { echo "$out already there"; return 1; }
  mkdir -p "$out"; echo "$1 commit $(git -C "$REPO" rev-parse --short HEAD) $(date -Is)" | tee -a "$GZ_OUT/runs.txt"
  ros2 bag record -s mcap -o "$out/bag" --compression-mode file --compression-format zstd -d 120 \
    -e '^/pode1/(plan|plan_kept|cmd_vel|odom|amcl_pose|tf|tf_static|scan|sim/truth|global_costmap/costmap|local_costmap/costmap|controller_selector)$|^/clock$' \
    > "$out/bag.log" 2>&1 & bag=$!
  BENCH_LOCK= BENCH_DOMAIN=61 BENCH_REPEATS=$5 BENCH_CONFIG=$cfg BENCH_CONTROLLERS=$A3G BENCH_OVERRIDES=$4 \
    BENCH_LAUNCH_ARGS="goal_controller:=$A3G mppi_auto:=false plan_keep_timed:=true nav_log_level:=info $3" \
    bash "$REPO/tools/nav_bench/run_bench.sh" "$out" "$2" & bench=$!
  while kill -0 $bench 2>/dev/null; do  # 조기 종료: 실패가 정한 수에 닿으면 멈춘다
    sleep 10
    if python3 "$HERE/judge.py" --stop "$6" "$out" "$cfg"; then echo "early stop" | tee -a "$out/EARLY_STOP"; kill -TERM $bench; break; fi
  done
  wait $bench; echo "$1 rc $? $(date -Is)" | tee -a "$GZ_OUT/runs.txt"
  kill -TERM $bag; wait $bag  # 스크립트가 띄운 배경 작업은 SIGINT를 무시한다
  python3 "$HERE/judge.py" "$out" "$cfg" | tee "$out/judge.txt"
}

case "${1:-}" in
  b) cell "pocket_on${TAG:-}" pocket lattice_on_block:=true "" "${2:-5}" pocket:2 ;;
  a)
    mkdir -p "$GZ_OUT"; python3 "$HERE/smac_override.py" "$2" "$GZ_OUT/smac$2.yaml" || exit 1
    for s in e3q2_cart_side oi_me; do
      cell "${s}_smac$2${TAG:-}" $s "" "$GZ_OUT/smac$2.yaml" "${3:-5}" contact:2
      cell "${s}_navfn${TAG:-}" $s "" "" "${3:-5}" contact:2
    done ;;
  *) sed -n 2,7p "$0"; exit 2 ;;
esac
