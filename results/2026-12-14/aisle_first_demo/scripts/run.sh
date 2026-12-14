#!/usr/bin/env bash
# 통로 먼저 Gazebo 판(A3g, f_cart · h_block, 끔 · 켬 × 5판). 기준 ../README.md 1~5절
#   bash run.sh check   # 설치본 확인(Gazebo 없음)
#   bash run.sh run     # 무거운 잠금 아래서 끔 묶음 → 켬 묶음, 끝나면 report.py
#   bash run.sh report  # report.py만 다시
# 환경 변수(괄호는 기본): AF_INSTALL(~/ros2camp/build_aisle1215/install) AF_ROOT(~/gz_runs/aisle_demo_1214)
set -u
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
REPO=$(cd "$HERE/../../../.." && pwd)
AF_INSTALL=${AF_INSTALL:-$HOME/ros2camp/build_aisle1215/install}
AF_ROOT=${AF_ROOT:-$HOME/gz_runs/aisle_demo_1214}
A3G=FollowPathMPPI_G_settle_A3_e_f_g
CFG=$REPO/docs/mppi_light_2026-11-27/gz_demo.yaml
LOCK=$HOME/ros2camp/.heavy_run.lock
env_on() { set +u; source "$AF_INSTALL/local_setup.bash"; set -u; export ROS_DOMAIN_ID=61; }

bench() {  # $1 = off|on
  # 무거운 잠금은 밖의 flock이 쥔다. run_bench.sh 자체 잠금(옛 WSL 경로)은 끈다
  BENCH_LOCK= BENCH_DOMAIN=61 BENCH_REPEATS=5 BENCH_CONFIG=$CFG BENCH_CONTROLLERS=$A3G \
    BENCH_LAUNCH_ARGS="aisle_first:=$([ "$1" = on ] && echo true || echo false) goal_controller:=$A3G mppi_auto:=false" \
    bash "$REPO/tools/nav_bench/run_bench.sh" "$AF_ROOT/aisle_$1" f_cart h_block
}

case "${1:-}" in
  check)
    env_on
    for p in pode_aisle_first pode_nav_config fleet_gz_sim pode_delay_comp pode_timing_shim; do
      prefix=$(ros2 pkg prefix "$p") || exit 1
      case $prefix in "$AF_INSTALL"*) ;; *) echo "$p from $prefix, not $AF_INSTALL"; exit 1 ;; esac
    done
    # 설치본 launch가 이 트리 파일인지(심볼릭 링크 설치)
    for pair in pode_nav_config:pode/pode_nav_config/launch/nav2.launch.py \
                fleet_gz_sim:sim/fleet_gz_sim/launch/one_pode.launch.py; do
      got=$(readlink -f "$AF_INSTALL/${pair%%:*}/share/${pair%%:*}/launch/$(basename "${pair#*:}")")
      [ "$got" = "$REPO/${pair#*:}" ] || { echo "installed ${pair%%:*} launch is $got, not this tree"; exit 1; }
    done
    grep -q "^    $A3G:" "$AF_INSTALL/pode_nav_config/share/pode_nav_config/params/nav_ctl_blocks.yaml" || { echo "no $A3G block"; exit 1; }
    [ -z "${LIBGL_ALWAYS_SOFTWARE:-}" ] || { echo "LIBGL_ALWAYS_SOFTWARE is set (GPU render wanted)"; exit 1; }
    echo "check ok: $AF_INSTALL, commit $(git -C "$REPO" rev-parse --short HEAD)"
    ;;
  run)
    bash "$0" check || exit 1
    mkdir -p "$AF_ROOT"
    echo "aisle_first_demo commit $(git -C "$REPO" rev-parse --short HEAD) $(date -Is)" >> "$AF_ROOT/commits.txt"
    env_on
    export -f bench; export REPO AF_ROOT A3G CFG
    flock "$LOCK" bash -c 'bench off; r1=$?; bench on; r2=$?; exit $((r1 | r2))'; rc=$?
    echo "bench rc $rc $(date -Is)" >> "$AF_ROOT/commits.txt"
    bash "$0" report
    exit $rc
    ;;
  report)
    env_on
    for d in aisle_off aisle_on; do
      python3 "$REPO/tools/nav_bench/report.py" --config "$CFG" --legs "$AF_ROOT/$d/legs" \
        --out "$AF_ROOT/$d/report" > "$AF_ROOT/$d/report.out" 2>&1 || echo "report $d failed, see $AF_ROOT/$d/report.out"
    done
    ;;
  *) sed -n '2,6p' "$0"; exit 2 ;;
esac
