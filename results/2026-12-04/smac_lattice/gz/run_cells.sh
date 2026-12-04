#!/usr/bin/env bash
# Smac Lattice Gazebo 칸(docs/smac_lattice_criteria_2026-12-04.md 4 · 5절). 준비만 했다: 12-04에는 돌리지 않았다.
# 기본은 명령만 찍는다(DRY=1). 실제로 돌리려면 사용자 말이 있은 뒤 WSL에서:
#   DRY=0 bash results/2026-12-04/smac_lattice/gz/run_cells.sh stage1
#   DRY=0 bash results/2026-12-04/smac_lattice/gz/run_cells.sh stage2   (1단계 통과 뒤)
# 환경 변수:
#   INSTALL   이 브랜치를 빌드한 install(기본 ~/gg_build/n5_smac/install)
#   OUT_ROOT  원자료 폴더(기본 ~/gz_runs/smac_lattice_2026-12-04)
#   FOOTPRINT_ARGS  2단계 R4의 F1 칸에 더할 gz.launch.py 인자(발자국 막힘 판정 트랙, 합친 뒤 정한다). 비면 R4의 F1 칸은 건너뛴다
# 도메인 76, Gazebo 잠금 /mnt/c/Users/pjw/ros2camp/.heavy_run.lock(nav_bench run_bench.sh가 시나리오마다 잡는다), GALLIUM_DRIVER=d3d12.
set -u
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
REPO=$(cd "$HERE/../../../.." && pwd)
DRY=${DRY:-1}
STAGE=${1:-stage1}
INSTALL=${INSTALL:-$HOME/gg_build/n5_smac/install}
OUT_ROOT=${OUT_ROOT:-$HOME/gz_runs/smac_lattice_2026-12-04}
LOCK=/mnt/c/Users/pjw/ros2camp/.heavy_run.lock
export ROS_DOMAIN_ID=76 GALLIUM_DRIVER=d3d12 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST RMW_IMPLEMENTATION=rmw_fastrtps_cpp
BENCH=$REPO/tools/nav_bench/run_bench.sh

run() {
  echo "+ $*"
  [ "$DRY" = 0 ] || return 0
  "$@"
}

setup() {
  if [ "$DRY" = 0 ]; then
    set +u
    source /opt/ros/jazzy/setup.bash
    source "$INSTALL/setup.bash" || { echo "no install at $INSTALL"; exit 1; }
    set -u
    ros2 pkg prefix nav2_smac_planner > /dev/null || { echo "nav2_smac_planner missing"; exit 1; }
  fi
  [ "$DRY" = 0 ] && mkdir -p "$OUT_ROOT"
}

# 1단계: 장면마다 N 5 -> S 5 -> S 5 -> N 5(ABBA). 칸 이름 = <장면>_<N|S>_<a|b>
bench_cell() {  # scene config smac(true|false) half
  local scene=$1 config=$2 smac=$3 half=$4 cell
  cell=${scene}_$([ "$smac" = true ] && echo S || echo N)_$half
  run env BENCH_DOMAIN=76 BENCH_LOCK="$LOCK" BENCH_CONFIG="$HERE/$config" \
    BENCH_CONTROLLERS=FollowPathGoal BENCH_REPEATS=5 \
    BENCH_LAUNCH_ARGS="nav_smac_lattice:=$smac" \
    bash "$BENCH" "$OUT_ROOT/stage1/$cell" "$scene"
}

stage1() {
  for spec in "f_cart corridor.yaml" "hall_cart corridor.yaml" "e3_box e3.yaml"; do
    set -- $spec
    bench_cell "$1" "$2" false a
    bench_cell "$1" "$2" true a
    bench_cell "$1" "$2" true b
    bench_cell "$1" "$2" false b
  done
  echo "판정: python3 $REPO/tools/nav_bench/smac_cells.py --root $OUT_ROOT/stage1 --out $OUT_ROOT/stage1/judge"
}

# 2단계: gz.launch.py, 판마다 Gazebo 한 번. 잠금은 판마다 잡고 놓는다
lock_run() {  # name timeout_s launch args...
  local name=$1 limit=$2; shift 2
  local dir=$OUT_ROOT/stage2/$name
  run mkdir -p "$dir"
  if [ "$DRY" != 0 ]; then
    echo "+ (lock $LOCK) cd $dir && timeout $limit ros2 launch fleet_gz_sim gz.launch.py $* result_dir:=$dir"
    return 0
  fi
  until mkdir "$LOCK" 2>/dev/null; do sleep 60; done
  echo "smac_lattice $name $(date -Is)" > "$LOCK/owner"
  ( cd "$dir" && GZ_PARTITION=smac_$name timeout -s INT "$limit" \
      ros2 launch fleet_gz_sim gz.launch.py "$@" result_dir:="$dir" > launch.log 2>&1 )
  echo "$name exit $?" | tee -a "$OUT_ROOT/stage2/runs.txt"
  rm -rf "$LOCK"
  sleep 180  # 기다리는 다른 무거운 작업이 잠금을 잡게
}

stage2() {
  local base="layout:=v7 gui:=false rviz:=none sim_dock_stub:=true fleet_record:=true"
  for k in 1 2 3; do
    for p in N S; do
      local smac=false; [ $p = S ] && smac=true
      # R1 · R3: 주문 8건, 3대(keeper 기본 켬)
      lock_run "R1_${p}_$k" 1500 $base scenario:=gz_v7 nav_smac_lattice:=$smac
      # R2: 붙어 선 청소 로봇 옆(띄운 뒤 aisle_pass_stage.py로 pode3을 세운다, 150 s)
      if [ "$DRY" != 0 ]; then
        echo "+ R2_${p}_$k: gz.launch.py $base scenario:=gz_v7 cleaners:=pode3 monitor:=false nav_smac_lattice:=$smac" \
             "& python3 $REPO/tools/aisle_pass_stage.py pode3 1.40,0.278,0 (150 s 뒤 INT)"
      else
        echo "R2는 aisle_pass_stage.py를 띄운 직후 돌려야 해서 이 스크립트가 자동으로 하지 않는다(README 참고)"
      fi
      # R4: 가운데 통로 상자 + 발자국 막힘 판정 끔(F0)
      lock_run "R4_${p}F0_$k" 1500 $base scenario:=gz_v7 obstacles:=v7_corridor_box nav_smac_lattice:=$smac
      if [ -n "${FOOTPRINT_ARGS:-}" ]; then
        lock_run "R4_${p}F1_$k" 1500 $base scenario:=gz_v7 obstacles:=v7_corridor_box \
          nav_smac_lattice:=$smac $FOOTPRINT_ARGS
      else
        echo "R4_${p}F1_$k: FOOTPRINT_ARGS 비어 건너뜀(보류)"
      fi
    done
  done
}

setup
case $STAGE in
  stage1) stage1 ;;
  stage2) stage2 ;;
  *) echo "usage: run_cells.sh stage1|stage2"; exit 2 ;;
esac
