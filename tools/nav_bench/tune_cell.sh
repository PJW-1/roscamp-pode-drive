#!/usr/bin/env bash
# MPPI 시뮬 튜닝(12-02, docs/mppi_sim_tune_criteria_2026-12-02.md 7절) 칸 하나를 run_bench.sh로 돈다.
#   tune_cell.sh CELL DOMAIN CONFIG SCENARIO "CONTROLLERS" REPEATS [CMD_RESPONSE] [OVERRIDES]
# 결과: results/2026-12-02/mppi_sim_tune/<CELL>. 먼저 env를 source한다(ROS, ~/pinky_deps_ws, 이 저장소 install).
# - 이 튜닝 작업(MPPI_TUNE=1)이 아닌 gz sim(다른 세션의 청소 작업 등)이 돌면 끝날 때까지 기다린다(사용자 답 4).
#   튜닝 칸끼리는 두 도메인으로 같이 돈다(기준 문서 7절).
# - ANGULAR_ACCEL(환경 변수)이 있으면 모델 각가속도 한계를 그 값으로(sim_angular_accel, 응답 노드 판).
# - ODOM_HZ(환경 변수)가 있으면 모델 odom 주기를 그 값으로(sim_odom_hz, 12-03 0b-6 맞추기 칸).
# - 잠금(BENCH_LOCK)은 이 PC 경로에 도메인마다 따로 둔다. 이 PC는 두 도메인을 같이 돈다(기준 문서 7절).
#   TUNE_LOCK(환경 변수)이 있으면 그 값을 BENCH_LOCK으로 쓴다(빈 값이면 잠그지 않는다: 바깥 대기열이 잠금을 쥘 때).
# - TUNE_OUT_ROOT(환경 변수)이 있으면 결과를 <TUNE_OUT_ROOT>/<CELL>에 쓴다(12-03 A4 칸: results/2026-12-03/mppi_a4/sim).
# - BENCH_BAG_REGEX(환경 변수)는 run_bench.sh로 그대로 넘어가 칸 bag을 남긴다.
# - TUNE_LAUNCH_EXTRA(환경 변수)가 있으면 one_pode.launch.py 인자로 더 준다(12-11 A3h: nav_map_variant:=a1).
set -u
main() {
here=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
repo=$(cd "$here/../.." && pwd)
[ $# -ge 6 ] || { echo "usage: tune_cell.sh CELL DOMAIN CONFIG SCENARIO \"CONTROLLERS\" REPEATS [CMD_RESPONSE] [OVERRIDES]"; exit 2; }
cell=$1 dom=$2 cfg=$3 scen=$4 ctls=$5 reps=$6 resp=${7:-}
ovr=${8:-$repo/sim/fleet_gz_sim/nav_overrides/mppi_tune_sg.yaml}
[[ $cell =~ ^[A-Za-z0-9_.-]+$ ]] || { echo "bad CELL: $cell"; exit 2; }
out=${TUNE_OUT_ROOT:-$repo/results/2026-12-02/mppi_sim_tune}/$cell
[ -e "$out/runs.txt" ] && { echo "$out already has runs.txt; pick another CELL"; exit 2; }
export MPPI_TUNE=1

foreign() {
  # 명령줄이 gz sim으로 시작하는 것만(이 검사를 담은 셸 명령줄은 빼려고)
  [ "${TWO_SLOT:-0}" = 1 ] && return 0  # 무거운 작업 칸 둘 규칙(v2_chain.sh TWO_SLOT): 다른 칸의 Gazebo는 정상
  for p in $(pgrep -f "^gz sim"); do
    [ "$p" = $$ ] && continue
    { tr '\0' '\n' < "/proc/$p/environ"; } 2>/dev/null | grep -qx "MPPI_TUNE=1" && continue
    [ -r "/proc/$p/environ" ] && echo "$p"
  done
}
waited=
while [ -n "$(foreign)" ]; do
  [ -z "$waited" ] && echo "$cell: other gz sim running ($(foreign | tr '\n' ' ')), waiting $(date +%T)"
  waited=1
  sleep 60
done

mkdir -p "$out"
{ echo "cell $cell domain $dom config $cfg scenario $scen controllers $ctls repeats $reps"
  echo "cmd_response ${resp:-off} angular_accel ${ANGULAR_ACCEL:-model} odom_hz ${ODOM_HZ:-model} overrides $ovr"
  [ -n "${TUNE_LAUNCH_EXTRA:-}" ] && echo "launch_extra $TUNE_LAUNCH_EXTRA"
  echo "bag ${BENCH_BAG_REGEX:-off} lock ${TUNE_LOCK-/home/ane/ros2camp/.heavy_run.lock.d$dom}"
  echo "git $(git -C "$repo" rev-parse --short HEAD)$(git -C "$repo" diff --quiet HEAD || echo ' (dirty)')"; } > "$out/cell.txt"
BENCH_DOMAIN=$dom BENCH_LOCK=${TUNE_LOCK-/home/ane/ros2camp/.heavy_run.lock.d$dom} BENCH_CONFIG=$cfg \
  BENCH_CONTROLLERS=$ctls BENCH_REPEATS=$reps BENCH_OVERRIDES=$ovr \
  BENCH_LAUNCH_ARGS="mppi_auto:=false${resp:+ cmd_response:=$resp}${ANGULAR_ACCEL:+ sim_angular_accel:=$ANGULAR_ACCEL}${ODOM_HZ:+ sim_odom_hz:=$ODOM_HZ}${TUNE_LAUNCH_EXTRA:+ $TUNE_LAUNCH_EXTRA}" \
  bash "$here/run_bench.sh" "$out" "$scen"
}
# 함수 전체를 먼저 읽으므로 도는 중에 이 파일을 고쳐도 안전하다
main "$@"
exit $?
