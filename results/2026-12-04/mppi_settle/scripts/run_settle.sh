#!/usr/bin/env bash
# 넘김 정착 칸(docs/mppi_settle_criteria_2026-12-04.md 5절)을 돈다. Gazebo를 띄운다(주 세션이 돌린다).
#   bash run_settle.sh check          # 설치본 플러그인 확인만(Gazebo 없음)
#   bash run_settle.sh smoke          # 연기 판 ST_smoke(oe3 1판, G_settle · G) + 유효 조건
#   bash run_settle.sh oe3 | e3box    # 본 칸 하나
#   bash run_settle.sh all            # check → smoke → oe3 → e3box(칸 사이 75 s). 연기 판이 유효하지 않으면 멈춘다
#   bash run_settle.sh r1 ST_oe3 "FollowPathMPPI_G_settle" 2   # 실시간 비 보충 칸(<칸>_r1): 모자란 controller만, 모자란 판 수만큼
# 환경 변수(괄호는 기본):
#   ST_ENV      source할 ROS 환경 파일(이 세션의 scratchpad env.sh)
#   ST_BUILD    이 브랜치 colcon 빌드 폴더(~/gg_build/n5_settle). 고친 코드는 ~/gg_build/n5_settle2
#   ST_INSTALL  colcon install 폴더($ST_BUILD/install)
#   ST_ROOT     원자료 폴더(~/gz_runs/mppi_settle_2026-12-04). 본 칸은 $ST_ROOT/sim/<칸>, 연기 판은 $ST_ROOT/smoke/ST_smoke
#   ST_DOMAIN   ROS 도메인(76)
#   ST_COMMIT   돌리는 커밋(Windows git으로 미리 구해 넘긴다. WSL git은 이 worktree를 못 읽는다). $ST_ROOT/commits.txt에 남긴다
#   TUNE_LOCK   무거운 작업 잠금 폴더(/mnt/c/Users/pjw/ros2camp/.heavy_run.lock). 빈 값이면 잠그지 않는다
# GIT_DIR · GIT_WORK_TREE는 내보내지 않는다(12-03 밤 core.worktree 사고). 그래서 cell.txt의 git 줄은 비어 있을 수 있다.
set -u
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
REPO=$(cd "$HERE/../../../.." && pwd)
ST_ENV=${ST_ENV:-/mnt/c/Users/pjw/AppData/Local/Temp/claude/95f025f67f393570/ed85ca25-6e98-4e0c-9dea-520ff81b1351/scratchpad/env.sh}
ST_BUILD=${ST_BUILD:-$HOME/gg_build/n5_settle}
ST_INSTALL=${ST_INSTALL:-$ST_BUILD/install}
ST_ROOT=${ST_ROOT:-$HOME/gz_runs/mppi_settle_2026-12-04}
ST_DOMAIN=${ST_DOMAIN:-76}
ST_COMMIT=${ST_COMMIT:-unknown}
export TUNE_LOCK=${TUNE_LOCK-/mnt/c/Users/pjw/ros2camp/.heavy_run.lock}
unset GIT_DIR GIT_WORK_TREE
set +u
source "$ST_ENV"
source "$ST_INSTALL/local_setup.bash"
set -u
export ROS_DOMAIN_ID=$ST_DOMAIN

O=$REPO/sim/fleet_gz_sim/nav_overrides/mppi_settle.yaml
CFG=$REPO/docs/mppi_sim_tune_2026-12-02
RESP=v_delay=0.03,v_tau=0.065,w_delay=0.03,w_tau=0.072
export ODOM_HZ=30 ANGULAR_ACCEL=20
export BENCH_BAG_REGEX='^/pode1/(cmd_vel|cmd_vel_gz|odom|plan|plan_kept|amcl_pose|tf|tf_static|sim/truth|controller_selector|[A-Za-z0-9_]+/(compute_ms|delay_comp_pred))$'
CTLS="FollowPathGoal FollowPathMPPI_G FollowPathMPPI_G_settle"
G0B6=$REPO/results/2026-12-03/mppi_0b6/sim

check() {
  python3 "$HERE/check_plugins.py" "$O" --need-prefix "$ST_INSTALL" pode_timing_shim pode_delay_comp || return 1
  python3 "$HERE/check_plugins.py" "$O" --sim-merge --need-prefix "$ST_INSTALL" pode_timing_shim pode_delay_comp | tail -1
  [ "${PIPESTATUS[0]}" = 0 ] || return 1
  for p in fleet_gz_sim pode_timing_shim pode_delay_comp; do
    pre=$(ros2 pkg prefix $p 2>/dev/null) || { echo "no package $p"; return 1; }
    case "$pre" in "$ST_INSTALL"/*) echo "$p $pre" ;; *) echo "$p comes from $pre, not $ST_INSTALL"; return 1 ;; esac
  done
  # 설치본 DelayCompShim이 정착 파라미터를 아는지(이 브랜치 빌드인지)
  grep -aq delay_comp_settle_enabled "$ST_INSTALL/pode_delay_comp/lib/libpode_delay_comp_plugin.so" \
    || { echo "installed pode_delay_comp has no settle"; return 1; }
  grep -q 'GALLIUM_DRIVER=${GALLIUM_DRIVER:-d3d12}' "$REPO/tools/nav_bench/run_bench.sh" \
    && echo "GALLIUM_DRIVER d3d12 set by run_bench.sh on WSL ($(grep -qi microsoft /proc/version && echo wsl || echo not wsl))"
}

note_commit() { mkdir -p "$ST_ROOT"; echo "$1 commit $ST_COMMIT $(date -Is)" >> "$ST_ROOT/commits.txt"; }

smoke() {
  local out=$ST_ROOT/smoke
  note_commit ST_smoke
  TUNE_OUT_ROOT=$out bash "$REPO/tools/nav_bench/tune_cell.sh" ST_smoke $ST_DOMAIN "$CFG/oe3.yaml" oe3 \
    "FollowPathMPPI_G_settle FollowPathMPPI_G" 1 "$RESP" "$O"
  local rc=$?
  echo "ST_smoke exit $rc $(date +%T)"
  [ $rc = 0 ] || return 1
  local run=$out/ST_smoke/oe3 v=0
  for name in FollowPathMPPI_G_settle FollowPathMPPI_G; do
    python3 "$G0B6/g_valid.py" --run "$run" --name $name --others FollowPathMPPI_G FollowPathMPPI_G_settle \
      > "$out/ST_smoke/valid_$name.json" 2> "$out/ST_smoke/valid_$name.err" || v=1
    echo "ST_smoke valid $name exit $v"
  done
  python3 "$HERE/settle_analyze.py" --valid-settle "$run" || v=1
  echo "ST_smoke valid all exit $v"
  [ $v = 0 ]
}

cell() {  # cell NAME SCENE_FILE SCENE CTLS REPS
  note_commit "$1"
  TUNE_OUT_ROOT=$ST_ROOT/sim bash "$REPO/tools/nav_bench/tune_cell.sh" "$1" $ST_DOMAIN "$CFG/$2" "$3" "$4" "$5" "$RESP" "$O"
  local rc=$?
  echo "$1 exit $rc $(date +%T)"
  return $rc
}

echo "commit $ST_COMMIT $(date +%T) root $ST_ROOT domain $ST_DOMAIN lock ${TUNE_LOCK:-none}"
case "${1:-}" in
  check) check ;;
  smoke) check && smoke ;;
  oe3) check && cell ST_oe3 oe3.yaml oe3 "$CTLS" 10 ;;
  e3box) check && cell ST_e3box e3_box.yaml e3_box "$CTLS" 10 ;;
  all)
    check || { echo "plugin check failed, stop"; exit 1; }
    smoke || { echo "smoke not valid, stop"; exit 1; }
    sleep 75
    cell ST_oe3 oe3.yaml oe3 "$CTLS" 10 || { echo "ST_oe3 failed, stop"; exit 1; }
    sleep 75
    cell ST_e3box e3_box.yaml e3_box "$CTLS" 10 ;;
  r1)
    [ $# -eq 4 ] || { echo "usage: run_settle.sh r1 CELL \"CONTROLLERS\" REPS"; exit 2; }
    case "$2" in
      ST_oe3) check && cell ST_oe3_r1 oe3.yaml oe3 "$3" "$4" ;;
      ST_e3box) check && cell ST_e3box_r1 e3_box.yaml e3_box "$3" "$4" ;;
      *) echo "unknown cell $2"; exit 2 ;;
    esac ;;
  *) sed -n '2,16p' "$0"; exit 2 ;;
esac
