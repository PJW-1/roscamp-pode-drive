#!/usr/bin/env bash
# RotationShim 없는 G 칸(docs/mppi_noshim_criteria_2026-12-03.md 5절)을 돈다. Gazebo를 띄운다(주 세션이 돌린다).
#   bash run_noshim.sh check          # 설치본 플러그인 확인만(Gazebo 없음)
#   bash run_noshim.sh smoke          # 연기 판 NS_smoke(oe3 1판, G_noshim · L1_noshim) + 유효 조건
#   bash run_noshim.sh oe3 | e3box    # 본 칸 하나
#   bash run_noshim.sh all            # check → smoke → oe3 → e3box(칸 사이 75 s). 연기 판이 유효하지 않으면 멈춘다
#   bash run_noshim.sh r1 NS_oe3 "FollowPathMPPI_G_noshim" 2   # 실시간 비 보충 칸(<칸>_r1): 모자란 controller만, 모자란 판 수만큼
# 환경 변수(괄호는 기본):
#   NS_ENV      source할 ROS 환경 파일(이 세션의 scratchpad env.sh)
#   NS_INSTALL  이 브랜치 colcon install 폴더(~/gg_build/n4_noshim/install)
#   NS_ROOT     원자료 폴더(~/gz_runs/mppi_noshim_2026-12-03). 본 칸은 $NS_ROOT/sim/<칸>, 연기 판은 $NS_ROOT/smoke/NS_smoke
#   NS_DOMAIN   ROS 도메인(74)
#   TUNE_LOCK   무거운 작업 잠금 폴더(/mnt/c/Users/pjw/ros2camp/.heavy_run.lock). 빈 값이면 잠그지 않는다
set -u
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
REPO=$(cd "$HERE/../../../.." && pwd)
NS_ENV=${NS_ENV:-/mnt/c/Users/pjw/AppData/Local/Temp/claude/95f025f67f393570/ed85ca25-6e98-4e0c-9dea-520ff81b1351/scratchpad/env.sh}
NS_INSTALL=${NS_INSTALL:-$HOME/gg_build/n4_noshim/install}
NS_ROOT=${NS_ROOT:-$HOME/gz_runs/mppi_noshim_2026-12-03}
NS_DOMAIN=${NS_DOMAIN:-74}
export TUNE_LOCK=${TUNE_LOCK-/mnt/c/Users/pjw/ros2camp/.heavy_run.lock}
set +u
source "$NS_ENV"
source "$NS_INSTALL/local_setup.bash"
set -u
export ROS_DOMAIN_ID=$NS_DOMAIN
# Windows git이 만든 worktree는 .git 파일이 C:/ 경로를 가리켜 WSL git이 못 읽는다. tune_cell.sh가 cell.txt에 커밋을 적도록 /mnt 경로로 준다
if [ -f "$REPO/.git" ]; then
  gd=$(sed -n 's/^gitdir: //p' "$REPO/.git" | tr -d '\r')
  if [[ $gd =~ ^([A-Za-z]):/(.*)$ ]]; then
    export GIT_DIR="/mnt/${BASH_REMATCH[1],,}/${BASH_REMATCH[2]}" GIT_WORK_TREE=$REPO
    export GIT_CONFIG_COUNT=2 GIT_CONFIG_KEY_0=core.filemode GIT_CONFIG_VALUE_0=false \
      GIT_CONFIG_KEY_1=core.autocrlf GIT_CONFIG_VALUE_1=true
  fi
fi

O=$REPO/sim/fleet_gz_sim/nav_overrides/mppi_noshim.yaml
CFG=$REPO/docs/mppi_sim_tune_2026-12-02
RESP=v_delay=0.03,v_tau=0.065,w_delay=0.03,w_tau=0.072
export ODOM_HZ=30 ANGULAR_ACCEL=20
export BENCH_BAG_REGEX='^/pode1/(cmd_vel|cmd_vel_gz|odom|plan|plan_kept|amcl_pose|tf|tf_static|sim/truth|controller_selector|[A-Za-z0-9_]+/(compute_ms|delay_comp_pred))$'
CTLS="FollowPathGoal FollowPathMPPI_G FollowPathMPPI_G_noshim FollowPathMPPI_L1_noshim"
G0B6=$REPO/results/2026-12-03/mppi_0b6/sim

check() {
  python3 "$HERE/check_plugins.py" "$O" --need-prefix "$NS_INSTALL" pode_timing_shim pode_delay_comp || return 1
  python3 "$HERE/check_plugins.py" "$O" --sim-merge --need-prefix "$NS_INSTALL" pode_timing_shim pode_delay_comp | tail -1
  [ "${PIPESTATUS[0]}" = 0 ] || return 1
  for p in fleet_gz_sim pode_timing_shim pode_delay_comp; do
    pre=$(ros2 pkg prefix $p 2>/dev/null) || { echo "no package $p"; return 1; }
    case "$pre" in "$NS_INSTALL"/*) echo "$p $pre" ;; *) echo "$p comes from $pre, not $NS_INSTALL"; return 1 ;; esac
  done
}

smoke() {
  local out=$NS_ROOT/smoke
  TUNE_OUT_ROOT=$out bash "$REPO/tools/nav_bench/tune_cell.sh" NS_smoke $NS_DOMAIN "$CFG/oe3.yaml" oe3 \
    "FollowPathMPPI_G_noshim FollowPathMPPI_L1_noshim" 1 "$RESP" "$O"
  local rc=$?
  echo "NS_smoke exit $rc $(date +%T)"
  [ $rc = 0 ] || return 1
  local run=$out/NS_smoke/oe3
  python3 "$G0B6/g_valid.py" --run "$run" --name FollowPathMPPI_G_noshim --others FollowPathMPPI_L1_noshim \
    > "$out/NS_smoke/valid_G_noshim.json" 2> "$out/NS_smoke/valid.err"
  local v1=$?
  python3 "$HERE/../noshim_analyze.py" --valid-l1 "$run"
  local v2=$?
  echo "NS_smoke valid G_noshim exit $v1, L1_noshim exit $v2"
  [ $v1 = 0 ] && [ $v2 = 0 ]
}

cell() {  # cell NAME SCENE_FILE SCENE CTLS REPS
  TUNE_OUT_ROOT=$NS_ROOT/sim bash "$REPO/tools/nav_bench/tune_cell.sh" "$1" $NS_DOMAIN "$CFG/$2" "$3" "$4" "$5" "$RESP" "$O"
  local rc=$?
  echo "$1 exit $rc $(date +%T)"
  return $rc
}

echo "git $(git -C "$REPO" rev-parse --short HEAD) $(date +%T) root $NS_ROOT domain $NS_DOMAIN lock ${TUNE_LOCK:-none}"
case "${1:-}" in
  check) check ;;
  smoke) check && smoke ;;
  oe3) check && cell NS_oe3 oe3.yaml oe3 "$CTLS" 10 ;;
  e3box) check && cell NS_e3box e3_box.yaml e3_box "$CTLS" 10 ;;
  all)
    check || { echo "plugin check failed, stop"; exit 1; }
    smoke || { echo "smoke not valid, stop"; exit 1; }
    sleep 75
    cell NS_oe3 oe3.yaml oe3 "$CTLS" 10 || { echo "NS_oe3 failed, stop"; exit 1; }
    sleep 75
    cell NS_e3box e3_box.yaml e3_box "$CTLS" 10 ;;
  r1)
    [ $# -eq 4 ] || { echo "usage: run_noshim.sh r1 CELL \"CONTROLLERS\" REPS"; exit 2; }
    case "$2" in
      NS_oe3) check && cell NS_oe3_r1 oe3.yaml oe3 "$3" "$4" ;;
      NS_e3box) check && cell NS_e3box_r1 e3_box.yaml e3_box "$3" "$4" ;;
      *) echo "unknown cell $2"; exit 2 ;;
    esac ;;
  *) sed -n '2,14p' "$0"; exit 2 ;;
esac
