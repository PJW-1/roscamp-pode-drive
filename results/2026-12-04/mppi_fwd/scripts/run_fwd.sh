#!/usr/bin/env bash
# 후진 금지 칸(docs/mppi_fwd_criteria_2026-12-04.md 5절)을 돈다. Gazebo를 headless로 띄운다. 이 PC(학원, 리눅스) 경로가 기본값이다.
#   bash run_fwd.sh check          # 설치본 플러그인 확인만(Gazebo 없음)
#   bash run_fwd.sh smoke          # 연기 판 FW_smoke(oe3 1판, G_fwd · G) + 유효 조건
#   bash run_fwd.sh oe3 | e3box    # 본 칸 하나 + 실시간 비 기록 · 보충
#   bash run_fwd.sh all            # check → smoke → oe3 → e3box(칸 사이 75 s), 칸마다 실시간 비 보충. 연기 판이 유효하지 않으면 멈춘다
#   DRY=1 bash run_fwd.sh all      # 명령만 출력(ROS 환경도 읽지 않는다)
# 실시간 비: 본 칸이 끝나면 fwd_analyze.py --short가 구간마다 실시간 비를 $FW_ROOT/rtf_<칸>.txt에 남기고,
#   0.9 미만 판이 있으면 모자란 controller만, 가장 많이 모자란 판 수만큼 보충 칸 <칸>_r1을 돈다(분석은 모자란 수만 쓴다).
#   보충 뒤에도 모자라면 멈춘다(두 번째 보충은 없다. 판정 못 함).
# 환경 변수(괄호는 기본):
#   FW_INSTALL  이 브랜치 colcon install 폴더($REPO/install)
#   FW_ROOT     원자료 폴더(~/ros2camp/podedrive_ws/mppi_fwd_2026-12-04). 본 칸은 $FW_ROOT/sim/<칸>, 연기 판은 $FW_ROOT/smoke/FW_smoke
#   FW_DOMAIN   ROS 도메인(78. 실물은 6)
#   TUNE_LOCK   무거운 작업 잠금 폴더(~/ros2camp/.heavy_run.lock). 빈 값이면 잠그지 않는다
set -u
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
REPO=$(cd "$HERE/../../../.." && pwd)
FW_INSTALL=${FW_INSTALL:-$REPO/install}
FW_ROOT=${FW_ROOT:-$HOME/ros2camp/podedrive_ws/mppi_fwd_2026-12-04}
FW_DOMAIN=${FW_DOMAIN:-78}
DRY=${DRY:-0}
export TUNE_LOCK=${TUNE_LOCK-$HOME/ros2camp/.heavy_run.lock}
unset GIT_DIR GIT_WORK_TREE
if [ "$DRY" != 1 ]; then
  set +u
  source /opt/ros/jazzy/setup.bash
  source "$HOME/pinky_deps_ws/install/setup.bash"
  source "$FW_INSTALL/local_setup.bash"
  set -u
fi
export ROS_DOMAIN_ID=$FW_DOMAIN ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST RMW_IMPLEMENTATION=rmw_fastrtps_cpp
unset ROS_DISCOVERY_SERVER ROS_STATIC_PEERS ROS_SUPER_CLIENT FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE

O=$REPO/sim/fleet_gz_sim/nav_overrides/mppi_fwd.yaml
CFG=$REPO/docs/mppi_sim_tune_2026-12-02
RESP=v_delay=0.03,v_tau=0.065,w_delay=0.03,w_tau=0.072
export ODOM_HZ=30 ANGULAR_ACCEL=20
export BENCH_BAG_REGEX='^/pode1/(cmd_vel|cmd_vel_gz|odom|plan|plan_kept|amcl_pose|tf|tf_static|sim/truth|controller_selector|[A-Za-z0-9_]+/(compute_ms|delay_comp_pred))$'
RPP=FollowPathGoal G=FollowPathMPPI_G GF=FollowPathMPPI_G_fwd
CTLS="$RPP $G $GF"
G0B6=$REPO/results/2026-12-03/mppi_0b6/sim
SETTLE=$REPO/results/2026-12-04/mppi_settle/scripts
AN=$HERE/fwd_analyze.py

# DRY=1이면 명령을 출력만 한다
run() { if [ "$DRY" = 1 ]; then echo "DRY: $(printf '%q ' "$@")"; else "$@"; fi; }
pause() { if [ "$DRY" = 1 ]; then echo "DRY: sleep $1"; else sleep "$1"; fi; }

check() {
  if [ "$DRY" = 1 ]; then echo "DRY: check_plugins.py $O (install $FW_INSTALL), ros2 pkg prefix fleet_gz_sim pode_timing_shim pode_delay_comp"; return 0; fi
  python3 "$SETTLE/check_plugins.py" "$O" --need-prefix "$FW_INSTALL" pode_timing_shim pode_delay_comp || return 1
  python3 "$SETTLE/check_plugins.py" "$O" --sim-merge --need-prefix "$FW_INSTALL" pode_timing_shim pode_delay_comp | tail -1
  [ "${PIPESTATUS[0]}" = 0 ] || return 1
  for p in fleet_gz_sim pode_timing_shim pode_delay_comp; do
    pre=$(ros2 pkg prefix $p 2>/dev/null) || { echo "no package $p"; return 1; }
    case "$pre" in "$FW_INSTALL"/*) echo "$p $pre" ;; *) echo "$p comes from $pre, not $FW_INSTALL"; return 1 ;; esac
  done
}

note() { [ "$DRY" = 1 ] && return 0; mkdir -p "$FW_ROOT"; echo "$1 commit $(git -C "$REPO" rev-parse --short HEAD) $(date -Is)" >> "$FW_ROOT/commits.txt"; }

tune() {  # tune OUT_ROOT CELL SCENE_FILE SCENE CTLS REPS
  note "$2"
  run env TUNE_OUT_ROOT="$1" bash "$REPO/tools/nav_bench/tune_cell.sh" "$2" "$FW_DOMAIN" "$CFG/$3" "$4" "$5" "$6" "$RESP" "$O"
  local rc=$?
  echo "$2 exit $rc $(date +%T)"
  return $rc
}

smoke() {
  local out=$FW_ROOT/smoke v=0
  tune "$out" FW_smoke oe3.yaml oe3 "$GF $G" 1 || return 1
  local run=$out/FW_smoke/oe3
  for name in $GF $G; do
    if [ "$DRY" = 1 ]; then echo "DRY: g_valid.py --run $run --name $name"; continue; fi
    python3 "$G0B6/g_valid.py" --run "$run" --name $name --others $G $GF \
      > "$out/FW_smoke/valid_$name.json" 2> "$out/FW_smoke/valid_$name.err" || v=1
    echo "FW_smoke valid $name exit $v"
  done
  run python3 "$AN" --valid-smoke "$out/FW_smoke" oe3 || v=1
  echo "FW_smoke valid all exit $v"
  [ $v = 0 ]
}

# 실시간 비 기록과 보충(<칸>_r1). 모자란 판이 남으면 1
topup() {  # topup CELL SCENE_FILE SCENE
  if [ "$DRY" = 1 ]; then
    echo "DRY: python3 $AN --short $FW_ROOT/sim $1 > $FW_ROOT/rtf_$1.txt"
    echo "DRY: (0.9 미만 판이 있으면) tune $FW_ROOT/sim ${1}_r1 $2 $3 \"<모자란 controller>\" <가장 많이 모자란 판 수>"
    return 0
  fi
  python3 "$AN" --short "$FW_ROOT/sim" "$1" > "$FW_ROOT/rtf_$1.txt" || return 1
  grep -v '^rtf ' "$FW_ROOT/rtf_$1.txt"
  local ctls reps
  ctls=$(awk '/^short /{printf "%s ", $2}' "$FW_ROOT/rtf_$1.txt")
  reps=$(awk '/^short /{if ($3 > m) m = $3} END {print m + 0}' "$FW_ROOT/rtf_$1.txt")
  grep -q '^incomplete ' "$FW_ROOT/rtf_$1.txt" && { echo "$1 has reps with missing legs (not top-up), stop"; return 1; }
  [ "$reps" = 0 ] && { echo "$1 realtime ok"; return 0; }
  echo "$1 short: $ctls x $reps, top-up ${1}_r1"
  pause 75
  tune "$FW_ROOT/sim" "${1}_r1" "$2" "$3" "${ctls% }" "$reps" || return 1
  python3 "$AN" --short "$FW_ROOT/sim" "$1" > "$FW_ROOT/rtf_$1_after_r1.txt" || return 1
  grep -v '^rtf ' "$FW_ROOT/rtf_$1_after_r1.txt"
  grep -q '^short ' "$FW_ROOT/rtf_$1_after_r1.txt" && { echo "$1 still short after r1, stop"; return 1; }
  return 0
}

cell() {  # cell NAME SCENE_FILE SCENE
  tune "$FW_ROOT/sim" "$1" "$2" "$3" "$CTLS" 10 || return 1
  topup "$1" "$2" "$3"
}

echo "git $(git -C "$REPO" rev-parse --short HEAD) $(date +%T) root $FW_ROOT domain $FW_DOMAIN lock ${TUNE_LOCK:-none} install $FW_INSTALL dry $DRY"
case "${1:-}" in
  check) check ;;
  smoke) check && smoke ;;
  oe3) check && cell FW_oe3 oe3.yaml oe3 ;;
  e3box) check && cell FW_e3box e3_box.yaml e3_box ;;
  all)
    check || { echo "plugin check failed, stop"; exit 1; }
    smoke || { echo "smoke not valid, stop"; exit 1; }
    pause 75
    cell FW_oe3 oe3.yaml oe3 || { echo "FW_oe3 failed, stop"; exit 1; }
    pause 75
    cell FW_e3box e3_box.yaml e3_box ;;
  *) sed -n '2,16p' "$0"; exit 2 ;;
esac
