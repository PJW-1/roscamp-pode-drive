#!/usr/bin/env bash
# 잡음 다시 뽑기 재비교 칸(docs/mppi_regen2_criteria_2026-12-05.md 5절)을 돈다. Gazebo를 headless로 띄운다(주 세션이 돌린다).
# 12-04 run_regen.sh를 바탕으로 칸 구성(RPP 포함 목록, 칸마다 10판) · 경로(집 PC, WSL) · 도메인 81만 바꿨다.
#   bash run_regen2.sh check          # 설치본 플러그인 확인만(Gazebo 없음)
#   bash run_regen2.sh smoke          # 연기 판 R2_smoke_B(oe3 1판, B 설정) + 유효 조건
#   bash run_regen2.sh oe3 | e3box    # 장면 하나: A1 → B1 → B2 → A2(칸 사이 75 s) + 실시간 비 보충
#   bash run_regen2.sh all            # check → smoke → oe3 → e3box. 연기 판이 유효하지 않으면 멈춘다
#   DRY=1 bash run_regen2.sh all      # 명령만 출력(ROS 환경도 읽지 않는다)
# 칸마다: 도는 동안 ros2 param get으로 MPPI 두 블록의 regenerate_noises를 읽어 <칸>/params.txt에, 끝나면 g_valid.py를
#   <칸>/valid_<controller>.json에 남긴다. RPP(FollowPathGoal)는 잡음 · 지연 보상 설정이 없어 읽지 않는다.
# 실시간 비: 장면의 네 칸 뒤 묶음(A · B)마다 regen2_analyze.py --short로 모자란 판을 보고, 모자라면 보충 칸 R2_<장면>_<묶음>_r1을
#   모자란 MPPI controller만 한 번 돈다. 원자료에 구간이 빠진 판이 있으면 멈춘다(실행 고장).
# 환경 변수(괄호는 기본):
#   R2_ENV      source할 ROS 환경 파일(이 세션의 scratchpad env.sh)
#   R2_INSTALL  이 브랜치 colcon install 폴더(~/gg_build/w5_regen2/install)
#   R2_ROOT     원자료 폴더(~/gz_runs/mppi_regen2_2026-12-05). 본 칸은 $R2_ROOT/sim/<칸>, 연기 판은 $R2_ROOT/smoke/<칸>
#   R2_DOMAIN   ROS 도메인(81. 실물은 6)
#   R2_COMMIT   돌리는 커밋(Windows git으로 미리 구해 넘긴다. WSL git은 이 worktree를 못 읽는다). $R2_ROOT/commits.txt에 남긴다
#   TUNE_LOCK   무거운 작업 잠금 폴더(/mnt/c/Users/pjw/ros2camp/.heavy_run.lock). 빈 값이면 잠그지 않는다
# GIT_DIR · GIT_WORK_TREE는 내보내지 않는다(12-03 밤 core.worktree 사고).
set -u
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
REPO=$(cd "$HERE/../../../.." && pwd)
R2_ENV=${R2_ENV:-/mnt/c/Users/pjw/AppData/Local/Temp/claude/95f025f67f393570/ed85ca25-6e98-4e0c-9dea-520ff81b1351/scratchpad/env.sh}
R2_INSTALL=${R2_INSTALL:-$HOME/gg_build/w5_regen2/install}
R2_ROOT=${R2_ROOT:-$HOME/gz_runs/mppi_regen2_2026-12-05}
R2_DOMAIN=${R2_DOMAIN:-81}
R2_COMMIT=${R2_COMMIT:-unknown}
DRY=${DRY:-0}
export TUNE_LOCK=${TUNE_LOCK-/mnt/c/Users/pjw/ros2camp/.heavy_run.lock}
unset GIT_DIR GIT_WORK_TREE
if [ "$DRY" != 1 ]; then
  set +u
  source "$R2_ENV"
  source "$R2_INSTALL/local_setup.bash"
  set -u
fi
export ROS_DOMAIN_ID=$R2_DOMAIN

NAV=$REPO/sim/fleet_gz_sim/nav_overrides
OA=$NAV/mppi_settle.yaml OB=$NAV/mppi_regen.yaml
CFG=$REPO/docs/mppi_sim_tune_2026-12-02
RESP=v_delay=0.03,v_tau=0.065,w_delay=0.03,w_tau=0.072
export ODOM_HZ=30 ANGULAR_ACCEL=20
export BENCH_BAG_REGEX='^/pode1/(cmd_vel|cmd_vel_gz|odom|plan|plan_kept|amcl_pose|tf|tf_static|sim/truth|controller_selector|[A-Za-z0-9_]+/(compute_ms|delay_comp_pred))$'
RPP=FollowPathGoal G=FollowPathMPPI_G GS=FollowPathMPPI_G_settle GR=FollowPathMPPI_G_regen GSR=FollowPathMPPI_G_settle_regen
CTL_A="$RPP $G $GS" CTL_B="$RPP $GR $GSR"  # 칸 목록 · 순서(정착 v3 칸과 같은 꼴)
MP_A="$G $GS" MP_B="$GR $GSR"              # 잡음 설정 · 유효 조건을 볼 MPPI 블록
REPS=10
G0B6=$REPO/results/2026-12-03/mppi_0b6/sim
SETTLE=$REPO/results/2026-12-04/mppi_settle/scripts
AN=$HERE/regen2_analyze.py

run() { if [ "$DRY" = 1 ]; then echo "DRY: $(printf '%q ' "$@")"; else "$@"; fi; }
pause() { if [ "$DRY" = 1 ]; then echo "DRY: sleep $1"; else sleep "$1"; fi; }

check() {
  if [ "$DRY" = 1 ]; then echo "DRY: check_plugins.py $OA $OB (install $R2_INSTALL), 패키지 경로, 정착 · regenerate_noises, GALLIUM"; return 0; fi
  for o in "$OA" "$OB"; do
    python3 "$SETTLE/check_plugins.py" "$o" --need-prefix "$R2_INSTALL" pode_timing_shim pode_delay_comp || return 1
    python3 "$SETTLE/check_plugins.py" "$o" --sim-merge --need-prefix "$R2_INSTALL" pode_timing_shim pode_delay_comp | tail -1
    [ "${PIPESTATUS[0]}" = 0 ] || return 1
  done
  for p in fleet_gz_sim pode_timing_shim pode_delay_comp; do
    pre=$(ros2 pkg prefix $p 2>/dev/null) || { echo "no package $p"; return 1; }
    case "$pre" in "$R2_INSTALL"/*|"$R2_INSTALL") echo "$p $pre" ;; *) echo "$p comes from $pre, not $R2_INSTALL"; return 1 ;; esac
  done
  grep -aq delay_comp_settle_enabled "$R2_INSTALL/pode_delay_comp/lib/libpode_delay_comp_plugin.so" \
    || { echo "installed pode_delay_comp has no settle"; return 1; }
  # 설치본 MPPI가 regenerate_noises를 아는지(시스템 Nav2)
  grep -aq regenerate_noises "$(ros2 pkg prefix nav2_mppi_controller)/lib/libmppi_controller.so" \
    || { echo "nav2_mppi_controller has no regenerate_noises"; return 1; }
  # 칸 목록의 controller가 두 덮어쓰기 파일의 controller_plugins에 있는지
  for c in $CTL_A; do grep -q "^    - $c\$" "$OA" || { echo "$c not in $OA"; return 1; }; done
  for c in $CTL_B; do grep -q "^    - $c\$" "$OB" || { echo "$c not in $OB"; return 1; }; done
  grep -q 'GALLIUM_DRIVER=${GALLIUM_DRIVER:-d3d12}' "$REPO/tools/nav_bench/run_bench.sh" \
    && echo "GALLIUM_DRIVER d3d12 set by run_bench.sh on WSL ($(grep -qi microsoft /proc/version && echo wsl || echo not wsl))"
}

note() { [ "$DRY" = 1 ] && return 0; mkdir -p "$R2_ROOT"; echo "$1 commit $R2_COMMIT $(date -Is)" >> "$R2_ROOT/commits.txt"; }

# 칸이 도는 동안 regenerate_noises를 읽는다. 블록마다 한 번 읽히면 끝(5 s마다, 칸이 끝나면 그만)
watch_params() {  # watch_params CELL_DIR WAIT_PID CTLS...
  local dir=$1 wpid=$2; shift 2
  local left=("$@") out c v
  while [ ${#left[@]} -gt 0 ] && kill -0 "$wpid" 2>/dev/null; do
    sleep 5
    local next=()
    for c in "${left[@]}"; do
      kill -0 "$wpid" 2>/dev/null || { next+=("$c"); continue; }
      out=$(timeout 15 ros2 param get --no-daemon --spin-time 3 /pode1/controller_server "$c.regenerate_noises" 2>/dev/null)
      v=$(echo "$out" | grep -o 'Boolean value is: .*' | head -1)
      # 읽는 동안 칸이 끝났으면 버린다(다음 실행의 controller_server 값일 수 있음)
      if [ -n "$v" ] && kill -0 "$wpid" 2>/dev/null; then echo "$c $v" >> "$dir/params.txt"; else next+=("$c"); fi
    done
    left=("${next[@]}")
  done
  for c in "${left[@]}"; do echo "$c unknown" >> "$dir/params.txt"; done
}

valid() {  # valid CELL_DIR SCENE MPPI_CTLS...
  local dir=$1 scen=$2; shift 2
  local c rc
  # 기록기가 kill -9로 끝나 metadata.yaml이 없으면 mcap을 그대로 두고 metadata만 다시 만든다(12-04 regen 기준 10절)
  if [ -f "$dir/$scen/bag/bag_0.mcap" ] && [ ! -f "$dir/$scen/bag/metadata.yaml" ]; then
    timeout 300 ros2 bag reindex "$dir/$scen/bag" -s mcap > "$dir/bag_reindex.txt" 2>&1
    echo "$(basename "$dir") bag reindex exit $?" | tee -a "$dir/bag_reindex.txt"
  fi
  for c in "$@"; do
    python3 "$G0B6/g_valid.py" --run "$dir/$scen" --name "$c" --others "$@" > "$dir/valid_$c.json" 2> "$dir/valid_$c.err"
    rc=$?
    echo "$(basename "$dir") g_valid $c exit $rc"
  done
}

tune() {  # tune OUT_ROOT CELL SCENE_FILE SCENE OVERRIDES CTLS MPPI_CTLS REPS
  local out=$1 cell=$2 sf=$3 scen=$4 ovr=$5 ctls=$6 mp=$7 reps=$8
  note "$cell"
  if [ "$DRY" = 1 ]; then
    run env TUNE_OUT_ROOT="$out" bash "$REPO/tools/nav_bench/tune_cell.sh" "$cell" "$R2_DOMAIN" "$CFG/$sf" "$scen" "$ctls" "$reps" "$RESP" "$ovr"
    echo "DRY: watch_params $out/$cell $mp; valid $out/$cell $scen $mp"
    return 0
  fi
  TUNE_OUT_ROOT="$out" bash "$REPO/tools/nav_bench/tune_cell.sh" "$cell" "$R2_DOMAIN" "$CFG/$sf" "$scen" "$ctls" "$reps" "$RESP" "$ovr" &
  local tpid=$!
  # run_bench가 잠금을 잡고 이 칸을 시작한 뒤(runs.txt의 start 줄)부터 읽는다. 그 전에는 이 칸의 controller_server가 없다
  while ! grep -q " start " "$out/$cell/runs.txt" 2>/dev/null && kill -0 $tpid 2>/dev/null; do sleep 2; done
  watch_params "$out/$cell" $tpid $mp &
  local wpid=$!
  wait $tpid
  local rc=$?
  wait $wpid
  echo "$cell exit $rc $(date +%T)"
  [ -d "$out/$cell/$scen" ] && valid "$out/$cell" "$scen" $mp
  return $rc
}

smoke() {
  local out=$R2_ROOT/smoke
  tune "$out" R2_smoke_B oe3.yaml oe3 "$OB" "$CTL_B" "$MP_B" 1 || return 1
  if [ "$DRY" = 1 ]; then echo "DRY: python3 $AN --valid $out/R2_smoke_B B"; return 0; fi
  python3 "$AN" --valid "$out/R2_smoke_B" B
  local v=$?
  echo "R2_smoke_B valid exit $v"
  [ $v = 0 ]
}

# 장면 하나: A1 B1 B2 A2, 그다음 묶음마다 실시간 비 보충(한 번)
scene() {  # scene TAG SCENE_FILE SCENE
  local t=$1 sf=$2 scen=$3 spec g k mp ctls reps
  local first=1
  for spec in "A 1" "B 1" "B 2" "A 2"; do
    set -- $spec
    [ $first = 1 ] || pause 75
    first=0
    if [ "$1" = A ]; then
      tune "$R2_ROOT/sim" "R2_${t}_A$2" "$sf" "$scen" "$OA" "$CTL_A" "$MP_A" $REPS || return 1
    else
      tune "$R2_ROOT/sim" "R2_${t}_B$2" "$sf" "$scen" "$OB" "$CTL_B" "$MP_B" $REPS || return 1
    fi
  done
  # 두 묶음 모두 빠진 판을 먼저 본다(빠진 판이 하나라도 있으면 어떤 보충도 돌지 않고 멈춘다)
  for g in A B; do
    if [ "$DRY" = 1 ]; then
      echo "DRY: python3 $AN --short $R2_ROOT/sim $scen $g > $R2_ROOT/rtf_${t}_$g.txt"
      continue
    fi
    python3 "$AN" --short "$R2_ROOT/sim" "$scen" "$g" > "$R2_ROOT/rtf_${t}_$g.txt" || return 1
    grep -v '^rtf ' "$R2_ROOT/rtf_${t}_$g.txt"
    grep -q '^incomplete ' "$R2_ROOT/rtf_${t}_$g.txt" && { echo "R2_${t}_$g has runs with missing legs, stop"; return 1; }
  done
  for g in A B; do
    if [ "$DRY" = 1 ]; then echo "DRY: 모자라면 R2_${t}_${g}_r1(모자란 MPPI controller만, 가장 많이 모자란 판 수만큼)"; continue; fi
    ctls=$(awk '/^short /{printf "%s ", $2}' "$R2_ROOT/rtf_${t}_$g.txt")
    reps=$(awk '/^short /{if ($3 > m) m = $3} END {print m + 0}' "$R2_ROOT/rtf_${t}_$g.txt")
    [ "$reps" = 0 ] && { echo "R2_${t}_$g realtime ok"; continue; }
    echo "R2_${t}_$g short: $ctls x $reps, top-up R2_${t}_${g}_r1"
    pause 75
    if [ "$g" = A ]; then k=$OA; else k=$OB; fi
    tune "$R2_ROOT/sim" "R2_${t}_${g}_r1" "$sf" "$scen" "$k" "${ctls% }" "${ctls% }" "$reps" || return 1
    python3 "$AN" --short "$R2_ROOT/sim" "$scen" "$g" > "$R2_ROOT/rtf_${t}_${g}_after_r1.txt" || return 1
    grep -v '^rtf ' "$R2_ROOT/rtf_${t}_${g}_after_r1.txt"
    grep -q '^incomplete ' "$R2_ROOT/rtf_${t}_${g}_after_r1.txt" && { echo "R2_${t}_${g}_r1 has runs with missing legs, stop"; return 1; }
    # 보충 뒤에도 모자라면 판정 못 함(기준 5절). 다음 장면은 계속 돈다
    grep -q '^short ' "$R2_ROOT/rtf_${t}_${g}_after_r1.txt" && echo "R2_${t}_$g still short after r1 (판정 못 함)"
  done
  return 0
}

echo "commit $R2_COMMIT $(date +%T) root $R2_ROOT domain $R2_DOMAIN lock ${TUNE_LOCK:-none} install $R2_INSTALL dry $DRY"
case "${1:-}" in
  check) check ;;
  smoke) check && smoke ;;
  oe3) check && scene oe3 oe3.yaml oe3 ;;
  e3box) check && scene e3box e3_box.yaml e3_box ;;
  all)
    check || { echo "plugin check failed, stop"; exit 1; }
    smoke || { echo "smoke not valid, stop"; exit 1; }
    pause 75
    scene oe3 oe3.yaml oe3 || { echo "oe3 failed, stop"; exit 1; }
    pause 75
    scene e3box e3_box.yaml e3_box || { echo "e3box failed, stop"; exit 1; } ;;
  *) sed -n '2,20p' "$0"; exit 2 ;;
esac
