#!/usr/bin/env bash
# MPPI v2 칸을 차례로 돈다(docs/mppi_v2_criteria_2026-12-09.md 5 · 6절). 다른 창에 Gazebo를 최대한 양보한다.
#   v2_chain.sh PLAN        # PLAN 줄마다: 칸 장면파일 장면 "controller들" 판수 덮어쓰기파일 (# 줄은 건너뜀)
#   v2_chain.sh --dry PLAN  # 칸 목록과 명령만 보여 준다
# 환경 변수(괄호는 기본):
#   V2_ENV      source할 ROS 환경(scratchpad v2/env.sh: ROS, pinky_deps_ws, simenv.sh 88)
#   V2_INSTALL  이 브랜치 colcon install(~/gg_build/mppi-v2/install)
#   V2_ROOT     원자료 폴더(~/gz_runs/mppi_v2_2026-12-09). 칸은 $V2_ROOT/sim/<칸>
#   V2_DOMAIN   ROS 도메인(88)
#   YIELD_GAP_S 남의 gz sim이 끝난 뒤 비어 있어야 하는 초(300), REST_S 칸 뒤 쉬는 초(120)
#   PRIORITY    1이면 우선 모드(기준 11.4절): 지금 잠금을 쥔 일이 끝나기를 기다려(flock) 두 잠금을 잡고,
#               사슬이 끝날 때까지 놓지 않는다. 300 s 빈 시간 · load 기다림 · 칸 사이 쉼은 건너뛴다(0)
#   HOLD_FILE   우선 모드에서 "chain done" 뒤 이 파일이 생길 때까지 잠금을 쥐고 기다린다(없으면 바로 놓음)
#   HOLD_MAX_S  HOLD_FILE을 기다리는 최대 초(1800, 넘으면 놓음). 사슬을 시작할 때 옛 HOLD_FILE은 지운다
#   GATE_CMD    칸이 끝날 때마다(일찍 끝난 칸 · 다시 시작할 때 이미 끝난 칸도) "GATE_CMD 칸"을 돌린다(기준 11.5 · 11.6절).
#               0 = 뒤 칸을 돈다(GATE_SKIP_FILE에 적힌 칸은 건너뜀), 0이 아니면 뒤 칸을 돌지 않고 끝낸다(잠금 쥠은 HOLD_FILE대로)
#   BENCH_BAG_REGEX 칸 bag에 남길 토픽 정규식(비우지 않으면 그 값, 기본은 아래 export 줄)
#   NEXT_HOLDER 우선 모드에서 HOLD_FILE 뒤 잠금을 놓을 때 알리는 다음 차례(chain.log "hold: v2 holder released both locks")
#   FOREIGN_MAX_S 우선 모드에서 잠금을 잡은 뒤 남의 Gazebo가 끝나기를 기다리는 최대 초(900, 넘으면 놓고 멈춤)
#   LOCK_A      무거운 작업 칸 잠금(~/ros2camp/.heavy_run.lock). 집 PC 칸 2는 .heavy_run.lock2(run_a3h.sh A3H_SLOT=2)
#   TWO_SLOT    1이면 무거운 작업 칸 둘 규칙(12-11 19:2x 사용자 "GPU 최대, 병렬"): 다른 칸의 Gazebo를 기다리지 않는다(foreign()이
#               늘 비어 있음, tune_cell.sh도 같음). 느려진 판은 실시간 비 규칙이 거른다. 기본 0(학원 PC · 옛 동작 그대로)
set -u
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
REPO=$(cd "$HERE/../../../.." && pwd)
DRY=0; [ "${1:-}" = --dry ] && { DRY=1; shift; }
PLAN=${1:?usage: v2_chain.sh [--dry] PLAN}
V2_ENV=${V2_ENV:-/tmp/claude-1000/s/638183226865/scratchpad/v2/env.sh}
V2_INSTALL=${V2_INSTALL:-$HOME/gg_build/mppi-v2/install}
V2_ROOT=${V2_ROOT:-$HOME/gz_runs/mppi_v2_2026-12-09}
V2_DOMAIN=${V2_DOMAIN:-88}
YIELD_GAP_S=${YIELD_GAP_S:-300}
LOAD_MAX=${LOAD_MAX:-8}  # 1분 평균 load가 이보다 크면 기다림(남의 CPU 일이 실시간 비를 깎음)
REST_S=${REST_S:-120}
PRIORITY=${PRIORITY:-0}
HOLD_FILE=${HOLD_FILE:-}
HOLD_MAX_S=${HOLD_MAX_S:-1800}
FOREIGN_MAX_S=${FOREIGN_MAX_S:-900}
GATE_CMD=${GATE_CMD:-}
NEXT_HOLDER=${NEXT_HOLDER:-?}
export GATE_SKIP_FILE=${GATE_SKIP_FILE:-$V2_ROOT/gate_skip.txt}
HELD=
LOCK_A=${LOCK_A:-$HOME/ros2camp/.heavy_run.lock}
TWO_SLOT=${TWO_SLOT:-0}
export TWO_SLOT
LOCK_B=${LOCK_B:-$HOME/ros2camp/academy_1207_pm/gz.lock}  # 집 PC는 run_a3h.sh가 바꾼다
PRECHECK=${PRECHECK:-$HOME/ros2camp/academy_1207_pm/precheck.sh}
RESP=v_delay=0.03,v_tau=0.065,w_delay=0.03,w_tau=0.072
export ODOM_HZ=30 ANGULAR_ACCEL=20
export BENCH_BAG_REGEX=${BENCH_BAG_REGEX:-'^/pode1/(cmd_vel|cmd_vel_gz|odom|plan|plan_kept|amcl_pose|tf|tf_static|sim/truth|controller_selector|plan_keep/decision|[A-Za-z0-9_]+/(compute_ms|delay_comp_pred))$'}
export GZ_CHAIN=mppiv2_$$ GZ_GUARD_DIR=$V2_ROOT/guard
export GZ_MIN_WSL_MB=4500 GZ_WATCH_WSL_MB=1500 GZ_PRE_TRIES=10 GZ_PRE_WAIT_S=60
unset GIT_DIR GIT_WORK_TREE
COMMIT=$(git -C "$REPO" rev-parse --short HEAD)$(git -C "$REPO" diff --quiet HEAD -- . ':!results' || echo '-dirty')
mkdir -p "$V2_ROOT/sim" "$GZ_GUARD_DIR"
LOG=$V2_ROOT/chain.log
say() { echo "$(date '+%F %T') $*" | tee -a "$LOG"; }

cells=()
while IFS= read -r line; do
  case "$line" in ''|'#'*) continue ;; esac
  cells+=("$line")
done < "$PLAN"
[ ${#cells[@]} -gt 0 ] || { echo "no cells in $PLAN"; exit 2; }

foreign() {  # 이 사슬 밖의 Gazebo 서버(명령줄이 gz sim · 경로/gz sim · gzserver). 환경을 못 읽어도 남의 것으로 본다
  local p
  [ "$TWO_SLOT" = 1 ] && return 0  # 두 칸 규칙: 다른 칸의 Gazebo는 정상
  for p in $(pgrep -f "(^|/| )gz sim( |$)|gzserver|gz-sim-server"); do
    [ "$p" = $$ ] && continue
    case "$(cat /proc/$p/comm 2>/dev/null)" in bash|sh|dash|pgrep|grep|timeout|flock) continue ;; esac
    { tr '\0' '\n' < "/proc/$p/environ"; } 2>/dev/null | grep -qx "GZ_CHAIN=$GZ_CHAIN" && continue
    echo "$p"
  done
}
release() { flock -u 8 2>/dev/null; flock -u 9 2>/dev/null; exec 8>&- 9>&-; HELD=; }
take_turn_priority() {  # 우선 모드: 잠금 둘을 기다려 잡고(남의 일은 끊지 않음), 남의 Gazebo가 끝나기를 기다림
  local noted=0 t0
  [ -n "$HELD" ] && return 0
  [ -e "$GZ_GUARD_DIR/STOP" ] && { say "STOP set: $(cat "$GZ_GUARD_DIR/STOP")"; return 75; }
  say "priority: waiting for both locks (current holder finishes first)"
  exec 8>>"$LOCK_A" 9>>"$LOCK_B"
  flock 8 && flock 9 || { release; say "priority: flock failed"; return 75; }
  t0=$(date +%s)
  while [ -n "$(foreign)" ]; do
    [ -e "$GZ_GUARD_DIR/STOP" ] && { release; say "STOP set: $(cat "$GZ_GUARD_DIR/STOP")"; return 75; }
    [ $(( $(date +%s) - t0 )) -ge "$FOREIGN_MAX_S" ] && { release; say "priority: other gz sim still running after ${FOREIGN_MAX_S} s, stop"; return 75; }
    [ $noted = 0 ] && say "priority: other gz sim still running ($(foreign | tr '\n' ' ')), waiting"
    noted=1; sleep 15
  done
  HELD=1; say "priority: turn is mine (locks held until the chain ends)"
}
take_turn() {  # 남의 Gazebo가 없고 300 s 비었고 잠금 둘을 기다리지 않고 잡을 수 있을 때까지
  local last=0 noted=0 lnoted=0 now f load
  while :; do
    [ -e "$GZ_GUARD_DIR/STOP" ] && { say "STOP set: $(cat "$GZ_GUARD_DIR/STOP")"; return 75; }
    now=$(date +%s); f=$(foreign)
    if [ -n "$f" ]; then
      [ $noted = 0 ] && say "yield: other gz sim running ($(echo $f)), waiting"
      noted=1; last=$now; sleep 30; continue
    fi
    if [ $last -gt 0 ] && [ $((now - last)) -lt "$YIELD_GAP_S" ]; then sleep 30; continue; fi
    load=$(cut -d' ' -f1 /proc/loadavg)
    if awk -v l="$load" -v m="$LOAD_MAX" 'BEGIN{exit !(l > m)}'; then
      [ "$lnoted" = 0 ] && say "yield: load $load > $LOAD_MAX, waiting"
      lnoted=1; sleep 60; continue
    fi
    exec 8>>"$LOCK_A" 9>>"$LOCK_B"
    if flock -n 8 && flock -n 9; then
      [ -z "$(foreign)" ] && { [ $noted = 1 ] && say "yield: turn is mine"; return 0; }
    fi
    release
    [ $noted = 0 ] && say "yield: a lock is held by someone else, waiting"
    noted=1; last=$now; sleep 60
  done
}
early_stop() {  # 칸 안 모든 controller가 앞 3판을 같은 실패로 끝냈으면 0
  python3 - "$1" "$2" <<'PY'
import json, sys
from pathlib import Path
legs, ctls = Path(sys.argv[1]), sys.argv[2].split()
recs = []
for f in legs.glob("*.json"):
    try:
        r = json.loads(f.read_text())
    except Exception:
        continue
    recs.append((f.stat().st_mtime, r.get("controller"), r.get("status")))
recs.sort()
for c in ctls:
    st = [s for _, cc, s in recs if cc == c][:3]
    if len(st) < 3 or len(set(st)) != 1 or st[0] == "SUCCEEDED":
        sys.exit(1)
sys.exit(0)
PY
}
run_cell() {  # 칸 장면파일 장면 controller들 판수 덮어쓰기
  local cell=$1 cfg=$2 scen=$3 ctls=$4 reps=$5 ovr=$6 out pid rc
  out=$V2_ROOT/sim/$cell
  say "$cell start commit $COMMIT scene $scen controllers [$ctls] reps $reps overrides $ovr"
  {
    echo "== $cell $(date -Is)"; free -m
    nvidia-smi --query-gpu=name,driver_version --format=csv 2>&1
    env | grep -E '^(LIBGL|GALLIUM|MESA|__GLX|GZ_|ROS_|RMW)' | sort
    "$PRECHECK" "$V2_DOMAIN" 2>&1
  } >> "$V2_ROOT/cell_env.log"
  "$PRECHECK" "$V2_DOMAIN" > /dev/null 2>&1 || { say "$cell: precheck failed (real topics?), stop"; return 75; }
  local ms0 ms1
  ms0=$(find "$GZ_GUARD_DIR" -maxdepth 1 -name 'memstop_*' | wc -l)
  gz_guard_pre || { say "$cell: memory guard refused"; return 75; }
  TUNE_LOCK= TUNE_OUT_ROOT=$V2_ROOT/sim setsid bash "$REPO/tools/nav_bench/tune_cell.sh" "$cell" "$V2_DOMAIN" \
    "$cfg" "$scen" "$ctls" "$reps" "$RESP" "$ovr" >> "$V2_ROOT/sim_$cell.out" 2>&1 8>&- 9>&- &
  pid=$!; CELL_PID=$pid
  [ "$(ps -o pgid= -p $pid | tr -d ' ')" = "$pid" ] || say "$cell: warning, cell is not its own process group"
  while kill -0 $pid 2>/dev/null; do
    sleep 20
    if [ -d "$out/legs" ] && early_stop "$out/legs" "$ctls"; then
      say "$cell: early stop (first 3 legs of every controller failed the same way)"
      touch "$out/EARLY_STOP"; kill -TERM -- -$pid 2>/dev/null
      local k=0
      while kill -0 $pid 2>/dev/null && [ $k -lt 60 ]; do sleep 1; k=$((k + 1)); done
      kill -KILL -- -$pid 2>/dev/null
      break
    fi
  done
  wait $pid; rc=$?
  if kill -0 -- -$pid 2>/dev/null; then  # 우두머리가 끝난 뒤 남은 묶음
    kill -TERM -- -$pid 2>/dev/null; sleep 10; kill -KILL -- -$pid 2>/dev/null
  fi
  CELL_PID=
  gz_guard_post || { say "$cell: guard post failed (processes left), stop"; return 75; }
  ms1=$(find "$GZ_GUARD_DIR" -maxdepth 1 -name 'memstop_*' | wc -l)
  if [ "$ms1" -gt "$ms0" ]; then say "$cell: stopped by the memory guard"; rm -f "$out/EARLY_STOP"; [ $rc = 0 ] && rc=1
  elif [ -e "$out/EARLY_STOP" ]; then rc=3
  elif [ $rc = 0 ]; then touch "$out/DONE"
  fi
  say "$cell end rc $rc $(tail -1 "$V2_ROOT/sim_$cell.out" 2>/dev/null)"
  echo "$cell commit $COMMIT $(date -Is) rc $rc" >> "$V2_ROOT/commits.txt"
  return $rc
}

split() {  # 계획 한 줄을 셸 따옴표 규칙으로 나눈다(명령 치환 없이)
  mapfile -t F < <(python3 -c 'import shlex, sys; print("\n".join(shlex.split(sys.argv[1])))' "$1")
  [ ${#F[@]} -eq 6 ] || { echo "bad plan line: $1"; exit 2; }
}
if [ $DRY = 1 ]; then
  echo "locks A $LOCK_A B $LOCK_B two_slot $TWO_SLOT priority $PRIORITY"
  for c in "${cells[@]}"; do split "$c"; set -- "${F[@]}"; echo "cell $1 cfg $2 scen $3 ctls [$4] reps $5 ovr $6"; done
  exit 0
fi
[ "$PRIORITY" = 1 ] && [ -n "$HOLD_FILE" ] && rm -f "$HOLD_FILE"  # 옛 실행의 HOLD_FILE로 바로 놓지 않게
[ -n "$GATE_CMD" ] && rm -f "$GATE_SKIP_FILE"  # 건너뛸 칸은 이번 사슬의 판정이 다시 적는다
set +u; source "$V2_ENV"; source "$V2_INSTALL/local_setup.bash"; set -u
source "$HERE/gz_guard.sh"
CELL_PID=
cleanup() {  # 사슬이 어떻게 끝나든 칸 묶음 · 감시자를 정리하고 잠금을 놓는다
  [ -n "$CELL_PID" ] && { kill -TERM -- -"$CELL_PID" 2>/dev/null; sleep 15; kill -KILL -- -"$CELL_PID" 2>/dev/null; }
  gz_watch_stop 2>/dev/null; release
}
trap cleanup EXIT
trap 'exit 130' INT TERM
say "chain $$ plan $PLAN commit $COMMIT domain $ROS_DOMAIN_ID install $V2_INSTALL"
for pkg in fleet_gz_sim pode_delay_comp pode_timing_shim; do
  pre=$(ros2 pkg prefix $pkg 2>/dev/null)
  case "$pre" in "$V2_INSTALL"/*) ;; *) say "$pkg comes from '$pre', not $V2_INSTALL: stop"; exit 2 ;; esac
done
# run_cell 반환: 0 끝남(DONE), 3 조기 종료(다시 돌지 않음), 75 환경 멈춤, 그 밖 = 못 끝남(옮기고 다시, 두 번이면 멈춤)
early=0; gate_stop=
for c in "${cells[@]}"; do
  split "$c"; set -- "${F[@]}"
  cell=$1; d=$V2_ROOT/sim/$1
  cfg=$2; case "$cfg" in /*) ;; *) cfg=$REPO/$cfg ;; esac
  ovr=$6; case "$ovr" in /*) ;; *) ovr=$REPO/$ovr ;; esac
  if [ -n "$GATE_CMD" ] && [ -e "$GATE_SKIP_FILE" ] && grep -qxF "$cell" "$GATE_SKIP_FILE"; then
    say "$cell skipped by the gate"; continue
  fi
  tries=0
  if [ -e "$d/DONE" ]; then say "$cell already finished, skip"; rc=0
  elif [ -e "$d/EARLY_STOP" ]; then say "$cell already finished (early stop), skip"; rc=3
  else
    while :; do
      if [ "$PRIORITY" = 1 ]; then take_turn_priority || exit 75; else take_turn || exit 75; fi
      if [ -e "$d" ]; then mv "$d" "$V2_ROOT/aborted_${cell}_$(date +%H%M%S)"; say "$cell unfinished before: moved aside"; fi
      n=$(find "$V2_ROOT" -maxdepth 1 -name "aborted_${cell}_*" | wc -l)
      [ "$n" -ge 2 ] || [ "$tries" -ge 2 ] && { say "$cell did not finish twice: stop"; exit 1; }
      tries=$((tries + 1))
      run_cell "$cell" "$cfg" "$3" "$4" "$5" "$ovr"; rc=$?
      [ $rc = 75 ] && exit 75
      [ $rc = 0 ] || [ $rc = 3 ] && break
      say "$cell did not finish (rc $rc), run again after a rest"
      if [ "$PRIORITY" = 1 ]; then :; else release; sleep "$REST_S"; fi
    done
    [ "$PRIORITY" = 1 ] || release
  fi
  if [ -n "$GATE_CMD" ]; then  # 일찍 끝난 칸도 판정한다(후보마다 판정이 멈춤을 정함)
    say "gate: $GATE_CMD $cell"
    $GATE_CMD "$cell" >> "$V2_ROOT/gate_$cell.out" 2>&1; g=$?
    if [ $g = 0 ]; then say "gate: $cell → $(tail -1 "$V2_ROOT/gate_$cell.out" | cut -c1-200)"
    else say "gate: $cell stop (rc $g), later cells are not run"; gate_stop=$cell; break; fi
  else
    [ $rc = 3 ] && early=$((early + 1))
    [ $early -ge 2 ] && { say "early stop in two cells: stage stops"; exit 1; }
  fi
  [ "$PRIORITY" = 1 ] || sleep "$REST_S"
done
if [ -n "$gate_stop" ]; then say "chain done (gate stop after $gate_stop)"; else say "chain done"; fi
if [ "$PRIORITY" = 1 ] && [ -n "$HOLD_FILE" ] && [ -n "$HELD" ]; then  # 결과를 먼저 보고할 때까지 잠금을 쥠
  say "priority: holding locks until $HOLD_FILE exists (max ${HOLD_MAX_S} s)"
  t0=$(date +%s)
  while [ ! -e "$HOLD_FILE" ] && [ $(( $(date +%s) - t0 )) -lt "$HOLD_MAX_S" ]; do sleep 10; done
  release
  say "hold: v2 holder released both locks (next: $NEXT_HOLDER)"
fi
