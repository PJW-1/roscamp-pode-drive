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
REST_S=${REST_S:-120}
LOCK_A=$HOME/ros2camp/.heavy_run.lock
LOCK_B=$HOME/ros2camp/academy_1207_pm/gz.lock
RESP=v_delay=0.03,v_tau=0.065,w_delay=0.03,w_tau=0.072
export ODOM_HZ=30 ANGULAR_ACCEL=20
export BENCH_BAG_REGEX='^/pode1/(cmd_vel|cmd_vel_gz|odom|plan|plan_kept|amcl_pose|tf|tf_static|sim/truth|controller_selector|[A-Za-z0-9_]+/(compute_ms|delay_comp_pred))$'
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
  for p in $(pgrep -f "(^|/)gz sim|gzserver|gz-sim-server"); do
    [ "$p" = $$ ] && continue
    case "$(cat /proc/$p/comm 2>/dev/null)" in bash|sh|dash|pgrep|grep|timeout|flock) continue ;; esac
    { tr '\0' '\n' < "/proc/$p/environ"; } 2>/dev/null | grep -qx "GZ_CHAIN=$GZ_CHAIN" && continue
    echo "$p"
  done
}
release() { flock -u 8 2>/dev/null; flock -u 9 2>/dev/null; exec 8>&- 9>&-; }
take_turn() {  # 남의 Gazebo가 없고 300 s 비었고 잠금 둘을 기다리지 않고 잡을 수 있을 때까지
  local last=0 noted=0 now f
  while :; do
    [ -e "$GZ_GUARD_DIR/STOP" ] && { say "STOP set: $(cat "$GZ_GUARD_DIR/STOP")"; return 75; }
    now=$(date +%s); f=$(foreign)
    if [ -n "$f" ]; then
      [ $noted = 0 ] && say "yield: other gz sim running ($(echo $f)), waiting"
      noted=1; last=$now; sleep 30; continue
    fi
    if [ $last -gt 0 ] && [ $((now - last)) -lt "$YIELD_GAP_S" ]; then sleep 30; continue; fi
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
    "$HOME/ros2camp/academy_1207_pm/precheck.sh" "$V2_DOMAIN" 2>&1
  } >> "$V2_ROOT/cell_env.log"
  "$HOME/ros2camp/academy_1207_pm/precheck.sh" "$V2_DOMAIN" > /dev/null 2>&1 || { say "$cell: precheck failed (real topics?), stop"; return 75; }
  gz_guard_pre || { say "$cell: memory guard refused"; return 75; }
  local ms0 ms1
  ms0=$(find "$GZ_GUARD_DIR" -maxdepth 1 -name 'memstop_*' | wc -l)
  TUNE_LOCK= TUNE_OUT_ROOT=$V2_ROOT/sim setsid bash "$REPO/tools/nav_bench/tune_cell.sh" "$cell" "$V2_DOMAIN" \
    "$cfg" "$scen" "$ctls" "$reps" "$RESP" "$ovr" >> "$V2_ROOT/sim_$cell.out" 2>&1 8>&- 9>&- &
  pid=$!; CELL_PID=$pid
  while kill -0 $pid 2>/dev/null; do
    sleep 20
    if [ -d "$out/legs" ] && early_stop "$out/legs" "$ctls"; then
      say "$cell: early stop (first 3 legs of every controller failed the same way)"
      touch "$out/EARLY_STOP"; kill -TERM -- -$pid 2>/dev/null; break
    fi
  done
  wait $pid; rc=$?; CELL_PID=
  gz_guard_post || say "$cell: guard post failed"
  ms1=$(find "$GZ_GUARD_DIR" -maxdepth 1 -name 'memstop_*' | wc -l)
  [ "$ms1" -gt "$ms0" ] && { say "$cell: stopped by the memory guard"; [ $rc = 0 ] && rc=1; }
  [ -e "$out/EARLY_STOP" ] && [ $rc = 0 ] && rc=1
  [ $rc = 0 ] && touch "$out/DONE"
  say "$cell end rc $rc $(tail -1 "$V2_ROOT/sim_$cell.out" 2>/dev/null)"
  echo "$cell commit $COMMIT $(date -Is) rc $rc" >> "$V2_ROOT/commits.txt"
  return $rc
}

split() {  # 계획 한 줄을 셸 따옴표 규칙으로 나눈다(명령 치환 없이)
  mapfile -t F < <(python3 -c 'import shlex, sys; print("\n".join(shlex.split(sys.argv[1])))' "$1")
  [ ${#F[@]} -eq 6 ] || { echo "bad plan line: $1"; exit 2; }
}
if [ $DRY = 1 ]; then
  for c in "${cells[@]}"; do split "$c"; set -- "${F[@]}"; echo "cell $1 cfg $2 scen $3 ctls [$4] reps $5 ovr $6"; done
  exit 0
fi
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
fails=0
for c in "${cells[@]}"; do
  split "$c"; set -- "${F[@]}"
  cfg=$2; case "$cfg" in /*) ;; *) cfg=$REPO/$cfg ;; esac
  ovr=$6; case "$ovr" in /*) ;; *) ovr=$REPO/$ovr ;; esac
  [ -e "$V2_ROOT/sim/$1/DONE" ] && { say "$1 already done, skip"; continue; }
  if [ -e "$V2_ROOT/sim/$1" ]; then
    n=$(find "$V2_ROOT" -maxdepth 1 -name "aborted_$1_*" | wc -l)
    [ "$n" -ge 1 ] && { say "$1 did not finish twice: stop"; exit 1; }
    mv "$V2_ROOT/sim/$1" "$V2_ROOT/aborted_$1_$(date +%H%M%S)"; say "$1 unfinished before: moved aside, run again"
  fi
  take_turn || exit 75
  run_cell "$1" "$cfg" "$3" "$4" "$5" "$ovr"; rc=$?
  release
  [ $rc = 75 ] && exit 75
  if [ $rc != 0 ]; then fails=$((fails + 1)); say "$1 failed rc $rc (fails $fails)"; fi
  [ $fails -ge 2 ] && { say "two cells failed: stop"; exit 1; }
  sleep "$REST_S"
done
say "chain done"
