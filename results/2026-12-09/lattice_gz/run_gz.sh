#!/usr/bin/env bash
# Lattice 2차 Gazebo: 장면 셋 x 설정 둘(RPP + NavFn, RPP + Lattice 해석적 확장 끔 · pad 0), 장면마다 5판.
# launch마다 두 잠금(무거운 작업 · Gazebo)을 잡았다 놓는다. 판 기준은 criteria_gz.md.
#   run_gz.sh OUT_DIR
# 환경 변수:
#   WAIT_PIDS   이 프로세스들이 모두 끝난 뒤 시작한다(앞 차례 사슬, 비면 바로)
#   GZ_INSTALL  이 브랜치 설치(기본 ~/gg_build/lattice-1209/install)
#   LOCK_A · LOCK_B · RUN_BENCH · MIN_START_MB  시험용(기본은 실제 잠금, nav_bench run_bench.sh, 6000 MB)
# OUT_DIR/HOLD 파일이 있으면 다음 launch를 시작하지 않고 기다린다(다른 세션 판에 양보).
# 칸이 끝나면 OUT_DIR/<장면>__<설정>/done을 남기고, 다시 돌리면 done인 칸은 건너뛴다.
# 멈춤: 한 칸에 같은 실패가 두 번(4), 불완전 launch(Nav2가 안 뜸 · 판 기록 5개 못 채움)가 사슬 전체에서 두 번(3),
#       메모리 모자람(5). 첫 불완전 launch는 기록을 <칸>.try1로 옮기고 그 칸을 한 번 더 돈다.
set -u
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
ROOT=$(cd "$HERE/../../.." && pwd)
OUT=$(readlink -f "${1:?OUT_DIR}")
mkdir -p "$OUT"
LOG=$OUT/runs.txt
LOCK_A=${LOCK_A:-$HOME/ros2camp/.heavy_run.lock}
LOCK_B=${LOCK_B:-$HOME/ros2camp/academy_1207_pm/gz.lock}
RUN_BENCH=${RUN_BENCH:-$ROOT/tools/nav_bench/run_bench.sh}   # 시험에서만 바꾼다
DOMAIN=75
MIN_START_MB=${MIN_START_MB:-6000}   # launch 전 여유 메모리
MIN_RUN_MB=1500     # 판 중 이보다 모자라면 그 launch를 멈춘다
# 장면 순서와 설정 순서(장면마다 앞뒤를 바꿔 시간에 따른 차이를 고르게)
ORDER="oo_oi:navfn oo_oi:lattice_noae_pad0 me_q2:lattice_noae_pad0 me_q2:navfn oi_me:navfn oi_me:lattice_noae_pad0"

say() { echo "$(date '+%F %T') $*" | tee -a "$LOG"; }
launch_args() {
  case $1 in
    navfn) echo "" ;;
    lattice_noae_pad0) echo "global_planner:=lattice global_footprint:=poly global_footprint_padding:=0 lattice_analytic_expansion:=false" ;;
    *) return 1 ;;
  esac
}
avail_mb() { awk '/MemAvailable/ {print int($2/1024)}' /proc/meminfo; }
release() { flock -u 8 2>/dev/null; flock -u 9 2>/dev/null; exec 8>&- 9>&-; }
take_locks() {  # 둘 다 잡을 때까지(하나만 쥐고 기다리지 않는다). HOLD가 생기면 놓고 다시 기다린다
  while :; do
    while [ -e "$OUT/HOLD" ]; do sleep 30; done
    exec 8>>"$LOCK_A" 9>>"$LOCK_B"
    if flock -n 8 && flock -n 9; then
      [ -e "$OUT/HOLD" ] || return 0
    fi
    release
    sleep 20
  done
}

set +u
source /opt/ros/jazzy/setup.bash
source "$HOME/pinky_deps_ws/install/setup.bash"
source "${GZ_INSTALL:-$HOME/gg_build/lattice-1209/install}/setup.bash"
source "$HOME/ros2camp/academy_1207_pm/simenv.sh" "$DOMAIN" > /dev/null || exit 2
set -u
for p in ${WAIT_PIDS:-}; do
  [ -d "/proc/$p" ] && say "앞 차례 $p 끝을 기다림"
  while [ -d "/proc/$p" ]; do sleep 30; done
done
say "시작 $(git -C "$ROOT" rev-parse --short HEAD) 도메인 $DOMAIN"

# launch 하나: 끝 코드 0 = 판 5개 기록, 1 = 불완전(Nav2가 안 뜸 · 판 기록 모자람 · bench 실패), 5 = 메모리
run_cell() {
  local scene=$1 var=$2 cell=$3 args=$4 tries=0 bench rc n memstop=0
  take_locks
  while [ "$(avail_mb)" -lt "$MIN_START_MB" ]; do
    tries=$((tries + 1))
    [ $tries -gt 10 ] && { say "$scene:$var 여유 메모리 $(avail_mb) MB < $MIN_START_MB"; release; return 5; }
    sleep 60
  done
  mkdir -p "$cell"
  say "$scene:$var launch 시작 (여유 $(avail_mb) MB, 부하 $(cut -d' ' -f1-3 /proc/loadavg)) 인자: ${args:-없음}"
  BENCH_LOCK="" BENCH_DOMAIN=$DOMAIN BENCH_CONFIG="$HERE/scenes/$scene.yaml" BENCH_LAUNCH_ARGS="$args" \
    timeout -s INT -k 60 3000 bash "$RUN_BENCH" "$cell" "$scene" > "$cell/run_bench.out" 2>&1 &
  bench=$!
  while kill -0 $bench 2>/dev/null; do
    if [ $memstop = 0 ] && [ "$(avail_mb)" -lt "$MIN_RUN_MB" ]; then
      say "$scene:$var 판 중 여유 메모리 $(avail_mb) MB < $MIN_RUN_MB, launch를 멈춤"
      memstop=1; kill -INT $bench 2>/dev/null
    fi
    sleep 2
  done
  wait $bench; rc=$?
  release
  n=$(ls "$cell"/legs/*.json 2>/dev/null | wc -l)
  say "$scene:$var 끝 rc $rc, 판 기록 $n개 ($(tail -1 "$cell/run_bench.out" 2>/dev/null))"
  [ $memstop = 1 ] && return 5
  [ $rc = 0 ] && [ "$n" -ge 5 ] && return 0
  return 1
}

broken=0
for item in $ORDER; do
  scene=${item%%:*}; var=${item#*:}
  cell=$OUT/${scene}__$var
  [ -f "$cell/done" ] && { say "$item 이미 끝남, 건너뜀"; continue; }
  args=$(launch_args "$var") || { say "모르는 설정 $var"; exit 2; }
  while :; do
    run_cell "$scene" "$var" "$cell" "$args"; rc=$?
    [ $rc = 5 ] && { say "메모리로 멈춤, 사슬 멈춤"; exit 5; }
    [ $rc = 0 ] && break
    broken=$((broken + 1))
    if [ $broken -ge 2 ]; then
      say "불완전 launch가 두 번째, 사슬 멈춤(기록은 $cell 에 남김)"
      exit 3
    fi
    say "$item 불완전 launch, 기록을 ${cell}.try$broken 로 옮기고 이 칸을 한 번 더 돌린다"
    mv "$cell" "${cell}.try$broken"
  done
  rep=$(python3 "$HERE/gz_summary.py" "$OUT" --repeated "$scene" "$var")
  if [ $? != 0 ]; then
    say "$item 같은 실패 두 번: $rep, 사슬 멈춤"
    exit 4
  fi
  touch "$cell/done"
done
python3 "$HERE/gz_summary.py" "$OUT" > "$OUT/summary.md" 2>&1
say "모두 끝. 요약 $OUT/summary.md"
