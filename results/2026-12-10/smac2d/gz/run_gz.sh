#!/usr/bin/env bash
# Smac 2D Gazebo: 장면 다섯 x 설정 둘(RPP + NavFn, RPP + Smac 2D), 장면마다 5판.
# 틀은 라티스 4차 사슬(2a79cfc2 lattice_gz4/run_gz.sh)과 같다. 두 설정 모두 전역 지도 1 cm(a1),
# 길 유지 노드 로그 info(기록만). 전역 발자국은 파일 기본값 그대로다. launch마다 두 잠금을 잡았다 놓는다.
#   run_gz.sh OUT_DIR
# 순서: e3q2_cart_aisle -> me_q2 -> e3q2_cart_side -> oo_oi -> oi_me, 장면마다 설정 앞뒤를 번갈아
#   (첫 장면 smac2d -> navfn, 둘째 navfn -> smac2d, ...)
# 환경 변수:
#   WAIT_PIDS   이 프로세스들이 모두 끝난 뒤 시작한다(비면 바로)
#   GZ_INSTALL  이 브랜치 설치(기본 ~/gg_build/smac2d-1210/install)
#   SIMENV      도메인을 묶는 스크립트(기본 학원 simenv.sh, 없으면 이 폴더의 ../simenv_academy.sh)
#   LOCK_ALT    두 번째 무거운 작업 칸(집 PC, 12-11 19시 두 칸 규칙). LOCK_A가 차 있으면 이 칸을 잡는다
#   LOCK_A · LOCK_B · RUN_BENCH · MIN_START_MB · GZ_CHECK_INSTALL=0  시험용(기본은 실제 잠금, nav_bench run_bench.sh,
#               6000 MB, 설치 확인 켬)
# 설치 확인: fleet_gz_sim · pode_nav_config · pode_plan_keep이 GZ_INSTALL에서 오고, 설치된 launch 파일이 작업 트리와 같은지 본다(2).
# OUT_DIR/HOLD 파일이 있으면 다음 launch를 시작하지 않고 기다린다(다른 세션 판에 양보).
# 칸이 끝나면 OUT_DIR/<장면>__<설정>/done을 남기고, 다시 돌리면 done인 칸은 건너뛴다(판정은 다시 본다).
# 칸마다 gz_summary.py --cell로 판정한다:
#   smac2d 칸 실패(1)면 멈춘다(4). 어느 칸이든 판정 불가(2)면 멈춘다(4). navfn 칸 실패는 기록만 하고 계속한다.
# 멈춤: 위 판정(4), 불완전 launch(Nav2가 안 뜸 · 판 기록 5개 못 채움)가 사슬 전체에서 두 번(3), 메모리 모자람(5).
#       첫 불완전 launch는 기록을 <칸>.try1로 옮기고 그 칸을 한 번 더 돈다. done 없이 남은 칸도 불완전 launch로 센다.
#       멈추면 OUT_DIR/STOPPED에 까닭을 남기고, 그 폴더로 다시 돌리면 거절한다(6).
set -u
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
ROOT=$(cd "$HERE/../../../.." && pwd)
OUT=$(readlink -f "${1:?OUT_DIR}")
mkdir -p "$OUT"
LOG=$OUT/runs.txt
LOCK_A=${LOCK_A:-$HOME/ros2camp/.heavy_run.lock}
# 학원 PC에는 두 번째 잠금 gz.lock이 있다. 그 폴더가 없는 PC(집)는 잠금 하나(LOCK_A)만 잡는다
if [ -d "$HOME/ros2camp/academy_1207_pm" ]; then LOCK_B=${LOCK_B:-$HOME/ros2camp/academy_1207_pm/gz.lock}; else LOCK_B=${LOCK_B:-$LOCK_A}; fi
SIMENV=${SIMENV:-$HOME/ros2camp/academy_1207_pm/simenv.sh}   # 없으면 이 폴더의 ../simenv_academy.sh
[ -f "$SIMENV" ] || SIMENV=$HERE/../simenv_academy.sh
RUN_BENCH=${RUN_BENCH:-$ROOT/tools/nav_bench/run_bench.sh}   # 시험에서만 바꾼다
DOMAIN=75
MIN_START_MB=${MIN_START_MB:-6000}   # launch 전 여유 메모리
MIN_RUN_MB=1500     # 판 중 이보다 모자라면 그 launch를 멈춘다
SCENES="e3q2_cart_aisle me_q2 e3q2_cart_side oo_oi oi_me"

say() { echo "$(date '+%F %T') $*" | tee -a "$LOG"; }
cells() {  # 장면:설정 순서(장면마다 앞뒤를 바꿔 시간에 따른 차이를 고르게)
  local s i=0
  for s in $SCENES; do
    if [ $((i % 2)) = 0 ]; then echo "$s:smac2d $s:navfn"; else echo "$s:navfn $s:smac2d"; fi
    i=$((i + 1))
  done
}
launch_args() {
  case $1 in
    navfn|smac2d) echo "nav_map_variant:=a1 global_planner:=$1 plan_keep_log_level:=info" ;;
    *) return 1 ;;
  esac
}
avail_mb() { awk '/MemAvailable/ {print int($2/1024)}' /proc/meminfo; }
release() { flock -u 8 2>/dev/null; flock -u 9 2>/dev/null; exec 8>&- 9>&-; }
# 12-11 19시 두 칸 규칙: LOCK_ALT(두 번째 무거운 작업 칸, 예 ~/ros2camp/.heavy_run.lock2)를 주면
# LOCK_A가 차 있을 때 그 칸을 잡는다. LOCK_B가 LOCK_A와 같은 집 PC에서만 쓴다(학원 PC 두 잠금 동작은 그대로)
LOCK_ALT=${LOCK_ALT:-}
take_locks() {  # 둘 다 잡을 때까지(하나만 쥐고 기다리지 않는다). HOLD가 생기면 놓고 다시 기다린다
  local L
  while :; do
    while [ -e "$OUT/HOLD" ]; do sleep 30; done
    for L in "$LOCK_A" ${LOCK_ALT:+"$LOCK_ALT"}; do
      [ "$L" = "$LOCK_A" ] || [ "$LOCK_B" = "$LOCK_A" ] || continue
      exec 8>>"$L" 9>>"$LOCK_B"
      if flock -n 8 && { [ "$LOCK_B" = "$LOCK_A" ] || flock -n 9; }; then
        [ -e "$OUT/HOLD" ] || { say "잠금 $L"; return 0; }
      fi
      release
    done
    sleep 20
  done
}

STOP_FILE=$OUT/STOPPED
summarize() { python3 "$HERE/gz_summary.py" "$OUT" > "$OUT/summary.md" 2>&1; }
stop_chain() {  # 끝 코드, 까닭
  echo "$2" > "$STOP_FILE"
  say "$2, 사슬 멈춤"
  summarize
  exit "$1"
}
if [ -e "$STOP_FILE" ]; then
  say "앞 사슬이 멈춘 폴더다($(cat "$STOP_FILE")). 새 폴더로 돌린다"; exit 6
fi
INSTALL=${GZ_INSTALL:-$HOME/gg_build/smac2d-1210/install}
set +u
source /opt/ros/jazzy/setup.bash || { say "ROS source 실패"; exit 2; }
source "$HOME/pinky_deps_ws/install/setup.bash" || { say "pinky_deps_ws source 실패"; exit 2; }
source "$INSTALL/setup.bash" || { say "$INSTALL source 실패"; exit 2; }
source "$SIMENV" "$DOMAIN" > /dev/null || { say "simenv source 실패"; exit 2; }
set -u
check_install() {  # 설치가 이 작업 트리 코드인지
  local pkg f inst
  for pkg in fleet_gz_sim pode_nav_config pode_plan_keep; do
    [ "$(ros2 pkg prefix "$pkg" 2>/dev/null)" = "$INSTALL/$pkg" ] || { say "$pkg가 $INSTALL에서 오지 않는다"; return 1; }
  done
  for f in sim/fleet_gz_sim/launch/one_pode.launch.py:fleet_gz_sim sim/fleet_gz_sim/fleet_gz_sim/launch_parts.py:fleet_gz_sim \
           pode/pode_nav_config/launch/nav2.launch.py:pode_nav_config \
           pode/pode_nav_config/launch/pode_nav_params.py:pode_nav_config; do
    inst=$(find "$INSTALL/${f#*:}" -name "$(basename "${f%%:*}")" -print -quit)
    cmp -s "$ROOT/${f%%:*}" "$inst" || { say "설치된 $(basename "${f%%:*}")가 작업 트리와 다르다(다시 빌드)"; return 1; }
  done
}
for p in ${WAIT_PIDS:-}; do
  [ -d "/proc/$p" ] && say "앞 차례 $p 끝을 기다림"
  while [ -d "/proc/$p" ]; do sleep 30; done
done
if [ "${GZ_CHECK_INSTALL:-1}" != 0 ]; then check_install || exit 2; fi
say "시작 $(git -C "$ROOT" rev-parse --short HEAD) 도메인 $DOMAIN 설치 $INSTALL"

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
  say "$scene:$var launch 시작 (여유 $(avail_mb) MB, 부하 $(cut -d' ' -f1-3 /proc/loadavg)) 인자: $args"
  # 바깥 환경의 BENCH_ 값이 판 조건을 바꾸지 않게 고정한다(라이다 잡음 0.003 = 4차와 같음, 판 수 · controller는 장면 파일)
  env -u BENCH_REPEATS -u BENCH_CONTROLLERS -u BENCH_BAG_REGEX -u BENCH_LOCK_GAP_S -u BENCH_OVERRIDES \
    BENCH_LIDAR_NOISE=0.003 BENCH_LOCK="" BENCH_DOMAIN=$DOMAIN BENCH_CONFIG="$HERE/scenes/$scene.yaml" \
    BENCH_LAUNCH_ARGS="$args" \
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

judge_cell() {  # 장면, 설정
  local v rc
  v=$(python3 "$HERE/gz_summary.py" "$OUT" --cell "$1" "$2" 2>&1); rc=$?
  say "판정 $v"
  [ $rc = 0 ] && return 0
  if [ $rc = 1 ]; then
    [ "$2" = smac2d ] && stop_chain 4 "Smac 2D $1 실패: NavFn 그대로"
    say "$1:$2 NavFn 실패는 기록만 하고 계속한다"
    return 0
  fi
  stop_chain 4 "$1:$2 판정 불가(끝 코드 $rc)"
}

broken=$(find "$OUT" -maxdepth 1 -name "*__*.try*" -type d | wc -l)
for item in $(cells); do
  scene=${item%%:*}; var=${item#*:}
  cell=$OUT/${scene}__$var
  # 이미 끝난 칸도 판정을 다시 본다(done을 남긴 뒤 판정 전에 끊겼을 수 있다)
  [ -f "$cell/done" ] && { say "$item 이미 끝남, 건너뜀"; judge_cell "$scene" "$var"; continue; }
  args=$(launch_args "$var") || { say "모르는 설정 $var"; exit 2; }
  if [ -d "$cell" ]; then  # done 없이 남은 칸 = 앞 사슬이 launch 도중 끊김. 불완전 launch로 센다
    broken=$((broken + 1))
    [ $broken -ge 2 ] && stop_chain 3 "$item 끊긴 launch가 남아 있고 불완전 launch가 두 번째(기록은 $cell 에 남김)"
    say "$item 끊긴 launch 기록을 ${cell}.try$broken 로 옮기고 이 칸을 다시 돈다"
    mv "$cell" "${cell}.try$broken"
  fi
  while :; do
    run_cell "$scene" "$var" "$cell" "$args"; rc=$?
    [ $rc = 5 ] && stop_chain 5 "$item 메모리 모자람"
    [ $rc = 0 ] && break
    broken=$((broken + 1))
    [ $broken -ge 2 ] && stop_chain 3 "$item 불완전 launch가 두 번째(기록은 $cell 에 남김)"
    say "$item 불완전 launch, 기록을 ${cell}.try$broken 로 옮기고 이 칸을 한 번 더 돌린다"
    mv "$cell" "${cell}.try$broken"
  done
  touch "$cell/done"  # launch가 끝까지 돌았다(판정과 무관)
  judge_cell "$scene" "$var"
done
summarize
say "모두 끝. $(grep -m1 '^전체 판정' "$OUT/summary.md"). 요약 $OUT/summary.md"
