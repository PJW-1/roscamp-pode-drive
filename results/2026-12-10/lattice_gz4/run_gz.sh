#!/usr/bin/env bash
# Lattice 4차 Gazebo: 판정 장면 넷 x 설정 둘(RPP + NavFn, RPP + Lattice 반지름 0.05 m · 해석적 확장 끔 · pad 0.01),
# 장면마다 5판. 참고 칸 하나(3차 통로 카트 장면, NavFn, local costmap 기록, 판정 안 함)는 PART=ref로 따로 돌린다.
# 3차 사슬(../lattice_gz3/run_gz.sh)과 같은 틀이다. 두 설정 모두 길 유지 노드 로그를 info로 둔다(기록만).
# launch마다 두 잠금(무거운 작업 · Gazebo)을 잡았다 놓는다. 판 기준은 criteria_gz4.md.
#   run_gz.sh OUT_DIR             판정 칸 8개(사용자 순서 me_q2 -> e3q2_cart_side -> oo_oi -> oi_me)
#   PART=ref run_gz.sh OUT_DIR    참고 칸 하나(판정을 보고한 뒤 잠금 차례가 다시 올 때, 사용자 12-10 17:3x)
#                                 판정 칸 STOPPED · 판 전 확인과 무관하게 돌고, 멈추면 STOPPED_ref에 남긴다
# 환경 변수:
#   WAIT_PIDS   이 프로세스들이 모두 끝난 뒤 시작한다(앞 차례 사슬, 비면 바로)
#   GZ_INSTALL  이 브랜치 설치(기본 ~/gg_build/lattice-1209/install)
#   LOCK_A · LOCK_B · RUN_BENCH · MIN_START_MB · GZ_CHECK_INSTALL=0  시험용(기본은 실제 잠금, nav_bench run_bench.sh,
#               6000 MB, 설치 확인 켬)
# 설치 확인: launch 전에 fleet_gz_sim · pode_nav_config가 GZ_INSTALL에서 오고, 설치된 launch 파일이 작업 트리와 같은지 본다(2).
# 판 전 확인: OUT_DIR/plan_check(plan_check.sh 결과)에서 두 첫 계획이 모두 카트 옆을 지나야 시작한다(아니면 7).
# OUT_DIR/HOLD 파일이 있으면 다음 launch를 시작하지 않고 기다린다(다른 세션 판에 양보).
# 칸이 끝나면 OUT_DIR/<장면>__<설정>/done을 남기고, 다시 돌리면 done인 칸은 건너뛴다.
# 멈춤: 판정 칸 하나에 같은 실패가 두 번(4, 참고 칸은 세지 않음), 불완전 launch(Nav2가 안 뜸 · 판 기록 5개 못 채움)가 사슬 전체에서 두 번(3),
#       메모리 모자람(5). 첫 불완전 launch는 기록을 <칸>.try1로 옮기고 그 칸을 한 번 더 돈다.
#       멈추면 OUT_DIR/STOPPED에 까닭을 남기고, 그 폴더로 다시 돌리면 거절한다(6). 불완전 launch 수는 <칸>.try* 수로 이어 센다.
#       done 없이 남은 칸(앞 사슬이 launch 도중 끊김)도 불완전 launch로 센다.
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
LAT=lattice_r005_noae_pad001
ORDER="me_q2:$LAT me_q2:navfn e3q2_cart_side:navfn e3q2_cart_side:$LAT oo_oi:$LAT oo_oi:navfn oi_me:navfn oi_me:$LAT"
REF="e3q2_cart_aisle:navfn"   # 참고 칸(판정 안 함)
PART=${PART:-judged}
case $PART in judged) CELLS=$ORDER ;; ref) CELLS=$REF ;; *) echo "PART는 judged 또는 ref" >&2; exit 2 ;; esac

say() { echo "$(date '+%F %T') $*" | tee -a "$LOG"; }
launch_args() {
  case $1 in
    navfn) echo "plan_keep_log_level:=info" ;;
    lattice_r005_noae_pad001) echo "global_planner:=lattice global_footprint:=poly global_footprint_padding:=0.01 lattice_analytic_expansion:=false lattice_primitives:=r005 plan_keep_log_level:=info" ;;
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

STOP_FILE=$OUT/STOPPED
[ "$PART" = ref ] && STOP_FILE=$OUT/STOPPED_ref   # 참고 칸이 멈춰도 판정 칸의 멈춤 까닭을 덮지 않는다
stop_chain() {  # 끝 코드, 까닭
  echo "$2" > "$STOP_FILE"
  say "$2, 사슬 멈춤"
  exit "$1"
}
if [ -e "$STOP_FILE" ]; then
  say "앞 사슬이 멈춘 폴더다($(cat "$STOP_FILE")). 새 폴더로 돌린다"; exit 6
fi
INSTALL=${GZ_INSTALL:-$HOME/gg_build/lattice-1209/install}
set +u
source /opt/ros/jazzy/setup.bash || { say "ROS source 실패"; exit 2; }
source "$HOME/pinky_deps_ws/install/setup.bash" || { say "pinky_deps_ws source 실패"; exit 2; }
source "$INSTALL/setup.bash" || { say "$INSTALL source 실패"; exit 2; }
source "$HOME/ros2camp/academy_1207_pm/simenv.sh" "$DOMAIN" > /dev/null || { say "simenv source 실패"; exit 2; }
set -u
check_install() {  # 설치가 이 작업 트리 코드인지
  local pkg f inst
  for pkg in fleet_gz_sim pode_nav_config pode_plan_keep; do
    [ "$(ros2 pkg prefix "$pkg" 2>/dev/null)" = "$INSTALL/$pkg" ] || { say "$pkg가 $INSTALL에서 오지 않는다"; return 1; }
  done
  for f in sim/fleet_gz_sim/launch/one_pode.launch.py:fleet_gz_sim sim/fleet_gz_sim/fleet_gz_sim/launch_parts.py:fleet_gz_sim \
           pode/pode_nav_config/launch/nav2.launch.py:pode_nav_config \
           pode/pode_nav_config/launch/pode_nav_params.py:pode_nav_config \
           pode/pode_nav_config/params/lattice/diff_r005_res0025.json:pode_nav_config; do
    inst=$(find "$INSTALL/${f#*:}" -name "$(basename "${f%%:*}")" -print -quit)
    cmp -s "$ROOT/${f%%:*}" "$inst" || { say "설치된 $(basename "${f%%:*}")가 작업 트리와 다르다(다시 빌드)"; return 1; }
  done
}
for p in ${WAIT_PIDS:-}; do
  [ -d "/proc/$p" ] && say "앞 차례 $p 끝을 기다림"
  while [ -d "/proc/$p" ]; do sleep 30; done
done
if [ "${GZ_CHECK_INSTALL:-1}" != 0 ]; then check_install || exit 2; fi
if [ "$PART" = judged ]; then
  if ! plan=$(python3 "$HERE/plan_check.py" judge "$OUT/plan_check" 2>&1); then
    say "판 전 확인 미통과, launch 안 함: $(echo "$plan" | tr '\n' ' ')"
    exit 7
  fi
  say "판 전 확인: $(echo "$plan" | tr '\n' ' ')"
fi
say "시작($PART) $(git -C "$ROOT" rev-parse --short HEAD) 도메인 $DOMAIN 설치 $INSTALL"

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

check_repeated() {  # 판정 칸에 같은 실패가 두 번이면 멈춘다(참고 칸은 세지 않음)
  local rep
  case " $REF " in *" $1 "*) return 0 ;; esac
  rep=$(python3 "$HERE/gz_summary.py" "$OUT" --repeated "$2" "$3") || stop_chain 4 "$1 같은 실패 두 번: $rep"
}

# 불완전 launch는 이 PART의 칸 것만 센다(참고 칸과 판정 칸이 서로의 멈춤에 끼지 않게)
broken=0
for item in $CELLS; do
  broken=$((broken + $(find "$OUT" -maxdepth 1 -name "${item%%:*}__${item#*:}.try*" -type d | wc -l)))
done
for item in $CELLS; do
  scene=${item%%:*}; var=${item#*:}
  cell=$OUT/${scene}__$var
  # 이미 끝난 칸도 같은 실패를 다시 본다(done을 남긴 뒤 검사 전에 끊겼을 수 있다)
  [ -f "$cell/done" ] && { say "$item 이미 끝남, 건너뜀"; check_repeated "$item" "$scene" "$var"; continue; }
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
  check_repeated "$item" "$scene" "$var"
done
SUMMARY=$OUT/summary.md
[ "$PART" = ref ] && SUMMARY=$OUT/summary_ref.md   # 참고 칸은 판정 요약을 덮지 않는다
python3 "$HERE/gz_summary.py" "$OUT" > "$SUMMARY" 2>&1
say "모두 끝. 요약 $SUMMARY"
