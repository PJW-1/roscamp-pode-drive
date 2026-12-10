#!/usr/bin/env bash
# MPPI A3f + 라티스 Gazebo: 4차 판정 장면 넷을 me_q2 -> e3q2_cart_side -> oo_oi -> oi_me 순서로, 장면마다 5판.
# controller는 MPPI A3f(102fa341의 mppi_v2_V4s_ef.yaml 블록 FollowPathMPPI_G_settle_A3_e_f 그대로),
# 계획기는 라티스 4차 B(r005, 해석적 확장 끔, 다각형 몸, pad 0.01). 판 기준은 criteria_mppi_lattice.md.
# 틀은 4차 사슬(../lattice_gz4/run_gz.sh)과 같고, 멈추는 규칙만 다르다:
#   장면 칸이 끝날 때마다 판정해서 통과가 아니면(실패 · 판정 불가) 거기서 멈춘다(4). 뒤 장면은 돌지 않는다.
#   run_gz.sh OUT_DIR
# 환경 변수:
#   GZ_INSTALL  이 브랜치 설치(기본 ~/gg_build/lattice-mppi-1210/install)
#   LOCK_A · LOCK_B · RUN_BENCH · MIN_START_MB · GZ_CHECK_INSTALL=0 · PLAN_CHECK_DIR  시험용(기본은 실제 잠금,
#               nav_bench run_bench.sh, 6000 MB, 설치 확인 켬, OUT_DIR/plan_check)
# 설치 확인: fleet_gz_sim · pode_nav_config · pode_plan_keep · pode_timing_shim · pode_delay_comp가 GZ_INSTALL에서 오고,
#   설치된 launch 파일이 작업 트리와 같고, A3f 덮어쓰기 파일이 102fa341과 같은지 본다(2).
# 판 전 확인: PLAN_CHECK_DIR(plan_check.sh 결과)에서 me_q2 S자 · e3q2_cart_side 카트 남쪽 통과여야 시작한다(아니면 7).
# OUT_DIR/HOLD 파일이 있으면 다음 launch를 시작하지 않고 기다린다.
# 칸이 끝나면 OUT_DIR/<장면>__mppi_a3f_lattice/done을 남기고, 다시 돌리면 done인 칸은 건너뛴다(판정은 다시 본다).
# 멈춤: 장면 미달(4), 불완전 launch(Nav2가 안 뜸 · 판 기록 5개 못 채움)가 사슬 전체에서 두 번(3), 메모리 모자람(5).
#       첫 불완전 launch는 기록을 <칸>.try1로 옮기고 그 칸을 한 번 더 돈다. done 없이 남은 칸도 불완전 launch로 센다.
#       멈추면 OUT_DIR/STOPPED에 까닭을 남기고, 그 폴더로 다시 돌리면 거절한다(6).
set -u
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
ROOT=$(cd "$HERE/../../.." && pwd)
OUT=$(readlink -f "${1:?OUT_DIR}")
mkdir -p "$OUT"
LOG=$OUT/runs.txt
LOCK_A=${LOCK_A:-$HOME/ros2camp/.heavy_run.lock}
LOCK_B=${LOCK_B:-$HOME/ros2camp/academy_1207_pm/gz.lock}
RUN_BENCH=${RUN_BENCH:-$ROOT/tools/nav_bench/run_bench.sh}   # 시험에서만 바꾼다
PLAN_CHECK_DIR=${PLAN_CHECK_DIR:-$OUT/plan_check}
DOMAIN=75
MIN_START_MB=${MIN_START_MB:-6000}   # launch 전 여유 메모리
MIN_RUN_MB=1500     # 판 중 이보다 모자라면 그 launch를 멈춘다
VAR=mppi_a3f_lattice
SCENES="me_q2 e3q2_cart_side oo_oi oi_me"   # 사용자 순서
A3F_BASE=102fa341   # A3f 블록을 가져온 MPPI 커밋
OVERRIDES=sim/fleet_gz_sim/nav_overrides/mppi_v2_V4s_ef.yaml
# 계획기 = 라티스 4차 B. 시뮬 응답 · odom · 각가속도 = MPPI v2 사슬(v2_chain.sh · tune_cell.sh)이 A3f를 판정한 설정
LAUNCH_ARGS="global_planner:=lattice global_footprint:=poly global_footprint_padding:=0.01 lattice_analytic_expansion:=false lattice_primitives:=r005 plan_keep_log_level:=info mppi_auto:=false cmd_response:=v_delay=0.03,v_tau=0.065,w_delay=0.03,w_tau=0.072 sim_angular_accel:=20 sim_odom_hz:=30"

say() { echo "$(date '+%F %T') $*" | tee -a "$LOG"; }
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
stop_chain() {  # 끝 코드, 까닭
  echo "$2" > "$STOP_FILE"
  say "$2, 사슬 멈춤"
  python3 "$HERE/mppi_summary.py" "$OUT" > "$OUT/summary.md" 2>&1
  exit "$1"
}
if [ -e "$STOP_FILE" ]; then
  say "앞 사슬이 멈춘 폴더다($(cat "$STOP_FILE")). 새 폴더로 돌린다"; exit 6
fi
INSTALL=${GZ_INSTALL:-$HOME/gg_build/lattice-mppi-1210/install}
set +u
source /opt/ros/jazzy/setup.bash || { say "ROS source 실패"; exit 2; }
source "$HOME/pinky_deps_ws/install/setup.bash" || { say "pinky_deps_ws source 실패"; exit 2; }
source "$INSTALL/setup.bash" || { say "$INSTALL source 실패"; exit 2; }
source "$HOME/ros2camp/academy_1207_pm/simenv.sh" "$DOMAIN" > /dev/null || { say "simenv source 실패"; exit 2; }
set -u
check_install() {  # 설치가 이 작업 트리 코드인지, A3f 블록이 102fa341 그대로인지
  local pkg f inst
  for pkg in fleet_gz_sim pode_nav_config pode_plan_keep pode_timing_shim pode_delay_comp; do
    [ "$(ros2 pkg prefix "$pkg" 2>/dev/null)" = "$INSTALL/$pkg" ] || { say "$pkg가 $INSTALL에서 오지 않는다"; return 1; }
  done
  for f in sim/fleet_gz_sim/launch/one_pode.launch.py:fleet_gz_sim sim/fleet_gz_sim/fleet_gz_sim/launch_parts.py:fleet_gz_sim \
           pode/pode_nav_config/launch/nav2.launch.py:pode_nav_config \
           pode/pode_nav_config/launch/pode_nav_params.py:pode_nav_config \
           pode/pode_nav_config/params/lattice/diff_r005_res0025.json:pode_nav_config; do
    inst=$(find "$INSTALL/${f#*:}" -name "$(basename "${f%%:*}")" -print -quit)
    cmp -s "$ROOT/${f%%:*}" "$inst" || { say "설치된 $(basename "${f%%:*}")가 작업 트리와 다르다(다시 빌드)"; return 1; }
  done
  git -C "$ROOT" show "$A3F_BASE:$OVERRIDES" | cmp -s - "$ROOT/$OVERRIDES" \
    || { say "$OVERRIDES가 $A3F_BASE와 다르다"; return 1; }
}
if [ "${GZ_CHECK_INSTALL:-1}" != 0 ]; then check_install || exit 2; fi
if ! plan=$(python3 "$HERE/plan_check.py" judge "$PLAN_CHECK_DIR" 2>&1); then
  say "판 전 확인 미통과, launch 안 함: $(echo "$plan" | tr '\n' ' ')"
  exit 7
fi
say "판 전 확인: $(echo "$plan" | tr '\n' ' ')"
say "시작 $(git -C "$ROOT" rev-parse --short HEAD) 도메인 $DOMAIN 설치 $INSTALL"

# launch 하나: 끝 코드 0 = 판 5개 기록, 1 = 불완전(Nav2가 안 뜸 · 판 기록 모자람 · bench 실패), 5 = 메모리
run_cell() {
  local scene=$1 cell=$2 tries=0 bench rc n memstop=0
  take_locks
  while [ "$(avail_mb)" -lt "$MIN_START_MB" ]; do
    tries=$((tries + 1))
    [ $tries -gt 10 ] && { say "$scene 여유 메모리 $(avail_mb) MB < $MIN_START_MB"; release; return 5; }
    sleep 60
  done
  mkdir -p "$cell"
  say "$scene launch 시작 (여유 $(avail_mb) MB, 부하 $(cut -d' ' -f1-3 /proc/loadavg)) 인자: $LAUNCH_ARGS 덮어쓰기: $OVERRIDES"
  # 바깥 환경의 BENCH_ 값이 판 조건을 바꾸지 않게 고정한다(라이다 잡음 0.003 = 4차와 같음, 판 수 · controller는 장면 파일)
  env -u BENCH_REPEATS -u BENCH_CONTROLLERS -u BENCH_BAG_REGEX -u BENCH_LOCK_GAP_S \
    BENCH_LIDAR_NOISE=0.003 BENCH_LOCK="" BENCH_DOMAIN=$DOMAIN BENCH_CONFIG="$HERE/scenes/$scene.yaml" \
    BENCH_LAUNCH_ARGS="$LAUNCH_ARGS" BENCH_OVERRIDES="$ROOT/$OVERRIDES" \
    timeout -s INT -k 60 3000 bash "$RUN_BENCH" "$cell" "$scene" > "$cell/run_bench.out" 2>&1 &
  bench=$!
  while kill -0 $bench 2>/dev/null; do
    if [ $memstop = 0 ] && [ "$(avail_mb)" -lt "$MIN_RUN_MB" ]; then
      say "$scene 판 중 여유 메모리 $(avail_mb) MB < $MIN_RUN_MB, launch를 멈춤"
      memstop=1; kill -INT $bench 2>/dev/null
    fi
    sleep 2
  done
  wait $bench; rc=$?
  release
  n=$(ls "$cell"/legs/*.json 2>/dev/null | wc -l)
  say "$scene 끝 rc $rc, 판 기록 $n개 ($(tail -1 "$cell/run_bench.out" 2>/dev/null))"
  [ $memstop = 1 ] && return 5
  [ $rc = 0 ] && [ "$n" -ge 5 ] && return 0
  return 1
}

judge_cell() {  # 장면이 통과가 아니면 멈춘다(사용자 멈추는 규칙)
  local v rc
  v=$(python3 "$HERE/mppi_summary.py" "$OUT" --cell "$1" 2>&1); rc=$?
  say "판정 $v"
  [ $rc = 0 ] && return 0
  if [ $rc = 1 ]; then
    stop_chain 4 "$1 실패: 라티스를 닫는다(시연은 NavFn). 뒤 장면은 돌지 않음"
  fi
  stop_chain 4 "$1 통과 아님(끝 코드 $rc): 뒤 장면은 돌지 않음"
}

broken=$(find "$OUT" -maxdepth 1 -name "*__$VAR.try*" -type d | wc -l)
for scene in $SCENES; do
  cell=$OUT/${scene}__$VAR
  [ -f "$cell/done" ] && { say "$scene 이미 끝남, 건너뜀"; judge_cell "$scene"; continue; }
  if [ -d "$cell" ]; then  # done 없이 남은 칸 = 앞 사슬이 launch 도중 끊김. 불완전 launch로 센다
    broken=$((broken + 1))
    [ $broken -ge 2 ] && stop_chain 3 "$scene 끊긴 launch가 남아 있고 불완전 launch가 두 번째(기록은 $cell 에 남김)"
    say "$scene 끊긴 launch 기록을 ${cell}.try$broken 로 옮기고 이 칸을 다시 돈다"
    mv "$cell" "${cell}.try$broken"
  fi
  while :; do
    run_cell "$scene" "$cell"; rc=$?
    [ $rc = 5 ] && stop_chain 5 "$scene 메모리 모자람"
    [ $rc = 0 ] && break
    broken=$((broken + 1))
    [ $broken -ge 2 ] && stop_chain 3 "$scene 불완전 launch가 두 번째(기록은 $cell 에 남김)"
    say "$scene 불완전 launch, 기록을 ${cell}.try$broken 로 옮기고 이 칸을 한 번 더 돌린다"
    mv "$cell" "${cell}.try$broken"
  done
  touch "$cell/done"  # launch가 끝까지 돌았다(판정과 무관)
  judge_cell "$scene"
done
python3 "$HERE/mppi_summary.py" "$OUT" > "$OUT/summary.md" 2>&1
say "모두 끝. 네 장면 통과. 요약 $OUT/summary.md"
