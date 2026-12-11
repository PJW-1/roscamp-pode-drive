#!/usr/bin/env bash
# 옆면 카트 장면(E-3 -> Q2, 카트를 남쪽 진열대(서) 아래 면에 붙임) RPP + NavFn 한 칸, N판(기본 3). nav_bench 한 launch.
# 원본 origin/feat/lattice-hall-2026-12-09 results/2026-12-10/lattice_gz4/run_gz.sh(판 기준 criteria_gz4.md). 바꾼 것:
#   - 칸을 e3q2_cart_side:navfn 하나로, 판 수 BENCH_REPEATS=N(장면 파일 repeats 5 대신), 판정은 gz_summary.py --repeats N
#   - 잠금: LOCK_A · LOCK_B를 잡지 않는다(무거운 작업 잠금은 바깥에서 쥐고 HEAVY_LOCK_HELD=1, 여기서는 확인만)
#   - 환경: w6_env.sh + BUILD_DIR/local_setup.bash(원본 /opt/ros + pinky_deps_ws + GZ_INSTALL/setup.bash + 학원 simenv.sh),
#     도메인 79(원본 75), GALLIUM_DRIVER=d3d12, LOCALHOST. nav_bench는 이 폴더 사본(run_bench.sh는 main 그대로,
#     bench_node.py는 lattice 브랜치 판: 카트를 판 사이에도 두는 static_always가 그 판에만 있다)
#   - 설치 확인(check_install): 꾸러미 fleet_gz_sim · pode_nav_config · pode_plan_keep이 BUILD_DIR에서 오는지, 그리고 SRC_ROOT
#     (빌드한 코드 트리, 기본 /mnt/c/Users/pjw/ros2camp/wt/ngc-1211)의 launch · 파라미터 파일과 설치본이 같은지.
#     GZ_CHECK_INSTALL=0이면 건너뛴다. 원본이 비교하던 Lattice 전용 파일(diff_r005_res0025.json)은 뺐고 nav2_params.yaml을 더했다
#   - 판 전 첫 계획 확인(plan_check/plan_check.sh): NavFn 하나, 지도는 arena_v7_a1(1 cm)에 카트 칸을 1 cm 단위로 칠함,
#     도메인 PLAN_DOMAIN(기본 149). 카트 옆을 지나지 않거나 결과가 없으면 Gazebo 판을 돌리지 않는다(끝 코드 7). 판단은 원본 그대로
#   - plan_keep_log_level:=info(길 유지 기록만)는 설치본 one_pode.launch.py가 그 인자를 선언할 때만 넘긴다
#   - 판 앞 precheck(도메인 비었나) · gz_guard_pre, 판 뒤 gz_guard_post를 더했다
# 그대로인 것: 메모리(launch 전 6000 MB까지 10분 기다림, 판 중 1500 MB 밑이면 멈춤), 불완전 launch(Nav2가 안 뜸 · 판 기록
#   N개 못 채움 · bench 실패)는 기록을 .try1로 옮기고 한 번 더, 두 번째면 멈춤, 같은 실패 두 판이면 멈춤 기록, 판정 규칙.
# 사용(WSL, 무거운 작업 잠금 안): HEAVY_LOCK_HELD=1 BUILD_DIR=... [R=...] [SRC_ROOT=...] bash run_cart.sh [N=3]
# 끝 코드: 0 칸이 끝까지 돌고 판정함, 3 불완전 launch 두 번, 4 같은 실패 두 판, 5 메모리, 7 판 전 첫 계획 확인 미통과(판 안 돎),
#         1 설정 · 설치 확인 · precheck · 가드 멈춤
HERE=$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)
# shellcheck disable=SC1091
. "$HERE/../common.sh"
N=${1:-3}
DOMAIN=79
OUT=$R/cart
LOG=$OUT/runs.txt
SCENE=e3q2_cart_side; VAR=navfn
CELL=$OUT/${SCENE}__$VAR
RUN_BENCH=$HERE/nav_bench/run_bench.sh
SRC_ROOT=${SRC_ROOT:-/mnt/c/Users/pjw/ros2camp/wt/ngc-1211}
MIN_START_MB=6000
MIN_RUN_MB=1500
heavy_check || exit 1
need_build || exit 1
mkdir -p "$OUT"
guard_on
trap 'gz_guard_post > /dev/null 2>&1' EXIT
trap 'exit 130' INT TERM HUP
ros_env "$DOMAIN" "ngc_cart_$$" || exit 1

check_install() {  # 설치가 시험할 코드 트리의 것인지
  local pkg f inst
  for pkg in fleet_gz_sim pode_nav_config pode_plan_keep; do
    [ "$(ros2 pkg prefix "$pkg" 2>/dev/null)" = "$BUILD_DIR/$pkg" ] || { say "$pkg does not come from $BUILD_DIR"; return 1; }
  done
  [ -d "$SRC_ROOT" ] || { say "no SRC_ROOT $SRC_ROOT (give SRC_ROOT or GZ_CHECK_INSTALL=0)"; return 1; }
  for f in sim/fleet_gz_sim/launch/one_pode.launch.py:fleet_gz_sim sim/fleet_gz_sim/fleet_gz_sim/launch_parts.py:fleet_gz_sim \
           pode/pode_nav_config/launch/nav2.launch.py:pode_nav_config \
           pode/pode_nav_config/launch/pode_nav_params.py:pode_nav_config \
           pode/pode_nav_config/params/nav2_params.yaml:pode_nav_config; do
    if [ "$(basename "${f%%:*}")" = launch_parts.py ]; then
      # 파이썬 꾸러미는 --symlink-install에서 install 밖(build 쪽)에 있다: 실제로 불러오는 파일과 비교한다
      inst=$(python3 -c 'import fleet_gz_sim.launch_parts as m; print(m.__file__)' 2>/dev/null)
    else
      inst=$(find -L "$BUILD_DIR/${f#*:}" -name "$(basename "${f%%:*}")" -print -quit)
    fi
    [ -n "$inst" ] || { say "installed $(basename "${f%%:*}") not found under $BUILD_DIR"; return 1; }
    cmp -s "$SRC_ROOT/${f%%:*}" "$inst" || { say "installed $(basename "${f%%:*}") differs from $SRC_ROOT (rebuild)"; return 1; }
  done
  say "install check ok: $BUILD_DIR matches $SRC_ROOT"
}
avail_mb() { awk '/MemAvailable/ {print int($2/1024)}' /proc/meminfo; }

if [ "${GZ_CHECK_INSTALL:-1}" != 0 ]; then check_install || exit 1; else say "install check skipped (GZ_CHECK_INSTALL=0)"; fi
args=""
if grep -q '"plan_keep_log_level"' "$BUILD_DIR/fleet_gz_sim/share/fleet_gz_sim/launch/one_pode.launch.py" 2>/dev/null; then
  args="plan_keep_log_level:=info"
fi
say "start cart N=$N build=$BUILD_DIR domain=$DOMAIN chain=$GZ_CHAIN launch args: ${args:-none (plan_keep_log_level not declared)}"

# launch 하나: 0 = 판 N개 기록, 1 = 불완전, 5 = 메모리, 6 = precheck · 가드
run_cell() {
  local bench rc n memstop=0 tries=0
  while [ "$(avail_mb)" -lt "$MIN_START_MB" ]; do
    tries=$((tries + 1))
    [ $tries -gt 10 ] && { say "free memory $(avail_mb) MB < $MIN_START_MB"; return 5; }
    sleep 60
  done
  mkdir -p "$CELL"
  precheck "$DOMAIN" > "$CELL/precheck.txt" 2>&1 || { say "precheck failed: $(tail -n 1 "$CELL/precheck.txt")"; return 6; }
  gz_guard_pre || { say "guard pre failed"; return 6; }
  say "$SCENE:$VAR launch (free $(avail_mb) MB, load $(cut -d' ' -f1-3 /proc/loadavg))"
  BENCH_LOCK="" BENCH_DOMAIN=$DOMAIN BENCH_CONFIG="$HERE/scenes/$SCENE.yaml" BENCH_LAUNCH_ARGS="$args" BENCH_REPEATS=$N \
    timeout -s INT -k 60 3000 bash "$RUN_BENCH" "$CELL" "$SCENE" > "$CELL/run_bench.out" 2>&1 &
  bench=$!
  while kill -0 $bench 2>/dev/null; do
    if [ $memstop = 0 ] && [ "$(avail_mb)" -lt "$MIN_RUN_MB" ]; then
      say "$SCENE:$VAR free memory $(avail_mb) MB < $MIN_RUN_MB during the run, stopping the launch"
      memstop=1; kill -INT $bench 2>/dev/null
    fi
    sleep 2
  done
  wait $bench; rc=$?
  gz_guard_post >> "$LOG" 2>&1
  n=$(ls "$CELL"/legs/*.json 2>/dev/null | wc -l)
  say "$SCENE:$VAR end rc $rc, $n run records ($(tail -1 "$CELL/run_bench.out" 2>/dev/null))"
  [ -e "$GZ_GUARD_DIR/STOP" ] && return 6
  [ $memstop = 1 ] && return 5
  [ $rc = 0 ] && [ "$n" -ge "$N" ] && return 0
  return 1
}

if [ -f "$CELL/done" ]; then
  say "$SCENE:$VAR done before, skip the launch"
else
  # 판 전 첫 계획 확인(헤드리스). 실패하거나 결과가 없으면 이 장면의 Gazebo 판은 돌리지 않는다
  rm -rf "$OUT/plan_check"
  plan=$(bash "$HERE/plan_check/plan_check.sh" "$OUT/plan_check" 2>&1); prc=$?
  echo "$plan" > "$OUT/plan_check.txt"
  if [ $prc != 0 ]; then
    say "plan check failed (rc=$prc), no Gazebo run: $(echo "$plan" | tail -n 2 | tr '\n' ' ')"
    echo "{\"scene\": \"cart\", \"summary\": true, \"verdict\": \"not run (plan check rc=$prc)\", \"runs\": 0, \"valid_runs\": 0, \"launch_done\": false, \"repeats\": $N}" > "$OUT/judge.jsonl"
    exit 7
  fi
  say "plan check: $(echo "$plan" | tail -n 1)"
  broken=$(find "$OUT" -maxdepth 1 -name "${SCENE}__$VAR.try*" -type d | wc -l)
  if [ -d "$CELL" ]; then  # done 없이 남은 칸 = 앞 사슬이 launch 도중 끊김. 불완전 launch로 센다
    broken=$((broken + 1))
    [ $broken -ge 2 ] && { say "unfinished launch left and this is the second incomplete launch: stop"; exit 3; }
    mv "$CELL" "$CELL.try$broken"
  fi
  while :; do
    run_cell; rc=$?
    [ $rc = 5 ] && { say "memory short: stop"; exit 5; }
    [ $rc = 6 ] && exit 1
    [ $rc = 0 ] && break
    broken=$((broken + 1))
    [ $broken -ge 2 ] && { say "second incomplete launch (records left in $CELL): stop"; exit 3; }
    say "incomplete launch, records moved to $CELL.try$broken, running the cell once more"
    mv "$CELL" "$CELL.try$broken"
  done
  touch "$CELL/done"
fi
status=0
rep=$(python3 "$HERE/gz_summary.py" "$OUT" --repeats "$N" --repeated "$SCENE" "$VAR") || { say "same failure twice: $rep"; status=4; }
python3 "$HERE/gz_summary.py" "$OUT" --repeats "$N" --no-plot --json "$OUT/judge.jsonl" > "$OUT/summary.md" 2>&1
say "judged -> $OUT/summary.md ($(grep '^판정' "$OUT/summary.md"))"
exit $status
