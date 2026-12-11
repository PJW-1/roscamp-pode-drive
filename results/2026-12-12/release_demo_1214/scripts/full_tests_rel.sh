#!/usr/bin/env bash
# R1 빌드 · R2 전체 시험(release/demo-1214 트리 하나). WSL에서 돈다.
# 원본 results/2026-12-11/team_dev_sync/scripts/full_tests.sh. 시험 범위 · 잠금 · 판정 줄 꼴은 그대로이고 바꾼 것은:
#   - 트리는 release 하나(~/gg_build/r1214/release/src, prep는 rel_headless.sh), 단계 둘로 나눔(build, test)
#   - build: 실패 패키지 수(failed_pkgs)를 요약 줄에 더 적고, 성공하면 install/.built_head에 커밋을 적는다(Gazebo 큐가 본다)
#   - INCR(증분 빌드)은 뺐다(늘 깨끗한 빌드)
# 사용: full_tests_rel.sh build <커밋>
#       full_tests_rel.sh test <ROS 도메인(39)> <커밋>
MODE=$1
case $MODE in
  build) SHA=$2 ;;
  test) DOM=$2 SHA=$3 ;;
  *) echo "usage: full_tests_rel.sh build <sha> | test <domain> <sha>"; exit 2 ;;
esac
W=$HOME/gg_build/r1214/release
SRC=$W/src
OUT=$W/out
LOCK_FM=$HOME/.fleet_manager_tests.lock   # fleet_manager 시험(도메인 50~59 · 56 고정). 다른 창과 같은 잠금 파일을 쓴다
LOCK_PIN=$HOME/.s1211_pinned.lock         # service_bridge(94) · fleet_gz_sim(42 · 44 · 97) · tools/test(TEST_DOMAIN). 같은 잠금 파일
[ "$(git -C "$SRC" rev-parse HEAD)" = "$(git -C "$SRC" rev-parse "$SHA^{commit}")" ] || { echo "src is not $SHA"; exit 2; }
mkdir -p "$OUT"
# shellcheck disable=SC1091
source /mnt/c/Users/pjw/ros2camp/wt/w6_env.sh
export PYTHONDONTWRITEBYTECODE=1
cd "$SRC" || exit 3

if [ "$MODE" = build ]; then
  rm -rf "${SRC:?}/build" "${SRC:?}/install" "${SRC:?}/log" "${OUT:?}"/*
  { echo "name release sha $(git -C "$SRC" rev-parse HEAD)"; date -Is; nproc; free -m | head -2; } > "$OUT/env.txt"
  colcon list --names-only > "$OUT/packages.txt" 2>&1
  nice -n 10 colcon build --event-handlers console_direct- > "$OUT/build.log" 2>&1
  brc=$?
  nf=$(grep -oE '[0-9]+ packages? failed' "$OUT/build.log" | tail -1 | cut -d' ' -f1)
  echo "build rc=$brc packages=$(wc -l < "$OUT/packages.txt") failed_pkgs=${nf:-0} $(grep -E '^Summary:' "$OUT/build.log" | tail -1)" > "$OUT/summary.txt"
  date -Is >> "$OUT/env.txt"
  [ "$brc" = 0 ] && [ "${nf:-0}" = 0 ] || { echo "BUILD FAILED"; exit 4; }
  git rev-parse HEAD > "$SRC/install/.built_head"
  exit 0
fi

grep -q '^build rc=0 .*failed_pkgs=0' "$OUT/summary.txt" 2>/dev/null || { echo "no successful build in $OUT/summary.txt"; exit 4; }
[ "$(cat "$SRC/install/.built_head" 2>/dev/null)" = "$(git rev-parse HEAD)" ] || { echo "install was not built from HEAD"; exit 4; }
# shellcheck disable=SC1091
source install/setup.bash
export ROS_DOMAIN_ID=$DOM ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
echo "test domain $DOM $(date -Is)" >> "$OUT/env.txt"
run_py() {  # <이름> <cwd> <대상> [잠금] [잠금 2]
  local label=$1 cwd=$2 tgt=$3 lock=${4:-} lock2=${5:-} rc
  # 폴더가 트리에 없으면 'not in tree'(README 0.7: 동기화 없는 release에는 팀 묶음 넷이 없다. 받을지는 r2_judge.py가 정한다)
  if [ ! -e "$SRC/$cwd/$tgt" ]; then echo "$label not in tree" >> "$OUT/summary.txt"; return; fi
  local cmd=(timeout -k 30 5400 nice -n "${TEST_NICE:-10}" python3 -m pytest -q -p no:cacheprovider -o junit_family=xunit2
             "--junitxml=$OUT/$label.xml" "$tgt")
  if [ -n "$lock2" ]; then (cd "$SRC/$cwd" && flock "$lock" flock "$lock2" "${cmd[@]}") > "$OUT/$label.log" 2>&1
  elif [ -n "$lock" ]; then (cd "$SRC/$cwd" && flock "$lock" "${cmd[@]}") > "$OUT/$label.log" 2>&1
  else (cd "$SRC/$cwd" && "${cmd[@]}") > "$OUT/$label.log" 2>&1; fi
  rc=$?
  echo "$label rc=$rc $(grep -E '(passed|failed|error|no tests ran)' "$OUT/$label.log" | tail -1)" >> "$OUT/summary.txt"
}
# central 시험은 도메인 57 ~ 66을 코드에 고정한다(fleet_manager 50 ~ 59 · 62, service_bridge 57 ~ 59 · 66과 겹침)
run_py central pc/central test "$LOCK_FM" "$LOCK_PIN"
run_py fleet_core pc/fleet_core test
run_py fleet_manager pc/fleet_manager test "$LOCK_FM"
run_py service_bridge pc/service_bridge test "$LOCK_PIN"
run_py pode_avoidance pode/pode_avoidance test
run_py pode_compute_bench pode/pode_compute_bench test
run_py pode_fsm pode/pode_fsm test
run_py pode_nav_config pode/pode_nav_config test
run_py pode_peer_obstacles pode/pode_peer_obstacles test
run_py pode_plan_keep pode/pode_plan_keep test
run_py pode_scan_filter pode/pode_scan_filter test
run_py fake_robots sim/fake_robots test
run_py fleet_gz_sim sim/fleet_gz_sim test "$LOCK_PIN"
run_py tools_test tools test "$LOCK_PIN"
run_py fpcr_bench tools fpcr_bench
run_py bridge_unit tests/service_bridge unit
run_py storyboard_tools design/storyboard_tools tests
run_py design_tools design/tools tests
run_py log_ingest pc/log_ingest test
run_py log_recorder pc/log_recorder test
run_py design_db design/db tests
run_py design_logdb design/logdb tests
run_py tools_ci tools ci
if [ -f tools/real_pode/transport_cleaner/test_robots.sh ]; then
  (cd tools/real_pode/transport_cleaner && timeout 1800 nice -n "${TEST_NICE:-10}" bash test_robots.sh) > "$OUT/test_robots.log" 2>&1
  echo "test_robots rc=$? $(tail -2 "$OUT/test_robots.log" | tr '\n' ' ')" >> "$OUT/summary.txt"
else echo "test_robots not in tree" >> "$OUT/summary.txt"; fi
# C++ gtest(ament_add_gtest)가 있는 CMake 패키지
gt=()
for p in pode_follow_wall pode_timing_shim pode_rl_controller pode_compute_bench; do
  # 폴더가 없으면 'not in tree', 폴더는 있는데 colcon이 모르면 'absent'(r2_judge.py는 둘 다 판정 불가로 센다)
  if grep -qx "$p" "$OUT/packages.txt"; then gt+=("$p")
  elif [ -d "$SRC/pode/$p" ]; then echo "gtest_$p absent" >> "$OUT/summary.txt"
  else echo "gtest_$p not in tree" >> "$OUT/summary.txt"; fi
done
if [ ${#gt[@]} -gt 0 ]; then
  for p in "${gt[@]}"; do rm -rf "build/$p/test_results"; done
  timeout 3600 nice -n "${TEST_NICE:-10}" colcon test --packages-select "${gt[@]}" --event-handlers console_direct- > "$OUT/gtest.log" 2>&1
  echo "gtest_run rc=$?" >> "$OUT/summary.txt"
  colcon test-result --test-result-base build --verbose > "$OUT/gtest_result.txt" 2>&1
  echo "gtest(${gt[*]}) rc=$? $(grep -E '^Summary:' "$OUT/gtest_result.txt" | tail -1)" >> "$OUT/summary.txt"
  mkdir -p "$OUT/gtest_xml"
  for p in "${gt[@]}"; do cp build/"$p"/test_results/"$p"/*.xml "$OUT/gtest_xml/" 2>/dev/null; done
fi
date -Is >> "$OUT/env.txt"
echo done >> "$OUT/summary.txt"
