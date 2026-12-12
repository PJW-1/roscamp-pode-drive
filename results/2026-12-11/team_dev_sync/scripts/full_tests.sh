#!/usr/bin/env bash
# 전체 빌드(G1) + 전체 시험(G2) 한 트리. WSL에서 돈다.
# 사용: full_tests.sh <main|team|merged> <ROS 도메인> <커밋>
#   INCR="<패키지> ..."를 주면 build · install을 지우지 않고 그 패키지만 다시 빌드한다(G2 다시 판, 두 칸이 찬 동안의
#   작은 빌드 규칙: --packages-select, --parallel-workers 1, nice -n 19). 바뀐 패키지 목록은 부르는 쪽(g2b.sh)이 정한다.
#   사본 ~/gg_build/s1211/<이름>/src(prep_tree.sh가 만든 git 사본, LF)에서 깨끗이 빌드하고
#   (install이 src 안에 생겨 run_scenarios.sh가 그대로 돈다)
#   시험 묶음마다 pytest junit xml을 out/에 남긴다. 도메인을 코드에 고정한 묶음은 잠금 하나로 트리 사이에서 한 번에 하나만 돈다.
NAME=$1 DOM=$2 SHA=$3
case $NAME in main|team|merged) ;; *) echo "bad name $NAME"; exit 2 ;; esac
W=$HOME/gg_build/s1211/$NAME
SRC=$W/src
OUT=$W/out
LOCK_FM=$HOME/.fleet_manager_tests.lock   # fleet_manager 시험(도메인 50~59 · 56 고정)
LOCK_PIN=$HOME/.s1211_pinned.lock         # service_bridge(94) · fleet_gz_sim(42 · 44 · 97) · tools/test(TEST_DOMAIN)
[ "$(git -C "$SRC" rev-parse HEAD)" = "$(git -C "$SRC" rev-parse "$SHA^{commit}")" ] || { echo "src is not $SHA"; exit 2; }
mkdir -p "$OUT"
if [ -z "${INCR:-}" ]; then rm -rf "${SRC:?}/build" "${SRC:?}/install" "${SRC:?}/log"; fi
rm -rf "${OUT:?}"/*
# shellcheck disable=SC1091
source /mnt/c/Users/pjw/ros2camp/wt/w6_env.sh
export ROS_DOMAIN_ID=$DOM ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST PYTHONDONTWRITEBYTECODE=1
{ echo "name $NAME sha $(git -C "$SRC" rev-parse HEAD) domain $DOM incr ${INCR:-none}"; date -Is; nproc; free -m | head -2; } > "$OUT/env.txt"
cd "$SRC" || exit 3
colcon list --names-only > "$OUT/packages.txt" 2>&1
if [ -n "${INCR:-}" ]; then
  # shellcheck disable=SC2086
  nice -n 19 colcon build --packages-select $INCR --parallel-workers 1 --event-handlers console_direct- > "$OUT/build.log" 2>&1
else
  nice -n 10 colcon build --event-handlers console_direct- > "$OUT/build.log" 2>&1
fi
brc=$?
echo "build rc=$brc packages=$(wc -l < "$OUT/packages.txt") $(grep -E '^Summary:' "$OUT/build.log" | tail -1)" > "$OUT/summary.txt"
[ "$brc" = 0 ] || { echo "BUILD FAILED"; date -Is >> "$OUT/env.txt"; exit 4; }
# shellcheck disable=SC1091
source install/setup.bash
run_py() {  # <이름> <cwd> <대상> [잠금] [잠금 2]
  local label=$1 cwd=$2 tgt=$3 lock=${4:-} lock2=${5:-} rc
  if [ ! -e "$SRC/$cwd/$tgt" ]; then echo "$label absent" >> "$OUT/summary.txt"; return; fi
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
# 12-11: 팀 dev가 더한 묶음(#57 · #59 · #51)
run_py log_ingest pc/log_ingest test
run_py log_recorder pc/log_recorder test
run_py design_db design/db tests
run_py design_logdb design/logdb tests
run_py tools_ci tools ci
if [ -f tools/real_pode/transport_cleaner/test_robots.sh ]; then
  (cd tools/real_pode/transport_cleaner && timeout 1800 nice -n "${TEST_NICE:-10}" bash test_robots.sh) > "$OUT/test_robots.log" 2>&1
  echo "test_robots rc=$? $(tail -2 "$OUT/test_robots.log" | tr '\n' ' ')" >> "$OUT/summary.txt"
else echo "test_robots absent" >> "$OUT/summary.txt"; fi
# C++ gtest(ament_add_gtest)가 있는 CMake 패키지
gt=()
for p in pode_follow_wall pode_timing_shim pode_rl_controller pode_compute_bench; do
  grep -qx "$p" "$OUT/packages.txt" && gt+=("$p")
done
if [ ${#gt[@]} -gt 0 ]; then
  # INCR이면 build를 지우지 않았으므로 앞 판의 시험 결과 XML을 지우고 돈다(새로 돌지 않은 시험이 옛 통과로 읽히지 않게)
  for p in "${gt[@]}"; do rm -rf "build/$p/test_results"; done
  timeout 3600 nice -n "${TEST_NICE:-10}" colcon test --packages-select "${gt[@]}" --event-handlers console_direct- > "$OUT/gtest.log" 2>&1
  # compare.py가 읽는 '묶음 rc=' 꼴: 0이 아니면(시간 초과 · 중단) 이 묶음 전체를 실패 한 번으로 센다
  echo "gtest_run rc=$?" >> "$OUT/summary.txt"
  colcon test-result --test-result-base build --verbose > "$OUT/gtest_result.txt" 2>&1
  echo "gtest(${gt[*]}) rc=$? $(grep -E '^Summary:' "$OUT/gtest_result.txt" | tail -1)" >> "$OUT/summary.txt"
  mkdir -p "$OUT/gtest_xml"
  for p in "${gt[@]}"; do cp build/"$p"/test_results/"$p"/*.xml "$OUT/gtest_xml/" 2>/dev/null; done
fi
date -Is >> "$OUT/env.txt"
echo done >> "$OUT/summary.txt"
