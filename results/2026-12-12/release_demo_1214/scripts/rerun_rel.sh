#!/usr/bin/env bash
# R2 다시 돌기: 알려진 실패 목록 밖의 실패 하나를 release 빌드에서 한 번 혼자 돈다. 전체 판과 같은 cwd · 잠금 · 도메인(39).
# 원본 results/2026-12-11/team_dev_sync/scripts/rerun.sh(트리 · 도메인 · 경로만 바꿈).
# 사용: rerun_rel.sh <묶음> <pytest 대상(cwd 기준, 예: test/test_x.py::test_y 또는 묶음 전체 test)> <번호>
#       rerun_rel.sh gtest:<xml 이름> <CMake 패키지> <번호>
L=$1 ID=$2 N=$3 DOM=39
S=$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)
FIX=$S/../../../2026-12-11/team_dev_sync/scripts/fix_xml.py
case $L in
  central) C=pc/central; K=$HOME/.fleet_manager_tests.lock; K2=$HOME/.s1211_pinned.lock ;; fleet_core) C=pc/fleet_core ;; fleet_manager) C=pc/fleet_manager; K=$HOME/.fleet_manager_tests.lock ;;
  service_bridge) C=pc/service_bridge; K=$HOME/.fleet_manager_tests.lock; K2=$HOME/.s1211_pinned.lock ;;
  pode_avoidance|pode_compute_bench|pode_fsm|pode_nav_config|pode_peer_obstacles|pode_plan_keep|pode_scan_filter) C=pode/$L ;;
  fake_robots) C=sim/fake_robots ;; fleet_gz_sim) C=sim/fleet_gz_sim; K=$HOME/.s1211_pinned.lock ;;
  tools_test|fpcr_bench) C=tools; [ "$L" = tools_test ] && K=$HOME/.s1211_pinned.lock ;;
  bridge_unit) C=tests/service_bridge ;; storyboard_tools) C=design/storyboard_tools ;; design_tools) C=design/tools ;;
  log_ingest|log_recorder) C=pc/$L ;; design_db) C=design/db ;; design_logdb) C=design/logdb ;; tools_ci) C=tools ;;
  test_robots) C=tools/real_pode/transport_cleaner ;;
  gtest:*) C=. ;;
  *) echo "bad label $L"; exit 2 ;;
esac
SRC=$HOME/gg_build/r1214/release/src
OUT=$HOME/gg_build/r1214/rerun
mkdir -p "$OUT"
# shellcheck disable=SC1091
source /mnt/c/Users/pjw/ros2camp/wt/w6_env.sh
# shellcheck disable=SC1090
source "$SRC/install/setup.bash"
export ROS_DOMAIN_ID=$DOM ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST PYTHONDONTWRITEBYTECODE=1
X=$OUT/release__${L}__${N}.xml
rm -f "$X"
cd "$SRC/$C" || exit 3
case $L in
  gtest:*)
    stem=${L#gtest:}
    rm -rf "build/$ID/test_results"
    timeout 3600 colcon test --packages-select "$ID" --event-handlers console_direct- > "$OUT/release__${L}__${N}.log" 2>&1
    colcon test-result --test-result-base "build/$ID" >> "$OUT/release__${L}__${N}.log" 2>&1
    rc=$?
    cp "build/$ID/test_results/$ID/$stem.xml" "$X" 2>/dev/null
    [ -f "$X" ] || echo '<testsuites><testsuite><testcase classname="gtest" name="run"><failure message="no xml"/></testcase></testsuite></testsuites>' > "$X"
    ;;
  test_robots)
    # 셸 시험: 끝 코드로 xml 한 칸을 쓴다(실패 0이면 통과)
    timeout 1800 nice -n 10 bash test_robots.sh > "$OUT/release__${L}__${N}.log" 2>&1
    rc=$?
    if [ "$rc" = 0 ]; then echo '<testsuites><testsuite><testcase classname="&lt;run&gt;" name="exit code"/></testsuite></testsuites>' > "$X"
    else echo "<testsuites><testsuite><testcase classname=\"&lt;run&gt;\" name=\"exit code\"><failure message=\"rc=$rc\"/></testcase></testsuite></testsuites>" > "$X"; fi
    ;;
  *)
    cmd=(timeout -k 30 3600 nice -n 10 python3 -m pytest -q -p no:cacheprovider -o junit_family=xunit2
         "--junitxml=$X" "$ID")
    if [ -n "${K2:-}" ]; then flock "$K" flock "$K2" "${cmd[@]}"
    elif [ -n "${K:-}" ]; then flock "$K" "${cmd[@]}"; else "${cmd[@]}"; fi > "$OUT/release__${L}__${N}.log" 2>&1
    rc=$?
    python3 "$FIX" "$X" "$ID" "$rc"
    ;;
esac
echo "release $L $N rc=$rc $(grep -E '(passed|failed|error)' "$OUT/release__${L}__${N}.log" | tail -1)" | tee -a "$OUT/summary.txt"
exit $rc
