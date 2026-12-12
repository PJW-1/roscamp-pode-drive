#!/usr/bin/env bash
# G2 다시 돌기: 한 시험을 한 트리의 빌드에서 한 번 돈다. 전체 판과 같은 cwd · 잠금 · 도메인.
# 사용: rerun.sh <main|team|merged> <묶음> <pytest 대상(cwd 기준, 예: test/test_x.py::test_y)> <번호>
#       rerun.sh <트리> gtest:<xml 이름> <CMake 패키지> <번호>   (C++ gtest: 그 패키지의 colcon test를 한 번)
T=$1 L=$2 ID=$3 N=$4
case $T in main) DOM=31 ;; team) DOM=32 ;; merged) DOM=33 ;; *) echo "bad tree"; exit 2 ;; esac
case $L in
  central) C=pc/central; K=$HOME/.fleet_manager_tests.lock; K2=$HOME/.s1211_pinned.lock ;; fleet_core) C=pc/fleet_core ;; fleet_manager) C=pc/fleet_manager; K=$HOME/.fleet_manager_tests.lock ;;
  service_bridge) C=pc/service_bridge; K=$HOME/.fleet_manager_tests.lock; K2=$HOME/.s1211_pinned.lock ;;  # fleet_manager 57 ~ 59와 겹침
  pode_avoidance|pode_compute_bench|pode_fsm|pode_nav_config|pode_peer_obstacles|pode_plan_keep|pode_scan_filter) C=pode/$L ;;
  fake_robots) C=sim/fake_robots ;; fleet_gz_sim) C=sim/fleet_gz_sim; K=$HOME/.s1211_pinned.lock ;;
  tools_test|fpcr_bench) C=tools; [ "$L" = tools_test ] && K=$HOME/.s1211_pinned.lock ;;
  bridge_unit) C=tests/service_bridge ;; storyboard_tools) C=design/storyboard_tools ;; design_tools) C=design/tools ;;
  log_ingest|log_recorder) C=pc/$L ;; design_db) C=design/db ;; design_logdb) C=design/logdb ;; tools_ci) C=tools ;;
  gtest:*) C=. ;;
  *) echo "bad label $L"; exit 2 ;;
esac
SRC=$HOME/gg_build/s1211/$T/src
OUT=$HOME/gg_build/s1211/rerun
mkdir -p "$OUT"
# shellcheck disable=SC1091
source /mnt/c/Users/pjw/ros2camp/wt/w6_env.sh
# shellcheck disable=SC1090
source "$SRC/install/setup.bash"
export ROS_DOMAIN_ID=$DOM ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST PYTHONDONTWRITEBYTECODE=1
X=$OUT/${T}__${L}__${N}.xml
rm -f "$X"
cd "$SRC/$C" || exit 3
case $L in
  gtest:*)
    stem=${L#gtest:}
    rm -rf "build/$ID/test_results"
    timeout 3600 colcon test --packages-select "$ID" --event-handlers console_direct- > "$OUT/${T}__${L}__${N}.log" 2>&1
    colcon test-result --test-result-base "build/$ID" >> "$OUT/${T}__${L}__${N}.log" 2>&1
    rc=$?
    cp "build/$ID/test_results/$ID/$stem.xml" "$X" 2>/dev/null
    [ -f "$X" ] || echo '<testsuites><testsuite><testcase classname="gtest" name="run"><failure message="no xml"/></testcase></testsuite></testsuites>' > "$X"
    ;;
  *)
    cmd=(timeout -k 30 3600 nice -n 10 python3 -m pytest -q -p no:cacheprovider -o junit_family=xunit2
         "--junitxml=$X" "$ID")
    if [ -n "${K2:-}" ]; then flock "$K" flock "$K2" "${cmd[@]}"
    elif [ -n "${K:-}" ]; then flock "$K" "${cmd[@]}"; else "${cmd[@]}"; fi > "$OUT/${T}__${L}__${N}.log" 2>&1
    rc=$?
    python3 /mnt/c/Users/pjw/ros2camp/wt/sync-1211/results/2026-12-11/team_dev_sync/scripts/fix_xml.py "$X" "$ID" "$rc"
    ;;
esac
echo "$T $L $N rc=$rc $(grep -E '(passed|failed|error)' "$OUT/${T}__${L}__${N}.log" | tail -1)" | tee -a "$OUT/summary.txt"
exit $rc
