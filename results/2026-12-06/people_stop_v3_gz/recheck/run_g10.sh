#!/usr/bin/env bash
# G10 TT-73 3차 고침 Gazebo 판(기준 docs/people_stop_v3_criteria_2026-12-06.md, 288a0760): 빌드 -> 켬 70 -> 끔 40 -> 상한 5 -> 지표.
# 주 세션이 GO 파일(판 코드 SHA 한 줄)을 만들면 시작한다. 무거운 실행 잠금은 이 사슬이 내내 쥔다(run_bench.sh는 BENCH_LOCK= 로 잠금 끔).
D=/mnt/c/Users/pjw/AppData/Local/Temp/claude/95f025f67f393570/ed85ca25-6e98-4e0c-9dea-520ff81b1351/scratchpad/w6/g10
WT=/mnt/c/Users/pjw/ros2camp/wt/w6-people3
B=$HOME/gg_build/w6-people3
echo "G10 wait $(date -Is)"
until [ -s "$D/GO" ]; do sleep 30; done
CODE=$(head -1 "$D/GO" | tr -d '\r\n ')
LOCKD=/mnt/c/Users/pjw/ros2camp/.heavy_run.lock
until mkdir "$LOCKD" 2>/dev/null; do echo "lock held by $(cat "$LOCKD/owner" 2>/dev/null), waiting $(date +%T)"; sleep 60; done
echo "g10 chain $$ $(date -Is)" > "$LOCKD/owner"
trap 'rm -rf "$LOCKD"' EXIT
HEAD=$(git -C "$WT" rev-parse --short=8 HEAD)
echo "G10 start $(date -Is) GO $CODE worktree HEAD $HEAD"
# 판 코드는 기준 문서 커밋의 부모(1d9c8dbc). worktree의 그 뒤 커밋은 문서 · 결과 도구만이어야 한다
if [ -n "$(git -C "$WT" diff --name-only "$CODE" HEAD -- pode pc tools/nav_bench/*.py tools/nav_bench/*.sh tools/nav_bench/*.yaml)" ]; then
  echo "code changed after $CODE:"; git -C "$WT" diff --name-only "$CODE" HEAD -- pode pc tools/nav_bench; echo "G10 DONE rc=8 $(date -Is)"; exit 8
fi
source /opt/ros/jazzy/setup.bash
for f in $HOME/ros2_deps_ws/install/setup.bash $HOME/pinky_deps_ws/install/setup.bash; do [ -f "$f" ] && source "$f"; done
echo "build start $(date +%T)"
MAKEFLAGS=-j4 colcon build --base-paths "$WT" --build-base "$B/build" --install-base "$B/install" \
  --packages-up-to fleet_gz_sim pode_people_stop pode_fsm --packages-skip pode_rl_controller pode_compute_bench \
  --packages-skip-regex 'learning.*' > "$D/build.log" 2>&1
brc=$?; tail -4 "$D/build.log"; echo "build end $(date +%T) rc=$brc"
[ $brc = 0 ] || { echo "G10 DONE rc=7 $(date -Is)"; exit 7; }
source /mnt/c/Users/pjw/AppData/Local/Temp/claude/95f025f67f393570/ed85ca25-6e98-4e0c-9dea-520ff81b1351/scratchpad/env.sh
set +u; source "$B/install/setup.bash"
for t in test_people_rule test_people_stop; do "$B/build/pode_people_stop/$t" 2>&1 | tail -2; done
cd "$WT" || exit 1
export BENCH_CONFIG=tools/nav_bench/people_stop.yaml BENCH_CONTROLLERS=FollowPathGoal BENCH_DOMAIN=94 BENCH_LOCK=
ON="people_stop:=true people_stop_hold:=true people_stop_diag:=true people_stop_ahead:=true"
echo "== on start $(date -Is)"
BENCH_LAUNCH_ARGS="$ON people_stop_wait_cap_s:=45" BENCH_PEOPLE_DIAG=1 \
  tools/nav_bench/run_bench.sh ~/gz_runs/people_v3_on p_none p_pass p_stand p_long p_loop p_box p_corridor
echo "== on end $(date -Is) rc=$?"
echo "== off start $(date -Is)"
BENCH_LAUNCH_ARGS="" tools/nav_bench/run_bench.sh ~/gz_runs/people_v3_off p_none p_pass p_stand p_box
echo "== off end $(date -Is) rc=$?"
echo "== cap start $(date -Is)"
BENCH_LAUNCH_ARGS="$ON people_stop_wait_cap_s:=10" BENCH_PEOPLE_DIAG=1 BENCH_REPEATS=5 \
  tools/nav_bench/run_bench.sh ~/gz_runs/people_v3_cap p_long
echo "== cap end $(date -Is) rc=$?"
for d in people_v3_on people_v3_off people_v3_cap; do
  python3 tools/nav_bench/people_report.py --config tools/nav_bench/people_stop.yaml \
    --legs ~/gz_runs/$d/legs --out ~/gz_runs/$d/people.csv > ~/gz_runs/$d/people_report.txt 2>&1
  echo "people_report $d rc=$?"
done
echo "G10 DONE rc=0 $(date -Is)"
