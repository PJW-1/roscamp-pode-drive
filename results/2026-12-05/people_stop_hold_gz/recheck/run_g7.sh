#!/usr/bin/env bash
# G7 TT-73 고친 뒤 재판(기준 docs/people_stop_hold_criteria_2026-12-05.md): 진단 p_long 10(고침 끔) -> 켬 70 -> 끔 40 -> 지표.
# G6 사슬이 끝나고(chain_g6.log의 G6 DONE) 주 세션이 GO 파일(코드 커밋 SHA 한 줄)을 만들면 시작한다.
# 무거운 실행 잠금은 이 사슬이 내내 쥐고, run_bench.sh에는 BENCH_LOCK= 로 잠금 · 틈 쉬기를 끈다.
D=/mnt/c/Users/pjw/AppData/Local/Temp/claude/95f025f67f393570/ed85ca25-6e98-4e0c-9dea-520ff81b1351/scratchpad/w5/g7
G6L=$HOME/gz_runs/cleaner_v2_gz_rerun/chain_g6.log
echo "G7 wait $(date -Is)"
until grep -q "G6 DONE" "$G6L" 2>/dev/null && [ -s "$D/GO" ]; do
  if ! grep -q "G6 DONE" "$G6L" 2>/dev/null && ! pgrep -f "g6/run_g6.sh" > /dev/null; then
    echo "G6 runner gone without G6 DONE $(date -Is)"; echo "G7 DONE rc=9 $(date -Is)"; exit 9; fi
  sleep 30
done
CODE=$(head -1 "$D/GO" | tr -d '\r\n ')
LOCKD=/mnt/c/Users/pjw/ros2camp/.heavy_run.lock
until mkdir "$LOCKD" 2>/dev/null; do echo "lock held by $(cat "$LOCKD/owner" 2>/dev/null), waiting $(date +%T)"; sleep 60; done
echo "g7 chain $$ $(date -Is)" > "$LOCKD/owner"
trap 'rm -rf "$LOCKD"' EXIT
source /mnt/c/Users/pjw/AppData/Local/Temp/claude/95f025f67f393570/ed85ca25-6e98-4e0c-9dea-520ff81b1351/scratchpad/env.sh
set +u; source $HOME/gg_build/w5_people_g7/install/setup.bash
cd /mnt/c/Users/pjw/ros2camp/wt/w5-people || exit 1
export BENCH_CONFIG=tools/nav_bench/people_stop.yaml BENCH_CONTROLLERS=FollowPathGoal BENCH_DOMAIN=94 BENCH_LOCK=
echo "G7 start $(date -Is) code $CODE build $HOME/gg_build/w5_people_g7"
echo "== diag (hold off) start $(date -Is)"
BENCH_LAUNCH_ARGS="people_stop:=true people_stop_diag:=true" BENCH_PEOPLE_DIAG=1 \
  tools/nav_bench/run_bench.sh ~/gz_runs/people_diag_off p_long
echo "== diag end $(date -Is) rc=$?"
echo "== hold on start $(date -Is)"
BENCH_LAUNCH_ARGS="people_stop:=true people_stop_hold:=true people_stop_diag:=true" BENCH_PEOPLE_DIAG=1 \
  tools/nav_bench/run_bench.sh ~/gz_runs/people_hold_on p_none p_pass p_stand p_long p_loop p_box p_corridor
echo "== hold on end $(date -Is) rc=$?"
echo "== off start $(date -Is)"
BENCH_LAUNCH_ARGS="" tools/nav_bench/run_bench.sh ~/gz_runs/people_hold_off p_none p_pass p_stand p_box
echo "== off end $(date -Is) rc=$?"
for d in people_diag_off people_hold_on people_hold_off; do
  python3 tools/nav_bench/people_report.py --config tools/nav_bench/people_stop.yaml \
    --legs ~/gz_runs/$d/legs --out ~/gz_runs/$d/people.csv > ~/gz_runs/$d/people_report.txt 2>&1
  echo "people_report $d rc=$?"
done
echo "G7 DONE rc=0 $(date -Is)"
