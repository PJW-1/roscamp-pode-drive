#!/usr/bin/env bash
# 판 차례(잠금 없는 몫). 12-11 사용자 지시: 시험 · 헤드리스는 무거운 실행 잠금 없이 돈다(Gazebo만 잠금).
#   bash chain.sh <main 커밋> <team 커밋> <merged 커밋>
# G1 · G2: 세 트리 빌드 · 전체 시험(합친 트리와 main을 같이, 그 뒤 team), shared_lane_failure 번갈아,
# compare.py. G3: 합친 트리로 팀 run_scenarios.sh. Gazebo(G4)는 잠금 순서 3번에서 따로. 다시 돌기(rerun.sh)는 결과를 본 뒤 따로.
S=/mnt/c/Users/pjw/ros2camp/wt/sync-1211/results/2026-12-11/team_dev_sync/scripts
B=$HOME/gg_build/s1211
mkdir -p "$B"
log() { echo "$(date -Is) $*" | tee -a "$B/chain.log"; }
log "start main=$1 team=$2 merged=$3"
for t in "main:$1" "team:$2" "merged:$3"; do
  bash "$S/prep_tree.sh" "${t%%:*}" "${t#*:}" >> "$B/chain.log" 2>&1 || { log "prep failed $t"; exit 3; }
done
bash "$S/full_tests.sh" merged 33 "$3" > "$B/full_merged.out" 2>&1 &
pm=$!
bash "$S/full_tests.sh" main 31 "$1" > "$B/full_main.out" 2>&1 &
pb=$!
wait $pm; log "full merged rc=$?"
wait $pb; log "full main rc=$?"
bash "$S/full_tests.sh" team 32 "$2" > "$B/full_team.out" 2>&1; log "full team rc=$?"
bash "$S/slf_alt.sh" > "$B/slf_alt.out" 2>&1; log "slf_alt rc=$?"
python3 "$S/compare.py" "$B" > "$B/compare.txt" 2>&1; log "compare rc=$?"
bash "$S/scen.sh" merged > "$B/scen.out" 2>&1; log "G3 scen rc=$?"
log end
