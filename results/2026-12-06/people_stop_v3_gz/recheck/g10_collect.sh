#!/bin/bash
# G10 판 기록 가운데 작은 것과 확인 · 판정 출력을 결과 폴더로 모은다(판 기록 json · bag은 WSL에 둔다).
WT=/mnt/c/Users/pjw/ros2camp/wt/w6-people3
T=$WT/results/2026-12-06/people_stop_v3_gz
H=$WT/results/2026-12-05/people_stop_gz/recheck/tt73_handcheck.py
CFG=$WT/tools/nav_bench/people_stop.yaml
mkdir -p $T/runs $T/recheck
J=$T/recheck/g10_judge.py   # 저장소에 커밋한 판정 도구를 쓴다(스크래치 사본이 아님)
for d in people_v3_on people_v3_off people_v3_cap; do
  cp ~/gz_runs/$d/people.csv $T/runs/${d}_people.csv 2>/dev/null
  cp ~/gz_runs/$d/people_report.txt $T/runs/${d}_people_report.txt 2>/dev/null
  cp ~/gz_runs/$d/runs.txt $T/runs/${d}_runs.txt 2>/dev/null
done
python3 $H ~/gz_runs/people_v3_on/legs on > $T/recheck/handcheck_on.txt
python3 $H ~/gz_runs/people_v3_off/legs off > $T/recheck/handcheck_off.txt
python3 $H ~/gz_runs/people_v3_cap/legs on > $T/recheck/handcheck_cap.txt
python3 $WT/tools/nav_bench/people_contacts.py --config $CFG --legs ~/gz_runs/people_v3_on/legs --scenario p_loop \
  > $T/recheck/p_loop_contacts.tsv; echo "contacts rc=$?"
(cd $WT/tools/nav_bench && python3 $T/cap_check.py --config $CFG --legs ~/gz_runs/people_v3_cap/legs --cap 10) \
  > $T/recheck/cap_check.txt 2>&1; echo "cap_check rc=$?"
grep -h "start 2026\|end 2026\|G10\|people_report\|build" ~/gz_runs/chain_g10.log > $T/runs/chain_g10_lines.txt
# 칸이 실패(rc != 0)했거나 지표를 내지 못했으면 판정 앞에 적고 종합을 판정 못 함으로 둔다(판 수가 10이어도 마지막 판 뒤 실패일 수 있다)
bad=$(grep -E "^== (on|off|cap) end .* rc=[1-9]|^people_report .* rc=[1-9]|^G10 DONE rc=[1-9]" ~/gz_runs/chain_g10.log)
G10_OFF_LEGS=$HOME/gz_runs/people_v3_off/legs python3 $J ~/gz_runs/people_v3_on/people.csv ~/gz_runs/people_v3_off/people.csv \
  $T/recheck/handcheck_on.txt $T/recheck/handcheck_off.txt \
  $WT/results/2026-12-06/people_stop_v3_prep/people_hold_on_people.csv > $T/recheck/judge_g10.txt 2>&1
echo "judge rc=$?"
if [ -n "$bad" ]; then
  { echo "!!! 칸 실패가 있었다(아래 줄). 위 종합과 상관없이 G10 종합: 판정 못 함. runs.txt · bench.out을 손으로 보고 다시 돌 칸을 정한다"; echo "$bad"; } >> $T/recheck/judge_g10.txt
fi
echo COLLECT G10 DONE
