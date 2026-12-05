#!/bin/bash
# G10 판 기록 가운데 작은 것과 확인 · 판정 출력을 결과 폴더로 모은다(판 기록 json · bag은 WSL에 둔다).
WT=/mnt/c/Users/pjw/ros2camp/wt/w6-people3
T=$WT/results/2026-12-06/people_stop_v3_gz
D=/mnt/c/Users/pjw/AppData/Local/Temp/claude/95f025f67f393570/ed85ca25-6e98-4e0c-9dea-520ff81b1351/scratchpad/w6/g10
H=$WT/results/2026-12-05/people_stop_gz/recheck/tt73_handcheck.py
CFG=$WT/tools/nav_bench/people_stop.yaml
mkdir -p $T/runs $T/recheck
cp $D/g10_judge.py $D/run_g10.sh $D/g10_collect.sh $T/recheck/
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
python3 $D/g10_judge.py ~/gz_runs/people_v3_on/people.csv ~/gz_runs/people_v3_off/people.csv \
  $T/recheck/handcheck_on.txt $T/recheck/handcheck_off.txt \
  $WT/results/2026-12-06/people_stop_v3_prep/people_hold_on_people.csv > $T/recheck/judge_g10.txt 2>&1
echo "judge rc=$?"
echo COLLECT G10 DONE
