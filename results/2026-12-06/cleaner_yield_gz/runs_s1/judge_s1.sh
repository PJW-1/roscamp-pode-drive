#!/usr/bin/env bash
# G9b 1단계 판정(주 세션): 버리지 않은 판 폴더 모두를 yield_metrics.py --json으로 모아 g9b_judge.py --test stage1(저장소 커밋 판)
SP=/mnt/c/Users/pjw/AppData/Local/Temp/claude/95f025f67f393570/ed85ca25-6e98-4e0c-9dea-520ff81b1351/scratchpad
R=$HOME/gz_runs/cleaner_yield_gz_s1
source /opt/ros/jazzy/setup.bash; source $HOME/gg_build/w7-yield1s/install/setup.bash
T=/mnt/c/Users/pjw/ros2camp/wt/w7-yield1s/results/2026-12-06/cleaner_yield_gz/scripts
O=$SP/w6/g9b1_judge; mkdir -p $O
ls $R > $O/runs_ls.txt
runs=$(ls -d $R/fleet8_baseline_[0-9] $R/fleet8_stage1_[0-9] $R/p3park_baseline_[0-9] $R/p3park_stage1_[0-9] 2>/dev/null)
echo "runs: $(echo $runs | wc -w)"
for r in $runs; do python3 $T/yield_metrics.py --check $r > /dev/null 2>&1; echo "$(basename $r) check rc=$?"; done
python3 $T/yield_metrics.py $runs --json $O/s1.jsonl --summary $O/s1_summary.md --csv $O/s1.csv > $O/metrics.out 2>&1; echo "metrics rc=$?"
python3 $T/g9b_judge.py $O/s1.jsonl --test stage1 > $O/judge.txt 2>&1; echo "judge rc=$?"
cat $O/judge.txt
