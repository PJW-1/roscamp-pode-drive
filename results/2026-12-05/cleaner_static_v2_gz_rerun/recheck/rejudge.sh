#!/bin/bash
# 고친 판정 도구로 13판(+ 앞 단계 V5 3판)을 원자료에서 다시 판정한다. 원래 판정 파일은 건드리지 않는다
source /opt/ros/jazzy/setup.bash
source ~/gg_build/w5_tt75gz/install/setup.bash
R=$HOME/gz_runs/cleaner_v2_gz_rerun
H=/mnt/c/Users/pjw/ros2camp/wt/w5-tt75gz/results/2026-12-05/cleaner_static_v2_gz_rerun/scripts
runs=()
for n in v5_1 v5_2 v5_3 v8b_1 v8b_2 v1_1 v1_2 v1_3 v2_1 v2_2 v3_1 v3_2 v3_3 v7_1 v7_2 v7_3; do runs+=("$R/$n"); done
nice -n 10 python3 "$H/analyze.py" "${runs[@]}" --json "$R/analysis_fixed2.jsonl" > "$R/judge_fixed2.txt" 2> "$R/judge_fixed2.err"
echo "rc=$?"
cat "$R/judge_fixed2.txt"; head -c 600 "$R/judge_fixed2.err"
