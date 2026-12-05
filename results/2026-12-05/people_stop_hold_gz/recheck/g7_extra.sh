#!/usr/bin/env bash
# G7 실패 판 살펴보기 출력(적기만, 판정에 쓰지 않음)
S=/mnt/c/Users/pjw/AppData/Local/Temp/claude/95f025f67f393570/ed85ca25-6e98-4e0c-9dea-520ff81b1351/scratchpad/w5/g7
O=/mnt/c/Users/pjw/ros2camp/wt/w5-people/results/2026-12-05/people_stop_hold_gz/recheck
L=$HOME/gz_runs/people_hold_on/legs
cp $S/g7_lastexit.py $S/leg_wait.py $S/leg_clear.py $S/leg_diag.py $S/g7_extra.sh $O/
cd /mnt/c/Users/pjw/ros2camp/wt/w5-people
python3 $S/g7_lastexit.py tools/nav_bench/people_stop.yaml $L/p_pass_*.json $L/p_stand_*.json > $O/lastexit_hold_on.txt 2>&1
python3 $S/leg_clear.py $L/p_pass_*.json $L/p_stand_*.json $L/p_long_*.json > $O/wait_clear_hold_on.txt 2>&1
python3 $S/leg_wait.py $L/p_pass_FollowPathGoal_5.json 10 > $O/leg_wait_p_pass_5.txt 2>&1
python3 $S/leg_diag.py $L/p_pass_FollowPathGoal_5.json > $O/leg_diag_p_pass_5.txt 2>&1
python3 $S/leg_diag.py $L/p_pass_FollowPathGoal_3.json > $O/leg_diag_p_pass_3.txt 2>&1
wc -l $O/lastexit_hold_on.txt $O/wait_clear_hold_on.txt $O/leg_wait_p_pass_5.txt $O/leg_diag_p_pass_5.txt $O/leg_diag_p_pass_3.txt
