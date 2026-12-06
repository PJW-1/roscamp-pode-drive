#!/bin/bash
# G10 cap cell timeline: plugin events per leg (legs json) + controller_server/bt_navigator lines (launch log)
WT=/mnt/c/Users/pjw/ros2camp/wt/w6-people3
T=$WT/results/2026-12-06/people_stop_v3_gz
LOG=~/gz_runs/people_v3_cap/p_long/launch_1.out
cd $WT/tools/nav_bench
echo "## 1. legs json: times from leg start (sim s). stop = cap_check.py stop; wait_start/wait_cap/wait_end = people_diag event"
python3 -B $T/recheck/cap_timeline.py ~/gz_runs/people_v3_cap/legs ~/gz_runs/people_v3_on/legs
echo
echo "## 2. launch log ($LOG): per leg, FollowPath aborts and their cause, then the BT goal result"
awk '/Failed to make progress/{p++} /waited longer than wait_cap_s/{c++} /\[follow_path\] \[ActionServer\] Aborting handle/{a++}
     /bt_navigator.*Goal failed/{n++; printf "leg %d: follow_path aborts %d (progress checker %d, wait_cap %d), then bt_navigator Goal failed\n", n-1, a, p, c; a=0; p=0; c=0}' $LOG
echo
echo "## 3. launch log, leg 0 (wall clock s)"
grep -n "Failed to make progress\|wait_cap_s\|\[follow_path\] \[ActionServer\] Aborting handle\|bt_navigator.*Goal failed" $LOG | sed -n '1,/Goal failed/p'
echo
echo "## 4. on cell p_long (cap 45): progress checker failures in the launch log"
grep -c "Failed to make progress" ~/gz_runs/people_v3_on/p_long/launch_1.out
grep -c "wait_cap_s" ~/gz_runs/people_v3_on/p_long/launch_1.out
