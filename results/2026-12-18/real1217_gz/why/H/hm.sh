source /mnt/c/Users/pjw/ros2camp/wt/w6_env.sh 2>/dev/null
O=$HOME/gz_runs/real1217_1218
H=/mnt/c/Users/pjw/ros2camp/wt/real1217-gz-1218/results/2026-12-18/real1217_gz
S=/mnt/c/Users/pjw/AppData/Local/Temp/claude/s/347330648408/scratchpad/r1218/an_H
nice -n 19 python3 $H/homing_meet.py $O/box3_1/fleet_record.jsonl 192 205 > $S/hm_box3_1.txt 2>&1
for r in run1 box3_2 box3_3; do echo "== $r"; nice -n 19 python3 $H/homing_meet.py $O/$r/fleet_record.jsonl 0 900 2>&1 | grep -v "^fleet map"; done > $S/hm_all.txt
echo rc $?
