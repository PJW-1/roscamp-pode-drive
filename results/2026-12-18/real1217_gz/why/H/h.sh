source /mnt/c/Users/pjw/ros2camp/wt/w6_env.sh 2>/dev/null
O=$HOME/gz_runs/real1217_1218
nice -n 19 python3 /mnt/c/Users/pjw/ros2camp/wt/real1217-gz-1218/results/2026-12-18/real1217_gz/hflip.py $O/run1/fleet_record.jsonl $O/box3_1/fleet_record.jsonl $O/box3_2/fleet_record.jsonl $O/box3_3/fleet_record.jsonl > /mnt/c/Users/pjw/AppData/Local/Temp/claude/s/347330648408/scratchpad/r1218/an_H/out.txt 2>&1
echo rc $?
