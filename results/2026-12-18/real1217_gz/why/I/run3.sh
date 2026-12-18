source /mnt/c/Users/pjw/ros2camp/wt/w6_env.sh 2>/dev/null
D=/mnt/c/Users/pjw/AppData/Local/Temp/claude/s/347330648408/scratchpad/r1218/an_I
R=/mnt/c/Users/pjw/ros2camp/wt/real1217-gz-1218
for n in "$@"; do
  nice -n 19 python3 $D/yield_why.py $R $HOME/gz_runs/real1217_1218/$n/fleet_record.jsonl $D/${n}_v3.json > $D/${n}_v3.txt 2>&1 &
done
wait
