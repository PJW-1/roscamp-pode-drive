source /mnt/c/Users/pjw/ros2camp/wt/w6_env.sh
D=/mnt/c/Users/pjw/AppData/Local/Temp/claude/s/347330648408/scratchpad/r1218/an_G
R=/mnt/c/Users/pjw/ros2camp/wt/real1217-gz-1218
cd $D
# 쓰임: run.sh <판> <t_from> <t_to>  -> <판>_lap2.txt
nice -n 19 python3 lap2.py $R $D/$1.jsonl $2 $3 > $D/$1_lap2.txt 2>&1
echo $1 exit $?
