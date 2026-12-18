source /mnt/c/Users/pjw/ros2camp/wt/w6_env.sh; source $HOME/gg_build/real1217_1218/src/install/local_setup.bash
cd /mnt/c/Users/pjw/AppData/Local/Temp/claude/s/347330648408/scratchpad/r1218/an_F
for r in run1 box3_1 box3_2 box3_3; do nice -n 19 python3 bagcheck.py ~/gz_runs/real1217_1218/$r & done; wait
