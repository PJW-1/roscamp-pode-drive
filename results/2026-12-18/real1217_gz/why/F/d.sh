cd /mnt/c/Users/pjw/AppData/Local/Temp/claude/s/347330648408/scratchpad/r1218/an_F
for r in run1 box3_1 box3_2 box3_3; do nice -n 19 python3 detours.py ~/gz_runs/real1217_1218/$r & done; wait
