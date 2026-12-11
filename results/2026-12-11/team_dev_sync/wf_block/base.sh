#!/usr/bin/env bash
D=/mnt/c/Users/pjw/AppData/Local/Temp/claude/s/347330648408/scratchpad/wfb
rm -f $D/out/base_merged.jsonl $D/out/base_main.jsonl
for T in merged main; do
  flock $HOME/ros2camp/.heavy_run.lock2 bash $D/run.sh $T wfblock.py $D/out/base_$T.jsonl 1,2,3,4,5,6,7,8 '[[0.90,0.195,20,0.0]]'
done
echo BASE_DONE
