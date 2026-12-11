#!/usr/bin/env bash
D=/mnt/c/Users/pjw/AppData/Local/Temp/claude/s/347330648408/scratchpad/wfb
SC='[[0.90,0.195,20,10],[0.90,0.195,20,30],[0.90,0.195,20,60],[1.15,0.195,20,10],[1.15,0.195,20,30],[1.15,0.195,20,60],[1.45,0.195,20,10],[1.45,0.195,20,30],[1.45,0.195,20,60],[1.15,0.195,10,120]]'
mkdir -p $HOME/gg_build/wfblock1211
rm -f $D/out/merged.jsonl $D/out/main.jsonl
for T in merged main; do
  flock $HOME/ros2camp/.heavy_run.lock2 bash $D/run.sh $T wfblock.py $D/out/$T.jsonl 1,2,3,4,5,6,7,8 "$SC"
done
cp $D/out/*.jsonl $D/wfblock.py $HOME/gg_build/wfblock1211/
echo BATCH_DONE
