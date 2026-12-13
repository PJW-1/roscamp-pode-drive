# 3판(run_fh4x.sh)이 끝나기를 기다린 뒤 hold 묶음 8판을 시작한다
S=/mnt/c/Users/pjw/AppData/Local/Temp/claude/s/347330648408/scratchpad
while pgrep -f "[r]un_fh4x.sh" > /dev/null; do sleep 5; done
echo "run 3 finished $(date +%T)"; tail -n 1 $HOME/gz_runs/r1214/integ_1214a/h4/3_on/run_fh4.log
export TAG=integ_1214b_hold CC=hold
bash $S/integ_r0.sh || exit 1
bash $S/integ_batch.sh
