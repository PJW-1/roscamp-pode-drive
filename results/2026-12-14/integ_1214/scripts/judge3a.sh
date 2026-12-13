# predict 1차 3판 손 판정: 06:02 묶음을 멈출 때 신호로 끝나 판정 전에 닫혔다(교착 중)
S=/mnt/c/Users/pjw/AppData/Local/Temp/claude/s/347330648408/scratchpad
HERE=/mnt/c/Users/pjw/ros2camp/wt/final-h4/results/2026-12-13/final_h4
source $S/integ_env.sh
source $HOME/gg_build/r1214/integ/src/install/setup.bash
OUT=$HOME/gz_runs/r1214/integ_1214a/h4/3_on
python3 "$HERE/fh4_judge.py" run "$OUT" --src $HOME/gg_build/r1214/integ/src --want $HOME/gz_runs/r1214/integ_1214a/r0/params_check.json --clean-avoid on --json "$OUT/fh4.json" > "$OUT/fh4.txt" 2> "$OUT/fh4.err"; echo "judge rc=$?"
echo "hand-judged $(date -Is): stopped by a signal at 06:02:43 while deadlocked (pode1 waits for Q1 from 198 s)" >> "$OUT/run_meta.txt"
tail -n 1 "$OUT/fh4.txt" | cut -c1-400; tail -2 "$OUT/fh4.err"
