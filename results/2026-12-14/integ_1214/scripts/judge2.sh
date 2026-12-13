# hold 2판 손 판정: 판 스크립트가 도중에 고쳐져 판정 전에 끝났다(끝 코드 2). 판정기는 safety.json과 기록만 읽는다
S=/mnt/c/Users/pjw/AppData/Local/Temp/claude/s/347330648408/scratchpad
HERE=/mnt/c/Users/pjw/ros2camp/wt/final-h4/results/2026-12-13/final_h4
source $S/integ_env.sh
source $HOME/gg_build/r1214/integ/src/install/setup.bash
OUT=$HOME/gz_runs/r1214/integ_1214b_hold/h4/2_on
SRC=$HOME/gg_build/r1214/integ/src
python3 "$HERE/fh4_judge.py" run "$OUT" --src "$SRC" --want $HOME/gz_runs/r1214/integ_1214b_hold/r0/params_check.json --clean-avoid on --json "$OUT/fh4.json" > "$OUT/fh4.txt" 2> "$OUT/fh4.err"; echo "judge rc=$?"
echo "hand-judged $(date -Is): the run script was edited while it ran and stopped before judging (rc 2)" >> "$OUT/run_meta.txt"
tail -n 1 "$OUT/fh4.txt" | cut -c1-500; tail -3 "$OUT/fh4.err"
