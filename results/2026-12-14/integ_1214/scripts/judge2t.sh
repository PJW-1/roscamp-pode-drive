# hold 2판: bag에 06:18 이후 화면 판 기록이 섞였다. 판 끝(summary.json, 06:17:48)까지만 자른 사본으로 다시 판정한다
S=/mnt/c/Users/pjw/AppData/Local/Temp/claude/s/347330648408/scratchpad
HERE=/mnt/c/Users/pjw/ros2camp/wt/final-h4/results/2026-12-13/final_h4
source $S/integ_env.sh
source $HOME/gg_build/r1214/integ/src/install/setup.bash
R=$HOME/gz_runs/r1214/integ_1214b_hold/h4/2_on
T=$HOME/gz_runs/r1214/integ_1214b_hold/h4_trim/2_on
mkdir -p $(dirname $T); rm -rf $T; mkdir $T
for f in $R/*; do [ "$(basename $f)" = bag ] || cp -r $f $T/; done
start=$(stat -c %Y $R/bag/metadata.yaml); s0=$(python3 -c "import yaml;d=yaml.safe_load(open('$R/bag/metadata.yaml'));print(d['rosbag2_bagfile_information']['starting_time']['nanoseconds_since_epoch']/1e9)")
end=$(stat -c %Y $R/summary.json)
lim=$(python3 -c "print($end - $s0 + 2)")
echo "bag start $s0 summary $end limit ${lim}s"
python3 $S/trim_bag.py $R/bag $T/bag $lim
python3 "$HERE/fh4_judge.py" run "$T" --src $HOME/gg_build/r1214/integ/src --want $HOME/gz_runs/r1214/integ_1214b_hold/r0/params_check.json --clean-avoid on --json "$T/fh4.json" > "$T/fh4.txt" 2> "$T/fh4.err"; echo "judge rc=$?"
echo "trimmed copy of 2_on: bag cut at ${lim}s (summary.json) because the 06:18 watch run wrote into the left-over recorder; judged $(date -Is)" >> $T/run_meta.txt
tail -n 1 $T/fh4.txt | cut -c1-420
source /opt/ros/jazzy/setup.bash; python3 $S/pair.py $T
