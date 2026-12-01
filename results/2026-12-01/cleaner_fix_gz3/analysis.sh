#!/usr/bin/env bash
# 11.7 판 분석(WSL). bag은 읽기만 한다. 중간 파일은 ~/gg_build/cleaner_fix_1201c/an 안.
# 인자: 판 이름들(기본 여섯 판)
source /opt/ros/jazzy/setup.bash
source "$HOME/ros2_deps_ws/install/setup.bash"
source "$HOME/pinky_deps_ws/install/local_setup.bash"
source ~/gg_build/cleaner_fix_1201c/install/local_setup.bash
W=/mnt/c/Users/pjw/ros2camp/pd-cleaner-fix2
D=$W/results/2026-12-01
G=$D/cleaner_fix_gz3
R=/home/pjw/gz_runs/cleaner_fix_1201c
O=~/gg_build/cleaner_fix_1201c/an
mkdir -p $O
runs="${*:-1_on 2_off 3_off 4_on 5_on 6_off}"
paths=""; for r in $runs; do paths="$paths $R/$r"; done
# 11.2 기준 숫자(11.3·11.5와 같은 도구)
python3 $D/cleaner_fix_gz/analyze.py $paths > $O/analyze.out 2>&1
grep '^{' $O/analyze.out > $G/analysis.jsonl
# 원인 나누기(11.5와 같은 도구)
python3 $D/cleaner_fix_gz2/cause.py $paths > $G/cause_1201c.jsonl 2> $O/cause.err
# 기준 3 원인 재현(실제 scan·TF 길)
cmake -S $D/cleaner_c3_repro -B $O/repro -DCMAKE_BUILD_TYPE=Release > $O/cmake.log 2>&1
cmake --build $O/repro >> $O/cmake.log 2>&1 || { echo "repro build failed"; exit 1; }
args=""; for r in $runs; do case $r in *_on) args="$args 1201c=$R/$r";; esac; done
python3 $D/cleaner_c3_repro/extract.py --scan $O $args > $O/extract_scan.out 2>&1
$O/repro/repro_scan $W/sim/fleet_gz_sim/maps/arena_v7_fine.yaml $O/scan_samples.csv $O/scan_repro.csv
python3 $G/summarize_scan.py $O > $O/summarize_scan.out 2>&1
cp $O/scan_summary.json $O/scan_rows_c3.csv $O/extract_scan.out $G/
tail -3 $O/analyze.out
cat $O/extract_scan.out
cat $O/summarize_scan.out | cut -c1-3000
