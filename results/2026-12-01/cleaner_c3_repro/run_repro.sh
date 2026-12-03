#!/usr/bin/env bash
# 기준 3 원인 재현을 돌린 명령(WSL). bag은 읽기만 한다. 빌드·중간 파일은 ~/gg_build/cleaner_c3 안.
# 먼저 ~/gg_build/cleaner_c3에서 colcon build --packages-up-to pode_follow_wall fleet_interfaces fleet_core(bag 메시지·fleet_core용).
source /opt/ros/jazzy/setup.bash
source ~/gg_build/cleaner_c3/install/local_setup.bash
W=/mnt/c/Users/pjw/ros2camp/pd-cleaner-c3
D=$W/results/2026-12-01/cleaner_c3_repro
O=~/gg_build/cleaner_c3/repro_out
mkdir -p $O
cmake -S $D -B ~/gg_build/cleaner_c3/repro -DCMAKE_BUILD_TYPE=Release > $O/cmake.log 2>&1
cmake --build ~/gg_build/cleaner_c3/repro || exit 1
args=""
for r in 1_on 2_off 3_off 4_on 5_on 6_off; do args="$args 1201=/home/pjw/gz_runs/cleaner_fix_1201/$r"; done
for r in 1_on 2_off 3_off 4_on 5_on 6_off; do args="$args 1201b=/home/pjw/gz_runs/cleaner_fix_1201b/$r"; done
python3 $D/extract.py $O $args
~/gg_build/cleaner_c3/repro/repro $W/sim/fleet_gz_sim/maps/arena_v7_fine.yaml $O/samples.csv $O/repro.csv
python3 $D/summarize.py $O
cp $O/summary.json $O/rows_line.csv $D/
