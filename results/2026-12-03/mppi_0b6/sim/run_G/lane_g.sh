#!/usr/bin/env bash
# 0b-6 (가) 칸(기준 문서 5.3절): odom 확인 판이 끝난 뒤 연기 판 → G_oe3 → G_e3box. 판 사이에 다른 세션이 잠금을 잡을 틈을 둔다
R=/home/ane/ros2camp/podedrive_ws/mppi_0b6_2026-12-03
until grep -qE "^(end |no lock|other gz|odom did not)" /home/ane/ros2camp/podedrive_ws/odom30_2026-12-03/check.out; do sleep 10; done
sleep 75
source $R/env.sh
cd $B6_REPO
O=$B6_REPO/sim/fleet_gz_sim/nav_overrides/mppi_0b6.yaml
CFG=$B6_REPO/docs/mppi_sim_tune_2026-12-02
A=$B6_REPO/results/2026-12-03/mppi_0b6/sim
echo "git $(git rev-parse --short HEAD) $(date +%T)"
TUNE_OUT_ROOT=$R/sim_smoke ODOM_HZ=30 bash tools/nav_bench/tune_cell.sh G_smoke $B6_DOM $CFG/oe3.yaml oe3 "FollowPathMPPI_G" 1 "$B6_RESP" $O
echo "G_smoke exit $? $(date +%T)"
python3 $A/g_valid.py --run $R/sim_smoke/G_smoke/oe3 --others > $R/sim_smoke/G_smoke/valid.json 2> $R/sim_smoke/G_smoke/valid.err
v=$?
echo "G_smoke valid exit $v"
[ $v = 0 ] || { echo "smoke not valid, stop"; exit 1; }
sleep 75
ODOM_HZ=30 bash tools/nav_bench/tune_cell.sh G_oe3 $B6_DOM $CFG/oe3.yaml oe3 "FollowPathMPPI_L1 FollowPathMPPI_G FollowPathGoal" 10 "$B6_RESP" $O
echo "G_oe3 exit $? $(date +%T)"
sleep 75
ODOM_HZ=30 bash tools/nav_bench/tune_cell.sh G_e3box $B6_DOM $CFG/e3_box.yaml e3_box "FollowPathMPPI_L1 FollowPathMPPI_G" 10 "$B6_RESP" $O
echo "G_e3box exit $? $(date +%T)"
