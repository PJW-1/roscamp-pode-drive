#!/usr/bin/env bash
# (가) 칸 분석: 3.2절 판정, 유효 조건, 예측 오차, 넘긴 뒤 머뭇거림. 칸 폴더는 바꾸지 않는다
R=/home/ane/ros2camp/podedrive_ws/mppi_0b6_2026-12-03
source $R/env.sh
A=$B6_REPO/results/2026-12-03/mppi_0b6/sim
cd $A
python3 b6_analyze.py --root $R/sim --out $A --cells G_oe3 G_e3box --judge32 G_oe3:G_e3box > $R/g_post_analyze.out 2>&1
echo "b6_analyze exit $?"
for pair in G_oe3:oe3 G_e3box:e3_box; do
  cell=${pair%%:*}; scen=${pair##*:}
  python3 g_valid.py --run $R/sim/$cell/$scen > $A/$cell/valid.json; echo "$cell valid exit $?"
  python3 pred_error.py --bag $R/sim/$cell/$scen/bag --ns /pode1 --pred-topic /pode1/FollowPathMPPI_G/delay_comp_pred \
    --out $A/$cell/pred_error_$cell.csv > $A/$cell/pred_error.json; echo "$cell pred_error exit $?"
  for w in $A/$cell/windows_${cell}_*.csv; do
    c=${w##*windows_${cell}_}; c=${c%.csv}
    python3 hesitation.py --bag $R/sim/$cell/$scen/bag --ns /pode1 --windows $w --out $A/$cell/hesitation_${cell}_$c.csv \
      > $A/$cell/hesitation_$c.json; echo "$cell hesitation $c exit $?"
  done
done
