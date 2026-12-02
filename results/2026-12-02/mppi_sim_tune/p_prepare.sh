#!/usr/bin/env bash
# P 칸 준비: 바탕 조합(BASE, 예: S_open+G_angle1)을 받아 후보 overrides와 두 줄 스크립트를 만든다.
#   bash p_prepare.sh BASE
# 후보: L1, BASE, BASE+P_follow10, BASE+P_align7, BASE+P_angle5, BASE+P_cost2. RPP(FollowPathGoal)를 맨 앞에 둬
# 돌아가는 구간을 RPP로 몰고 최종 칸의 RPP 줄로도 쓴다. 거르기 5판 없이 모두 10판(구간 수는 같다).
set -eu
base=$1
cd /home/ane/ros2camp/wt/mppi-sim-tune
Q=results/2026-12-02/mppi_sim_tune
ovr=$PWD/sim/fleet_gz_sim/nav_overrides/mppi_tune_p.yaml
specs="L1 $base $base+P_follow10 $base+P_align7 $base+P_angle5 $base+P_cost2"
python3 tools/nav_bench/mppi_tune.py "$ovr" $specs
ctls="FollowPathGoal"
for s in $specs; do ctls="$ctls FollowPathMPPI_${s//+/_}"; done
D=$PWD/docs/mppi_sim_tune_2026-12-02
b=FollowPathMPPI_${base//+/_}
# P 뒤에 최종 칸 가운데 P 결과와 무관한 줄(바탕 조합 · L1 · RPP)을 이어 돈다. P 후보가 뽑히면 그 후보만 따로 더 돈다
for lane in "63 c_moving $PWD/tools/nav_bench/scenarios.yaml F_e3box|$D/e3_box.yaml|e3_box|FollowPathGoal+FollowPathMPPI_L1+$b" \
            "64 f_cart $PWD/docs/mppi_light_2026-11-27/gz_demo.yaml F_e3side|$D/e3_side.yaml|e3_side|FollowPathGoal+$b"; do
  set -- $lane
  IFS='|' read -r fcell fcfg fscen fctl <<< "$4"
  fctl=${fctl//+/ }
  cat > $Q/lane_$1p.sh <<LANE
#!/usr/bin/env bash
# P 칸 도메인 $1: $2, 후보 7줄 × 10판 → 최종 칸 $fscen($fctl) 10판. 응답 노드 켬(0a 값), 각가속도 한계 20
main() {
cd /home/ane/ros2camp/wt/mppi-sim-tune || exit 1
RESP="v_delay=0.03,v_tau=0.065,w_delay=0.03,w_tau=0.072"
export ANGULAR_ACCEL=20
tools/nav_bench/tune_cell.sh P_$2 $1 $3 $2 "$ctls" 10 "\$RESP" $ovr || echo "P_$2 failed \$?"
tools/nav_bench/tune_cell.sh $fcell $1 $fcfg $fscen "$fctl" 10 "\$RESP" $ovr || echo "$fcell failed \$?"
echo "lane $1p done \$(date +%T)"
}
main "\$@"
exit \$?
LANE
  bash -n $Q/lane_$1p.sh
done
echo "$ctls"
