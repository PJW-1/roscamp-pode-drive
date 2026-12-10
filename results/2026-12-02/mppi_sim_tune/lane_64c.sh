#!/usr/bin/env bash
# 칸 줄 도메인 64, 3판(12-02 17:37): G_once_a_on이 끝나면 G once 뒤 절반을 바로 돈다(도메인 63의 G 기본 칸을 기다리지 않게 옮김)
main() {
cd /home/ane/ros2camp/wt/mppi-sim-tune || exit 1
D=$PWD/docs/mppi_sim_tune_2026-12-02
RESP="v_delay=0.03,v_tau=0.065,w_delay=0.03,w_tau=0.072"  # 0a 맞춤(+ 각가속도 한계 20)
export ANGULAR_ACCEL=20
tools/nav_bench/tune_cell.sh G_once_b_on 64 $D/e3_side.yaml e3_side "FollowPathMPPI_G_angle010_S_once FollowPathMPPI_G_angle1_S_once" 10 "$RESP" || echo "G_once_b failed $?"
echo "lane 64c done $(date +%T)"
}
main "$@"
exit $?
