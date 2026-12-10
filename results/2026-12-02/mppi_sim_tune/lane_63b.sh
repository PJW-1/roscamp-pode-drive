#!/usr/bin/env bash
# 칸 줄 도메인 63, 2판(12-02 17:00 다시 짬): S_a_on이 잡은 잠금을 기다렸다가 G 기본 모드 → G once 뒤 절반. 응답 노드 켬
main() {
cd /home/ane/ros2camp/wt/mppi-sim-tune || exit 1
D=$PWD/docs/mppi_sim_tune_2026-12-02
RESP="v_delay=0.03,v_tau=0.065,w_delay=0.03,w_tau=0.072"  # 0a 맞춤(+ 각가속도 한계 20)
export ANGULAR_ACCEL=20
tools/nav_bench/tune_cell.sh G_def_on 63 $D/e3_side.yaml e3_side "FollowPathMPPI_L1 FollowPathMPPI_G_noangle FollowPathMPPI_G_angle010 FollowPathMPPI_G_angle1" 10 "$RESP" || echo "G_def failed $?"
tools/nav_bench/tune_cell.sh G_once_b_on 63 $D/e3_side.yaml e3_side "FollowPathMPPI_G_angle010_S_once FollowPathMPPI_G_angle1_S_once" 10 "$RESP" || echo "G_once_b failed $?"
echo "lane 63 done $(date +%T)"
}
main "$@"
exit $?
