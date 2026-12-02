#!/usr/bin/env bash
# 칸 줄 도메인 64: S 뒤 절반 → G once 모드(응답 노드 켬)
main() {
cd /home/ane/ros2camp/wt/mppi-sim-tune || exit 1
D=$PWD/docs/mppi_sim_tune_2026-12-02
RESP="v_delay=0.03,v_tau=0.065,w_delay=0.03,w_tau=0.072"  # 0a 맞춤(+ 각가속도 한계 20)
export ANGULAR_ACCEL=20
tools/nav_bench/tune_cell.sh S_b_on 64 $D/oe3.yaml oe3 "FollowPathMPPI_S_0785 FollowPathMPPI_S_dis015 FollowPathMPPI_S_open" 10 "$RESP" || echo "S_b failed $?"
tools/nav_bench/tune_cell.sh G_once_on 64 $D/e3_side.yaml e3_side "FollowPathMPPI_S_once FollowPathMPPI_G_noangle_S_once FollowPathMPPI_G_angle010_S_once FollowPathMPPI_G_angle1_S_once" 10 "$RESP" || echo "G_once failed $?"
echo "lane 64 done $(date +%T)"
}
main "$@"
exit $?
