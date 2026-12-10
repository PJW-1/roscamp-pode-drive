#!/usr/bin/env bash
# 칸 줄 도메인 63: S 앞 절반 → G 기본 모드(응답 노드 켬: 0b에서 노드 판만 실물 A를 수치로 재현, 노드 없는 판은 재개입 0.56 s/구간)
main() {
cd /home/ane/ros2camp/wt/mppi-sim-tune || exit 1
D=$PWD/docs/mppi_sim_tune_2026-12-02
RESP="v_delay=0.03,v_tau=0.065,w_delay=0.03,w_tau=0.072"  # 0a 맞춤(+ 각가속도 한계 20)
export ANGULAR_ACCEL=20
tools/nav_bench/tune_cell.sh S_a_on 63 $D/oe3.yaml oe3 "FollowPathMPPI_L1 FollowPathMPPI_S_once FollowPathMPPI_S_050 FollowPathGoal" 10 "$RESP" || echo "S_a failed $?"
tools/nav_bench/tune_cell.sh G_def_on 63 $D/e3_side.yaml e3_side "FollowPathMPPI_L1 FollowPathMPPI_G_noangle FollowPathMPPI_G_angle010 FollowPathMPPI_G_angle1" 10 "$RESP" || echo "G_def failed $?"
echo "lane 63 done $(date +%T)"
}
main "$@"
exit $?
