#!/usr/bin/env bash
# P 칸 도메인 64: f_cart, 후보 7줄 × 10판 → 최종 칸 e3_side(FollowPathGoal FollowPathMPPI_S_open) 10판. 응답 노드 켬(0a 값), 각가속도 한계 20
main() {
cd /home/ane/ros2camp/wt/mppi-sim-tune || exit 1
RESP="v_delay=0.03,v_tau=0.065,w_delay=0.03,w_tau=0.072"
export ANGULAR_ACCEL=20
tools/nav_bench/tune_cell.sh P_f_cart 64 /home/ane/ros2camp/wt/mppi-sim-tune/docs/mppi_light_2026-11-27/gz_demo.yaml f_cart "FollowPathGoal FollowPathMPPI_L1 FollowPathMPPI_S_open FollowPathMPPI_S_open_P_follow10 FollowPathMPPI_S_open_P_align7 FollowPathMPPI_S_open_P_angle5 FollowPathMPPI_S_open_P_cost2" 10 "$RESP" /home/ane/ros2camp/wt/mppi-sim-tune/sim/fleet_gz_sim/nav_overrides/mppi_tune_p.yaml || echo "P_f_cart failed $?"
tools/nav_bench/tune_cell.sh F_e3side 64 /home/ane/ros2camp/wt/mppi-sim-tune/docs/mppi_sim_tune_2026-12-02/e3_side.yaml e3_side "FollowPathGoal FollowPathMPPI_S_open" 10 "$RESP" /home/ane/ros2camp/wt/mppi-sim-tune/sim/fleet_gz_sim/nav_overrides/mppi_tune_p.yaml || echo "F_e3side failed $?"
echo "lane 64p done $(date +%T)"
}
main "$@"
exit $?
