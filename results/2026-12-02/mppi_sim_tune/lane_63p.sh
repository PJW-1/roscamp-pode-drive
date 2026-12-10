#!/usr/bin/env bash
# P 칸 도메인 63: c_moving, 후보 7줄 × 10판 → 최종 칸 e3_box(FollowPathGoal FollowPathMPPI_L1 FollowPathMPPI_S_open) 10판. 응답 노드 켬(0a 값), 각가속도 한계 20
main() {
cd /home/ane/ros2camp/wt/mppi-sim-tune || exit 1
RESP="v_delay=0.03,v_tau=0.065,w_delay=0.03,w_tau=0.072"
export ANGULAR_ACCEL=20
tools/nav_bench/tune_cell.sh P_c_moving 63 /home/ane/ros2camp/wt/mppi-sim-tune/tools/nav_bench/scenarios.yaml c_moving "FollowPathGoal FollowPathMPPI_L1 FollowPathMPPI_S_open FollowPathMPPI_S_open_P_follow10 FollowPathMPPI_S_open_P_align7 FollowPathMPPI_S_open_P_angle5 FollowPathMPPI_S_open_P_cost2" 10 "$RESP" /home/ane/ros2camp/wt/mppi-sim-tune/sim/fleet_gz_sim/nav_overrides/mppi_tune_p.yaml || echo "P_c_moving failed $?"
tools/nav_bench/tune_cell.sh F_e3box 63 /home/ane/ros2camp/wt/mppi-sim-tune/docs/mppi_sim_tune_2026-12-02/e3_box.yaml e3_box "FollowPathGoal FollowPathMPPI_L1 FollowPathMPPI_S_open" 10 "$RESP" /home/ane/ros2camp/wt/mppi-sim-tune/sim/fleet_gz_sim/nav_overrides/mppi_tune_p.yaml || echo "F_e3box failed $?"
echo "lane 63p done $(date +%T)"
}
main "$@"
exit $?
