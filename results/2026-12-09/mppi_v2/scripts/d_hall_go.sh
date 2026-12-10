#!/usr/bin/env bash
# 막힌 칸 원인 확인 판(기준 11.10절)을 띄운다. 잠금 차례가 왔을 때만 돌린다(사용자 줄의 맨 끝).
# 우선 모드: 두 잠금을 잡으면 두 칸(A3f 10판 → RPP 5판)이 끝날 때까지 쥐고, 끝나면 바로 놓는다(HOLD 없음).
set -u
here=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
export BENCH_BAG_REGEX='^/pode1/(cmd_vel|cmd_vel_gz|odom|plan|plan_kept|amcl_pose|tf|tf_static|sim/truth|controller_selector|plan_keep/decision|global_costmap/costmap|global_costmap/costmap_updates|local_costmap/costmap|local_costmap/costmap_updates|scan|scan_filtered|[A-Za-z0-9_]+/(compute_ms|delay_comp_pred))$'
export PRIORITY=1 HOLD_FILE= GATE_CMD= NEXT_HOLDER=${NEXT_HOLDER:-청소(ros2camp-52)}
exec bash "$here/v2_chain.sh" "$here/../plan_D_hall.txt"
