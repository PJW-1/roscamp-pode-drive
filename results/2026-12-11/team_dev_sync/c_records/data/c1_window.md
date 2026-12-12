# C1 창: 여섯째 run1 195 ~ 230 s

벽시계 → Gazebo 시각: fleet_manager 줄 239개를 events.csv와 차례대로 짝지어, 줄마다 가장 가까운 짝의 차이를 썼다 (차이 범위 1797006451.769 ~ 1797006451.843 s).

## 로봇 자리(robots.csv, AMCL 보고 자리, 약 2.4 s마다)

| t s | pode1 x, y, 상태 | pode2 | pode3 |
|---|---|---|---|
| 195.0 | 0.769, 0.881, MOVING | 1.839, 0.418, IDLE | 0.225, 0.860, MOVING |
| 197.4 | 0.771, 0.883, MOVING | 1.835, 0.415, IDLE | 0.163, 0.688, MOVING |
| 199.8 | 0.642, 0.883, MOVING | 1.835, 0.415, IDLE | 0.180, 0.437, MOVING |
| 202.2 | 0.355, 0.847, MOVING | 1.835, 0.415, MOVING | 0.160, 0.278, MOVING |
| 204.6 | 0.359, 0.849, IDLE | 1.835, 0.415, RECOVERING | 0.163, 0.262, MOVING |
| 207.0 | 0.333, 0.852, IDLE | 1.835, 0.415, BLOCKED | 0.148, 0.193, IDLE |
| 209.4 | 0.333, 0.852, IDLE | 1.835, 0.415, BLOCKED | 0.143, 0.174, IDLE |
| 211.8 | 0.333, 0.852, IDLE | 1.835, 0.415, BLOCKED | 0.141, 0.172, IDLE |
| 214.2 | 0.333, 0.852, IDLE | 1.835, 0.415, BLOCKED | 0.142, 0.164, IDLE |
| 216.6 | 0.333, 0.852, MOVING | 1.907, 0.449, MOVING | 0.137, 0.135, IDLE |
| 219.0 | 0.237, 0.863, MOVING | 1.911, 0.489, IDLE | 0.136, 0.132, IDLE |
| 221.4 | 0.166, 0.728, MOVING | 1.911, 0.489, IDLE | 0.136, 0.132, IDLE |
| 223.8 | 0.249, 0.476, MOVING | 1.911, 0.489, IDLE | 0.136, 0.132, IDLE |
| 226.2 | 0.343, 0.292, MOVING | 1.911, 0.489, IDLE | 0.136, 0.132, IDLE |
| 228.6 | 0.356, 0.213, IDLE | 1.911, 0.489, IDLE | 0.136, 0.132, IDLE |

## 구역을 쥔 로봇(195 s 때와 그 뒤 바뀜, zones.csv)

- EXPRESS: pode1, HALL: pode1,pode2,pode3, J_E: 없음, OUT_DOCK: pode3, WORK_DOCK: pode2
- 198.316 OUT_DOCK: pode3 -> pode1
- 202.304 EXPRESS: pode1 -> 없음
- 222.504 OUT_DOCK: pode1 -> 없음

## 사건(events.csv)

- 197.004 pode2 DOCKED at WORK: x -6.1 cm, y -6.9 cm, yaw 0.0 deg
- 197.008 pode2 ORDER_BOUND R-008
- 197.012 assignments ASSIGNMENTS pode1:TO_OUTBOUND:OUTBOUND:R-007;pode2:FILL:WORK:R-008;pode3:WAIT::
- 197.700 pode3 SEGMENT_DONE pode3-66 seq 1 (follow_path) to O_OUT
- 198.300 pode1 ZONE_GRANTED EXPRESS+OUT_DOCK to O
- 198.304 pode1 ORDER_UPDATED pode1-61 update 1: base to O_F
- 201.208 pode2 ZONE_GRANTED WORK_DOCK+HALL to O_IN
- 201.208 pode2 DOCK_QUEUED OUTBOUND is busy, waits at O_IN
- 201.216 pode2 ORDER_SENT pode2-70: base to O_IN, horizon to O_F
- 201.252 assignments ASSIGNMENTS pode1:TO_OUTBOUND:OUTBOUND:R-007;pode2:TO_OUTBOUND:OUTBOUND:R-008;pode3:WAIT::
- 202.400 pode2 LOCAL_YIELD wait
- 203.304 pode3 LOCAL_YIELD wait
- 203.900 pode3 LOCAL_YIELD ends MOVING after 1 s
- 204.004 pode1 SEGMENT_DONE pode1-61 seq 2 (follow_path) to O_F
- 204.012 pode1 DOCK_FRONT faces the marker at O_F, docks into O
- 204.408 pode2 LOCAL_YIELD ends BLOCKED after 2 s
- 204.412 pode2 BLOCKED_WAIT stands before something on the way to O_IN
- 205.000 pode3 SEGMENT_DONE pode3-66 seq 2 (nav_goal) to E-1
- 205.004 pode3 DOCK_FRONT faces the marker at E-1, docks into P-1
- 207.104 pode1 DOCKED at OUTBOUND: x 5.7 cm, y -4.9 cm, yaw 0.0 deg
- 207.108 assignments ASSIGNMENTS pode1:SWAP:OUTBOUND:R-007;pode2:TO_OUTBOUND:OUTBOUND:R-008;pode3:WAIT::
- 214.408 pode2 ZONE_MARKED_BLOCKED Q1->W, Q1->W_F, W->W_X, W->M_E at (1.95, 0.39) in HALL, tried again in 60 s
- 214.416 pode2 REROUTE backs out to W, then another way
- 214.416 pode2 ZONE_GRANTED WORK_DOCK to W
- 214.424 pode2 DETOUR destination: W
- 214.428 pode2 ORDER_SENT pode2-74: base to W
- 214.432 pode2 RETREAT_START backs to W
- 215.204 pode1 ZONE_GRANTED OUT_DOCK+HALL to P-2
- 215.212 pode1 ORDER_SENT pode1-75: base to E-2
- 215.212 assignments ASSIGNMENTS pode1:WAIT::;pode2:TO_OUTBOUND:OUTBOUND:R-008;pode3:WAIT::
- 215.304 central ORDER_SHIPPED R-007 robot=pode1 placed=B:1,C:1 missing=-
- 216.604 pode3 DOCKED at P-1: x 2.2 cm, y 0.5 cm, yaw 0.0 deg
- 217.004 pode2 SEGMENT_DONE pode2-74 seq 1 (retreat) to W
- 217.004 pode2 RETREAT_DONE stands at W
- 221.804 pode1 SEGMENT_DONE pode1-75 seq 1 (follow_path) to O_OUT
- 227.104 pode1 SEGMENT_DONE pode1-75 seq 2 (nav_goal) to E-2
- 227.112 pode1 DOCK_FRONT faces the marker at E-2, docks into P-2

## launch.log 줄(planner, pode_fsm, recovery_probe, 대역, keepout 필터; Gazebo 시각으로 고침)

- 196.922 [sim_stand_in] pode2: dock WORK ok (-6.1, -6.9) cm
- 198.305 [pode1.pode_fsm] goal ended: SUPERSEDED
- 201.226 [pode2.planner_server] GridBased plugin failed to plan from (1.84, 0.41) to (1.65, 0.55): "Failed to create plan with tolerance of: 0.050000"
- 201.226 [pode2.planner_server] [compute_path_to_pose] [ActionServer] Aborting handle.
- 201.307 [pode2.global_costmap.global_costmap] KeepoutFilter: New filter mask arrived from /pode2/keepout_filter_mask topic. Updating old filter mask.
- 202.186 [pode2.planner_server] GridBased plugin failed to plan from (1.84, 0.41) to (1.65, 0.55): "Failed to create plan with tolerance of: 0.050000"
- 202.186 [pode2.planner_server] [compute_path_to_pose] [ActionServer] Aborting handle.
- 202.239 [pode2.pode_fsm] state MOVING -> RECOVERING wait (self-recovery attempts used 1)
- 202.352 [pode2.global_costmap.global_costmap] KeepoutFilter: New filter mask arrived from /pode2/keepout_filter_mask topic. Updating old filter mask.
- 202.387 [recovery_probe] sim_time=202.392 robot=pode2 event=start episode=1 state=RECOVERING truth_x=1.826 truth_y=0.426 truth_yaw=-0.162 amcl_x=1.835 amcl_y=0.415 amcl_yaw=-0.153 err_m=0.014 yaw_err_deg=0.495 report_age_s=0.012
- 203.184 [pode2.planner_server] GridBased plugin failed to plan from (1.84, 0.41) to (1.65, 0.55): "Failed to create plan with tolerance of: 0.050000"
- 203.184 [pode2.planner_server] [compute_path_to_pose] [ActionServer] Aborting handle.
- 203.185 [pode3.pode_fsm] state MOVING -> RECOVERING wait (self-recovery attempts used 1)
- 203.237 [recovery_probe] sim_time=203.240 robot=pode3 event=start episode=1 state=RECOVERING truth_x=0.182 truth_y=0.275 truth_yaw=-1.934 amcl_x=0.166 amcl_y=0.264 amcl_yaw=-1.916 err_m=0.020 yaw_err_deg=1.030 report_age_s=0.000
- 203.353 [pode2.global_costmap.global_costmap] KeepoutFilter: New filter mask arrived from /pode2/keepout_filter_mask topic. Updating old filter mask.
- 203.841 [pode3.pode_fsm] state RECOVERING -> MOVING  (self-recovery attempts used 0)
- 203.843 [recovery_probe] sim_time=203.844 robot=pode3 event=end episode=1 state=MOVING truth_x=0.182 truth_y=0.275 truth_yaw=-1.735 amcl_x=0.164 amcl_y=0.268 amcl_yaw=-1.714 err_m=0.020 yaw_err_deg=1.226 report_age_s=-0.008 next_state=MOVING duration_s=0.604 max_err_m=0.023
- 204.191 [pode2.planner_server] GridBased plugin failed to plan from (1.84, 0.41) to (1.65, 0.55): "Failed to create plan with tolerance of: 0.050000"
- 204.191 [pode2.planner_server] [compute_path_to_pose] [ActionServer] Aborting handle.
- 204.289 [pode2.pode_fsm] state RECOVERING -> BLOCKED  (self-recovery attempts used 1)
- 204.391 [recovery_probe] sim_time=204.392 robot=pode2 event=end episode=1 state=BLOCKED truth_x=1.826 truth_y=0.426 truth_yaw=-0.162 amcl_x=1.835 amcl_y=0.415 amcl_yaw=-0.153 err_m=0.014 yaw_err_deg=0.495 report_age_s=-0.008 next_state=BLOCKED duration_s=2.000 max_err_m=0.014
- 206.040 [recovery_probe] sim_time=206.040 robot=pode3 event=settled episode=1 state=IDLE truth_x=0.172 truth_y=0.228 truth_yaw=-1.877 amcl_x=0.154 amcl_y=0.216 amcl_yaw=-1.863 err_m=0.022 yaw_err_deg=0.828 report_age_s=0.008
- 206.392 [recovery_probe] sim_time=206.392 robot=pode2 event=settled episode=1 state=BLOCKED truth_x=1.826 truth_y=0.426 truth_yaw=-0.162 amcl_x=1.835 amcl_y=0.415 amcl_yaw=-0.153 err_m=0.014 yaw_err_deg=0.495 report_age_s=0.008
- 207.054 [sim_stand_in] pode1: dock OUTBOUND ok (5.7, -4.9) cm
- 209.245 [pode2.planner_server] GridBased plugin failed to plan from (1.84, 0.41) to (1.65, 0.55): "Failed to create plan with tolerance of: 0.050000"
- 209.245 [pode2.planner_server] [compute_path_to_pose] [ActionServer] Aborting handle.
- 209.429 [pode2.global_costmap.global_costmap] KeepoutFilter: New filter mask arrived from /pode2/keepout_filter_mask topic. Updating old filter mask.
- 210.183 [pode2.planner_server] GridBased plugin failed to plan from (1.84, 0.41) to (1.65, 0.55): "Failed to create plan with tolerance of: 0.050000"
- 210.183 [pode2.planner_server] [compute_path_to_pose] [ActionServer] Aborting handle.
- 210.358 [pode2.global_costmap.global_costmap] KeepoutFilter: New filter mask arrived from /pode2/keepout_filter_mask topic. Updating old filter mask.
- 211.184 [pode2.planner_server] GridBased plugin failed to plan from (1.84, 0.41) to (1.65, 0.55): "Failed to create plan with tolerance of: 0.050000"
- 211.184 [pode2.planner_server] [compute_path_to_pose] [ActionServer] Aborting handle.
- 211.244 [pode2.global_costmap.global_costmap] KeepoutFilter: New filter mask arrived from /pode2/keepout_filter_mask topic. Updating old filter mask.
- 212.178 [pode2.planner_server] GridBased plugin failed to plan from (1.84, 0.41) to (1.65, 0.55): "Failed to create plan with tolerance of: 0.050000"
- 212.178 [pode2.planner_server] [compute_path_to_pose] [ActionServer] Aborting handle.
- 214.415 [pode2.pode_fsm] goal ended: CANCELED
- 214.452 [pode2.bt_navigator_navigate_to_pose_rclcpp_node] Failed to get result for wait in node halt!
- 214.453 [pode2.pode_fsm] navigate_to_pose #8 canceled: 208 
- 216.521 [sim_stand_in] pode3: dock P-1 ok (2.2, 0.5) cm, min gap shelf 0.012 m wall 0.023 m
- 216.522 [sim_stand_in] PARK_DOCK robot=pode3 dock=P-1 ok=1 ex_cm=2.2 ey_cm=0.5 min_shelf_m=0.012 min_wall_m=0.023 body_r_m=0.085 why=-

## 보고된 장애물 점 확인

- 로봇 AMCL (1.8351, 0.4146, -8.8°)에서 보는 방향으로 곧게 가면 동쪽 벽 x 1.98에 0.147 m 뒤 (1.980, 0.392)에 닿는다. 점 (1.95, 0.39)은 벽에서 0.030 m, 로봇에서 0.118 m이다.
