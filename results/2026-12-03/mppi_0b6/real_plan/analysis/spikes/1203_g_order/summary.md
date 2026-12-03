# spike_align: 1203_g_order

- compute_ms 출처: 로봇 bag(로봇 수신 시각) · 호출 246개 · 구간 1개
  - 구간 0: 19:36:56.70 ~ 19:37:09.26 (12.6 s)
- CPU 시각 t0 = 1796294140.75 (19:35:40.75), 방법 상관(모든 compute_ms 합 대 goal 스레드 CPU 합), 불확실 ±1.30 s
  - 범위 1796294138.95 ~ 1796294141.11
  - 상관: goal 스레드 3개 합, r=0.958, r≥최대-0.05 띠 1796294139.45 ~ 1796294141.45
- 로봇 bag 토픽: FollowPathMPPI/compute_ms, FollowPathMPPI_G/compute_ms, FollowPathMPPI_G/delay_comp_pred, amcl_pose, cmd_vel, controller_selector, local_costmap/costmap, local_costmap/published_footprint, navigate_to_pose/_action/status, odom, optimal_trajectory, particle_cloud, plan, plan_kept, scan, state, tf, tf_static, transformed_global_plan

## 50 ms 넘은 호출 (4개)

| 시각 | 구간 · 구간 안 s | ms | 보드 % (앞/그/뒤 초) | 컨테이너 % | goal 스레드 % | pode_fsm % | 그 밖 코어 % | 스레드 상위 | 사건(±1 s, 종류) |
|---|---|---|---|---|---|---|---|---|---|
| 19:37:02.65 | 0 · 5.96 | 66.4 | 88.1 (88/88/96) | 145 | 33 | 68 | 139 | pode_fsm_node/23046:28 component_conta/23496:20 pode_fsm_node/23045:18 | amcl, costmap, log_controller_server, others_bump, plan, plan_kept |
| 19:37:03.05 | 0 · 6.35 | 65.3 | 96.3 (88/96/99) | 128 | 29 | 49 | 208 | component_conta/23496:19 pode_fsm_node/23045:16 pode_fsm_node/23046:13 | amcl, costmap, log_controller_server, others_bump, plan, plan_kept |
| 19:37:03.18 | 0 · 6.48 | 83.8 | 96.3 (88/96/99) | 128 | 29 | 49 | 208 | component_conta/23496:19 pode_fsm_node/23045:16 pode_fsm_node/23046:13 | amcl, costmap, log_controller_server, others_bump, plan, plan_kept |
| 19:37:04.16 | 0 · 7.46 | 69.4 | 99.3 (96/99/90) | 119 | 28 | 48 | 230 | pode_fsm_node/23045:18 component_conta/23496:17 pode_fsm_node/23046:12 | amcl, costmap, fleet_in, log_controller_server, others_bump, plan, plan_kept |

## 보드 CPU 97 % 넘은 초: 17 / 141줄 (기동 13 · G 구간 1 · 그 밖 3)

- 19:37:04.29 G구간 보드 99.3 % · 컨테이너 119 · pode_fsm 48 · 그 밖 230 · amcl, costmap, fleet_in, log_controller_server, others_bump, plan, plan_kept
- 19:37:34.30 그밖 보드 100.0 % · 컨테이너 57 · pode_fsm 21 · 그 밖 322 · costmap, others_bump
- 19:37:35.30 그밖 보드 100.0 % · 컨테이너 58 · pode_fsm 16 · 그 밖 326 · costmap, others_bump
- 19:37:36.30 그밖 보드 100.0 % · 컨테이너 0 · pode_fsm 0 · 그 밖 400 · costmap, others_bump
- 넘은 초의 '그 밖'(보드×4 - 컨테이너 - pode_fsm, 코어 %) 중앙값 304, 컨테이너 중앙값 46; 판 전체(감시 프로세스가 있는 줄) '그 밖' 중앙값 138

## '그 밖' 혹(판 중앙값 138 + 50 코어 % 이상, 붙은 초는 하나로): 7개

| 시작 | 초 수 | 그 밖 최대 | 보드 최대 | 앞 혹과 간격 s | G 구간 | 넘은 호출(±1 s) |
|---|---|---|---|---|---|---|
| 19:35:50.25 | 18 | 333 | 100 |  |  | 0 |
| 19:36:14.27 | 1 | 235 | 89 | 24.0 |  | 0 |
| 19:36:35.28 | 1 | 247 | 94 | 21.0 |  | 0 |
| 19:36:47.28 | 1 | 224 | 89 | 12.0 |  | 0 |
| 19:37:03.29 | 2 | 230 | 99 | 16.0 | 0 | 4 |
| 19:37:20.29 | 2 | 263 | 93 | 17.0 |  | 0 |
| 19:37:33.30 | 3 | 326 | 100 | 13.0 |  | 0 |

## 사건 종류별 동시 비율 (±1.0 s)

| 사건 | CPU 넘은 초 | 판 전체 초 | 넘은 호출 | 전체 호출 |
|---|---|---|---|---|
| amcl | 4/17 (24 %) | 26/106 (25 %) | 4/4 (100 %) | 246/246 (100 %) |
| bag_rec | 12/17 (71 %) | 17/106 (16 %) | 0/4 (0 %) | 0/246 (0 %) |
| costmap | 5/17 (29 %) | 93/106 (88 %) | 4/4 (100 %) | 246/246 (100 %) |
| fleet | 0/17 (0 %) | 19/106 (18 %) | 0/4 (0 %) | 56/246 (23 %) |
| fleet_cmd | 0/17 (0 %) | 14/106 (13 %) | 0/4 (0 %) | 56/246 (23 %) |
| fleet_in | 1/17 (6 %) | 16/106 (15 %) | 1/4 (25 %) | 92/246 (37 %) |
| fleet_other | 0/17 (0 %) | 6/106 (6 %) | 0/4 (0 %) | 0/246 (0 %) |
| g_leg | 0/17 (0 %) | 6/106 (6 %) | 0/4 (0 %) | 41/246 (17 %) |
| gap | 3/17 (18 %) | 3/106 (3 %) | 0/4 (0 %) | 0/246 (0 %) |
| log_cmd_watchdog | 3/17 (18 %) | 3/106 (3 %) | 0/4 (0 %) | 0/246 (0 %) |
| log_controller_server | 2/17 (12 %) | 14/106 (13 %) | 4/4 (100 %) | 132/246 (54 %) |
| log_other_node | 5/17 (29 %) | 8/106 (8 %) | 0/4 (0 %) | 20/246 (8 %) |
| log_pinky_bringup | 6/17 (35 %) | 6/106 (6 %) | 0/4 (0 %) | 0/246 (0 %) |
| log_pode_fsm | 3/17 (18 %) | 11/106 (10 %) | 0/4 (0 %) | 54/246 (22 %) |
| log_sllidar_node | 2/17 (12 %) | 2/106 (2 %) | 0/4 (0 %) | 0/246 (0 %) |
| nav_goal | 0/17 (0 %) | 6/106 (6 %) | 0/4 (0 %) | 21/246 (9 %) |
| others_bump | 17/17 (100 %) | 40/106 (38 %) | 4/4 (100 %) | 55/246 (22 %) |
| plan | 1/17 (6 %) | 17/106 (16 %) | 4/4 (100 %) | 246/246 (100 %) |
| plan_kept | 1/17 (6 %) | 17/106 (16 %) | 4/4 (100 %) | 246/246 (100 %) |
| robot_state | 0/17 (0 %) | 6/106 (6 %) | 0/4 (0 %) | 0/246 (0 %) |
| run_log | 0/17 (0 %) | 20/106 (19 %) | 0/4 (0 %) | 7/246 (3 %) |
| selector | 0/17 (0 %) | 3/106 (3 %) | 0/4 (0 %) | 0/246 (0 %) |
| timing_window | 0/17 (0 %) | 6/106 (6 %) | 0/4 (0 %) | 61/246 (25 %) |
