# spike_align: 1203_g_order3

- compute_ms 출처: 로봇 bag(로봇 수신 시각) · 호출 637개 · 구간 2개
  - 구간 0: 19:47:33.98 ~ 19:48:02.07 (28.1 s)
  - 구간 1: 19:48:50.44 ~ 19:49:04.45 (14.0 s)
- CPU 시각 t0 = 1796294777.04 (19:46:17.04), 방법 상관(모든 compute_ms 합 대 goal 스레드 CPU 합), 불확실 ±0.60 s
  - 범위 1796294775.94 ~ 1796294778.40
  - 상관: goal 스레드 6개 합, r=0.915, r≥최대-0.05 띠 1796294776.59 ~ 1796294777.64
- 로봇 bag 토픽: FollowPathMPPI/compute_ms, FollowPathMPPI_G/compute_ms, FollowPathMPPI_G/delay_comp_pred, amcl_pose, cmd_vel, controller_selector, local_costmap/costmap, local_costmap/published_footprint, navigate_to_pose/_action/status, odom, optimal_trajectory, particle_cloud, plan, plan_kept, scan, state, tf, tf_static, transformed_global_plan

## 50 ms 넘은 호출 (8개)

| 시각 | 구간 · 구간 안 s | ms | 보드 % (앞/그/뒤 초) | 컨테이너 % | goal 스레드 % | pode_fsm % | 그 밖 코어 % | 스레드 상위 | 사건(±1 s, 종류) |
|---|---|---|---|---|---|---|---|---|---|
| 19:47:40.24 | 0 · 6.27 | 60.8 | 98.1 (90/98/95) | 113 | 29 | 39 | 241 | component_conta/30973:20 pode_fsm_node/30532:13 component_conta/30969:9 | amcl, costmap, gap, log_controller_server, log_pinky_bringup, others_bump, plan, plan_kept |
| 19:47:41.05 | 0 · 7.07 | 102.9 | 98.1 (90/98/95) | 113 | 29 | 39 | 241 | component_conta/30973:20 pode_fsm_node/30532:13 component_conta/30969:9 | amcl, costmap, gap, log_controller_server, log_pinky_bringup, others_bump, plan, plan_kept |
| 19:47:41.16 | 0 · 7.18 | 60.9 | 94.6 (98/95/84) | 117 | 29 | 49 | 213 | pode_fsm_node/30532:19 component_conta/30973:18 pode_fsm_node/30533:14 | amcl, costmap, gap, log_controller_server, log_pinky_bringup, others_bump, plan, plan_kept |
| 19:47:56.86 | 0 · 22.88 | 52.6 | 93.3 (85/93/98) | 140 | 40 | 56 | 177 | component_conta/30973:28 pode_fsm_node/30533:21 pode_fsm_node/30532:18 | amcl, costmap, log_controller_server, others_bump, plan, plan_kept |
| 19:47:57.05 | 0 · 23.07 | 183.9 | 93.3 (85/93/98) | 140 | 40 | 56 | 177 | component_conta/30973:28 pode_fsm_node/30533:21 pode_fsm_node/30532:18 | amcl, costmap, log_controller_server, others_bump, plan, plan_kept, run_log |
| 19:47:57.21 | 0 · 23.23 | 100.9 | 98.4 (93/98/93) | 112 | 32 | 34 | 248 | component_conta/30973:23 component_conta/30969:9 pode_fsm_node/30532:9 | amcl, costmap, log_controller_server, others_bump, plan, plan_kept, run_log |
| 19:47:58.10 | 0 · 24.12 | 179.3 | 93.3 (98/93/84) | 119 | 30 | 59 | 195 | pode_fsm_node/30532:23 component_conta/30973:20 pode_fsm_node/30533:18 | amcl, costmap, log_controller_server, others_bump, plan, plan_kept, run_log |
| 19:47:58.23 | 0 · 24.26 | 61.1 | 93.3 (98/93/84) | 119 | 30 | 59 | 195 | pode_fsm_node/30532:23 component_conta/30973:20 pode_fsm_node/30533:18 | amcl, costmap, log_controller_server, others_bump, plan, plan_kept, run_log |

## 보드 CPU 97 % 넘은 초: 18 / 258줄 (기동 14 · G 구간 3 · 그 밖 1)

- 19:47:40.56 G구간 보드 98.1 % · 컨테이너 113 · pode_fsm 39 · 그 밖 241 · amcl, costmap, gap, log_controller_server, log_pinky_bringup, others_bump, plan, plan_kept
- 19:47:57.58 G구간 보드 98.4 % · 컨테이너 112 · pode_fsm 34 · 그 밖 248 · amcl, costmap, log_controller_server, others_bump, plan, plan_kept, run_log
- 19:49:04.59 G구간 보드 97.5 % · 컨테이너 109 · pode_fsm 45 · 그 밖 236 · amcl, costmap, fleet, g_leg, log_controller_server, log_pode_fsm, others_bump, plan, plan_kept, robot_state, run_log
- 19:50:32.62 그밖 보드 98.1 % · 컨테이너 0 · pode_fsm 14 · 그 밖 378 · others_bump
- 넘은 초의 '그 밖'(보드×4 - 컨테이너 - pode_fsm, 코어 %) 중앙값 280, 컨테이너 중앙값 52; 판 전체(감시 프로세스가 있는 줄) '그 밖' 중앙값 132

## '그 밖' 혹(판 중앙값 132 + 50 코어 % 이상, 붙은 초는 하나로): 16개

| 시작 | 초 수 | 그 밖 최대 | 보드 최대 | 앞 혹과 간격 s | G 구간 | 넘은 호출(±1 s) |
|---|---|---|---|---|---|---|
| 19:46:26.54 | 19 | 374 | 100 |  |  | 0 |
| 19:46:51.55 | 2 | 239 | 88 | 25.0 |  | 0 |
| 19:47:11.55 | 1 | 199 | 83 | 20.0 |  | 0 |
| 19:47:23.55 | 2 | 228 | 88 | 12.0 |  | 0 |
| 19:47:40.56 | 2 | 241 | 98 | 17.0 | 0 | 3 |
| 19:47:57.58 | 2 | 248 | 98 | 17.0 | 0 | 5 |
| 19:48:13.58 | 2 | 226 | 88 | 16.0 |  | 0 |
| 19:48:30.58 | 2 | 242 | 95 | 17.0 |  | 0 |
| 19:48:47.59 | 2 | 238 | 94 | 17.0 |  | 0 |
| 19:49:04.59 | 2 | 236 | 98 | 17.0 | 1 | 0 |
| 19:49:21.59 | 2 | 239 | 90 | 17.0 |  | 0 |
| 19:49:38.60 | 1 | 224 | 88 | 17.0 |  | 0 |
| 19:49:54.61 | 2 | 235 | 90 | 16.0 |  | 0 |
| 19:50:11.62 | 2 | 238 | 90 | 17.0 |  | 0 |
| 19:50:25.62 | 1 | 268 | 94 | 14.0 |  | 0 |
| 19:50:30.62 | 4 | 378 | 98 | 5.0 |  | 0 |

## 사건 종류별 동시 비율 (±1.0 s)

| 사건 | CPU 넘은 초 | 판 전체 초 | 넘은 호출 | 전체 호출 |
|---|---|---|---|---|
| amcl | 5/18 (28 %) | 83/248 (33 %) | 8/8 (100 %) | 554/637 (87 %) |
| bag_rec | 13/18 (72 %) | 19/248 (8 %) | 0/8 (0 %) | 0/637 (0 %) |
| costmap | 5/18 (28 %) | 231/248 (93 %) | 8/8 (100 %) | 637/637 (100 %) |
| fleet | 1/18 (6 %) | 53/248 (21 %) | 0/8 (0 %) | 144/637 (23 %) |
| fleet_cmd | 0/18 (0 %) | 31/248 (12 %) | 0/8 (0 %) | 52/637 (8 %) |
| fleet_in | 0/18 (0 %) | 52/248 (21 %) | 0/8 (0 %) | 213/637 (33 %) |
| fleet_other | 0/18 (0 %) | 9/248 (4 %) | 0/8 (0 %) | 0/637 (0 %) |
| g_leg | 1/18 (6 %) | 12/248 (5 %) | 0/8 (0 %) | 80/637 (13 %) |
| gap | 1/18 (6 %) | 6/248 (2 %) | 3/8 (38 %) | 37/637 (6 %) |
| log_cmd_watchdog | 3/18 (17 %) | 3/248 (1 %) | 0/8 (0 %) | 0/637 (0 %) |
| log_controller_server | 4/18 (22 %) | 46/248 (19 %) | 8/8 (100 %) | 386/637 (61 %) |
| log_other_node | 5/18 (28 %) | 5/248 (2 %) | 0/8 (0 %) | 0/637 (0 %) |
| log_pinky_bringup | 7/18 (39 %) | 9/248 (4 %) | 3/8 (38 %) | 36/637 (6 %) |
| log_pode_fsm | 3/18 (17 %) | 30/248 (12 %) | 0/8 (0 %) | 185/637 (29 %) |
| log_sllidar_node | 3/18 (17 %) | 3/248 (1 %) | 0/8 (0 %) | 0/637 (0 %) |
| nav_goal | 0/18 (0 %) | 12/248 (5 %) | 0/8 (0 %) | 34/637 (5 %) |
| others_bump | 18/18 (100 %) | 78/248 (31 %) | 8/8 (100 %) | 117/637 (18 %) |
| plan | 3/18 (17 %) | 53/248 (21 %) | 8/8 (100 %) | 637/637 (100 %) |
| plan_kept | 3/18 (17 %) | 53/248 (21 %) | 8/8 (100 %) | 637/637 (100 %) |
| robot_state | 1/18 (6 %) | 28/248 (11 %) | 0/8 (0 %) | 74/637 (12 %) |
| run_log | 2/18 (11 %) | 23/248 (9 %) | 4/8 (50 %) | 62/637 (10 %) |
| selector | 0/18 (0 %) | 3/248 (1 %) | 0/8 (0 %) | 0/637 (0 %) |
| timing_window | 0/18 (0 %) | 15/248 (6 %) | 0/8 (0 %) | 116/637 (18 %) |
