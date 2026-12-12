커밋: 헤드리스 `09793918e5b816a30f8aa3c78be505c0d9b9267d`, Gazebo `09793918e5b816a30f8aa3c78be505c0d9b9267d`

| 항목 | 내용 | 판정 | 근거 |
|---|---|---|---|
| R0 | 프로필 | 합격 | {'test_robots': True, 'test_fleet': True, 'params': True} diff {'clean_edge_every': [0, 1], 'clean_edge_corner_radius_m': [0, 0.12], 'clean_max_laps': [0, 1]} |
| R1 | 빌드 | 합격 | build rc=0 packages=23 failed_pkgs=0 Summary: 23 packages finished [2min 45s] |
| R2 | 전체 시험 | 불합격 | {'passed': 6840, 'skipped': 52, 'failed': 4}, 알려진 실패 2, 환경 0, 다시 돈 것 [(['fleet_manager', 'test.test_mode_wiring', 'test_dispatch_is_closed_until_the_system_mode_comes_and_pode_waits_follow_their_mode'], 'passed'), (['tools_test', 'test.test_coverage_report', 'test_sim_record_adds_truth_and_clock_to_the_real_topics'], 'failed')] |
| R3 | 팀 시나리오(G3) | 합격 | 시나리오 19개, 첫 판 실패 [] |
| R4 | 수동 출고(G5) | 불합격 | take_full False, lock False, put_empty False |
| R5 | Gazebo 운반 왕복 | 합격 | 판 1: 까닭 [], 기록 {"duration_s": 225.60000000000002, "rtf": 0.973, "safety": {"early": 0, "near": 0, "min_gap_m": 0.22367099796975828, "min_release_m": 0.1075171794651657}, "dock_d1_not_applicable": false, "dock": {"docked": {"WORK": 8, "OUTBOUND": 8}, "dock_front": {}, "dock_failed": 0, "robot_isolated": 0, "goal_re |
| R6 | Gazebo H4 | 합격 | 판 1: 까닭 [], 기록 {"cleaner_o_in_s": 87.8, "o_in_sum_item": true, "orders_shipped": 8, "rtf": 1.0, "wall_shelf_gap_m": 0.024, "met": false, "q2_gap_m": 0.1273, "whole_run_min_gap_m": 0.0907, "dock_d1_not_applicable": false, "dock": {"docked": {"WORK": 8, "OUTBOUND": 8}, "dock_front": {}, "dock_failed": 0, "robot_isol |
| R7 | Gazebo 청소 칸 | 합격 | 판 1: 까닭 [], 기록 {"min_gap_outer_wall_m": 0.017744521957020476, "min_gap_shelf_m": 0.043095883902853016, "laps_end_after_s": 166.7, "wall_s": 268, "rtf": 1.0010297800526204, "clean_edge_done": ["lap 1: 4/4 edge legs, skipped []"], "clean_laps_end": ["1 laps done, stays at P-1"], "clean_stuck": 0}; 판 2: 까닭 [], 기록 {"min_gap_outer_wall_m": 0.015546458653856066, "min_gap_shelf_m": 0.03799153814650675, "laps_end_after_s": 164.3, "wall_s": 267, "rtf": 0.9999831901268623, "clean_edge_done": ["lap 1: 4/4 edge legs, skipped []"], "clean_laps_end": ["1 laps done, stays at P-1"], "clean_stuck": 0} |

**release 회귀: 불합격** (R0 ~ R7 모두 합격일 때만 합격. 시간 항목과 launch 끝 코드는 판정하지 않음)
