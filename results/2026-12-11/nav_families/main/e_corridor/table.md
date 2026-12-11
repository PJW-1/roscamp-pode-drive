| 시나리오 | 컨트롤러 | 판 | 성공 | 시간 s (성공 판, 평균 ± SE) | 몸 여유 최소 m | 접촉 판 | BLOCKED | w 바뀜/분 | 각저크 RMS rad/s³ | 경로 오차 평균 m | 경로 오차 p95 m | CPU % | 주기 놓침 | 통로 밖 판 | 실시간 비 0.9 미만 판 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| e_corridor | RPP | 6 | 6/6 | 13.2 ± 0.1 | 0.086 | 0 | 0 | 44.8 | 31.2 | 0.006 | 0.013 | 13 | 0 | 0 | 0 |
| e_corridor | DWB | 6 | 6/6 | 13.2 ± 0.3 | 0.015 | 0 | 0 | 40.2 | 35.4 | 0.019 | 0.068 | 23 | 0 | 0 | 0 |
| e_corridor | MPPI A3g | 6 | 6/6 | 13.0 ± 0.1 | 0.066 | 0 | 0 | 17.7 | 20.6 | 0.007 | 0.018 | 15 | 0 | 0 | 0 |
| e_corridor | RL+shim | 6 | 6/6 | 12.8 ± 0.1 | 0.071 | 0 | 0 | 54.5 | 31.6 | 0.008 | 0.021 | 12 | 0 | 0 | 0 |
| e_corridor | RL | 6 | 6/6 | 12.1 ± 0.0 | 0.055 | 0 | 0 | 85.9 | 26.2 | 0.015 | 0.049 | 13 | 0 | 0 | 0 |

| 시나리오 | 컨트롤러 | 길 | 성공 | 시간 s | 달린 길 m | 라이다 최소 m | 몸 최소 거리 m | 도리도리 (판당, /분, /m) | 충돌 (합, /분, /m) | BLOCKED (합, /분, /m) | CPU % | cmd 간격 p95 ms |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| e_corridor | FollowPathGoal | 통로 | 6/6 | 13.2 ± 0.1 | 1.125 ± 0.007 | 0.139 ± 0.002 | 0.090 ± 0.002 | 10 ± 3 (44.8/분, 8.74/m) | 0 (0.0/분, 0.00/m) | 0 (0.0/분, 0.00/m) | 13 ± 1 | 52.0 ± 0.0 |
| e_corridor | FollowPathDWB | 통로 | 6/6 | 13.2 ± 0.7 | 1.163 ± 0.014 | 0.073 ± 0.004 | 0.021 ± 0.005 | 9 ± 5 (40.2/분, 7.60/m) | 0 (0.0/분, 0.00/m) | 0 (0.0/분, 0.00/m) | 23 ± 2 | 52.0 ± 0.0 |
| e_corridor | FollowPathMPPI_G_settle_A3_e_f_g | 통로 | 6/6 | 13.0 ± 0.3 | 1.129 ± 0.004 | 0.128 ± 0.009 | 0.080 ± 0.010 | 4 ± 1 (17.7/분, 3.40/m) | 0 (0.0/분, 0.00/m) | 0 (0.0/분, 0.00/m) | 15 ± 2 | 60.0 ± 0.0 |
| e_corridor | FollowPathRLShim | 통로 | 6/6 | 12.8 ± 0.2 | 1.138 ± 0.005 | 0.128 ± 0.003 | 0.076 ± 0.003 | 12 ± 2 (54.5/분, 10.25/m) | 0 (0.0/분, 0.00/m) | 0 (0.0/분, 0.00/m) | 12 ± 1 | 60.0 ± 0.0 |
| e_corridor | FollowPathRL | 통로 | 6/6 | 12.1 ± 0.1 | 1.164 ± 0.007 | 0.113 ± 0.004 | 0.060 ± 0.004 | 17 ± 2 (85.9/분, 14.89/m) | 0 (0.0/분, 0.00/m) | 0 (0.0/분, 0.00/m) | 13 ± 2 | 52.0 ± 0.0 |

| 시나리오 | 컨트롤러 | 길 | 첫 명령까지 s | 제자리 회전 s | 멈춤 s | 주행 s | 주행 중 평균 vx m/s |
|---|---|---|---|---|---|---|---|
| e_corridor | FollowPathGoal | 통로 | 0.0 ± 0.0 | 2.4 ± 0.1 | 0.4 ± 0.2 | 10.3 ± 0.1 | 0.110 ± 0.001 |
| e_corridor | FollowPathDWB | 통로 | 0.1 ± 0.0 | 0.5 ± 0.2 | 0.5 ± 0.8 | 12.0 ± 0.3 | 0.097 ± 0.002 |
| e_corridor | FollowPathMPPI_G_settle_A3_e_f_g | 통로 | 0.1 ± 0.1 | 2.8 ± 0.2 | 0.4 ± 0.1 | 9.7 ± 0.1 | 0.117 ± 0.001 |
| e_corridor | FollowPathRLShim | 통로 | 0.1 ± 0.0 | 2.5 ± 0.1 | 0.7 ± 0.1 | 9.5 ± 0.0 | 0.119 ± 0.000 |
| e_corridor | FollowPathRL | 통로 | 0.1 ± 0.0 | 0.7 ± 0.1 | 0.7 ± 0.0 | 10.7 ± 0.1 | 0.106 ± 0.001 |

| 시나리오 | 컨트롤러 | 통로 판 | 계획 경로 띠 안 | 실제 궤적 띠 안 | 출발 위치 오차 m (평균 ± sd, 최대) | 출발 방향 오차 ° (최대) | 옮긴 판 | 옮겨도 벗어난 판 | 다시 보낸 판 |
|---|---|---|---|---|---|---|---|---|---|
| e_corridor | FollowPathGoal | 6/6 | 6/6 | 6/6 | 0.000 ± 0.000, 0.000 | 0.0 | 5 | 0 | 0 |
| e_corridor | FollowPathDWB | 6/6 | 6/6 | 6/6 | 0.000 ± 0.000, 0.000 | 0.0 | 6 | 0 | 0 |
| e_corridor | FollowPathMPPI_G_settle_A3_e_f_g | 6/6 | 6/6 | 6/6 | 0.000 ± 0.000, 0.000 | 0.0 | 6 | 0 | 0 |
| e_corridor | FollowPathRLShim | 6/6 | 6/6 | 6/6 | 0.000 ± 0.000, 0.000 | 0.0 | 6 | 0 | 0 |
| e_corridor | FollowPathRL | 6/6 | 6/6 | 6/6 | 0.000 ± 0.000, 0.000 | 0.0 | 6 | 0 | 0 |

| 시나리오 | 차이 | 지표 | 평균 차이 ± 표준오차 | Welch t | 판 수 |
|---|---|---|---|---|---|
| e_corridor | RL - RPP | 시간 s | -1.05 ± 0.06 | t -17.4 | 6/6 |
| e_corridor | RL - RPP | 달린 길 m | 0.04 ± 0.00 | t 9.5 | 6/6 |
| e_corridor | RL - RPP | 몸 최소 거리 m | -0.03 ± 0.00 | t -16.5 | 6/6 |
| e_corridor | RL - RPP | 도리도리 /분 | 41.18 ± 6.44 | t 6.4 | 6/6 |
| e_corridor | RL - RPP | 주행 vx m/s | -0.00 ± 0.00 | t -7.2 | 6/6 |
| e_corridor | RL - DWB | 시간 s | -1.08 ± 0.29 | t -3.7 | 6/6 |
| e_corridor | RL - DWB | 달린 길 m | 0.00 ± 0.01 | t 0.2 | 6/6 |
| e_corridor | RL - DWB | 몸 최소 거리 m | 0.04 ± 0.00 | t 15.1 | 6/6 |
| e_corridor | RL - DWB | 도리도리 /분 | 45.74 ± 10.36 | t 4.4 | 6/6 |
| e_corridor | RL - DWB | 주행 vx m/s | 0.01 ± 0.00 | t 11.1 | 6/6 |
| e_corridor | RL - MPPI A3g | 시간 s | -0.88 ± 0.13 | t -6.9 | 6/6 |
| e_corridor | RL - MPPI A3g | 달린 길 m | 0.04 ± 0.00 | t 10.7 | 6/6 |
| e_corridor | RL - MPPI A3g | 몸 최소 거리 m | -0.02 ± 0.00 | t -4.8 | 6/6 |
| e_corridor | RL - MPPI A3g | 도리도리 /분 | 68.27 ± 3.99 | t 17.1 | 6/6 |
| e_corridor | RL - MPPI A3g | 주행 vx m/s | -0.01 ± 0.00 | t -18.3 | 6/6 |
| e_corridor | RL - RL+shim | 시간 s | -0.74 ± 0.07 | t -10.3 | 6/6 |
| e_corridor | RL - RL+shim | 달린 길 m | 0.03 ± 0.00 | t 7.5 | 6/6 |
| e_corridor | RL - RL+shim | 몸 최소 거리 m | -0.02 ± 0.00 | t -8.2 | 6/6 |
| e_corridor | RL - RL+shim | 도리도리 /분 | 31.46 ± 4.33 | t 7.3 | 6/6 |
| e_corridor | RL - RL+shim | 주행 vx m/s | -0.01 ± 0.00 | t -26.8 | 6/6 |
| e_corridor | RL+shim - RPP | 시간 s | -0.32 ± 0.08 | t -3.9 | 6/6 |
| e_corridor | RL+shim - RPP | 달린 길 m | 0.01 ± 0.00 | t 3.6 | 6/6 |
| e_corridor | RL+shim - RPP | 몸 최소 거리 m | -0.01 ± 0.00 | t -10.4 | 6/6 |
| e_corridor | RL+shim - RPP | 도리도리 /분 | 9.72 ± 6.35 | t 1.5 | 6/6 |
| e_corridor | RL+shim - RPP | 주행 vx m/s | 0.01 ± 0.00 | t 38.5 | 6/6 |
| e_corridor | RL+shim - DWB | 시간 s | -0.35 ± 0.30 | t -1.2 | 6/6 |
| e_corridor | RL+shim - DWB | 달린 길 m | -0.02 ± 0.01 | t -4.2 | 6/6 |
| e_corridor | RL+shim - DWB | 몸 최소 거리 m | 0.05 ± 0.00 | t 23.9 | 6/6 |
| e_corridor | RL+shim - DWB | 도리도리 /분 | 14.28 ± 10.31 | t 1.4 | 6/6 |
| e_corridor | RL+shim - DWB | 주행 vx m/s | 0.02 ± 0.00 | t 35.7 | 6/6 |
| e_corridor | RL+shim - MPPI A3g | 시간 s | -0.15 ± 0.14 | t -1.1 | 6/6 |
| e_corridor | RL+shim - MPPI A3g | 달린 길 m | 0.01 ± 0.00 | t 3.6 | 6/6 |
| e_corridor | RL+shim - MPPI A3g | 몸 최소 거리 m | -0.00 ± 0.00 | t -1.2 | 6/6 |
| e_corridor | RL+shim - MPPI A3g | 도리도리 /분 | 36.81 ± 3.85 | t 9.6 | 6/6 |
| e_corridor | RL+shim - MPPI A3g | 주행 vx m/s | 0.00 ± 0.00 | t 8.6 | 6/6 |
| e_corridor | MPPI A3g - RPP | 시간 s | -0.17 ± 0.13 | t -1.3 | 6/6 |
| e_corridor | MPPI A3g - RPP | 달린 길 m | 0.00 ± 0.00 | t 1.0 | 6/6 |
| e_corridor | MPPI A3g - RPP | 몸 최소 거리 m | -0.01 ± 0.00 | t -2.5 | 6/6 |
| e_corridor | MPPI A3g - RPP | 도리도리 /분 | -27.09 ± 6.12 | t -4.4 | 6/6 |
| e_corridor | MPPI A3g - RPP | 주행 vx m/s | 0.01 ± 0.00 | t 17.2 | 6/6 |
| e_corridor | MPPI A3g - DWB | 시간 s | -0.20 ± 0.32 | t -0.6 | 6/6 |
| e_corridor | MPPI A3g - DWB | 달린 길 m | -0.03 ± 0.01 | t -5.9 | 6/6 |
| e_corridor | MPPI A3g - DWB | 몸 최소 거리 m | 0.06 ± 0.00 | t 13.4 | 6/6 |
| e_corridor | MPPI A3g - DWB | 도리도리 /분 | -22.53 ± 10.17 | t -2.2 | 6/6 |
| e_corridor | MPPI A3g - DWB | 주행 vx m/s | 0.02 ± 0.00 | t 28.2 | 6/6 |
| e_corridor | DWB - RPP | 시간 s | 0.03 ± 0.30 | t 0.1 | 6/6 |
| e_corridor | DWB - RPP | 달린 길 m | 0.04 ± 0.01 | t 6.0 | 6/6 |
| e_corridor | DWB - RPP | 몸 최소 거리 m | -0.07 ± 0.00 | t -31.1 | 6/6 |
| e_corridor | DWB - RPP | 도리도리 /분 | -4.56 ± 11.35 | t -0.4 | 6/6 |
| e_corridor | DWB - RPP | 주행 vx m/s | -0.01 ± 0.00 | t -19.2 | 6/6 |

| 시나리오 | 차이(짝, 같은 반복 번호) | 시간 s 평균 ± SE | 짝 수 |
|---|---|---|---|
| e_corridor | DWB - RPP | 0.03 ± 0.30 | 6 |
| e_corridor | MPPI A3g - RPP | -0.17 ± 0.14 | 6 |
| e_corridor | RL+shim - RPP | -0.32 ± 0.05 | 6 |
| e_corridor | RL - RPP | -1.05 ± 0.06 | 6 |
