# 12-14 실물 1단계: RPP 한 바퀴 (pode2 혼자, C 8e95427a)

- 시각: 11:46:57 시작, 11:48:20 ~ 11:49:43 한 바퀴, 11:50 내림
- 로봇: pode2 (.201), P-1 북쪽, start.sh pode2 0.12 0.10 1.5708 0.12 (NAV_CTL 비움 = RPP), PLAN_KEEP · LOC_TRUST 기본
- 준비 2: SOURCE_COMMIT 8e95427a, kit_check 같음, pode_ps 스택 없음, 59.9 °C, throttled 0x0, 배터리 87.9 % 7.507 V
- 시작 판정: IDLE 29 s, G12 합격(6.8 s), G11 합격(P-1 score 1.00 / 39 beams)
- 파라미터: controller_plugins [FollowPath, FollowPathThrough, FollowPathReverse, FollowPathGoal], GridBased.plugin nav2_navfn_planner::NavfnPlanner, local inflation_radius 0.15
- bag: BAG_COSTMAP=1 BAG_MPPI_A3=g, 전역 · 지역 costmap 구독 확인. 로봇 ~/nav2fleet_real/bags/1214_rpp_lap (28 MB, 조각 1), PC $A3D/robot/1214_rpp_lap

| 줄 | 구간 | 결과 | 걸린 시간(goal 보냄 ~ 끝) | 끝 거리 m | 10 s 멈춤 |
|---|---|---|---|---|---|
| 0 | P-1 → O_OUT (자리 잡기) | SUCCEEDED | 8.1 s | - | 없음 |
| 1 | O_OUT → E-3 (trip) | SUCCEEDED | 13.9 s | 0.015 | 없음 |
| 2 | E-3 → Q2 (cart) | SUCCEEDED | 16.7 s | 0.041 | 없음 |
| 3 | Q2 → E-3 (return, 판정 밖) | SUCCEEDED | 17.5 s | 0.027 | 없음 |
| 4 | E-3 → O_OUT (trip) | SUCCEEDED | 9.3 s | 0.048 | 없음 |
| 5 | O_OUT → P-1 (돌아가기) | SUCCEEDED | 16.9 s | - | 없음 |

- 0.5 s 넘게 선 곳(odom)은 7번, 모두 goal 사이(앞 goal 끝 → 다음 goal 출발, 1.9 ~ 3.2 s)
- 판 뒤: 배터리 89.0 % 7.513 V, 68.1 °C, throttled 0x0
- 장애물(bag 전역 costmap에서 지도 · 금지 구역 밖 막힌 칸, 대략): (1.35, 0.09) 20 x 14 cm, (1.35, 0.33) 38 x 15 cm, (0.65, 0.37) 3 x 9 cm. 나머지는 벽 · 진열대 가장자리 어긋남으로 보임(사진으로 확인 필요)
- 기록: legs $A3D/runs/legs_1214_rpp_lap.csv, 요약 $A3D/summary/1214_rpp_lap_rpp.csv, 판정 ~/real_1214/judge.log
- $A3D = ~/ros2camp/wt/mppi-a3-real-1210/results/2026-12-10/mppi_a3_real
