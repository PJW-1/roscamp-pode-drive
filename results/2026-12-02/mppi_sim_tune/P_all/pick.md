# P 칸 판정 (c_moving · f_cart 10판, 응답 노드)

명령: `tools/nav_bench/tune_pick.py SAME|LOOPS|PARTS ... -- P_c_moving/tune_legs.csv P_f_cart/tune_legs.csv`

## L1 기준 "같다"(성공 −1판 이내, 접촉 판 늘지 않음, 시간 2 SE)

| 장면 | 구간 | controller | 성공 | 접촉 판 | 10 s 멈춤 구간 | 시간 차이 vs 기준 s (2 SE) [쓴 판] | 시간 규칙 | 경로 이탈 m (평균, 최대) | 같다(성공 · 접촉 · 시간, 10판) |
|---|---|---|---|---|---|---|---|---|---|
| c_moving | - | FollowPathMPPI_S_open | 8/10 (기준 10/10) | 3 (기준 0) | 2 | - [0/0] | X | 0.034, 0.185 | 판정 불가(시간 판 부족) |
| c_moving | - | FollowPathMPPI_S_open_P_follow10 | 10/10 (기준 10/10) | 2 (기준 0) | 0 | - [0/0] | X | 0.022, 0.129 | 판정 불가(시간 판 부족) |
| c_moving | - | FollowPathMPPI_S_open_P_align7 | 9/10 (기준 10/10) | 3 (기준 0) | 2 | - [0/0] | X | 0.023, 0.148 | 판정 불가(시간 판 부족) |
| c_moving | - | FollowPathMPPI_S_open_P_angle5 | 7/10 (기준 10/10) | 5 (기준 0) | 2 | - [0/0] | X | 0.021, 0.142 | 판정 불가(시간 판 부족) |
| c_moving | - | FollowPathMPPI_S_open_P_cost2 | 9/10 (기준 10/10) | 2 (기준 0) | 1 | - [0/0] | X | 0.023, 0.150 | 판정 불가(시간 판 부족) |
| f_cart | - | FollowPathMPPI_S_open | 10/10 (기준 9/10) | 0 (기준 0) | 0 | -3.4 (3.3) [7/6]; 옛 기준 - [0/0] | O | 0.018, 0.114 | O |
| f_cart | - | FollowPathMPPI_S_open_P_follow10 | 10/10 (기준 9/10) | 0 (기준 0) | 0 | -2.8 (3.6) [8/6]; 옛 기준 - [0/0] | O | 0.017, 0.121 | O |
| f_cart | - | FollowPathMPPI_S_open_P_align7 | 10/10 (기준 9/10) | 0 (기준 0) | 0 | -0.2 (6.3) [6/6]; 옛 기준 - [0/0] | O | 0.018, 0.118 | O |
| f_cart | - | FollowPathMPPI_S_open_P_angle5 | 10/10 (기준 9/10) | 1 (기준 0) | 0 | -4.0 (3.2) [6/6]; 옛 기준 - [0/0] | O | 0.017, 0.126 | X |
| f_cart | - | FollowPathMPPI_S_open_P_cost2 | 10/10 (기준 9/10) | 0 (기준 0) | 5 | +1.4 (5.4) [6/6]; 옛 기준 - [0/0] | O | 0.016, 0.126 | O |

## RPP 기준(시간은 참고)

| 장면 | 구간 | controller | 성공 | 접촉 판 | 10 s 멈춤 구간 | 시간 차이 vs 기준 s (2 SE) [쓴 판] | 시간 규칙 | 경로 이탈 m (평균, 최대) | 같다(성공 · 접촉, 10판. 시간은 참고) |
|---|---|---|---|---|---|---|---|---|---|
| c_moving | - | FollowPathMPPI_L1 | 10/10 (기준 10/10) | 0 (기준 0) | 0 | - [0/0] | X | 0.020, 0.129 | O |
| c_moving | - | FollowPathMPPI_S_open | 8/10 (기준 10/10) | 3 (기준 0) | 2 | - [0/0] | X | 0.034, 0.185 | X |
| c_moving | - | FollowPathMPPI_S_open_P_follow10 | 10/10 (기준 10/10) | 2 (기준 0) | 0 | - [0/0] | X | 0.022, 0.129 | X |
| c_moving | - | FollowPathMPPI_S_open_P_align7 | 9/10 (기준 10/10) | 3 (기준 0) | 2 | - [0/0] | X | 0.023, 0.148 | X |
| c_moving | - | FollowPathMPPI_S_open_P_angle5 | 7/10 (기준 10/10) | 5 (기준 0) | 2 | - [0/0] | X | 0.021, 0.142 | X |
| c_moving | - | FollowPathMPPI_S_open_P_cost2 | 9/10 (기준 10/10) | 2 (기준 0) | 1 | - [0/0] | X | 0.023, 0.150 | X |
| f_cart | - | FollowPathMPPI_L1 | 9/10 (기준 10/10) | 0 (기준 0) | 1 | +4.7 (2.6) [6/8]; 옛 기준 - [0/1] | X | 0.016, 0.105 | O |
| f_cart | - | FollowPathMPPI_S_open | 10/10 (기준 10/10) | 0 (기준 0) | 0 | +1.3 (2.7) [7/8]; 옛 기준 - [0/1] | O | 0.018, 0.114 | O |
| f_cart | - | FollowPathMPPI_S_open_P_follow10 | 10/10 (기준 10/10) | 0 (기준 0) | 0 | +2.0 (3.1) [8/8]; 옛 기준 - [0/1] | O | 0.017, 0.121 | O |
| f_cart | - | FollowPathMPPI_S_open_P_align7 | 10/10 (기준 10/10) | 0 (기준 0) | 0 | +4.5 (6.0) [6/8]; 옛 기준 - [0/1] | O | 0.018, 0.118 | O |
| f_cart | - | FollowPathMPPI_S_open_P_angle5 | 10/10 (기준 10/10) | 1 (기준 0) | 0 | +0.8 (2.5) [6/8]; 옛 기준 - [0/1] | O | 0.017, 0.126 | X |
| f_cart | - | FollowPathMPPI_S_open_P_cost2 | 10/10 (기준 10/10) | 0 (기준 0) | 5 | +6.1 (5.0) [6/8]; 옛 기준 - [0/1] | X | 0.016, 0.126 | O |

## 주기 놓침(실시간 비 0.9 이상 구간)

| 장면 | controller | 놓침 수 / 구간 수 (실시간 비 ≥ 0.9) | RPP 놓침 수 / 구간 수 | 느린 구간 (RPP) | RPP보다 많지 않다 |
|---|---|---|---|---|---|
| c_moving | FollowPathMPPI_L1 | 0 / 10 | 0 / 10 | 0 (0) | O |
| c_moving | FollowPathMPPI_S_open | 6 / 9 | 0 / 10 | 1 (0) | X |
| c_moving | FollowPathMPPI_S_open_P_follow10 | 0 / 10 | 0 / 10 | 0 (0) | O |
| c_moving | FollowPathMPPI_S_open_P_align7 | 0 / 10 | 0 / 10 | 0 (0) | O |
| c_moving | FollowPathMPPI_S_open_P_angle5 | 0 / 9 | 0 / 10 | 1 (0) | O |
| c_moving | FollowPathMPPI_S_open_P_cost2 | 0 / 10 | 0 / 10 | 0 (0) | O |
| f_cart | FollowPathMPPI_L1 | 2 / 10 | 0 / 10 | 0 (0) | X |
| f_cart | FollowPathMPPI_S_open | 0 / 10 | 0 / 10 | 0 (0) | O |
| f_cart | FollowPathMPPI_S_open_P_follow10 | 0 / 10 | 0 / 10 | 0 (0) | O |
| f_cart | FollowPathMPPI_S_open_P_align7 | 0 / 10 | 0 / 10 | 0 (0) | O |
| f_cart | FollowPathMPPI_S_open_P_angle5 | 0 / 10 | 0 / 10 | 0 (0) | O |
| f_cart | FollowPathMPPI_S_open_P_cost2 | 5 / 10 | 0 / 10 | 0 (0) | X |

## 구간 시간 나눔(성공 구간 평균)

| 장면 | 구간 | controller | 시간 s | 회전 s | 정지 s | 주행 s | 주행 속도 m/s | 경로 길이 m | 재개입 s | 경로 이탈 m (평균, 최대) |
|---|---|---|---|---|---|---|---|---|---|---|
| c_moving | - | FollowPathGoal | 25.2 | 8.0 | 0.9 | 16.3 | 0.11 | 1.83 | - | 0.015, 0.150 |
| c_moving | - | FollowPathMPPI_L1 | 35.3 | 11.7 | 4.6 | 19.0 | 0.10 | 1.83 | 9.06 | 0.020, 0.129 |
| c_moving | - | FollowPathMPPI_S_open | 35.7 | 13.4 | 2.6 | 19.7 | 0.10 | 1.89 | 10.46 | 0.021, 0.116 |
| c_moving | - | FollowPathMPPI_S_open_P_follow10 | 31.2 | 10.4 | 2.2 | 18.6 | 0.10 | 1.82 | 7.15 | 0.022, 0.129 |
| c_moving | - | FollowPathMPPI_S_open_P_align7 | 38.5 | 14.6 | 3.2 | 20.6 | 0.09 | 1.88 | 12.14 | 0.021, 0.146 |
| c_moving | - | FollowPathMPPI_S_open_P_angle5 | 34.8 | 12.1 | 2.8 | 19.9 | 0.09 | 1.90 | 8.75 | 0.021, 0.142 |
| c_moving | - | FollowPathMPPI_S_open_P_cost2 | 31.4 | 10.5 | 1.9 | 19.0 | 0.10 | 1.85 | 6.97 | 0.021, 0.150 |
| f_cart | - | FollowPathGoal | 18.0 | 5.3 | 0.8 | 11.9 | 0.11 | 1.31 | - | 0.012, 0.148 |
| f_cart | - | FollowPathMPPI_L1 | 25.1 | 7.7 | 3.3 | 14.1 | 0.10 | 1.38 | 5.57 | 0.016, 0.105 |
| f_cart | - | FollowPathMPPI_S_open | 22.7 | 7.1 | 1.5 | 14.0 | 0.10 | 1.36 | 5.09 | 0.018, 0.114 |
| f_cart | - | FollowPathMPPI_S_open_P_follow10 | 22.0 | 7.1 | 1.5 | 13.4 | 0.10 | 1.31 | 4.75 | 0.017, 0.121 |
| f_cart | - | FollowPathMPPI_S_open_P_align7 | 26.7 | 9.3 | 2.1 | 15.3 | 0.10 | 1.46 | 7.06 | 0.018, 0.118 |
| f_cart | - | FollowPathMPPI_S_open_P_angle5 | 24.9 | 8.1 | 1.6 | 15.2 | 0.10 | 1.47 | 5.66 | 0.017, 0.126 |
| f_cart | - | FollowPathMPPI_S_open_P_cost2 | 28.9 | 8.7 | 2.1 | 18.0 | 0.08 | 1.51 | 4.89 | 0.016, 0.126 |

## oe3 후속 판(F_oe3_P: S_open · P_follow10 · P_align7, 10판; RPP · L1 줄은 S 칸)

RPP 회전 3.79 s/구간, L1 재개입 6.01 s/구간, L1 접촉 판 0, 기준 줄(RPP · L1) 두 방향 10판 O
| 후보 | 성공(두 방향 10판) | 회전 s (≤ RPP+0.5) | 시간 차이 vs RPP s (2 SE) | 접촉 판 (L1 이하) | 10 s 멈춤 구간 | 재개입 s (≤ L1/2) | 통과(시간 뺌) |
|---|---|---|---|---|---|---|---|
| FollowPathMPPI_L1 | 20/20 O | 7.41 X | to_e3 +6.9 (2.5), to_oout +8.6 (2.4) X | 0 O | 0 O | 6.01 X | (기준) |
| FollowPathMPPI_S_open | 20/20 O | 5.59 X | to_e3 +2.9 (2.7), to_oout +3.7 (1.2) X | 0 O | 1 X | 3.12 X | X |
| FollowPathMPPI_S_open_P_follow10 | 20/20 O | 5.27 X | to_e3 +1.8 (0.9), to_oout +2.9 (1.7) X | 0 O | 0 O | 2.31 O | X |
| FollowPathMPPI_S_open_P_align7 | 20/20 O | 6.53 X | to_e3 +4.2 (0.8), to_oout +4.5 (1.3) X | 0 O | 0 O | 4.29 X | X |

통과: 없음

| 장면 | 구간 | controller | 시간 s | 회전 s | 정지 s | 주행 s | 주행 속도 m/s | 경로 길이 m | 재개입 s | 경로 이탈 m (평균, 최대) |
|---|---|---|---|---|---|---|---|---|---|---|
| oe3 | to_e3 | FollowPathMPPI_S_open | 13.7 | 5.7 | 1.6 | 6.4 | 0.10 | 0.60 | 2.95 | 0.014, 0.061 |
| oe3 | to_e3 | FollowPathMPPI_S_open_P_follow10 | 12.7 | 5.6 | 1.0 | 6.1 | 0.10 | 0.60 | 2.26 | 0.015, 0.073 |
| oe3 | to_e3 | FollowPathMPPI_S_open_P_align7 | 15.0 | 7.1 | 1.5 | 6.3 | 0.10 | 0.62 | 4.56 | 0.014, 0.072 |
| oe3 | to_oout | FollowPathMPPI_S_open | 12.4 | 5.5 | 1.4 | 5.4 | 0.10 | 0.54 | 3.28 | 0.019, 0.061 |
| oe3 | to_oout | FollowPathMPPI_S_open_P_follow10 | 11.6 | 4.9 | 0.9 | 5.7 | 0.10 | 0.54 | 2.35 | 0.018, 0.071 |
| oe3 | to_oout | FollowPathMPPI_S_open_P_align7 | 13.1 | 6.0 | 1.5 | 5.6 | 0.10 | 0.54 | 4.01 | 0.018, 0.076 |
