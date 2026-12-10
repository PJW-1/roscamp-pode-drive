# 최종 칸 판정: 바탕 S_open (10판, 응답 노드)

줄 출처: oe3 = S 칸(S_all), e3_side = F_e3side(RPP · S_open) + G_def_on(L1), e3_box = F_e3box, c_moving · f_cart = P 칸.
e3_side는 G 규칙 값(성공, 끝 ≤ 0.05 m, 10 s 멈춤 0, 끝 yaw ≤ 0.12 rad)으로도 본다: results.md 최종 절.

## oe3: S 규칙(RPP 대비 시간은 참고)

RPP 회전 3.79 s/구간, L1 재개입 6.01 s/구간, L1 접촉 판 0, 기준 줄(RPP · L1) 두 방향 10판 O
| 후보 | 성공(두 방향 10판) | 회전 s (≤ RPP+0.5) | 시간 차이 vs RPP s (2 SE) | 접촉 판 (L1 이하) | 10 s 멈춤 구간 | 재개입 s (≤ L1/2) | 통과(시간 뺌) |
|---|---|---|---|---|---|---|---|
| FollowPathMPPI_L1 | 20/20 O | 7.41 X | to_e3 +6.9 (2.5), to_oout +8.6 (2.4) X | 0 O | 0 O | 6.01 X | (기준) |
| FollowPathMPPI_S_open | 20/20 O | 6.36 X | to_e3 +3.5 (0.8), to_oout +4.8 (1.1) X | 0 O | 0 O | 3.70 X | X |

통과: 없음

## L1 기준 "같다"

| 장면 | 구간 | controller | 성공 | 접촉 판 | 10 s 멈춤 구간 | 시간 차이 vs 기준 s (2 SE) [쓴 판] | 시간 규칙 | 경로 이탈 m (평균, 최대) | 같다(성공 · 접촉 · 시간, 10판) |
|---|---|---|---|---|---|---|---|---|---|
| oe3 | to_e3 | FollowPathMPPI_S_open | 10/10 (기준 10/10) | 0 (기준 0) | 0 | -3.4 (2.7) [10/10] | O | 0.013, 0.052 | O |
| oe3 | to_oout | FollowPathMPPI_S_open | 10/10 (기준 10/10) | 0 (기준 0) | 0 | -3.8 (2.7) [10/10] | O | 0.017, 0.073 | O |
| e3_side | side5 | FollowPathMPPI_S_open | 10/10 (기준 10/10) | 0 (기준 0) | 0 | -1.0 (1.2) [10/10] | O | 0.009, 0.028 | O |
| e3_side | side7 | FollowPathMPPI_S_open | 10/10 (기준 10/10) | 0 (기준 0) | 0 | +0.0 (1.2) [10/10] | O | 0.010, 0.037 | O |
| e3_side | side9 | FollowPathMPPI_S_open | 10/10 (기준 10/10) | 0 (기준 0) | 0 | -2.1 (1.5) [10/10] | O | 0.012, 0.037 | O |
| e3_box | to_e3 | FollowPathMPPI_S_open | 10/10 (기준 10/10) | 0 (기준 0) | 0 | -3.9 (2.2) [10/10] | O | 0.017, 0.071 | O |
| e3_box | to_oout | FollowPathMPPI_S_open | 10/10 (기준 10/10) | 2 (기준 0) | 0 | -1.3 (2.6) [10/10] | O | 0.022, 0.101 | X |
| c_moving | - | FollowPathMPPI_S_open | 8/10 (기준 10/10) | 3 (기준 0) | 2 | - [0/0] | X | 0.034, 0.185 | 판정 불가(시간 판 부족) |
| f_cart | - | FollowPathMPPI_S_open | 10/10 (기준 9/10) | 0 (기준 0) | 0 | -3.4 (3.3) [7/6]; 옛 기준 - [0/0] | O | 0.018, 0.114 | O |

## RPP 기준(시간은 참고)

| 장면 | 구간 | controller | 성공 | 접촉 판 | 10 s 멈춤 구간 | 시간 차이 vs 기준 s (2 SE) [쓴 판] | 시간 규칙 | 경로 이탈 m (평균, 최대) | 같다(성공 · 접촉, 10판. 시간은 참고) |
|---|---|---|---|---|---|---|---|---|---|
| oe3 | to_e3 | FollowPathMPPI_L1 | 10/10 (기준 10/10) | 0 (기준 0) | 0 | +6.9 (2.5) [10/10] | X | 0.013, 0.067 | O |
| oe3 | to_e3 | FollowPathMPPI_S_open | 10/10 (기준 10/10) | 0 (기준 0) | 0 | +3.5 (0.8) [10/10] | X | 0.013, 0.052 | O |
| oe3 | to_oout | FollowPathMPPI_L1 | 10/10 (기준 10/10) | 0 (기준 0) | 0 | +8.6 (2.4) [10/10] | X | 0.017, 0.066 | O |
| oe3 | to_oout | FollowPathMPPI_S_open | 10/10 (기준 10/10) | 0 (기준 0) | 0 | +4.8 (1.1) [10/10] | X | 0.017, 0.073 | O |
| e3_side | side5 | FollowPathMPPI_L1 | 10/10 (기준 10/10) | 0 (기준 0) | 0 | +0.9 (1.0) [10/10] | O | 0.007, 0.020 | O |
| e3_side | side5 | FollowPathMPPI_S_open | 10/10 (기준 10/10) | 0 (기준 0) | 0 | -0.1 (0.7) [10/10] | O | 0.009, 0.028 | O |
| e3_side | side7 | FollowPathMPPI_L1 | 10/10 (기준 10/10) | 0 (기준 0) | 0 | +1.5 (0.9) [10/10] | X | 0.010, 0.024 | O |
| e3_side | side7 | FollowPathMPPI_S_open | 10/10 (기준 10/10) | 0 (기준 0) | 0 | +1.5 (0.9) [10/10] | X | 0.010, 0.037 | O |
| e3_side | side9 | FollowPathMPPI_L1 | 10/10 (기준 10/10) | 0 (기준 0) | 0 | +2.0 (1.4) [10/10] | X | 0.009, 0.036 | O |
| e3_side | side9 | FollowPathMPPI_S_open | 10/10 (기준 10/10) | 0 (기준 0) | 0 | -0.1 (0.6) [10/10] | O | 0.012, 0.037 | O |
| e3_box | to_e3 | FollowPathMPPI_L1 | 10/10 (기준 10/10) | 0 (기준 0) | 0 | +6.5 (2.1) [10/10] | X | 0.017, 0.078 | O |
| e3_box | to_e3 | FollowPathMPPI_S_open | 10/10 (기준 10/10) | 0 (기준 0) | 0 | +2.6 (1.0) [10/10] | X | 0.017, 0.071 | O |
| e3_box | to_oout | FollowPathMPPI_L1 | 10/10 (기준 10/10) | 0 (기준 0) | 0 | +4.6 (2.0) [10/10] | X | 0.018, 0.091 | O |
| e3_box | to_oout | FollowPathMPPI_S_open | 10/10 (기준 10/10) | 2 (기준 0) | 0 | +3.2 (1.8) [10/10] | X | 0.022, 0.101 | X |
| c_moving | - | FollowPathMPPI_L1 | 10/10 (기준 10/10) | 0 (기준 0) | 0 | - [0/0] | X | 0.020, 0.129 | O |
| c_moving | - | FollowPathMPPI_S_open | 8/10 (기준 10/10) | 3 (기준 0) | 2 | - [0/0] | X | 0.034, 0.185 | X |
| f_cart | - | FollowPathMPPI_L1 | 9/10 (기준 10/10) | 0 (기준 0) | 1 | +4.7 (2.6) [6/8]; 옛 기준 - [0/1] | X | 0.016, 0.105 | O |
| f_cart | - | FollowPathMPPI_S_open | 10/10 (기준 10/10) | 0 (기준 0) | 0 | +1.3 (2.7) [7/8]; 옛 기준 - [0/1] | O | 0.018, 0.114 | O |

## 주기 놓침(실시간 비 0.9 이상 구간, RPP와 비교)

| 장면 | controller | 놓침 수 / 구간 수 (실시간 비 ≥ 0.9) | RPP 놓침 수 / 구간 수 | 느린 구간 (RPP) | RPP보다 많지 않다 |
|---|---|---|---|---|---|
| oe3 | FollowPathMPPI_L1 | 0 / 20 | 0 / 20 | 0 (0) | O |
| oe3 | FollowPathMPPI_S_open | 0 / 20 | 0 / 20 | 0 (0) | O |
| e3_side | FollowPathMPPI_L1 | 2 / 30 | 0 / 30 | 0 (0) | X |
| e3_side | FollowPathMPPI_S_open | 0 / 30 | 0 / 30 | 0 (0) | O |
| e3_box | FollowPathMPPI_L1 | 0 / 20 | 0 / 20 | 0 (0) | O |
| e3_box | FollowPathMPPI_S_open | 0 / 20 | 0 / 20 | 0 (0) | O |
| c_moving | FollowPathMPPI_L1 | 0 / 10 | 0 / 10 | 0 (0) | O |
| c_moving | FollowPathMPPI_S_open | 6 / 9 | 0 / 10 | 1 (0) | X |
| f_cart | FollowPathMPPI_L1 | 2 / 10 | 0 / 10 | 0 (0) | X |
| f_cart | FollowPathMPPI_S_open | 0 / 10 | 0 / 10 | 0 (0) | O |

## 구간 시간 나눔(성공 구간 평균)

| 장면 | 구간 | controller | 시간 s | 회전 s | 정지 s | 주행 s | 주행 속도 m/s | 경로 길이 m | 재개입 s | 경로 이탈 m (평균, 최대) |
|---|---|---|---|---|---|---|---|---|---|---|
| oe3 | to_e3 | FollowPathGoal | 10.8 | 4.5 | 0.7 | 5.6 | 0.10 | 0.58 | - | 0.013, 0.037 |
| oe3 | to_e3 | FollowPathMPPI_L1 | 17.8 | 7.7 | 3.8 | 6.2 | 0.10 | 0.62 | 5.80 | 0.013, 0.067 |
| oe3 | to_e3 | FollowPathMPPI_S_open | 14.3 | 6.4 | 1.6 | 6.3 | 0.10 | 0.61 | 3.67 | 0.013, 0.052 |
| oe3 | to_oout | FollowPathGoal | 8.7 | 3.1 | 0.4 | 5.1 | 0.10 | 0.52 | - | 0.013, 0.039 |
| oe3 | to_oout | FollowPathMPPI_L1 | 17.2 | 7.2 | 3.8 | 6.2 | 0.09 | 0.56 | 6.23 | 0.017, 0.066 |
| oe3 | to_oout | FollowPathMPPI_S_open | 13.5 | 6.3 | 1.4 | 5.8 | 0.10 | 0.55 | 3.72 | 0.017, 0.073 |
| e3_side | side5 | FollowPathGoal | 4.2 | 1.3 | 0.5 | 2.4 | 0.07 | 0.18 | - | 0.009, 0.028 |
| e3_side | side5 | FollowPathMPPI_L1 | 5.0 | 1.3 | 1.2 | 2.5 | 0.08 | 0.18 | 0.91 | 0.007, 0.020 |
| e3_side | side5 | FollowPathMPPI_S_open | 4.1 | 1.2 | 0.4 | 2.4 | 0.08 | 0.18 | 0.56 | 0.009, 0.028 |
| e3_side | side7 | FollowPathGoal | 4.3 | 1.3 | 0.5 | 2.5 | 0.07 | 0.18 | - | 0.011, 0.023 |
| e3_side | side7 | FollowPathMPPI_L1 | 5.7 | 1.6 | 1.1 | 2.9 | 0.07 | 0.19 | 1.13 | 0.010, 0.024 |
| e3_side | side7 | FollowPathMPPI_S_open | 5.8 | 2.0 | 0.7 | 3.0 | 0.07 | 0.20 | 0.88 | 0.010, 0.037 |
| e3_side | side9 | FollowPathGoal | 5.0 | 1.7 | 0.7 | 2.5 | 0.08 | 0.19 | - | 0.010, 0.028 |
| e3_side | side9 | FollowPathMPPI_L1 | 7.0 | 2.1 | 1.7 | 3.2 | 0.07 | 0.20 | 1.37 | 0.009, 0.036 |
| e3_side | side9 | FollowPathMPPI_S_open | 4.9 | 1.6 | 0.4 | 2.9 | 0.07 | 0.20 | 0.53 | 0.012, 0.037 |
| e3_box | to_e3 | FollowPathGoal | 11.8 | 5.1 | 0.7 | 5.9 | 0.10 | 0.60 | - | 0.013, 0.039 |
| e3_box | to_e3 | FollowPathMPPI_L1 | 18.3 | 7.4 | 4.0 | 6.9 | 0.09 | 0.64 | 6.62 | 0.017, 0.078 |
| e3_box | to_e3 | FollowPathMPPI_S_open | 14.4 | 6.9 | 1.4 | 6.0 | 0.11 | 0.63 | 4.26 | 0.017, 0.071 |
| e3_box | to_oout | FollowPathGoal | 9.1 | 3.3 | 0.4 | 5.3 | 0.10 | 0.54 | - | 0.016, 0.041 |
| e3_box | to_oout | FollowPathMPPI_L1 | 13.6 | 4.5 | 2.3 | 6.8 | 0.09 | 0.57 | 4.26 | 0.018, 0.091 |
| e3_box | to_oout | FollowPathMPPI_S_open | 12.3 | 4.5 | 1.0 | 6.8 | 0.08 | 0.60 | 3.54 | 0.022, 0.101 |
| c_moving | - | FollowPathGoal | 25.2 | 8.0 | 0.9 | 16.3 | 0.11 | 1.83 | - | 0.015, 0.150 |
| c_moving | - | FollowPathMPPI_L1 | 35.3 | 11.7 | 4.6 | 19.0 | 0.10 | 1.83 | 9.06 | 0.020, 0.129 |
| c_moving | - | FollowPathMPPI_S_open | 35.7 | 13.4 | 2.6 | 19.7 | 0.10 | 1.89 | 10.46 | 0.021, 0.116 |
| f_cart | - | FollowPathGoal | 18.0 | 5.3 | 0.8 | 11.9 | 0.11 | 1.31 | - | 0.012, 0.148 |
| f_cart | - | FollowPathMPPI_L1 | 25.1 | 7.7 | 3.3 | 14.1 | 0.10 | 1.38 | 5.57 | 0.016, 0.105 |
| f_cart | - | FollowPathMPPI_S_open | 22.7 | 7.1 | 1.5 | 14.0 | 0.10 | 1.36 | 5.09 | 0.018, 0.114 |
