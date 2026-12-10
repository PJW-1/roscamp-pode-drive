# 최종 칸 판정: G (10판, 5.6절)

## oe3 (G_oe3): S 규칙, RPP 대비 시간은 참고

RPP 회전 3.85 s/구간, L1 재개입 5.60 s/구간, L1 접촉 판 0, 기준 줄(RPP · L1) 두 방향 10판 O
| 후보 | 성공(두 방향 10판) | 회전 s (≤ RPP+0.5) | 시간 차이 vs RPP s (2 SE) | 접촉 판 (L1 이하) | 10 s 멈춤 구간 | 재개입 s (≤ L1/2) | 통과(시간 뺌) |
|---|---|---|---|---|---|---|---|
| FollowPathMPPI_L1 | 20/20 O | 6.51 X | to_e3 +9.0 (2.8), to_oout +5.6 (1.1) X | 0 O | 2 X | 5.60 X | (기준) |
| FollowPathMPPI_G | 20/20 O | 3.96 O | to_e3 +0.6 (1.0), to_oout +1.2 (0.7) X | 0 O | 0 O | 1.12 O | O |

통과: ['FollowPathMPPI_G']

## e3_side (FG_e3side 기본 모드, FG_e3side_once once 모드): G 규칙

| controller | 성공 | 끝 ≤ 0.05 m | 10 s 멈춤 구간 | 끝 yaw 오차 ° (평균, 최대; ≤ 6.9) | 시간 s | 세 출발점 10판 | 통과 |
|---|---|---|---|---|---|---|---|
| FollowPathGoal | 30/30 | 30/30 | 0 | 3.5, 5.2 | 4.6 | O | O |
| FollowPathMPPI_G | 30/30 | 30/30 | 0 | 4.1, 6.2 | 5.6 | O | O |
| FollowPathMPPI_L1 | 30/30 | 30/30 | 0 | 4.5, 6.9 | 6.2 | O | X |
| FollowPathMPPI_G_S_once | 1/21 | 3/21 | 20 | 1.3, 3.5 | 2.8 | X | X |
| FollowPathMPPI_S_once | 2/24 | 2/24 | 22 | 1.8, 6.2 | 2.0 | X | X |

- FollowPathMPPI_G (once 짝 FollowPathMPPI_G_S_once): 두 모드 탈락, 끝 yaw 평균 2.7°, 시간 4.2 s
- FollowPathMPPI_L1 (once 짝 FollowPathMPPI_S_once): 두 모드 탈락, 끝 yaw 평균 3.2°, 시간 4.1 s

통과(끝 yaw 평균 작은 순, 그다음 시간): 없음 → 고름: 없음

## e3_box · c_moving · f_cart: L1과 같다

| 장면 | 구간 | controller | 성공 | 접촉 판 | 10 s 멈춤 구간 | 시간 차이 vs 기준 s (2 SE) [쓴 판] | 시간 규칙 | 경로 이탈 m (평균, 최대) | 같다(성공 · 접촉 · 시간, 10판) |
|---|---|---|---|---|---|---|---|---|---|
| e3_box | to_e3 | FollowPathMPPI_G | 10/10 (기준 10/10) | 0 (기준 0) | 0 | -5.9 (3.5) [10/10] | O | 0.015, 0.058 | O |
| e3_box | to_oout | FollowPathMPPI_G | 10/10 (기준 10/10) | 0 (기준 0) | 0 | -3.4 (2.7) [10/10] | O | 0.018, 0.056 | O |
| c_moving | - | FollowPathMPPI_G | 10/10 (기준 10/10) | 2 (기준 3) | 2 | - [0/0] | X | 0.017, 0.126 | 판정 불가(시간 판 부족) |
| f_cart | - | FollowPathMPPI_G | 10/10 (기준 10/10) | 0 (기준 0) | 2 | -9.5 (2.4) [6/4]; 옛 기준 - [0/0] | O | 0.016, 0.165 | O |

## 주기 놓침 (실시간 비 0.9 이상 구간)

| 장면 | controller | 놓침 수 / 구간 수 (실시간 비 ≥ 0.9) | RPP 놓침 수 / 구간 수 | 느린 구간 (RPP) | RPP보다 많지 않다 |
|---|---|---|---|---|---|
| oe3 | FollowPathMPPI_L1 | 2 / 20 | 0 / 20 | 0 (0) | X |
| oe3 | FollowPathMPPI_G | 0 / 20 | 0 / 20 | 0 (0) | O |
| e3_side | FollowPathMPPI_L1 | 1 / 30 | 0 / 30 | 0 (0) | X |
| e3_side | FollowPathMPPI_G | 4 / 30 | 0 / 30 | 0 (0) | X |
| e3_box | FollowPathMPPI_L1 | 3 / 20 | 0 / 20 | 0 (0) | X |
| e3_box | FollowPathMPPI_G | 2 / 20 | 0 / 20 | 0 (0) | X |
| c_moving | FollowPathMPPI_L1 | 9 / 10 | 0 / 10 | 0 (0) | X |
| c_moving | FollowPathMPPI_G | 5 / 10 | 0 / 10 | 0 (0) | X |
| f_cart | FollowPathMPPI_L1 | 3 / 10 | 0 / 10 | 0 (0) | X |
| f_cart | FollowPathMPPI_G | 8 / 10 | 0 / 10 | 0 (0) | X |

## 구간 시간 나눔 (기록)

| 장면 | 구간 | controller | 시간 s | 회전 s | 정지 s | 주행 s | 주행 속도 m/s | 경로 길이 m | 재개입 s | 경로 이탈 m (평균, 최대) |
|---|---|---|---|---|---|---|---|---|---|---|
| oe3 | to_e3 | FollowPathGoal | 11.0 | 4.6 | 0.7 | 5.6 | 0.10 | 0.58 | - | 0.012, 0.036 |
| oe3 | to_e3 | FollowPathMPPI_L1 | 20.1 | 7.6 | 5.7 | 6.8 | 0.09 | 0.61 | 6.87 | 0.017, 0.080 |
| oe3 | to_e3 | FollowPathMPPI_G | 11.6 | 4.3 | 1.7 | 5.5 | 0.11 | 0.58 | 1.21 | 0.016, 0.052 |
| oe3 | to_oout | FollowPathGoal | 8.6 | 3.0 | 0.3 | 5.1 | 0.10 | 0.52 | - | 0.014, 0.043 |
| oe3 | to_oout | FollowPathMPPI_L1 | 14.1 | 5.4 | 3.0 | 5.6 | 0.10 | 0.54 | 4.33 | 0.017, 0.073 |
| oe3 | to_oout | FollowPathMPPI_G | 9.8 | 3.6 | 1.2 | 5.0 | 0.11 | 0.53 | 1.04 | 0.021, 0.056 |
| e3_box | to_e3 | FollowPathGoal | 11.6 | 5.0 | 0.7 | 5.9 | 0.10 | 0.60 | - | 0.014, 0.044 |
| e3_box | to_e3 | FollowPathMPPI_L1 | 20.8 | 9.1 | 4.6 | 7.0 | 0.09 | 0.65 | 9.25 | 0.017, 0.073 |
| e3_box | to_e3 | FollowPathMPPI_G | 14.9 | 5.9 | 2.3 | 6.7 | 0.10 | 0.62 | 2.50 | 0.015, 0.058 |
| e3_box | to_oout | FollowPathGoal | 9.0 | 3.1 | 0.5 | 5.4 | 0.10 | 0.54 | - | 0.013, 0.033 |
| e3_box | to_oout | FollowPathMPPI_L1 | 13.3 | 4.4 | 2.4 | 6.5 | 0.08 | 0.58 | 3.62 | 0.022, 0.092 |
| e3_box | to_oout | FollowPathMPPI_G | 9.9 | 3.8 | 1.2 | 5.0 | 0.11 | 0.56 | 1.37 | 0.018, 0.056 |
| c_moving | - | FollowPathGoal | 25.6 | 8.2 | 1.0 | 16.4 | 0.11 | 1.84 | - | 0.015, 0.163 |
| c_moving | - | FollowPathMPPI_L1 | 37.9 | 11.4 | 5.6 | 20.9 | 0.09 | 1.81 | 9.79 | 0.019, 0.173 |
| c_moving | - | FollowPathMPPI_G | 34.6 | 10.0 | 5.2 | 19.2 | 0.09 | 1.81 | 6.56 | 0.017, 0.126 |
| f_cart | - | FollowPathGoal | 16.7 | 4.6 | 0.9 | 11.1 | 0.11 | 1.22 | - | 0.013, 0.163 |
| f_cart | - | FollowPathMPPI_L1 | 31.2 | 10.6 | 4.6 | 15.9 | 0.10 | 1.59 | 9.78 | 0.019, 0.140 |
| f_cart | - | FollowPathMPPI_G | 32.0 | 6.3 | 9.7 | 16.0 | 0.10 | 1.47 | 3.94 | 0.016, 0.165 |
