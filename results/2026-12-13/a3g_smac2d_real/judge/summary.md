# A3g + NavFn / Smac 2D Gazebo 판정 (criteria.md 6절)

전체 판정: **후보 아님** (끝 코드 1)

| 기준 | 판정 | Smac 2D | NavFn |
|---|---|---|---|
| 1. 안전(장면 여섯 Smac 2D 칸) | **못 채움** | e3q2_cart_side: 카트 Smac 2D 0.013 < NavFn 0.019 − 0.005; oi_me: 모서리 Smac 2D 0.089 < NavFn 0.095 − 0.005 | - |
| 2. 가던 중 제자리 회전 합 Smac 2D < NavFn | **못 채움** | 14 | 11 |
| 3. 장면별 평균 구간 시간 합 Smac 2D ≤ NavFn | 채움 | 76.57 s | 82.73 s |

## 1번: 장면별 안전 (Smac 2D 칸, 거리는 5판 최솟값. 카트 궤적 없는 판은 최솟값에서 빠지고 그 수를 괄호에 적음)

| 장면 | 판정 | 유효 판 | 성공 | 접촉 판 | 10 s 멈춤 | 카트 Smac 2D / NavFn m | 모서리 Smac 2D / NavFn m | 어긴 것 · 모르는 것 |
|---|---|---|---|---|---|---|---|---|
| e3q2_cart_aisle | 채움 | 5 | 5 | 0 | 0 | 0.012 / 0.011 | 0.031 / 0.029 | - |
| me_q2 | 채움 | 5 | 5 | 0 | 0 | - / - | 0.032 / 0.032 | - |
| e3q2_cart_side | **못 채움** | 5 | 5 | 0 | 0 | 0.013 / 0.019 | 0.066 / 0.066 | 카트 Smac 2D 0.013 < NavFn 0.019 − 0.005 |
| oo_oi | 채움 | 5 | 5 | 0 | 0 | - / - | 0.159 / 0.157 | - |
| oi_me | **못 채움** | 5 | 5 | 0 | 0 | - / - | 0.089 / 0.095 | 모서리 Smac 2D 0.089 < NavFn 0.095 − 0.005 |
| tb_drop | 채움 | 5 | 5 | 0 | 0 | 0.016 / 0.013 | 0.034 / 0.025 | - |

## 칸별 (시간 평균은 성공한 유효 판, 0.5 s 멈춤 · 5 mm 사건 · collision ahead · 회전 시간 · 10~15 cm 속도는 기록만)

| 장면 | 설정 | 칸 상태 | 유효 판 | 성공 | 접촉 판 | 10 s 멈춤 | 카트 m | 모서리 m | 가던 중 회전 합 | 평균 시간 s | 0.5 s 멈춤 | 5 mm 사건 | collision ahead | 회전 시간 합 s | 10~15 cm 속도 m/s (표본) |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| e3q2_cart_aisle | A3g + NavFn | 끝남 | 5 | 5 | 0 | 0 | 0.011 | 0.029 | 0 | 15.68 | 3 | 0 | 0 | 12.34 | 0.071 (323) |
| e3q2_cart_aisle | A3g + Smac 2D | 끝남 | 5 | 5 | 0 | 0 | 0.012 | 0.031 | 1 | 14.70 | 5 | 0 | 0 | 13.35 | 0.090 (384) |
| me_q2 | A3g + NavFn | 끝남 | 5 | 5 | 0 | 0 | - | 0.032 | 7 | 9.69 | 3 | 0 | 0 | 17.74 | 0.077 (291) |
| me_q2 | A3g + Smac 2D | 끝남 | 5 | 5 | 0 | 0 | - | 0.032 | 7 | 9.16 | 3 | 0 | 0 | 22.91 | 0.116 (147) |
| e3q2_cart_side | A3g + NavFn | 끝남 | 5 | 5 | 0 | 0 | 0.019 | 0.066 | 1 | 15.49 | 1 | 0 | 0 | 20.20 | 0.084 (334) |
| e3q2_cart_side | A3g + Smac 2D | 끝남 | 5 | 5 | 0 | 0 | 0.013 | 0.066 | 0 | 15.24 | 0 | 0 | 0 | 19.30 | 0.088 (329) |
| oo_oi | A3g + NavFn | 끝남 | 5 | 5 | 0 | 1 | - | 0.157 | 1 | 7.31 | 0 | 0 | 0 | 19.55 | - (0) |
| oo_oi | A3g + Smac 2D | 끝남 | 5 | 5 | 0 | 0 | - | 0.159 | 1 | 5.93 | 0 | 0 | 0 | 13.59 | - (0) |
| oi_me | A3g + NavFn | 끝남 | 5 | 5 | 0 | 0 | - | 0.095 | 0 | 13.89 | 0 | 0 | 0 | 14.82 | 0.120 (39) |
| oi_me | A3g + Smac 2D | 끝남 | 5 | 5 | 0 | 0 | - | 0.089 | 0 | 13.53 | 0 | 0 | 0 | 14.35 | 0.120 (20) |
| tb_drop | A3g + NavFn | 끝남 | 5 | 5 | 0 | 1 | 0.013 | 0.025 | 2 | 20.67 | 0 | 0 | 0 | 17.32 | 0.084 (312) |
| tb_drop | A3g + Smac 2D | 끝남 | 5 | 5 | 0 | 0 | 0.016 | 0.034 | 5 | 18.02 | 2 | 0 | 0 | 19.29 | 0.105 (221) |

10~15 cm 속도: 거리는 판 기록의 라이다 전 방향 최솟값(scan_min, 옆 구역 값은 시뮬 기록에 없음), 속도는 전진 명령 vx > 0.01(clearance_speed의 구간 · 문턱). 기록만.

## 판별 (유효 판만)

| 장면 | 설정 | 판 | 출처 | 결과 | 시간 s | 가던 중 회전 | 회전 시간 s | 0.5 s 멈춤 | 5 mm 사건 | 접촉 | 10 s 멈춤 | 몸 최소 m | 카트 m | 모서리 m | collision ahead | 10~15 cm 속도 | 실시간 비 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| e3q2_cart_aisle | navfn | 0 | e3q2_cart_aisle__navfn | SUCCEEDED | 16.42 | 0 | 3.21 | 2 | 0 | False | 0 | 0.021 | 0.039 | 0.033 | 0 | 0.077 (76) | 1.000 |
| e3q2_cart_aisle | navfn | 1 | e3q2_cart_aisle__navfn | SUCCEEDED | 12.42 | 0 | 1.87 | 0 | 0 | False | 0 | 0.012 | 0.012 | 0.042 | 0 | 0.088 (43) | 1.000 |
| e3q2_cart_aisle | navfn | 2 | e3q2_cart_aisle__navfn | SUCCEEDED | 15.23 | 0 | 3.02 | 1 | 0 | False | 0 | 0.021 | 0.021 | 0.048 | 0 | 0.083 (49) | 1.000 |
| e3q2_cart_aisle | navfn | 3 | e3q2_cart_aisle__navfn | SUCCEEDED | 14.83 | 0 | 1.98 | 0 | 0 | False | 0 | 0.011 | 0.011 | 0.029 | 0 | 0.068 (92) | 1.000 |
| e3q2_cart_aisle | navfn | 4 | e3q2_cart_aisle__navfn | SUCCEEDED | 19.53 | 0 | 2.25 | 0 | 0 | False | 0 | 0.017 | 0.017 | 0.041 | 0 | 0.046 (63) | 1.000 |
| e3q2_cart_aisle | smac2d | 0 | e3q2_cart_aisle__smac2d | SUCCEEDED | 16.14 | 0 | 2.99 | 2 | 0 | False | 0 | 0.026 | 0.032 | 0.033 | 0 | 0.102 (69) | 1.000 |
| e3q2_cart_aisle | smac2d | 1 | e3q2_cart_aisle__smac2d | SUCCEEDED | 13.65 | 0 | 2.33 | 0 | 0 | False | 0 | 0.017 | 0.017 | 0.031 | 0 | 0.097 (76) | 1.000 |
| e3q2_cart_aisle | smac2d | 2 | e3q2_cart_aisle__smac2d | SUCCEEDED | 16.85 | 1 | 3.46 | 1 | 0 | False | 0 | 0.024 | 0.024 | 0.031 | 0 | 0.062 (105) | 1.000 |
| e3q2_cart_aisle | smac2d | 3 | e3q2_cart_aisle__smac2d | SUCCEEDED | 11.68 | 0 | 2.15 | 0 | 0 | False | 0 | 0.012 | 0.012 | 0.035 | 0 | 0.117 (56) | 1.000 |
| e3q2_cart_aisle | smac2d | 4 | e3q2_cart_aisle__smac2d | SUCCEEDED | 15.19 | 0 | 2.42 | 2 | 0 | False | 0 | 0.018 | 0.018 | 0.037 | 0 | 0.090 (78) | 1.000 |
| me_q2 | navfn | 0 | me_q2__navfn | SUCCEEDED | 10.21 | 1 | 3.36 | 0 | 0 | False | 0 | 0.046 | - | 0.046 | 0 | 0.069 (67) | 1.000 |
| me_q2 | navfn | 1 | me_q2__navfn | SUCCEEDED | 8.24 | 1 | 3.34 | 1 | 0 | False | 0 | 0.037 | - | 0.037 | 0 | 0.095 (45) | 1.000 |
| me_q2 | navfn | 2 | me_q2__navfn | SUCCEEDED | 11.45 | 1 | 3.45 | 0 | 0 | False | 0 | 0.047 | - | 0.047 | 0 | 0.066 (74) | 1.000 |
| me_q2 | navfn | 3 | me_q2__navfn | SUCCEEDED | 7.85 | 2 | 3.48 | 1 | 0 | False | 0 | 0.032 | - | 0.032 | 0 | 0.112 (30) | 1.000 |
| me_q2 | navfn | 4 | me_q2__navfn | SUCCEEDED | 10.70 | 2 | 4.11 | 1 | 0 | False | 0 | 0.059 | - | 0.059 | 0 | 0.071 (75) | 1.000 |
| me_q2 | smac2d | 0 | me_q2__smac2d | SUCCEEDED | 7.32 | 1 | 3.35 | 0 | 0 | False | 0 | 0.032 | - | 0.032 | 0 | 0.114 (27) | 1.000 |
| me_q2 | smac2d | 1 | me_q2__smac2d | SUCCEEDED | 8.21 | 1 | 3.63 | 1 | 0 | False | 0 | 0.051 | - | 0.051 | 0 | 0.120 (33) | 1.000 |
| me_q2 | smac2d | 2 | me_q2__smac2d | SUCCEEDED | 7.64 | 1 | 3.32 | 0 | 0 | False | 0 | 0.046 | - | 0.046 | 0 | 0.109 (40) | 1.000 |
| me_q2 | smac2d | 3 | me_q2__smac2d | SUCCEEDED | 14.79 | 3 | 9.16 | 1 | 0 | False | 0 | 0.040 | - | 0.040 | 0 | 0.120 (19) | 1.000 |
| me_q2 | smac2d | 4 | me_q2__smac2d | SUCCEEDED | 7.82 | 1 | 3.44 | 1 | 0 | False | 0 | 0.045 | - | 0.045 | 0 | 0.119 (28) | 1.000 |
| e3q2_cart_side | navfn | 0 | e3q2_cart_side__navfn | SUCCEEDED | 15.57 | 0 | 4.07 | 0 | 0 | False | 0 | 0.028 | 0.028 | 0.066 | 0 | 0.070 (50) | 1.000 |
| e3q2_cart_side | navfn | 1 | e3q2_cart_side__navfn | SUCCEEDED | 14.87 | 0 | 4.32 | 0 | 0 | False | 0 | 0.038 | 0.038 | 0.087 | 0 | 0.088 (49) | 1.000 |
| e3q2_cart_side | navfn | 2 | e3q2_cart_side__navfn | SUCCEEDED | 15.03 | 0 | 4.00 | 1 | 0 | False | 0 | 0.036 | 0.036 | 0.077 | 0 | 0.075 (53) | 1.000 |
| e3q2_cart_side | navfn | 3 | e3q2_cart_side__navfn | SUCCEEDED | 16.34 | 1 | 4.32 | 0 | 0 | False | 0 | 0.019 | 0.019 | 0.077 | 0 | 0.070 (86) | 1.000 |
| e3q2_cart_side | navfn | 4 | e3q2_cart_side__navfn | SUCCEEDED | 15.64 | 0 | 3.48 | 0 | 0 | False | 0 | 0.067 | 0.068 | 0.089 | 0 | 0.105 (96) | 1.000 |
| e3q2_cart_side | smac2d | 0 | e3q2_cart_side__smac2d | SUCCEEDED | 16.13 | 0 | 4.10 | 0 | 0 | False | 0 | 0.013 | 0.013 | 0.073 | 0 | 0.063 (52) | 1.000 |
| e3q2_cart_side | smac2d | 1 | e3q2_cart_side__smac2d | SUCCEEDED | 14.32 | 0 | 3.14 | 0 | 0 | False | 0 | 0.057 | 0.057 | 0.070 | 0 | 0.101 (116) | 1.000 |
| e3q2_cart_side | smac2d | 2 | e3q2_cart_side__smac2d | SUCCEEDED | 14.42 | 0 | 3.72 | 0 | 0 | False | 0 | 0.037 | 0.037 | 0.082 | 0 | 0.090 (45) | 1.000 |
| e3q2_cart_side | smac2d | 3 | e3q2_cart_side__smac2d | SUCCEEDED | 15.32 | 0 | 4.06 | 0 | 0 | False | 0 | 0.019 | 0.019 | 0.066 | 0 | 0.087 (62) | 1.000 |
| e3q2_cart_side | smac2d | 4 | e3q2_cart_side__smac2d | SUCCEEDED | 15.99 | 0 | 4.28 | 0 | 0 | False | 0 | 0.038 | 0.038 | 0.073 | 0 | 0.082 (54) | 1.000 |
| oo_oi | navfn | 0 | oo_oi__navfn | SUCCEEDED | 5.31 | 0 | 2.25 | 0 | 0 | False | 0 | 0.103 | - | 0.168 | 0 | - (0) | 0.999 |
| oo_oi | navfn | 1 | oo_oi__navfn | SUCCEEDED | 15.15 | 1 | 10.40 | 0 | 0 | False | 1 | 0.103 | - | 0.162 | 0 | - (0) | 1.000 |
| oo_oi | navfn | 2 | oo_oi__navfn | SUCCEEDED | 5.29 | 0 | 2.25 | 0 | 0 | False | 0 | 0.103 | - | 0.157 | 0 | - (0) | 0.999 |
| oo_oi | navfn | 3 | oo_oi__navfn | SUCCEEDED | 5.23 | 0 | 2.30 | 0 | 0 | False | 0 | 0.103 | - | 0.170 | 0 | - (0) | 0.999 |
| oo_oi | navfn | 4 | oo_oi__navfn | SUCCEEDED | 5.56 | 0 | 2.35 | 0 | 0 | False | 0 | 0.103 | - | 0.159 | 0 | - (0) | 1.000 |
| oo_oi | smac2d | 0 | oo_oi__smac2d | SUCCEEDED | 5.57 | 0 | 2.35 | 0 | 0 | False | 0 | 0.103 | - | 0.170 | 0 | - (0) | 0.999 |
| oo_oi | smac2d | 1 | oo_oi__smac2d | SUCCEEDED | 6.16 | 0 | 2.85 | 0 | 0 | False | 0 | 0.103 | - | 0.160 | 0 | - (0) | 1.000 |
| oo_oi | smac2d | 2 | oo_oi__smac2d | SUCCEEDED | 5.57 | 0 | 2.40 | 0 | 0 | False | 0 | 0.103 | - | 0.159 | 0 | - (0) | 0.999 |
| oo_oi | smac2d | 3 | oo_oi__smac2d | SUCCEEDED | 5.88 | 0 | 2.45 | 0 | 0 | False | 0 | 0.103 | - | 0.159 | 0 | - (0) | 1.000 |
| oo_oi | smac2d | 4 | oo_oi__smac2d | SUCCEEDED | 6.47 | 1 | 3.54 | 0 | 0 | False | 0 | 0.103 | - | 0.161 | 0 | - (0) | 0.999 |
| oi_me | navfn | 0 | oi_me__navfn | SUCCEEDED | 14.61 | 0 | 3.10 | 0 | 0 | False | 0 | 0.095 | - | 0.095 | 0 | 0.120 (17) | 1.000 |
| oi_me | navfn | 1 | oi_me__navfn | SUCCEEDED | 13.38 | 0 | 2.78 | 0 | 0 | False | 0 | 0.097 | - | 0.097 | 0 | 0.120 (8) | 1.000 |
| oi_me | navfn | 2 | oi_me__navfn | SUCCEEDED | 13.88 | 0 | 2.84 | 0 | 0 | False | 0 | 0.095 | - | 0.095 | 0 | 0.120 (14) | 1.000 |
| oi_me | navfn | 3 | oi_me__navfn | SUCCEEDED | 13.47 | 0 | 2.92 | 0 | 0 | False | 0 | 0.102 | - | 0.102 | 0 | - (0) | 1.000 |
| oi_me | navfn | 4 | oi_me__navfn | SUCCEEDED | 14.11 | 0 | 3.17 | 0 | 0 | False | 0 | 0.102 | - | 0.102 | 0 | - (0) | 0.999 |
| oi_me | smac2d | 0 | oi_me__smac2d | SUCCEEDED | 13.62 | 0 | 2.69 | 0 | 0 | False | 0 | 0.100 | - | 0.100 | 0 | - (0) | 1.000 |
| oi_me | smac2d | 1 | oi_me__smac2d | SUCCEEDED | 14.01 | 0 | 3.13 | 0 | 0 | False | 0 | 0.102 | - | 0.106 | 0 | - (0) | 1.000 |
| oi_me | smac2d | 2 | oi_me__smac2d | SUCCEEDED | 13.18 | 0 | 2.67 | 0 | 0 | False | 0 | 0.104 | - | 0.104 | 0 | - (0) | 1.000 |
| oi_me | smac2d | 3 | oi_me__smac2d | SUCCEEDED | 13.96 | 0 | 3.03 | 0 | 0 | False | 0 | 0.089 | - | 0.089 | 0 | 0.120 (20) | 1.000 |
| oi_me | smac2d | 4 | oi_me__smac2d | SUCCEEDED | 12.88 | 0 | 2.83 | 0 | 0 | False | 0 | 0.104 | - | 0.107 | 0 | - (0) | 1.000 |
| tb_drop | navfn | 0 | tb_drop__navfn | SUCCEEDED | 16.38 | 0 | 3.02 | 0 | 0 | False | 0 | 0.016 | 0.016 | 0.052 | 0 | 0.114 (24) | 1.000 |
| tb_drop | navfn | 1 | tb_drop__navfn | SUCCEEDED | 32.50 | 0 | 3.01 | 0 | 0 | False | 1 | 0.013 | 0.013 | 0.034 | 0 | 0.051 (103) | 1.000 |
| tb_drop | navfn | 2 | tb_drop__navfn | SUCCEEDED | 20.02 | 2 | 5.16 | 0 | 0 | False | 0 | 0.021 | 0.049 | 0.025 | 0 | 0.102 (69) | 1.000 |
| tb_drop | navfn | 3 | tb_drop__navfn | SUCCEEDED | 16.43 | 0 | 2.93 | 0 | 0 | False | 0 | 0.018 | 0.018 | 0.039 | 0 | 0.089 (56) | 1.000 |
| tb_drop | navfn | 4 | tb_drop__navfn | SUCCEEDED | 18.03 | 0 | 3.19 | 0 | 0 | False | 0 | 0.016 | 0.016 | 0.026 | 0 | 0.101 (60) | 0.999 |
| tb_drop | smac2d | 0 | tb_drop__smac2d | SUCCEEDED | 19.92 | 1 | 4.52 | 1 | 0 | False | 0 | 0.022 | 0.022 | 0.064 | 0 | 0.120 (30) | 1.000 |
| tb_drop | smac2d | 1 | tb_drop__smac2d | SUCCEEDED | 19.99 | 2 | 5.16 | 1 | 0 | False | 0 | 0.020 | 0.020 | 0.062 | 0 | 0.087 (51) | 1.000 |
| tb_drop | smac2d | 2 | tb_drop__smac2d | SUCCEEDED | 19.36 | 1 | 3.77 | 0 | 0 | False | 0 | 0.026 | 0.046 | 0.034 | 0 | 0.101 (64) | 1.000 |
| tb_drop | smac2d | 3 | tb_drop__smac2d | SUCCEEDED | 16.76 | 1 | 3.02 | 0 | 0 | False | 0 | 0.016 | 0.016 | 0.044 | 0 | 0.119 (40) | 1.000 |
| tb_drop | smac2d | 4 | tb_drop__smac2d | SUCCEEDED | 14.07 | 0 | 2.82 | 0 | 0 | False | 0 | 0.016 | 0.016 | 0.058 | 0 | 0.107 (36) | 1.000 |

## 다시 돌 판 (0칸)

- 없음

## 보충 · 뺀 판

- e3q2_cart_aisle__navfn: {'state': 'done', 'legs': 5, 'invalid': [], 'missing': 0, 'r1': False, 'r1_state': 'missing'}
- e3q2_cart_aisle__smac2d: {'state': 'done', 'legs': 5, 'invalid': [], 'missing': 0, 'r1': False, 'r1_state': 'missing'}
- me_q2__navfn: {'state': 'done', 'legs': 5, 'invalid': [], 'missing': 0, 'r1': False, 'r1_state': 'missing'}
- me_q2__smac2d: {'state': 'done', 'legs': 5, 'invalid': [], 'missing': 0, 'r1': False, 'r1_state': 'missing'}
- e3q2_cart_side__navfn: {'state': 'done', 'legs': 5, 'invalid': [], 'missing': 0, 'r1': False, 'r1_state': 'missing'}
- e3q2_cart_side__smac2d: {'state': 'done', 'legs': 5, 'invalid': [], 'missing': 0, 'r1': False, 'r1_state': 'missing'}
- oo_oi__navfn: {'state': 'done', 'legs': 5, 'invalid': [], 'missing': 0, 'r1': False, 'r1_state': 'missing'}
- oo_oi__smac2d: {'state': 'done', 'legs': 5, 'invalid': [], 'missing': 0, 'r1': False, 'r1_state': 'missing'}
- oi_me__navfn: {'state': 'done', 'legs': 5, 'invalid': [], 'missing': 0, 'r1': False, 'r1_state': 'missing'}
- oi_me__smac2d: {'state': 'done', 'legs': 5, 'invalid': [], 'missing': 0, 'r1': False, 'r1_state': 'missing'}
- tb_drop__navfn: {'state': 'done', 'legs': 5, 'invalid': [], 'missing': 0, 'r1': False, 'r1_state': 'missing'}
- tb_drop__smac2d: {'state': 'done', 'legs': 5, 'invalid': [], 'missing': 0, 'r1': False, 'r1_state': 'missing'}
