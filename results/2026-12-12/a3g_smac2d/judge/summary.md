# A3g + NavFn / Smac 2D Gazebo 판정 (criteria.md 6절)

전체 판정: **후보 아님** (끝 코드 1)

| 기준 | 판정 | Smac 2D | NavFn |
|---|---|---|---|
| 1. 안전(장면 여섯 Smac 2D 칸) | **못 채움** | e3q2_cart_aisle: 실패 2판 · 접촉 1판 · 10 s 멈춤 2번 · 모서리 Smac 2D 0.000 < NavFn 0.016 − 0.005; e3q2_cart_side: 모서리 Smac 2D 0.069 < NavFn 0.076 − 0.005; tb_drop: 10 s 멈춤 2번 | - |
| 2. 가던 중 제자리 회전 합 Smac 2D < NavFn | **못 채움** | 51 | 46 |
| 3. 장면별 평균 구간 시간 합 Smac 2D ≤ NavFn | 채움 | 88.31 s | 91.42 s |

## 1번: 장면별 안전 (Smac 2D 칸, 거리는 5판 최솟값. 카트 궤적 없는 판은 최솟값에서 빠지고 그 수를 괄호에 적음)

| 장면 | 판정 | 유효 판 | 성공 | 접촉 판 | 10 s 멈춤 | 카트 Smac 2D / NavFn m | 모서리 Smac 2D / NavFn m | 어긴 것 · 모르는 것 |
|---|---|---|---|---|---|---|---|---|
| e3q2_cart_aisle | **못 채움** | 5 | 3 | 1 | 2 | 0.001 / 0.001 | 0.000 / 0.016 | 실패 2판 · 접촉 1판 · 10 s 멈춤 2번 · 모서리 Smac 2D 0.000 < NavFn 0.016 − 0.005 |
| me_q2 | 채움 | 5 | 5 | 0 | 0 | - / - | 0.032 / 0.031 | - |
| e3q2_cart_side | **못 채움** | 5 | 5 | 0 | 0 | 0.026 / 0.022 | 0.069 / 0.076 | 모서리 Smac 2D 0.069 < NavFn 0.076 − 0.005 |
| oo_oi | 채움 | 5 | 5 | 0 | 0 | - / - | 0.153 / 0.157 | - |
| oi_me | 채움 | 5 | 5 | 0 | 0 | - / - | 0.098 / 0.093 | - |
| tb_drop | **못 채움** | 5 | 5 | 0 | 2 | 0.008 / 0.002 | 0.028 / 0.031 | 10 s 멈춤 2번 |

## 칸별 (시간 평균은 성공한 유효 판, 0.5 s 멈춤 · 5 mm 사건 · collision ahead · 회전 시간 · 10~15 cm 속도는 기록만)

| 장면 | 설정 | 칸 상태 | 유효 판 | 성공 | 접촉 판 | 10 s 멈춤 | 카트 m | 모서리 m | 가던 중 회전 합 | 평균 시간 s | 0.5 s 멈춤 | 5 mm 사건 | collision ahead | 회전 시간 합 s | 10~15 cm 속도 m/s (표본) |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| e3q2_cart_aisle | A3g + NavFn | 끝남 | 5 | 4 | 0 | 4 | 0.001 | 0.016 | 24 | 23.11 | 11 | 1 | 0 | 19.75 | 0.076 (289) |
| e3q2_cart_aisle | A3g + Smac 2D | 끝남 | 5 | 3 | 1 | 2 | 0.001 | 0.000 | 26 | 21.61 | 10 | 7 | 0 | 34.22 | 0.052 (318) |
| me_q2 | A3g + NavFn | 끝남 | 5 | 5 | 0 | 0 | - | 0.031 | 5 | 10.25 | 2 | 0 | 0 | 20.14 | 0.072 (285) |
| me_q2 | A3g + Smac 2D | 끝남 | 5 | 5 | 0 | 0 | - | 0.032 | 6 | 7.53 | 3 | 0 | 0 | 17.06 | 0.113 (149) |
| e3q2_cart_side | A3g + NavFn | 끝남 | 5 | 5 | 0 | 0 | 0.022 | 0.076 | 2 | 14.66 | 0 | 0 | 0 | 17.77 | 0.086 (442) |
| e3q2_cart_side | A3g + Smac 2D | 끝남 | 5 | 5 | 0 | 0 | 0.026 | 0.069 | 1 | 15.83 | 0 | 0 | 0 | 20.60 | 0.089 (348) |
| oo_oi | A3g + NavFn | 끝남 | 5 | 5 | 0 | 0 | - | 0.157 | 2 | 5.87 | 0 | 0 | 0 | 13.98 | - (0) |
| oo_oi | A3g + Smac 2D | 끝남 | 5 | 5 | 0 | 0 | - | 0.153 | 2 | 6.03 | 0 | 0 | 0 | 14.41 | - (0) |
| oi_me | A3g + NavFn | 끝남 | 5 | 5 | 0 | 0 | - | 0.093 | 0 | 13.92 | 0 | 0 | 0 | 15.50 | 0.120 (28) |
| oi_me | A3g + Smac 2D | 끝남 | 5 | 5 | 0 | 0 | - | 0.098 | 1 | 13.91 | 0 | 0 | 0 | 15.39 | 0.120 (2) |
| tb_drop | A3g + NavFn | 끝남 | 5 | 5 | 0 | 2 | 0.002 | 0.031 | 13 | 23.60 | 6 | 1 | 0 | 34.19 | 0.096 (292) |
| tb_drop | A3g + Smac 2D | 끝남 | 5 | 5 | 0 | 2 | 0.008 | 0.028 | 15 | 23.39 | 5 | 0 | 0 | 29.16 | 0.109 (234) |

10~15 cm 속도: 거리는 판 기록의 라이다 전 방향 최솟값(scan_min, 옆 구역 값은 시뮬 기록에 없음), 속도는 전진 명령 vx > 0.01(clearance_speed의 구간 · 문턱). 기록만.

## 판별 (유효 판만)

| 장면 | 설정 | 판 | 출처 | 결과 | 시간 s | 가던 중 회전 | 회전 시간 s | 0.5 s 멈춤 | 5 mm 사건 | 접촉 | 10 s 멈춤 | 몸 최소 m | 카트 m | 모서리 m | collision ahead | 10~15 cm 속도 | 실시간 비 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| e3q2_cart_aisle | navfn | 0 | e3q2_cart_aisle__navfn | SUCCEEDED | 15.88 | 0 | 2.85 | 1 | 0 | False | 0 | 0.024 | 0.032 | 0.031 | 0 | 0.102 (65) | 1.000 |
| e3q2_cart_aisle | navfn | 1 | e3q2_cart_aisle__navfn | SUCCEEDED | 44.19 | 18 | 4.86 | 6 | 1 | False | 2 | 0.001 | 0.001 | 0.016 | 0 | 0.087 (50) | 1.000 |
| e3q2_cart_aisle | navfn | 2 | e3q2_cart_aisle__navfn | SUCCEEDED | 16.56 | 0 | 3.22 | 1 | 0 | False | 0 | 0.022 | 0.022 | 0.041 | 0 | 0.096 (39) | 0.994 |
| e3q2_cart_aisle | navfn | 3 | e3q2_cart_aisle__navfn | ABORTED | 44.95 | 6 | 5.67 | 2 | 0 | False | 2 | 0.008 | 0.008 | 0.049 | 0 | 0.044 (76) | 0.993 |
| e3q2_cart_aisle | navfn | 4 | e3q2_cart_aisle__navfn | SUCCEEDED | 15.82 | 0 | 3.15 | 1 | 0 | False | 0 | 0.028 | 0.030 | 0.045 | 0 | 0.068 (59) | 0.994 |
| e3q2_cart_aisle | smac2d | 0 | e3q2_cart_aisle__smac2d | SUCCEEDED | 21.58 | 2 | 5.70 | 3 | 0 | False | 0 | 0.013 | 0.042 | 0.023 | 0 | 0.042 (77) | 1.000 |
| e3q2_cart_aisle | smac2d | 1 | e3q2_cart_aisle__smac2d | ABORTED | 34.79 | 15 | 11.58 | 5 | 5 | True | 1 | 0.000 | 0.004 | 0.000 | 0 | 0.073 (31) | 1.000 |
| e3q2_cart_aisle | smac2d | 2 | e3q2_cart_aisle__smac2d | ABORTED | 19.83 | 5 | 7.37 | 1 | 2 | False | 0 | 0.001 | 0.001 | 0.039 | 0 | 0.052 (52) | 1.000 |
| e3q2_cart_aisle | smac2d | 3 | e3q2_cart_aisle__smac2d | SUCCEEDED | 27.23 | 4 | 6.27 | 0 | 0 | False | 1 | 0.022 | 0.022 | 0.026 | 0 | 0.044 (101) | 1.000 |
| e3q2_cart_aisle | smac2d | 4 | e3q2_cart_aisle__smac2d | SUCCEEDED | 16.03 | 0 | 3.31 | 1 | 0 | False | 0 | 0.026 | 0.029 | 0.037 | 0 | 0.068 (57) | 1.000 |
| me_q2 | navfn | 0 | me_q2__navfn | SUCCEEDED | 10.58 | 1 | 3.33 | 0 | 0 | False | 0 | 0.045 | - | 0.045 | 0 | 0.055 (80) | 1.000 |
| me_q2 | navfn | 1 | me_q2__navfn | SUCCEEDED | 10.31 | 1 | 4.97 | 1 | 0 | False | 0 | 0.037 | - | 0.037 | 0 | 0.120 (24) | 1.000 |
| me_q2 | navfn | 2 | me_q2__navfn | SUCCEEDED | 11.24 | 1 | 3.73 | 0 | 0 | False | 0 | 0.048 | - | 0.048 | 0 | 0.062 (79) | 1.000 |
| me_q2 | navfn | 3 | me_q2__navfn | SUCCEEDED | 7.35 | 1 | 3.48 | 0 | 0 | False | 0 | 0.031 | - | 0.031 | 0 | 0.120 (19) | 1.000 |
| me_q2 | navfn | 4 | me_q2__navfn | SUCCEEDED | 11.79 | 1 | 4.63 | 1 | 0 | False | 0 | 0.052 | - | 0.052 | 0 | 0.072 (83) | 1.000 |
| me_q2 | smac2d | 0 | me_q2__smac2d | SUCCEEDED | 7.18 | 1 | 3.37 | 0 | 0 | False | 0 | 0.032 | - | 0.032 | 0 | 0.119 (26) | 1.000 |
| me_q2 | smac2d | 1 | me_q2__smac2d | SUCCEEDED | 7.82 | 2 | 3.27 | 1 | 0 | False | 0 | 0.033 | - | 0.033 | 0 | 0.097 (39) | 1.000 |
| me_q2 | smac2d | 2 | me_q2__smac2d | SUCCEEDED | 7.52 | 0 | 3.55 | 0 | 0 | False | 0 | 0.038 | - | 0.038 | 0 | 0.120 (25) | 1.000 |
| me_q2 | smac2d | 3 | me_q2__smac2d | SUCCEEDED | 7.36 | 2 | 3.22 | 1 | 0 | False | 0 | 0.040 | - | 0.040 | 0 | 0.117 (30) | 0.999 |
| me_q2 | smac2d | 4 | me_q2__smac2d | SUCCEEDED | 7.78 | 1 | 3.65 | 1 | 0 | False | 0 | 0.043 | - | 0.043 | 0 | 0.120 (29) | 1.000 |
| e3q2_cart_side | navfn | 0 | e3q2_cart_side__navfn | SUCCEEDED | 16.26 | 1 | 4.31 | 0 | 0 | False | 0 | 0.022 | 0.022 | 0.076 | 0 | 0.061 (64) | 1.000 |
| e3q2_cart_side | navfn | 1 | e3q2_cart_side__navfn | SUCCEEDED | 13.99 | 0 | 3.10 | 0 | 0 | False | 0 | 0.066 | 0.072 | 0.076 | 0 | 0.091 (110) | 1.000 |
| e3q2_cart_side | navfn | 2 | e3q2_cart_side__navfn | SUCCEEDED | 14.54 | 1 | 4.12 | 0 | 0 | False | 0 | 0.037 | 0.037 | 0.091 | 0 | 0.088 (67) | 1.000 |
| e3q2_cart_side | navfn | 3 | e3q2_cart_side__navfn | SUCCEEDED | 13.95 | 0 | 3.07 | 0 | 0 | False | 0 | 0.057 | 0.076 | 0.089 | 0 | 0.100 (86) | 1.000 |
| e3q2_cart_side | navfn | 4 | e3q2_cart_side__navfn | SUCCEEDED | 14.59 | 0 | 3.17 | 0 | 0 | False | 0 | 0.067 | 0.067 | 0.076 | 0 | 0.084 (115) | 1.000 |
| e3q2_cart_side | smac2d | 0 | e3q2_cart_side__smac2d | SUCCEEDED | 16.97 | 0 | 4.07 | 0 | 0 | False | 0 | 0.037 | 0.037 | 0.069 | 0 | 0.070 (67) | 1.000 |
| e3q2_cart_side | smac2d | 1 | e3q2_cart_side__smac2d | SUCCEEDED | 15.40 | 0 | 4.07 | 0 | 0 | False | 0 | 0.060 | 0.060 | 0.076 | 0 | 0.103 (93) | 1.000 |
| e3q2_cart_side | smac2d | 2 | e3q2_cart_side__smac2d | SUCCEEDED | 16.09 | 0 | 4.07 | 0 | 0 | False | 0 | 0.043 | 0.043 | 0.074 | 0 | 0.091 (72) | 1.000 |
| e3q2_cart_side | smac2d | 3 | e3q2_cart_side__smac2d | SUCCEEDED | 14.11 | 1 | 3.92 | 0 | 0 | False | 0 | 0.026 | 0.026 | 0.080 | 0 | 0.093 (66) | 1.000 |
| e3q2_cart_side | smac2d | 4 | e3q2_cart_side__smac2d | SUCCEEDED | 16.58 | 0 | 4.46 | 0 | 0 | False | 0 | 0.027 | 0.027 | 0.069 | 0 | 0.082 (50) | 1.000 |
| oo_oi | navfn | 0 | oo_oi__navfn | SUCCEEDED | 5.50 | 0 | 2.30 | 0 | 0 | False | 0 | 0.103 | - | 0.160 | 0 | - (0) | 1.000 |
| oo_oi | navfn | 1 | oo_oi__navfn | SUCCEEDED | 6.13 | 1 | 3.33 | 0 | 0 | False | 0 | 0.103 | - | 0.161 | 0 | - (0) | 0.999 |
| oo_oi | navfn | 2 | oo_oi__navfn | SUCCEEDED | 5.45 | 0 | 2.30 | 0 | 0 | False | 0 | 0.103 | - | 0.160 | 0 | - (0) | 0.999 |
| oo_oi | navfn | 3 | oo_oi__navfn | SUCCEEDED | 6.19 | 0 | 2.85 | 0 | 0 | False | 0 | 0.103 | - | 0.157 | 0 | - (0) | 1.000 |
| oo_oi | navfn | 4 | oo_oi__navfn | SUCCEEDED | 6.06 | 1 | 3.19 | 0 | 0 | False | 0 | 0.103 | - | 0.159 | 0 | - (0) | 1.000 |
| oo_oi | smac2d | 0 | oo_oi__smac2d | SUCCEEDED | 5.94 | 0 | 2.50 | 0 | 0 | False | 0 | 0.103 | - | 0.162 | 0 | - (0) | 1.000 |
| oo_oi | smac2d | 1 | oo_oi__smac2d | SUCCEEDED | 6.24 | 1 | 3.42 | 0 | 0 | False | 0 | 0.103 | - | 0.160 | 0 | - (0) | 1.000 |
| oo_oi | smac2d | 2 | oo_oi__smac2d | SUCCEEDED | 5.80 | 0 | 2.45 | 0 | 0 | False | 0 | 0.103 | - | 0.156 | 0 | - (0) | 1.000 |
| oo_oi | smac2d | 3 | oo_oi__smac2d | SUCCEEDED | 6.16 | 0 | 2.80 | 0 | 0 | False | 0 | 0.103 | - | 0.153 | 0 | - (0) | 1.000 |
| oo_oi | smac2d | 4 | oo_oi__smac2d | SUCCEEDED | 6.03 | 1 | 3.23 | 0 | 0 | False | 0 | 0.103 | - | 0.164 | 0 | - (0) | 0.999 |
| oi_me | navfn | 0 | oi_me__navfn | SUCCEEDED | 13.78 | 0 | 2.87 | 0 | 0 | False | 0 | 0.096 | - | 0.096 | 0 | 0.120 (12) | 1.000 |
| oi_me | navfn | 1 | oi_me__navfn | SUCCEEDED | 14.99 | 0 | 3.82 | 0 | 0 | False | 0 | 0.104 | - | 0.104 | 0 | - (0) | 1.000 |
| oi_me | navfn | 2 | oi_me__navfn | SUCCEEDED | 13.20 | 0 | 2.69 | 0 | 0 | False | 0 | 0.100 | - | 0.101 | 0 | 0.120 (2) | 1.000 |
| oi_me | navfn | 3 | oi_me__navfn | SUCCEEDED | 13.16 | 0 | 2.74 | 0 | 0 | False | 0 | 0.093 | - | 0.093 | 0 | 0.120 (14) | 1.000 |
| oi_me | navfn | 4 | oi_me__navfn | SUCCEEDED | 14.49 | 0 | 3.37 | 0 | 0 | False | 0 | 0.103 | - | 0.103 | 0 | - (0) | 1.000 |
| oi_me | smac2d | 0 | oi_me__smac2d | SUCCEEDED | 13.66 | 0 | 2.84 | 0 | 0 | False | 0 | 0.098 | - | 0.098 | 0 | - (0) | 1.000 |
| oi_me | smac2d | 1 | oi_me__smac2d | SUCCEEDED | 13.89 | 0 | 3.12 | 0 | 0 | False | 0 | 0.103 | - | 0.104 | 0 | 0.120 (2) | 1.000 |
| oi_me | smac2d | 2 | oi_me__smac2d | SUCCEEDED | 13.60 | 1 | 2.86 | 0 | 0 | False | 0 | 0.103 | - | 0.103 | 0 | - (0) | 1.000 |
| oi_me | smac2d | 3 | oi_me__smac2d | SUCCEEDED | 13.92 | 0 | 3.18 | 0 | 0 | False | 0 | 0.103 | - | 0.103 | 0 | - (0) | 1.000 |
| oi_me | smac2d | 4 | oi_me__smac2d | SUCCEEDED | 14.51 | 0 | 3.39 | 0 | 0 | False | 0 | 0.104 | - | 0.104 | 0 | - (0) | 1.000 |
| tb_drop | navfn | 0 | tb_drop__navfn | SUCCEEDED | 34.86 | 7 | 12.60 | 3 | 0 | False | 1 | 0.007 | 0.007 | 0.038 | 0 | 0.109 (71) | 1.000 |
| tb_drop | navfn | 1 | tb_drop__navfn | SUCCEEDED | 26.92 | 3 | 9.60 | 1 | 1 | False | 1 | 0.002 | 0.002 | 0.047 | 0 | 0.106 (50) | 1.000 |
| tb_drop | navfn | 2 | tb_drop__navfn | SUCCEEDED | 20.02 | 2 | 4.24 | 1 | 0 | False | 0 | 0.026 | 0.043 | 0.043 | 0 | 0.074 (56) | 1.000 |
| tb_drop | navfn | 3 | tb_drop__navfn | SUCCEEDED | 17.09 | 0 | 2.76 | 0 | 0 | False | 0 | 0.026 | 0.026 | 0.031 | 0 | 0.120 (65) | 1.000 |
| tb_drop | navfn | 4 | tb_drop__navfn | SUCCEEDED | 19.11 | 1 | 5.00 | 1 | 0 | False | 0 | 0.023 | 0.035 | 0.038 | 0 | 0.060 (50) | 1.000 |
| tb_drop | smac2d | 0 | tb_drop__smac2d | SUCCEEDED | 17.41 | 2 | 3.90 | 0 | 0 | False | 0 | 0.019 | 0.019 | 0.065 | 0 | 0.119 (30) | 1.000 |
| tb_drop | smac2d | 1 | tb_drop__smac2d | SUCCEEDED | 19.69 | 2 | 4.68 | 1 | 0 | False | 0 | 0.019 | 0.019 | 0.065 | 0 | 0.120 (28) | 1.000 |
| tb_drop | smac2d | 2 | tb_drop__smac2d | SUCCEEDED | 42.93 | 8 | 12.59 | 4 | 0 | False | 2 | 0.008 | 0.008 | 0.028 | 0 | 0.106 (68) | 1.000 |
| tb_drop | smac2d | 3 | tb_drop__smac2d | SUCCEEDED | 17.84 | 1 | 4.01 | 0 | 0 | False | 0 | 0.027 | 0.045 | 0.039 | 0 | 0.109 (40) | 1.000 |
| tb_drop | smac2d | 4 | tb_drop__smac2d | SUCCEEDED | 19.08 | 2 | 3.98 | 0 | 0 | False | 0 | 0.027 | 0.043 | 0.034 | 0 | 0.105 (68) | 1.000 |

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
