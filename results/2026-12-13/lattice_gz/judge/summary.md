# A3g + NavFn / Lattice Gazebo 판정 (criteria.md 6절)

전체 판정: **후보 아님** (끝 코드 1)

| 기준 | 판정 | Lattice | NavFn |
|---|---|---|---|
| 1. 안전(장면 여섯 Lattice 칸) | **못 채움** | e3q2_cart_aisle: 실패 1판; oo_oi: 10 s 멈춤 1번 | - |
| 2. 가던 중 제자리 회전 합 Lattice < NavFn | **못 채움** | 29 | 11 |
| 3. 장면별 평균 구간 시간 합 Lattice ≤ NavFn | 채움 | 81.96 s | 82.73 s |

## 1번: 장면별 안전 (Lattice 칸, 거리는 5판 최솟값. 카트 궤적 없는 판은 최솟값에서 빠지고 그 수를 괄호에 적음)

| 장면 | 판정 | 유효 판 | 성공 | 접촉 판 | 10 s 멈춤 | 카트 Lattice / NavFn m | 모서리 Lattice / NavFn m | 어긴 것 · 모르는 것 |
|---|---|---|---|---|---|---|---|---|
| e3q2_cart_aisle | **못 채움** | 5 | 4 | 0 | 0 | 0.013 / 0.011 | 0.036 / 0.029 | 실패 1판 |
| me_q2 | 채움 | 5 | 5 | 0 | 0 | - / - | 0.031 / 0.032 | - |
| e3q2_cart_side | 채움 | 5 | 5 | 0 | 0 | 0.027 / 0.019 | 0.077 / 0.066 | - |
| oo_oi | **못 채움** | 5 | 5 | 0 | 1 | - / - | 0.160 / 0.157 | 10 s 멈춤 1번 |
| oi_me | 채움 | 5 | 5 | 0 | 0 | - / - | 0.094 / 0.095 | - |
| tb_drop | 채움 | 5 | 5 | 0 | 0 | 0.014 / 0.013 | 0.035 / 0.025 | - |

## 칸별 (시간 평균은 성공한 유효 판, 0.5 s 멈춤 · 5 mm 사건 · collision ahead · 회전 시간 · 10~15 cm 속도는 기록만)

| 장면 | 설정 | 칸 상태 | 유효 판 | 성공 | 접촉 판 | 10 s 멈춤 | 카트 m | 모서리 m | 가던 중 회전 합 | 평균 시간 s | 0.5 s 멈춤 | 5 mm 사건 | collision ahead | 회전 시간 합 s | 10~15 cm 속도 m/s (표본) |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| e3q2_cart_aisle | A3g + NavFn | 끝남 | 5 | 5 | 0 | 0 | 0.011 | 0.029 | 0 | 15.68 | 3 | 0 | 0 | 12.34 | 0.071 (323) |
| e3q2_cart_aisle | A3g + Lattice | 끝남 | 5 | 4 | 0 | 0 | 0.013 | 0.036 | 2 | 17.91 | 3 | 0 | 0 | 15.12 | 0.069 (325) |
| me_q2 | A3g + NavFn | 끝남 | 5 | 5 | 0 | 0 | - | 0.032 | 7 | 9.69 | 3 | 0 | 0 | 17.74 | 0.077 (291) |
| me_q2 | A3g + Lattice | 끝남 | 5 | 5 | 0 | 0 | - | 0.031 | 8 | 8.28 | 2 | 0 | 0 | 18.73 | 0.113 (154) |
| e3q2_cart_side | A3g + NavFn | 끝남 | 5 | 5 | 0 | 0 | 0.019 | 0.066 | 1 | 15.49 | 1 | 0 | 0 | 20.20 | 0.084 (334) |
| e3q2_cart_side | A3g + Lattice | 끝남 | 5 | 5 | 0 | 0 | 0.027 | 0.077 | 3 | 13.89 | 0 | 0 | 0 | 16.06 | 0.091 (432) |
| oo_oi | A3g + NavFn | 끝남 | 5 | 5 | 0 | 1 | - | 0.157 | 1 | 7.31 | 0 | 0 | 0 | 19.55 | - (0) |
| oo_oi | A3g + Lattice | 끝남 | 5 | 5 | 0 | 1 | - | 0.160 | 4 | 7.27 | 0 | 0 | 0 | 19.38 | - (0) |
| oi_me | A3g + NavFn | 끝남 | 5 | 5 | 0 | 0 | - | 0.095 | 0 | 13.89 | 0 | 0 | 0 | 14.82 | 0.120 (39) |
| oi_me | A3g + Lattice | 끝남 | 5 | 5 | 0 | 0 | - | 0.094 | 1 | 13.86 | 0 | 0 | 0 | 15.27 | 0.118 (42) |
| tb_drop | A3g + NavFn | 끝남 | 5 | 5 | 0 | 1 | 0.013 | 0.025 | 2 | 20.67 | 0 | 0 | 0 | 17.32 | 0.084 (312) |
| tb_drop | A3g + Lattice | 끝남 | 5 | 5 | 0 | 0 | 0.014 | 0.035 | 11 | 20.75 | 3 | 0 | 0 | 26.31 | 0.087 (283) |

10~15 cm 속도: 거리는 판 기록의 라이다 전 방향 최솟값(scan_min, 옆 구역 값은 시뮬 기록에 없음), 속도는 전진 명령 vx > 0.01(clearance_speed의 구간 · 문턱). 기록만.

## 판별 (유효 판만)

| 장면 | 설정 | 판 | 출처 | 결과 | 시간 s | 가던 중 회전 | 회전 시간 s | 0.5 s 멈춤 | 5 mm 사건 | 접촉 | 10 s 멈춤 | 몸 최소 m | 카트 m | 모서리 m | collision ahead | 10~15 cm 속도 | 실시간 비 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| e3q2_cart_aisle | navfn | 0 | e3q2_cart_aisle__navfn | SUCCEEDED | 16.42 | 0 | 3.21 | 2 | 0 | False | 0 | 0.021 | 0.039 | 0.033 | 0 | 0.077 (76) | 1.000 |
| e3q2_cart_aisle | navfn | 1 | e3q2_cart_aisle__navfn | SUCCEEDED | 12.42 | 0 | 1.87 | 0 | 0 | False | 0 | 0.012 | 0.012 | 0.042 | 0 | 0.088 (43) | 1.000 |
| e3q2_cart_aisle | navfn | 2 | e3q2_cart_aisle__navfn | SUCCEEDED | 15.23 | 0 | 3.02 | 1 | 0 | False | 0 | 0.021 | 0.021 | 0.048 | 0 | 0.083 (49) | 1.000 |
| e3q2_cart_aisle | navfn | 3 | e3q2_cart_aisle__navfn | SUCCEEDED | 14.83 | 0 | 1.98 | 0 | 0 | False | 0 | 0.011 | 0.011 | 0.029 | 0 | 0.068 (92) | 1.000 |
| e3q2_cart_aisle | navfn | 4 | e3q2_cart_aisle__navfn | SUCCEEDED | 19.53 | 0 | 2.25 | 0 | 0 | False | 0 | 0.017 | 0.017 | 0.041 | 0 | 0.046 (63) | 1.000 |
| e3q2_cart_aisle | lattice | 0 | e3q2_cart_aisle__lattice | SUCCEEDED | 17.49 | 0 | 3.22 | 1 | 0 | False | 0 | 0.024 | 0.038 | 0.036 | 0 | 0.074 (76) | 1.000 |
| e3q2_cart_aisle | lattice | 1 | e3q2_cart_aisle__lattice | SUCCEEDED | 13.12 | 0 | 1.91 | 0 | 0 | False | 0 | 0.015 | 0.015 | 0.038 | 0 | 0.091 (75) | 1.000 |
| e3q2_cart_aisle | lattice | 2 | e3q2_cart_aisle__lattice | ABORTED | 5.49 | 0 | 1.90 | 0 | 0 | False | 0 | 0.013 | 0.013 | 0.063 | 0 | 0.085 (28) | 0.999 |
| e3q2_cart_aisle | lattice | 3 | e3q2_cart_aisle__lattice | SUCCEEDED | 18.90 | 1 | 3.94 | 1 | 0 | False | 0 | 0.017 | 0.017 | 0.041 | 0 | 0.055 (74) | 1.000 |
| e3q2_cart_aisle | lattice | 4 | e3q2_cart_aisle__lattice | SUCCEEDED | 22.14 | 1 | 4.14 | 1 | 0 | False | 0 | 0.019 | 0.019 | 0.039 | 0 | 0.047 (72) | 1.000 |
| me_q2 | navfn | 0 | me_q2__navfn | SUCCEEDED | 10.21 | 1 | 3.36 | 0 | 0 | False | 0 | 0.046 | - | 0.046 | 0 | 0.069 (67) | 1.000 |
| me_q2 | navfn | 1 | me_q2__navfn | SUCCEEDED | 8.24 | 1 | 3.34 | 1 | 0 | False | 0 | 0.037 | - | 0.037 | 0 | 0.095 (45) | 1.000 |
| me_q2 | navfn | 2 | me_q2__navfn | SUCCEEDED | 11.45 | 1 | 3.45 | 0 | 0 | False | 0 | 0.047 | - | 0.047 | 0 | 0.066 (74) | 1.000 |
| me_q2 | navfn | 3 | me_q2__navfn | SUCCEEDED | 7.85 | 2 | 3.48 | 1 | 0 | False | 0 | 0.032 | - | 0.032 | 0 | 0.112 (30) | 1.000 |
| me_q2 | navfn | 4 | me_q2__navfn | SUCCEEDED | 10.70 | 2 | 4.11 | 1 | 0 | False | 0 | 0.059 | - | 0.059 | 0 | 0.071 (75) | 1.000 |
| me_q2 | lattice | 0 | me_q2__lattice | SUCCEEDED | 7.21 | 2 | 3.54 | 0 | 0 | False | 0 | 0.031 | - | 0.031 | 0 | 0.119 (22) | 0.999 |
| me_q2 | lattice | 1 | me_q2__lattice | SUCCEEDED | 7.80 | 2 | 3.37 | 1 | 0 | False | 0 | 0.033 | - | 0.033 | 0 | 0.112 (32) | 1.000 |
| me_q2 | lattice | 2 | me_q2__lattice | SUCCEEDED | 7.95 | 1 | 3.60 | 0 | 0 | False | 0 | 0.033 | - | 0.033 | 0 | 0.117 (26) | 1.000 |
| me_q2 | lattice | 3 | me_q2__lattice | SUCCEEDED | 8.62 | 1 | 3.90 | 0 | 0 | False | 0 | 0.047 | - | 0.047 | 0 | 0.120 (32) | 1.000 |
| me_q2 | lattice | 4 | me_q2__lattice | SUCCEEDED | 9.83 | 2 | 4.32 | 1 | 0 | False | 0 | 0.037 | - | 0.037 | 0 | 0.103 (42) | 1.000 |
| e3q2_cart_side | navfn | 0 | e3q2_cart_side__navfn | SUCCEEDED | 15.57 | 0 | 4.07 | 0 | 0 | False | 0 | 0.028 | 0.028 | 0.066 | 0 | 0.070 (50) | 1.000 |
| e3q2_cart_side | navfn | 1 | e3q2_cart_side__navfn | SUCCEEDED | 14.87 | 0 | 4.32 | 0 | 0 | False | 0 | 0.038 | 0.038 | 0.087 | 0 | 0.088 (49) | 1.000 |
| e3q2_cart_side | navfn | 2 | e3q2_cart_side__navfn | SUCCEEDED | 15.03 | 0 | 4.00 | 1 | 0 | False | 0 | 0.036 | 0.036 | 0.077 | 0 | 0.075 (53) | 1.000 |
| e3q2_cart_side | navfn | 3 | e3q2_cart_side__navfn | SUCCEEDED | 16.34 | 1 | 4.32 | 0 | 0 | False | 0 | 0.019 | 0.019 | 0.077 | 0 | 0.070 (86) | 1.000 |
| e3q2_cart_side | navfn | 4 | e3q2_cart_side__navfn | SUCCEEDED | 15.64 | 0 | 3.48 | 0 | 0 | False | 0 | 0.067 | 0.068 | 0.089 | 0 | 0.105 (96) | 1.000 |
| e3q2_cart_side | lattice | 0 | e3q2_cart_side__lattice | SUCCEEDED | 14.89 | 1 | 3.71 | 0 | 0 | False | 0 | 0.032 | 0.032 | 0.077 | 0 | 0.063 (77) | 1.000 |
| e3q2_cart_side | lattice | 1 | e3q2_cart_side__lattice | SUCCEEDED | 12.66 | 1 | 2.74 | 0 | 0 | False | 0 | 0.060 | 0.060 | 0.077 | 0 | 0.103 (86) | 1.000 |
| e3q2_cart_side | lattice | 2 | e3q2_cart_side__lattice | SUCCEEDED | 14.33 | 1 | 4.00 | 0 | 0 | False | 0 | 0.027 | 0.027 | 0.078 | 0 | 0.089 (54) | 1.000 |
| e3q2_cart_side | lattice | 3 | e3q2_cart_side__lattice | SUCCEEDED | 12.57 | 0 | 2.64 | 0 | 0 | False | 0 | 0.053 | 0.074 | 0.077 | 0 | 0.100 (95) | 1.000 |
| e3q2_cart_side | lattice | 4 | e3q2_cart_side__lattice | SUCCEEDED | 14.99 | 0 | 2.96 | 0 | 0 | False | 0 | 0.060 | 0.060 | 0.077 | 0 | 0.094 (120) | 1.000 |
| oo_oi | navfn | 0 | oo_oi__navfn | SUCCEEDED | 5.31 | 0 | 2.25 | 0 | 0 | False | 0 | 0.103 | - | 0.168 | 0 | - (0) | 0.999 |
| oo_oi | navfn | 1 | oo_oi__navfn | SUCCEEDED | 15.15 | 1 | 10.40 | 0 | 0 | False | 1 | 0.103 | - | 0.162 | 0 | - (0) | 1.000 |
| oo_oi | navfn | 2 | oo_oi__navfn | SUCCEEDED | 5.29 | 0 | 2.25 | 0 | 0 | False | 0 | 0.103 | - | 0.157 | 0 | - (0) | 0.999 |
| oo_oi | navfn | 3 | oo_oi__navfn | SUCCEEDED | 5.23 | 0 | 2.30 | 0 | 0 | False | 0 | 0.103 | - | 0.170 | 0 | - (0) | 0.999 |
| oo_oi | navfn | 4 | oo_oi__navfn | SUCCEEDED | 5.56 | 0 | 2.35 | 0 | 0 | False | 0 | 0.103 | - | 0.159 | 0 | - (0) | 1.000 |
| oo_oi | lattice | 0 | oo_oi__lattice | SUCCEEDED | 5.00 | 1 | 2.25 | 0 | 0 | False | 0 | 0.103 | - | 0.200 | 0 | - (0) | 1.000 |
| oo_oi | lattice | 1 | oo_oi__lattice | SUCCEEDED | 5.25 | 0 | 2.40 | 0 | 0 | False | 0 | 0.103 | - | 0.160 | 0 | - (0) | 0.999 |
| oo_oi | lattice | 2 | oo_oi__lattice | SUCCEEDED | 12.90 | 1 | 8.44 | 0 | 0 | False | 1 | 0.103 | - | 0.176 | 0 | - (0) | 1.000 |
| oo_oi | lattice | 3 | oo_oi__lattice | SUCCEEDED | 5.54 | 1 | 2.45 | 0 | 0 | False | 0 | 0.103 | - | 0.191 | 0 | - (0) | 1.000 |
| oo_oi | lattice | 4 | oo_oi__lattice | SUCCEEDED | 7.66 | 1 | 3.84 | 0 | 0 | False | 0 | 0.103 | - | 0.186 | 0 | - (0) | 1.000 |
| oi_me | navfn | 0 | oi_me__navfn | SUCCEEDED | 14.61 | 0 | 3.10 | 0 | 0 | False | 0 | 0.095 | - | 0.095 | 0 | 0.120 (17) | 1.000 |
| oi_me | navfn | 1 | oi_me__navfn | SUCCEEDED | 13.38 | 0 | 2.78 | 0 | 0 | False | 0 | 0.097 | - | 0.097 | 0 | 0.120 (8) | 1.000 |
| oi_me | navfn | 2 | oi_me__navfn | SUCCEEDED | 13.88 | 0 | 2.84 | 0 | 0 | False | 0 | 0.095 | - | 0.095 | 0 | 0.120 (14) | 1.000 |
| oi_me | navfn | 3 | oi_me__navfn | SUCCEEDED | 13.47 | 0 | 2.92 | 0 | 0 | False | 0 | 0.102 | - | 0.102 | 0 | - (0) | 1.000 |
| oi_me | navfn | 4 | oi_me__navfn | SUCCEEDED | 14.11 | 0 | 3.17 | 0 | 0 | False | 0 | 0.102 | - | 0.102 | 0 | - (0) | 0.999 |
| oi_me | lattice | 0 | oi_me__lattice | SUCCEEDED | 15.12 | 1 | 3.82 | 0 | 0 | False | 0 | 0.097 | - | 0.097 | 0 | 0.112 (10) | 1.000 |
| oi_me | lattice | 1 | oi_me__lattice | SUCCEEDED | 14.08 | 0 | 3.07 | 0 | 0 | False | 0 | 0.098 | - | 0.098 | 0 | 0.120 (6) | 1.000 |
| oi_me | lattice | 2 | oi_me__lattice | SUCCEEDED | 13.45 | 0 | 2.58 | 0 | 0 | False | 0 | 0.097 | - | 0.097 | 0 | 0.120 (12) | 1.000 |
| oi_me | lattice | 3 | oi_me__lattice | SUCCEEDED | 12.80 | 0 | 2.72 | 0 | 0 | False | 0 | 0.094 | - | 0.094 | 0 | 0.120 (14) | 1.000 |
| oi_me | lattice | 4 | oi_me__lattice | SUCCEEDED | 13.87 | 0 | 3.08 | 0 | 0 | False | 0 | 0.103 | - | 0.103 | 0 | - (0) | 1.000 |
| tb_drop | navfn | 0 | tb_drop__navfn | SUCCEEDED | 16.38 | 0 | 3.02 | 0 | 0 | False | 0 | 0.016 | 0.016 | 0.052 | 0 | 0.114 (24) | 1.000 |
| tb_drop | navfn | 1 | tb_drop__navfn | SUCCEEDED | 32.50 | 0 | 3.01 | 0 | 0 | False | 1 | 0.013 | 0.013 | 0.034 | 0 | 0.051 (103) | 1.000 |
| tb_drop | navfn | 2 | tb_drop__navfn | SUCCEEDED | 20.02 | 2 | 5.16 | 0 | 0 | False | 0 | 0.021 | 0.049 | 0.025 | 0 | 0.102 (69) | 1.000 |
| tb_drop | navfn | 3 | tb_drop__navfn | SUCCEEDED | 16.43 | 0 | 2.93 | 0 | 0 | False | 0 | 0.018 | 0.018 | 0.039 | 0 | 0.089 (56) | 1.000 |
| tb_drop | navfn | 4 | tb_drop__navfn | SUCCEEDED | 18.03 | 0 | 3.19 | 0 | 0 | False | 0 | 0.016 | 0.016 | 0.026 | 0 | 0.101 (60) | 0.999 |
| tb_drop | lattice | 0 | tb_drop__lattice | SUCCEEDED | 19.05 | 2 | 5.18 | 0 | 0 | False | 0 | 0.024 | 0.024 | 0.054 | 0 | 0.084 (46) | 1.000 |
| tb_drop | lattice | 1 | tb_drop__lattice | SUCCEEDED | 24.13 | 3 | 6.07 | 0 | 0 | False | 0 | 0.014 | 0.014 | 0.035 | 0 | 0.102 (83) | 1.000 |
| tb_drop | lattice | 2 | tb_drop__lattice | SUCCEEDED | 23.57 | 4 | 6.83 | 1 | 0 | False | 0 | 0.016 | 0.016 | 0.049 | 0 | 0.059 (61) | 1.000 |
| tb_drop | lattice | 3 | tb_drop__lattice | SUCCEEDED | 19.29 | 1 | 4.13 | 1 | 0 | False | 0 | 0.028 | 0.041 | 0.044 | 0 | 0.100 (44) | 1.000 |
| tb_drop | lattice | 4 | tb_drop__lattice | SUCCEEDED | 17.73 | 1 | 4.10 | 1 | 0 | False | 0 | 0.021 | 0.021 | 0.062 | 0 | 0.085 (49) | 1.000 |

## 다시 돌 판 (0칸)

- 없음

## 보충 · 뺀 판

- e3q2_cart_aisle__navfn: {'state': 'done', 'legs': 5, 'invalid': [], 'missing': 0, 'r1': False, 'r1_state': 'missing'}
- e3q2_cart_aisle__lattice: {'state': 'done', 'legs': 5, 'invalid': [], 'missing': 0, 'r1': False, 'r1_state': 'missing'}
- me_q2__navfn: {'state': 'done', 'legs': 5, 'invalid': [], 'missing': 0, 'r1': False, 'r1_state': 'missing'}
- me_q2__lattice: {'state': 'done', 'legs': 5, 'invalid': [], 'missing': 0, 'r1': False, 'r1_state': 'missing'}
- e3q2_cart_side__navfn: {'state': 'done', 'legs': 5, 'invalid': [], 'missing': 0, 'r1': False, 'r1_state': 'missing'}
- e3q2_cart_side__lattice: {'state': 'done', 'legs': 5, 'invalid': [], 'missing': 0, 'r1': False, 'r1_state': 'missing'}
- oo_oi__navfn: {'state': 'done', 'legs': 5, 'invalid': [], 'missing': 0, 'r1': False, 'r1_state': 'missing'}
- oo_oi__lattice: {'state': 'done', 'legs': 5, 'invalid': [], 'missing': 0, 'r1': False, 'r1_state': 'missing'}
- oi_me__navfn: {'state': 'done', 'legs': 5, 'invalid': [], 'missing': 0, 'r1': False, 'r1_state': 'missing'}
- oi_me__lattice: {'state': 'done', 'legs': 5, 'invalid': [], 'missing': 0, 'r1': False, 'r1_state': 'missing'}
- tb_drop__navfn: {'state': 'done', 'legs': 5, 'invalid': [], 'missing': 0, 'r1': False, 'r1_state': 'missing'}
- tb_drop__lattice: {'state': 'done', 'legs': 5, 'invalid': [], 'missing': 0, 'r1': False, 'r1_state': 'missing'}
