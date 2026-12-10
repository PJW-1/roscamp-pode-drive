**판정: V1 A1 채택: A1 미채택(바탕 그대로): e3_box 회전 s 평균 4.45 ≥ 바탕 4.43**

# MPPI v2 V1 칸 요약 (v2_analyze.py가 만든다)

- 기준: `docs/mppi_v2_criteria_2026-12-09.md` 2 ~ 5절.

## 유효 조건

- V1_oe3: RPP odom 채움, G_settle dc 채움/settle 채움, G_settle_A1 dc 채움/settle 채움
- V1_oe3_r1: RPP odom 채움, G_settle dc 채움/settle 채움, G_settle_A1 dc 채움/settle 채움
- V1_e3box: RPP odom 채움, G_settle dc 채움/settle 채움, G_settle_A1 dc 채움/settle 채움
- V1_e3box_r1: RPP odom 채움, G_settle dc 채움/settle 채움, G_settle_A1 dc 채움/settle 채움

## V1_oe3 (oe3)

| controller | 구간 | 성공 | 10 s 멈춤 | 접촉 | 모르는 구간 | 완비 | 회전 s 평균 | 지나침 ° 평균 (넘김 수) | 시간 s (방향별 평균 ± SE) | 재개입 s/구간 | compute ms p50 · p95 · 최대 (> 50) | 주기 놓침 (합 / rtf ≥ 0.9 구간) |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| RPP | 20 | 20/20 | 0 | 0 | 0 | 예 | 3.83 | 2.2 (39, 뺌 0) | to_e3 11.0 ± 0.0, to_oout 8.6 ± 0.0 | - | - · - · - (0) | 0 / 20 |
| G_settle | 18 | 18/18 | 3 | 0 | 0 | 아니오 | 4.06 | 4.0 (40, 뺌 0) | to_e3 11.5 ± 0.6, to_oout 13.0 ± 2.1 | 0.27 | 1.88 · 6.71 · 34.87 (0) | 21 / 18 |
| G_settle_A1 | 18 | 18/18 | 1 | 0 | 0 | 아니오 | 3.76 | 9.2 (28, 뺌 0) | to_e3 10.1 ± 0.3, to_oout 9.4 ± 0.8 | 0.26 | 1.73 · 4.34 · 15.90 (0) | 10 / 18 |

- 실시간 비: 버린 판 17개 [('FollowPathGoal', 5), ('FollowPathGoal', 6), ('FollowPathGoal', 7), ('FollowPathGoal', 8), ('FollowPathMPPI_G_settle', 4), ('FollowPathMPPI_G_settle', 5), ('FollowPathMPPI_G_settle', 6), ('FollowPathMPPI_G_settle', 7), ('FollowPathMPPI_G_settle', 8), ('FollowPathMPPI_G_settle', 9), ('FollowPathMPPI_G_settle_A1', 3), ('FollowPathMPPI_G_settle_A1', 4), ('FollowPathMPPI_G_settle_A1', 5), ('FollowPathMPPI_G_settle_A1', 6), ('FollowPathMPPI_G_settle_A1', 7), ('FollowPathMPPI_G_settle_A1', 8), ('FollowPathMPPI_G_settle_A1', 9)], 붙인 판 {'FollowPathGoal': [1, 2, 3, 4], 'FollowPathMPPI_G_settle': [2, 3, 4, 5, 6], 'FollowPathMPPI_G_settle_A1': [1, 2, 3, 4, 5, 6]}, 못 채운 판 {'FollowPathGoal': 0, 'FollowPathMPPI_G_settle': 1, 'FollowPathMPPI_G_settle_A1': 1}, 실시간 비를 모르는 구간 0
- 모자란 판 보충: {'FollowPathMPPI_G_settle': [], 'FollowPathMPPI_G_settle_A1': []}, 짝 없는 판(채우지 않음) 없음

10 s 멈춤 구간 (자리 = 멈춤 창 가운데 시각의 참값, 목표 앞 = E-3 목표 0.30 m 안):

| controller | 방향 | 판 | x | y | goal까지 m | E-3 목표 앞 | 멈춤 s | BLOCKED |
|---|---|---|---|---|---|---|---|---|
| G_settle | to_oout | 1 | 0.612 | 0.263 | 0.560 | False | 11.6 | 1 |
| G_settle | to_oout | 3 | 0.609 | 0.252 | 0.565 | False | 21.9 | 2 |
| G_settle | to_oout | 103 | 0.253 | 0.561 | 0.094 | False | 11.4 | 1 |
| G_settle_A1 | to_oout | 102 | 0.598 | 0.259 | 0.553 | False | 11.4 | 1 |

## V1_e3box (e3_box)

| controller | 구간 | 성공 | 10 s 멈춤 | 접촉 | 모르는 구간 | 완비 | 회전 s 평균 | 지나침 ° 평균 (넘김 수) | 시간 s (방향별 평균 ± SE) | 재개입 s/구간 | compute ms p50 · p95 · 최대 (> 50) | 주기 놓침 (합 / rtf ≥ 0.9 구간) |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| RPP | 20 | 20/20 | 0 | 0 | 0 | 예 | 4.04 | 4.4 (59, 뺌 1) | to_e3 11.6 ± 0.1, to_oout 9.1 ± 0.1 | - | - · - · - (0) | 0 / 20 |
| G_settle | 20 | 19/20 | 2 | 0 | 0 | 예 | 4.43 | 4.8 (69, 뺌 0) | to_e3 15.2 ± 1.3, to_oout 10.3 ± 1.1 | 0.90 | 2.08 · 7.95 · 39.86 (0) | 31 / 20 |
| G_settle_A1 | 20 | 20/20 | 0 | 0 | 0 | 예 | 4.45 | 9.9 (50, 뺌 0) | to_e3 12.1 ± 0.3, to_oout 9.2 ± 0.4 | 0.89 | 2.01 · 6.70 · 20.02 (0) | 15 / 20 |

- 실시간 비: 버린 판 17개 [('FollowPathGoal', 1), ('FollowPathGoal', 2), ('FollowPathGoal', 3), ('FollowPathGoal', 4), ('FollowPathGoal', 5), ('FollowPathGoal', 6), ('FollowPathGoal', 7), ('FollowPathGoal', 8), ('FollowPathMPPI_G_settle', 1), ('FollowPathMPPI_G_settle', 2), ('FollowPathMPPI_G_settle', 4), ('FollowPathMPPI_G_settle', 5), ('FollowPathMPPI_G_settle_A1', 1), ('FollowPathMPPI_G_settle_A1', 2), ('FollowPathMPPI_G_settle_A1', 4), ('FollowPathMPPI_G_settle_A1', 5), ('FollowPathMPPI_G_settle_A1', 8)], 붙인 판 {'FollowPathGoal': [0, 1, 2, 3, 4, 5, 6, 7], 'FollowPathMPPI_G_settle': [0, 1, 2, 3], 'FollowPathMPPI_G_settle_A1': [0, 1, 2, 3, 4]}, 못 채운 판 {'FollowPathGoal': 0, 'FollowPathMPPI_G_settle': 0, 'FollowPathMPPI_G_settle_A1': 0}, 실시간 비를 모르는 구간 0
- 모자란 판 보충: 없음, 짝 없는 판(채우지 않음) 없음

10 s 멈춤 구간 (자리 = 멈춤 창 가운데 시각의 참값, 목표 앞 = E-3 목표 0.30 m 안):

| controller | 방향 | 판 | x | y | goal까지 m | E-3 목표 앞 | 멈춤 s | BLOCKED |
|---|---|---|---|---|---|---|---|---|
| G_settle | to_e3 | 8 | 0.570 | 0.260 | 0.073 | True | 13.8 | 1 |
| G_settle | to_oout | 3 | 0.247 | 0.553 | 0.095 | False | 11.1 | 1 |
