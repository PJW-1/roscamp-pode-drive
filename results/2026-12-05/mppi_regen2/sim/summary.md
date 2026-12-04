# 잡음 다시 뽑기 재비교 칸 요약 (`regen2_analyze.py` 출력)

## (가) 해 없음 판정 (기준 4.1절)

| 대상 (비교) | 1 띠 안 멈춤 0 | 2 띠 밖 멈춤 X ≤ Y | 3 성공 40/40 | 4 접촉 0 | 5 지나침 X − Y ≤ 2 SE | 판정 |
|---|---|---|---|---|---|---|
| G_regen (G) | 채움 | 채움 (0 대 0) | 채움 | 채움 | 채움 (oe3 17.3 대 18.0° (차이 -0.7, 2 SE 6.2); e3_box 15.8 대 13.5° (차이 2.3, 2 SE 5.2)) | **통과** |
| G_settle_v3_regen (G_settle_v3) | 채움 | 채움 (0 대 0) | 채움 | 채움 | 채움 (oe3 7.2 대 5.1° (차이 2.1, 2 SE 2.8); e3_box 9.1 대 6.7° (차이 2.4, 2 SE 3.9)) | **통과** |

## (나) 효과: 띠 안 10 s 멈춤 구간 수, 두 장면 합 (기준 4.2절, Fisher 정확 검정 한쪽 Y > X)

| 대상 X (비교 Y) | X 띠 안 / 구간 | Y 띠 안 (자리 아는 것) / 구간 | p | 판정 |
|---|---|---|---|---|
| G_regen (G) | 0 / 80 | 3 / 80 | 0.1226 | **효과 보이지 못함** |
| G_settle_v3_regen (G_settle_v3) | 0 / 80 | 2 / 80 | 0.2484 | **효과 보이지 못함** |

## controller · 장면 (쓴 구간)

| 장면 | controller | 성공 | 10 s 멈춤 (띠 안 · 밖) | 접촉 | 시간 s (방향별 평균) | 지나침 ° (평균 · 가운데 · n) | compute ms (p50 · p95 · 최대 · >50) | CPU % (구간) | 재개입 s/구간 | 주기 놓침 |
|---|---|---|---|---|---|---|---|---|---|---|
| oe3 | G_regen | 40/40 | 0 · 0 | 0 | to_e3 11.0 · to_oout 9.9 | 17.3 · 0.0 · 120 | 1.49 · 2.43 · 16.73 · 0 | 15.1 (40) | 0.91 | 8 |
| oe3 | G | 39/40 | 1 · 0 | 0 | to_e3 12.2 · to_oout 10.0 | 18.0 · 0.0 · 125 | 1.52 · 3.00 · 32.76 · 0 | 15.6 (40) | 1.14 | 12 |
| oe3 | G_settle_v3_regen | 40/40 | 0 · 0 | 0 | to_e3 10.4 · to_oout 8.9 | 7.2 · 2.3 · 65 | 1.47 · 2.50 · 17.26 · 0 | 15.4 (40) | 0.11 | 3 |
| oe3 | G_settle_v3 | 40/40 | 1 · 0 | 0 | to_e3 10.8 · to_oout 9.5 | 5.1 · 0.0 · 82 | 1.52 · 2.69 · 14.48 · 0 | 15.5 (40) | 0.22 | 12 |
| oe3 | RPP (A 칸) | 38/38 | 0 · 0 | 0 | to_e3 10.9 · to_oout 8.6 | - · - · 0 | - · - · - · 0 | 13.8 (38) | - | 0 |
| oe3 | RPP (B 칸) | 40/40 | 0 · 0 | 0 | to_e3 11.0 · to_oout 8.7 | - · - · 0 | - · - · - · 0 | 13.1 (40) | - | 0 |
| e3_box | G_regen | 40/40 | 0 · 0 | 0 | to_e3 14.1 · to_oout 9.4 | 15.8 · 0.0 · 137 | 1.28 · 1.81 · 3.43 · 0 | 13.3 (40) | 1.57 | 0 |
| e3_box | G | 40/40 | 2 · 0 | 0 | to_e3 15.6 · to_oout 9.1 | 13.5 · 0.0 · 144 | 1.24 · 1.80 · 6.11 · 0 | 12.3 (40) | 1.34 | 2 |
| e3_box | G_settle_v3_regen | 40/40 | 0 · 0 | 0 | to_e3 12.3 · to_oout 8.9 | 9.1 · 0.5 · 89 | 1.27 · 1.76 · 2.91 · 0 | 13.5 (40) | 0.77 | 0 |
| e3_box | G_settle_v3 | 40/40 | 1 · 0 | 0 | to_e3 13.1 · to_oout 9.1 | 6.7 · 0.0 · 100 | 1.24 · 1.78 · 3.09 · 0 | 12.2 (40) | 0.78 | 1 |
| e3_box | RPP (A 칸) | 40/40 | 0 · 0 | 0 | to_e3 11.6 · to_oout 9.1 | - · - · 0 | - · - · - · 0 | 10.7 (40) | - | 0 |
| e3_box | RPP (B 칸) | 40/40 | 0 · 0 | 0 | to_e3 11.8 · to_oout 9.0 | - · - · 0 | - · - · - · 0 | 11.5 (40) | - | 0 |

## 방향별 시간 차이 (X − Y, 판정 밖)

- oe3 G_regen − G to_e3: 11.03 대 12.19 s, 차이 -1.16, SE 0.65
- oe3 G_regen − G to_oout: 9.91 대 10.01 s, 차이 -0.11, SE 0.52
- oe3 G_settle_v3_regen − G_settle_v3 to_e3: 10.41 대 10.77 s, 차이 -0.36, SE 0.39
- oe3 G_settle_v3_regen − G_settle_v3 to_oout: 8.88 대 9.52 s, 차이 -0.64, SE 0.58
- e3_box G_regen − G to_e3: 14.05 대 15.64 s, 차이 -1.59, SE 0.83
- e3_box G_regen − G to_oout: 9.43 대 9.08 s, 차이 0.36, SE 0.53
- e3_box G_settle_v3_regen − G_settle_v3 to_e3: 12.30 대 13.08 s, 차이 -0.78, SE 0.53
- e3_box G_settle_v3_regen − G_settle_v3 to_oout: 8.89 대 9.11 s, 차이 -0.22, SE 0.20

## 칸별 CPU % (쓴 구간 전체)

- R2_e3box_A1: 12.2 % (60구간)
- R2_e3box_A2: 11.3 % (60구간)
- R2_e3box_B1: 13.3 % (60구간)
- R2_e3box_B2: 12.2 % (60구간)
- R2_oe3_A1: 17.5 % (58구간)
- R2_oe3_A2: 12.5 % (60구간)
- R2_oe3_B1: 15.3 % (60구간)
- R2_oe3_B2: 13.8 % (60구간)

## 10 s 멈춤 (본 구간 전체)

| 칸 | controller | 판 | 방향 | x | y | goal m | 띠 안 | 찾은 창 | stall_far s | BLOCKED | 쓴 구간 |
|---|---|---|---|---|---|---|---|---|---|---|---|
| R2_oe3_A1 | G | 5 | to_e3 | 0.523 | 0.337 | 0.152 | True | stall | 10.7 | 1 | True |
| R2_oe3_A1 | G_settle_v3 | 7 | to_oout | 0.248 | 0.543 | 0.103 | True | stall | 11.5 | 1 | True |
| R2_e3box_A1 | G | 5 | to_e3 | 0.481 | 0.320 | 0.178 | True | stall | 11.7 | 1 | True |
| R2_e3box_A2 | G | 5 | to_e3 | 0.481 | 0.315 | 0.176 | True | stall | 11.4 | 1 | True |
| R2_e3box_A2 | G_settle_v3 | 9 | to_e3 | 0.573 | 0.255 | 0.069 | True | stall | 12.2 | 1 | True |

## (다) 결정성: A1 · A2 같은 판의 멈춤 (판정 밖, 기준 6절)

- 되풀이 1묶음, 한 번 3묶음, 모름(다른 칸의 같은 구간 기록 없음) 0묶음.

| 장면 | controller | 판 | 방향 | 갈래 | 칸별 (멈춤 · 앞 progress 실패 수 · 앞 구간 실패) | 앞선 수 같음 |
|---|---|---|---|---|---|---|
| e3_box | G | 5 | to_e3 | 되풀이 | R2_e3box_A1 멈춤 띠 안 · 0 · 아니오; R2_e3box_A2 멈춤 띠 안 · 0 · 아니오 | 예 |
| e3_box | G_settle_v3 | 9 | to_e3 | 한 번 | R2_e3box_A1 안 멈춤 · 1 · 아니오; R2_e3box_A2 멈춤 띠 안 · 1 · 아니오 | 예 |
| oe3 | G | 5 | to_e3 | 한 번 | R2_oe3_A1 멈춤 띠 안 · 0 · 아니오; R2_oe3_A2 안 멈춤 · 0 · 아니오 | 예 |
| oe3 | G_settle_v3 | 7 | to_oout | 한 번 | R2_oe3_A1 멈춤 띠 안 · 1 · 아니오; R2_oe3_A2 안 멈춤 · 0 · 아니오 | 아니오 |

## 버린 판 · 보충

- oe3 A: 버림 [('R2_oe3_A1', 'FollowPathGoal', 5)], 보충 {'FollowPathMPPI_G': [], 'FollowPathMPPI_G_settle': []}, 모자람 {'FollowPathMPPI_G': 0, 'FollowPathMPPI_G_settle': 0}, 빠진 판 없음
- oe3 B: 버림 없음, 보충 {'FollowPathMPPI_G_regen': [], 'FollowPathMPPI_G_settle_regen': []}, 모자람 {'FollowPathMPPI_G_regen': 0, 'FollowPathMPPI_G_settle_regen': 0}, 빠진 판 없음
- e3_box A: 버림 없음, 보충 {'FollowPathMPPI_G': [], 'FollowPathMPPI_G_settle': []}, 모자람 {'FollowPathMPPI_G': 0, 'FollowPathMPPI_G_settle': 0}, 빠진 판 없음
- e3_box B: 버림 없음, 보충 {'FollowPathMPPI_G_regen': [], 'FollowPathMPPI_G_settle_regen': []}, 모자람 {'FollowPathMPPI_G_regen': 0, 'FollowPathMPPI_G_settle_regen': 0}, 빠진 판 없음

## 칸 유효 조건 (기준 5절)

- R2_oe3_A1: 유효 {"FollowPathMPPI_G": true, "FollowPathMPPI_G:settle": true, "FollowPathMPPI_G:regen": true, "FollowPathMPPI_G_settle": true, "FollowPathMPPI_G_settle:settle": true, "FollowPathMPPI_G_settle:regen": true}
- R2_oe3_A2: 유효 {"FollowPathMPPI_G": true, "FollowPathMPPI_G:settle": true, "FollowPathMPPI_G:regen": true, "FollowPathMPPI_G_settle": true, "FollowPathMPPI_G_settle:settle": true, "FollowPathMPPI_G_settle:regen": true}
- R2_oe3_B1: 유효 {"FollowPathMPPI_G_regen": true, "FollowPathMPPI_G_regen:settle": true, "FollowPathMPPI_G_regen:regen": true, "FollowPathMPPI_G_settle_regen": true, "FollowPathMPPI_G_settle_regen:settle": true, "FollowPathMPPI_G_settle_regen:regen": true}
- R2_oe3_B2: 유효 {"FollowPathMPPI_G_regen": true, "FollowPathMPPI_G_regen:settle": true, "FollowPathMPPI_G_regen:regen": true, "FollowPathMPPI_G_settle_regen": true, "FollowPathMPPI_G_settle_regen:settle": true, "FollowPathMPPI_G_settle_regen:regen": true}
- R2_e3box_A1: 유효 {"FollowPathMPPI_G": true, "FollowPathMPPI_G:settle": true, "FollowPathMPPI_G:regen": true, "FollowPathMPPI_G_settle": true, "FollowPathMPPI_G_settle:settle": true, "FollowPathMPPI_G_settle:regen": true}
- R2_e3box_A2: 유효 {"FollowPathMPPI_G": true, "FollowPathMPPI_G:settle": true, "FollowPathMPPI_G:regen": true, "FollowPathMPPI_G_settle": true, "FollowPathMPPI_G_settle:settle": true, "FollowPathMPPI_G_settle:regen": true}
- R2_e3box_B1: 유효 {"FollowPathMPPI_G_regen": true, "FollowPathMPPI_G_regen:settle": true, "FollowPathMPPI_G_regen:regen": true, "FollowPathMPPI_G_settle_regen": true, "FollowPathMPPI_G_settle_regen:settle": true, "FollowPathMPPI_G_settle_regen:regen": true}
- R2_e3box_B2: 유효 {"FollowPathMPPI_G_regen": true, "FollowPathMPPI_G_regen:settle": true, "FollowPathMPPI_G_regen:regen": true, "FollowPathMPPI_G_settle_regen": true, "FollowPathMPPI_G_settle_regen:settle": true, "FollowPathMPPI_G_settle_regen:regen": true}

## 정착 요약 줄

- R2_oe3_A1: {"G_settle_v3": {"handoffs": 48.0, "settles": 24.0, "timeouts": 0.0, "blocked": 0.0, "wait_s_mean": 0.345, "wait_s_max": 0.476, "w_start_abs_mean": 0.905, "w_end_abs_mean": 0.255}}
- R2_oe3_A2: {"G_settle_v3": {"handoffs": 36.0, "settles": 28.0, "timeouts": 0.0, "blocked": 0.0, "wait_s_mean": 0.315, "wait_s_max": 0.432, "w_start_abs_mean": 0.847, "w_end_abs_mean": 0.3}}
- R2_oe3_B1: {"G_settle_v3_regen": {"handoffs": 31.0, "settles": 22.0, "timeouts": 0.0, "blocked": 0.0, "wait_s_mean": 0.368, "wait_s_max": 0.44, "w_start_abs_mean": 0.961, "w_end_abs_mean": 0.293}}
- R2_oe3_B2: {"G_settle_v3_regen": {"handoffs": 35.0, "settles": 24.0, "timeouts": 0.0, "blocked": 0.0, "wait_s_mean": 0.345, "wait_s_max": 0.432, "w_start_abs_mean": 0.913, "w_end_abs_mean": 0.287}}
- R2_e3box_A1: {"G_settle_v3": {"handoffs": 50.0, "settles": 38.0, "timeouts": 0.0, "blocked": 0.0, "wait_s_mean": 0.3, "wait_s_max": 0.468, "w_start_abs_mean": 0.803, "w_end_abs_mean": 0.301}}
- R2_e3box_A2: {"G_settle_v3": {"handoffs": 55.0, "settles": 33.0, "timeouts": 0.0, "blocked": 0.0, "wait_s_mean": 0.316, "wait_s_max": 0.42, "w_start_abs_mean": 0.852, "w_end_abs_mean": 0.3}}
- R2_e3box_B1: {"G_settle_v3_regen": {"handoffs": 45.0, "settles": 34.0, "timeouts": 0.0, "blocked": 0.0, "wait_s_mean": 0.31, "wait_s_max": 0.412, "w_start_abs_mean": 0.838, "w_end_abs_mean": 0.297}}
- R2_e3box_B2: {"G_settle_v3_regen": {"handoffs": 46.0, "settles": 35.0, "timeouts": 0.0, "blocked": 1.0, "wait_s_mean": 0.295, "wait_s_max": 0.4, "w_start_abs_mean": 0.809, "w_end_abs_mean": 0.279}}
