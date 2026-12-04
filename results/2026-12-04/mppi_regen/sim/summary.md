# 잡음 다시 뽑기 칸 요약 (`regen_analyze.py` 출력)

## 판정 (기준 4절)

| 대상 (비교) | 1 띠 안 멈춤 0 | 2 띠 밖 멈춤 X ≤ Y | 3 성공 20/20 | 4 접촉 0 | 5 지나침 X − Y ≤ 2 SE | 판정 |
|---|---|---|---|---|---|---|
| G_regen (G) | 채움 | 채움 (0 대 0) | 채움 | 채움 | 채움 (oe3 14.5 대 13.7° (차이 0.8, 2 SE 7.3); e3_box 14.1 대 17.3° (차이 -3.2, 2 SE 7.6)) | **통과** |
| G_settle_v3_regen (G_settle_v3) | 채움 | 채움 (0 대 1) | 채움 | 채움 | 채움 (oe3 6.1 대 5.1° (차이 1.0, 2 SE 3.3); e3_box 9.4 대 8.0° (차이 1.4, 2 SE 5.7)) | **통과** |

## controller · 장면 (쓴 구간)

| 장면 | controller | 성공 | 10 s 멈춤 (띠 안 · 밖) | 접촉 | 시간 s (방향별 평균) | 지나침 ° (평균 · 가운데 · n) | compute ms (p50 · p95 · 최대 · >50) | CPU % (구간) | 재개입 s/구간 | 주기 놓침 |
|---|---|---|---|---|---|---|---|---|---|---|
| oe3 | G_regen | 20/20 | 0 · 0 | 0 | to_e3 11.1 · to_oout 10.1 | 14.5 · 0.0 · 74 | 1.27 · 1.67 · 2.86 · 0 | 9.2 (20) | 1.05 | 0 |
| oe3 | G | 20/20 | 0 · 0 | 0 | to_e3 12.4 · to_oout 9.0 | 13.7 · 0.0 · 61 | 1.30 · 1.94 · 4.66 · 0 | 9.3 (20) | 0.90 | 0 |
| oe3 | G_settle_v3_regen | 20/20 | 0 · 0 | 0 | to_e3 10.2 · to_oout 8.9 | 6.1 · 4.6 · 32 | 1.25 · 1.70 · 3.32 · 0 | 9.5 (20) | 0.02 | 0 |
| oe3 | G_settle_v3 | 20/20 | 0 · 0 | 0 | to_e3 11.3 · to_oout 8.9 | 5.1 · 1.6 · 35 | 1.32 · 1.85 · 4.51 · 0 | 9.4 (20) | 0.21 | 1 |
| e3_box | G_regen | 20/20 | 0 · 0 | 0 | to_e3 14.2 · to_oout 8.6 | 14.1 · 0.0 · 67 | 1.30 · 1.72 · 2.79 · 0 | 9.0 (20) | 1.29 | 0 |
| e3_box | G | 20/20 | 0 · 0 | 0 | to_e3 14.3 · to_oout 10.7 | 17.3 · 0.0 · 80 | 1.27 · 1.68 · 2.37 · 0 | 8.5 (20) | 2.02 | 0 |
| e3_box | G_settle_v3_regen | 20/20 | 0 · 0 | 0 | to_e3 12.5 · to_oout 9.0 | 9.4 · 0.0 · 45 | 1.27 · 1.73 · 5.01 · 0 | 9.2 (20) | 0.99 | 0 |
| e3_box | G_settle_v3 | 20/20 | 0 · 1 | 0 | to_e3 13.6 · to_oout 9.2 | 8.0 · 0.0 · 48 | 1.26 · 1.66 · 2.75 · 0 | 8.6 (20) | 0.94 | 0 |

## 방향별 시간 차이 (X − Y, 판정 밖)

- oe3 G_regen − G to_e3: 11.12 대 12.35 s, 차이 -1.23, SE 0.66
- oe3 G_regen − G to_oout: 10.12 대 9.04 s, 차이 1.08, SE 0.64
- oe3 G_settle_v3_regen − G_settle_v3 to_e3: 10.22 대 11.34 s, 차이 -1.11, SE 0.78
- oe3 G_settle_v3_regen − G_settle_v3 to_oout: 8.86 대 8.89 s, 차이 -0.03, SE 0.07
- e3_box G_regen − G to_e3: 14.20 대 14.34 s, 차이 -0.14, SE 0.70
- e3_box G_regen − G to_oout: 8.59 대 10.75 s, 차이 -2.16, SE 0.77
- e3_box G_settle_v3_regen − G_settle_v3 to_e3: 12.46 대 13.56 s, 차이 -1.09, SE 0.82
- e3_box G_settle_v3_regen − G_settle_v3 to_oout: 8.97 대 9.22 s, 차이 -0.25, SE 0.31

## 칸별 CPU % (쓴 구간 전체)

- RG_e3box_A1: 8.6 % (20구간)
- RG_e3box_A2: 8.5 % (20구간)
- RG_e3box_B1: 9.1 % (20구간)
- RG_e3box_B2: 9.2 % (20구간)
- RG_oe3_A1: 10.3 % (20구간)
- RG_oe3_A2: 8.4 % (20구간)
- RG_oe3_B1: 9.5 % (20구간)
- RG_oe3_B2: 9.2 % (20구간)

## 10 s 멈춤 (본 구간 전체)

| 칸 | controller | 판 | 방향 | x | y | goal m | 띠 안 | 찾은 창 | stall_far s | BLOCKED | 쓴 구간 |
|---|---|---|---|---|---|---|---|---|---|---|---|
| RG_e3box_A2 | G_settle_v3 | 1 | to_e3 | 0.604 | 0.221 | 0.041 | False | blocked | 0.0 | 1 | True |

## A 칸 판 번호 반복 (판정 밖, 기준 4절 "5번 판을 읽는 법")

- G_settle_v3 판 1 to_e3: 1칸 — RG_e3box_A2 (앞 progress 실패 0)

## 버린 판 · 보충

- oe3 A: 버림 없음, 보충 {'FollowPathMPPI_G': [], 'FollowPathMPPI_G_settle': []}, 모자람 {'FollowPathMPPI_G': 0, 'FollowPathMPPI_G_settle': 0}, 빠진 판 없음
- oe3 B: 버림 없음, 보충 {'FollowPathMPPI_G_regen': [], 'FollowPathMPPI_G_settle_regen': []}, 모자람 {'FollowPathMPPI_G_regen': 0, 'FollowPathMPPI_G_settle_regen': 0}, 빠진 판 없음
- e3_box A: 버림 없음, 보충 {'FollowPathMPPI_G': [], 'FollowPathMPPI_G_settle': []}, 모자람 {'FollowPathMPPI_G': 0, 'FollowPathMPPI_G_settle': 0}, 빠진 판 없음
- e3_box B: 버림 없음, 보충 {'FollowPathMPPI_G_regen': [], 'FollowPathMPPI_G_settle_regen': []}, 모자람 {'FollowPathMPPI_G_regen': 0, 'FollowPathMPPI_G_settle_regen': 0}, 빠진 판 없음

## 칸 유효 조건 (기준 5절)

- RG_oe3_A1: 유효 {"FollowPathMPPI_G": true, "FollowPathMPPI_G:settle": true, "FollowPathMPPI_G:regen": true, "FollowPathMPPI_G_settle": true, "FollowPathMPPI_G_settle:settle": true, "FollowPathMPPI_G_settle:regen": true}
- RG_oe3_A2: 유효 {"FollowPathMPPI_G": true, "FollowPathMPPI_G:settle": true, "FollowPathMPPI_G:regen": true, "FollowPathMPPI_G_settle": true, "FollowPathMPPI_G_settle:settle": true, "FollowPathMPPI_G_settle:regen": true}
- RG_oe3_B1: 유효 {"FollowPathMPPI_G_regen": true, "FollowPathMPPI_G_regen:settle": true, "FollowPathMPPI_G_regen:regen": true, "FollowPathMPPI_G_settle_regen": true, "FollowPathMPPI_G_settle_regen:settle": true, "FollowPathMPPI_G_settle_regen:regen": true}
- RG_oe3_B2: 유효 {"FollowPathMPPI_G_regen": true, "FollowPathMPPI_G_regen:settle": true, "FollowPathMPPI_G_regen:regen": true, "FollowPathMPPI_G_settle_regen": true, "FollowPathMPPI_G_settle_regen:settle": true, "FollowPathMPPI_G_settle_regen:regen": true}
- RG_e3box_A1: 유효 {"FollowPathMPPI_G": true, "FollowPathMPPI_G:settle": true, "FollowPathMPPI_G:regen": true, "FollowPathMPPI_G_settle": true, "FollowPathMPPI_G_settle:settle": true, "FollowPathMPPI_G_settle:regen": true}
- RG_e3box_A2: 유효 {"FollowPathMPPI_G": true, "FollowPathMPPI_G:settle": true, "FollowPathMPPI_G:regen": true, "FollowPathMPPI_G_settle": true, "FollowPathMPPI_G_settle:settle": true, "FollowPathMPPI_G_settle:regen": true}
- RG_e3box_B1: 유효 {"FollowPathMPPI_G_regen": true, "FollowPathMPPI_G_regen:settle": true, "FollowPathMPPI_G_regen:regen": true, "FollowPathMPPI_G_settle_regen": true, "FollowPathMPPI_G_settle_regen:settle": true, "FollowPathMPPI_G_settle_regen:regen": true}
- RG_e3box_B2: 유효 {"FollowPathMPPI_G_regen": true, "FollowPathMPPI_G_regen:settle": true, "FollowPathMPPI_G_regen:regen": true, "FollowPathMPPI_G_settle_regen": true, "FollowPathMPPI_G_settle_regen:settle": true, "FollowPathMPPI_G_settle_regen:regen": true}

## 정착 요약 줄

- RG_oe3_A1: {"G_settle_v3": {"handoffs": 19.0, "settles": 12.0, "timeouts": 0.0, "blocked": 0.0, "wait_s_mean": 0.399, "wait_s_max": 0.452, "w_start_abs_mean": 0.939, "w_end_abs_mean": 0.291}}
- RG_oe3_A2: {"G_settle_v3": {"handoffs": 20.0, "settles": 15.0, "timeouts": 0.0, "blocked": 0.0, "wait_s_mean": 0.346, "wait_s_max": 0.44, "w_start_abs_mean": 0.871, "w_end_abs_mean": 0.285}}
- RG_oe3_B1: {"G_settle_v3_regen": {"handoffs": 17.0, "settles": 11.0, "timeouts": 0.0, "blocked": 0.0, "wait_s_mean": 0.369, "wait_s_max": 0.4, "w_start_abs_mean": 0.967, "w_end_abs_mean": 0.287}}
- RG_oe3_B2: {"G_settle_v3_regen": {"handoffs": 15.0, "settles": 11.0, "timeouts": 0.0, "blocked": 0.0, "wait_s_mean": 0.377, "wait_s_max": 0.44, "w_start_abs_mean": 0.968, "w_end_abs_mean": 0.282}}
- RG_e3box_A1: {"G_settle_v3": {"handoffs": 26.0, "settles": 19.0, "timeouts": 0.0, "blocked": 0.0, "wait_s_mean": 0.302, "wait_s_max": 0.392, "w_start_abs_mean": 0.815, "w_end_abs_mean": 0.315}}
- RG_e3box_A2: {"G_settle_v3": {"handoffs": 26.0, "settles": 23.0, "timeouts": 0.0, "blocked": 0.0, "wait_s_mean": 0.284, "wait_s_max": 0.44, "w_start_abs_mean": 0.775, "w_end_abs_mean": 0.301}}
- RG_e3box_B1: {"G_settle_v3_regen": {"handoffs": 26.0, "settles": 22.0, "timeouts": 0.0, "blocked": 0.0, "wait_s_mean": 0.265, "wait_s_max": 0.4, "w_start_abs_mean": 0.721, "w_end_abs_mean": 0.306}}
- RG_e3box_B2: {"G_settle_v3_regen": {"handoffs": 24.0, "settles": 20.0, "timeouts": 0.0, "blocked": 0.0, "wait_s_mean": 0.289, "wait_s_max": 0.44, "w_start_abs_mean": 0.794, "w_end_abs_mean": 0.308}}
