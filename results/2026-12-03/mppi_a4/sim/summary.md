# A4 시뮬 칸 요약(a4_analyze.py가 만든다)

| 칸 | controller | 넘김 | 붙음 | 지나침 | 느림 | 엉뚱한 방향 | 출렁임 | 기타 | 창 안 다음 개입 없음만 지나침 | 넘길 때 odom w 절댓값 ≥ 0.4 지나침 | < 0.4 지나침 | 넘길 때 odom w 절댓값 p50 | 넘길 때 명령 w 절댓값 p50 | b 흔적 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| D0 | FollowPathMPPI_L1 | 57 | 12 (21 %) | 17 (30 %) | 22 (39 %) | 0 (0 %) | 0 (0 %) | 6 (11 %) | 24 % (n 25) | 17/35 | 0/22 | 0.85 | 0.86 | 50 % |
| D1 | FollowPathMPPI_E_wz02 | 88 | 21 (24 %) | 33 (38 %) | 28 (32 %) | 0 (0 %) | 0 (0 %) | 6 (7 %) | 69 % (n 39) | 33/59 | 0/29 | 0.61 | 0.68 | 34 % |
| D1 | FollowPathMPPI_L1 | 101 | 11 (11 %) | 69 (68 %) | 15 (15 %) | 0 (0 %) | 0 (0 %) | 6 (6 %) | 83 % (n 41) | 68/89 | 1/12 | 0.80 | 0.86 | 21 % |
| D1 | FollowPathMPPI_P_a035w3 | 104 | 32 (31 %) | 45 (43 %) | 26 (25 %) | 0 (0 %) | 0 (0 %) | 1 (1 %) | 61 % (n 49) | 45/66 | 0/38 | 0.56 | 0.63 | 33 % |
| D1 | FollowPathMPPI_S_open | 108 | 6 (6 %) | 95 (88 %) | 2 (2 %) | 0 (0 %) | 0 (0 %) | 5 (5 %) | 70 % (n 10) | 95/105 | 0/3 | 0.99 | 1.00 | 7 % |
| D2 | FollowPathMPPI_L1 | 120 | 8 (7 %) | 100 (83 %) | 7 (6 %) | 0 (0 %) | 0 (0 %) | 5 (4 %) | 71 % (n 31) | 100/111 | 0/9 | 0.83 | 0.91 | 13 % |
| P_c_moving | FollowPathMPPI_L1 | 114 | 38 (33 %) | 45 (39 %) | 29 (25 %) | 1 (1 %) | 0 (0 %) | 1 (1 %) | 49 % (n 35) | 44/74 | 1/40 | 0.55 | 0.62 | 47 % |
| P_c_moving | FollowPathMPPI_P_a035w3 | 125 | 33 (26 %) | 29 (23 %) | 54 (43 %) | 0 (0 %) | 0 (0 %) | 9 (7 %) | 22 % (n 40) | 28/55 | 1/70 | 0.34 | 0.42 | 57 % |
| P_e3box | FollowPathMPPI_L1 | 106 | 28 (26 %) | 46 (43 %) | 27 (25 %) | 0 (0 %) | 0 (0 %) | 5 (5 %) | 55 % (n 38) | 45/82 | 1/24 | 0.63 | 0.69 | 38 % |
| P_e3box | FollowPathMPPI_P_a035w3 | 99 | 26 (26 %) | 46 (46 %) | 21 (21 %) | 0 (0 %) | 0 (0 %) | 6 (6 %) | 55 % (n 40) | 45/76 | 1/23 | 0.64 | 0.70 | 34 % |
| 실물 1202_l1 | L1 | 26 | 4 (15 %) | 17 (65 %) | 4 (15 %) | 0 (0 %) | 0 (0 %) | 1 (4 %) | 75 % (n 8) | 17/20 | 0/6 | 0.61 | 0.66 | 28 % |

| 칸 | controller | 구간 | 성공 | 재개입 s/구간 (± SE) | w 바뀜/분 (± SE) | 회전 s/구간 | 시간 s (성공) | 접촉 판 | 10 s 멈춤 구간 |
|---|---|---|---|---|---|---|---|---|---|
| D0 | FollowPathMPPI_L1 | 20 | 20/20 | 0.19 ± 0.05 | 13.9 ± 1.3 | 3.12 | 10.4 | 0 | 3 |
| D1 | FollowPathGoal | 20 | 20/20 | - ± - | 27.9 ± 2.9 | 3.74 | 9.7 | 0 | 0 |
| D1 | FollowPathMPPI_E_wz02 | 20 | 20/20 | 2.64 ± 0.24 | 12.8 ± 0.4 | 5.04 | 13.4 | 0 | 0 |
| D1 | FollowPathMPPI_L1 | 20 | 20/20 | 6.33 ± 0.70 | 13.5 ± 0.5 | 7.37 | 17.4 | 0 | 0 |
| D1 | FollowPathMPPI_P_a035w3 | 20 | 20/20 | 3.43 ± 0.45 | 14.2 ± 0.7 | 5.56 | 15.5 | 0 | 1 |
| D1 | FollowPathMPPI_S_open | 20 | 20/20 | 3.53 ± 0.30 | 20.9 ± 0.5 | 6.07 | 13.3 | 0 | 0 |
| D2 | FollowPathMPPI_L1 | 20 | 20/20 | 13.97 ± 0.89 | 10.5 ± 0.3 | 12.61 | 27.3 | 1 | 1 |
| P_c_moving | FollowPathMPPI_L1 | 10 | 10/10 | 9.66 ± 1.19 | 12.7 ± 1.2 | 11.59 | 35.8 | 2 | 0 |
| P_c_moving | FollowPathMPPI_P_a035w3 | 10 | 10/10 | 6.97 ± 0.69 | 16.2 ± 1.8 | 10.86 | 39.5 | 0 | 2 |
| P_e3box | FollowPathMPPI_L1 | 20 | 20/20 | 3.72 ± 0.35 | 13.5 ± 0.9 | 5.59 | 14.9 | 0 | 1 |
| P_e3box | FollowPathMPPI_P_a035w3 | 20 | 20/20 | 3.95 ± 0.72 | 11.7 ± 0.6 | 5.28 | 14.6 | 0 | 0 |

## 판정(기준 문서 5절)

```
{
 "a": {
  "grade": "지지",
  "overshoot": [
   0.2982456140350877,
   0.6831683168316832,
   0.8333333333333334
  ],
  "reint": [
   0.18800000000000508,
   6.326099999999997,
   13.9656
  ],
  "reint_d2_d0": [
   13.777599999999994,
   0.8931216525847919
  ],
  "ov_full": true,
  "ov_thr": true,
  "re_full": true,
  "re_thr": true,
  "n": [
   57,
   101,
   120
  ]
 },
 "c": {
  "grade": "약함",
  "ratio": [
   0.8981481481481481,
   0.8316831683168318
  ],
  "cls_ok": false,
  "reint": [
   3.5330000000000146,
   6.326099999999997
  ],
  "reint_diff": [
   -2.793099999999982,
   0.7608187137966343
  ],
  "re_ok": true,
  "n": [
   108,
   101
  ]
 },
 "d": {
  "grade": "약함",
  "ratio": [
   0.25,
   0.1485148514851485
  ],
  "cls_ok": false,
  "reint": [
   3.4260000000000175,
   6.326099999999997
  ],
  "reint_diff": [
   -2.9000999999999793,
   0.8301981054004696
  ],
  "re_ok": true,
  "n": [
   104,
   101
  ]
 },
 "e": {
  "grade": "배제",
  "why": "L1 출렁임 비율 < 0.05: 넘김 실패의 주된 꼴이 아님",
  "wobble": [
   0.0,
   0.0
  ],
  "cls_ok": false,
  "dori": [
   12.81268287534912,
   13.505456207046844
  ],
  "dori_diff": [
   -0.6927733316977243,
   0.5999714888994637
  ],
  "dori_ok": false,
  "n": [
   88,
   101
  ]
 },
 "b": {
  "real": [
   0.28,
   "판정 못 함",
   25
  ],
  "sim_D1": [
   0.21,
   "판정 못 함",
   100
  ]
 },
 "reproduce": {
  "grade": "재현 안 됨",
  "top": [
   "overshoot",
   "overshoot"
  ],
  "tvd": 0.0502665651180503,
  "reint": 6.326099999999997,
  "c": [
   true,
   true,
   false
  ]
 },
 "pass": {
  "FollowPathMPPI_S_open": {
   "pass": false,
   "checks": {
    "success": true,
    "turn": false,
    "time": false,
    "contact": true,
    "blocked": true,
    "reint": false
   },
   "reint": 3.5330000000000146
  },
  "FollowPathMPPI_E_wz02": {
   "pass": false,
   "checks": {
    "success": true,
    "turn": false,
    "time": false,
    "contact": true,
    "blocked": true,
    "reint": true
   },
   "reint": 2.642399999999982
  },
  "FollowPathMPPI_P_a035w3": {
   "pass": false,
   "checks": {
    "success": true,
    "turn": false,
    "time": false,
    "contact": true,
    "blocked": false,
    "reint": false
   },
   "reint": 3.4260000000000175,
   "P_c_moving": {
    "contact_P": 0,
    "contact_L1": 2,
    "blocked_P": 2,
    "ok": false
   },
   "P_e3box": {
    "contact_P": 0,
    "contact_L1": 0,
    "blocked_P": 0,
    "ok": true
   },
   "final": false
  }
 }
}
```

## 실시간 비 보충

```
{"D1": {"dropped": [], "added": {}, "short": {}, "legs_without_rtf": 0}, "D0": {"dropped": [], "added": {}, "short": {}, "legs_without_rtf": 0}, "D2": {"dropped": [], "added": {}, "short": {}, "legs_without_rtf": 0}, "P_c_moving": {"dropped": [], "added": {}, "short": {}, "legs_without_rtf": 0}, "P_e3box": {"dropped": [], "added": {}, "short": {}, "legs_without_rtf": 0}}
```
