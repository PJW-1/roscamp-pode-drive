# MPPI v2 멈춤 원인 기록

- 제자리 회전 명령 = v == 0, |w| >= 0.02. shim = label rot, MPPI = label mppi. 한 주기 끼어듦 = 길이 1 rot 조각 가운데 앞뒤가 mppi인 것. compute 없는 controller는 해당 없음.
- shim 각도 = kept 항목마다 |shim_angle(길, 도착 + 0.05 s 참값 자세)|, goal 0.05 m 안 뺌. 걸림 0.25, 풀림 0.3925 (controller 이름에 A3_d가 있으면 풀림 0.15).
- 길 바꿈 = took_new 참, verdict != same, 판 첫 판단 아님. 지킨 길 지움 = fresh/no_kept이고 바로 앞 판단이 abort/error. 통로 = 0.6 < x < 1.6 점의 최소 y < 0.364이면 남쪽, 아니면 가운데.

## V4s_two_d

- 풀림 문턱 0.15: FollowPathMPPI_G_settle_A3_d (걸림 0.25는 같다)

### controller별 합

| controller | 판 수 | 판 시간 합(s) | shim 회전 | MPPI 회전 | 한 주기 끼어듦 (길이1/조각) | 각도 n | ≤0.15 | 0.15~0.25 | 0.25~0.3925 | >0.3925 | 가운데값 | 길 바꿈/판단 | 막힘 | 지킨 길 지움 | 그 밖 (verdict/why) | 통로 바뀜 | abort |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| FollowPathMPPI_G_settle_A3_d | 10 | 165.5 | 1078 | 117 | 0 (0/34) | 154 | 64 | 39 | 20 | 31 | 0.172 | 1/163 | 0 | 0 | 1 (fresh/short_rest 1) | 0 | 0 |

### 판별

| controller | 판 | status | 판 시간(s) | shim 회전 | MPPI 회전 | 한 주기 끼어듦 (길이1/조각) | 각도 n | ≤0.15 | 0.15~0.25 | 0.25~0.3925 | >0.3925 | 가운데값 | 길 바꿈/판단 | 막힘 | 지킨 길 지움 | 그 밖 (verdict/why) | 통로 바뀜 | abort |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| FollowPathMPPI_G_settle_A3_d | 0 | SUCCEEDED | 19.5 | 143 | 22 | 0 (0/6) | 18 | 6 | 5 | 4 | 3 | 0.224 | 0/19 | 0 | 0 | 0 (-) | 0 | 0 |
| FollowPathMPPI_G_settle_A3_d | 1 | SUCCEEDED | 16.2 | 110 | 7 | 0 (0/2) | 14 | 3 | 6 | 2 | 3 | 0.235 | 1/16 | 0 | 0 | 1 (fresh/short_rest 1) | 0 | 0 |
| FollowPathMPPI_G_settle_A3_d | 2 | SUCCEEDED | 15.9 | 103 | 11 | 0 (0/3) | 15 | 6 | 4 | 2 | 3 | 0.170 | 0/16 | 0 | 0 | 0 (-) | 0 | 0 |
| FollowPathMPPI_G_settle_A3_d | 3 | SUCCEEDED | 16.8 | 119 | 13 | 0 (0/4) | 16 | 7 | 4 | 2 | 3 | 0.164 | 0/17 | 0 | 0 | 0 (-) | 0 | 0 |
| FollowPathMPPI_G_settle_A3_d | 4 | SUCCEEDED | 15.5 | 84 | 10 | 0 (0/3) | 15 | 8 | 3 | 1 | 3 | 0.141 | 0/15 | 0 | 0 | 0 (-) | 0 | 0 |
| FollowPathMPPI_G_settle_A3_d | 5 | SUCCEEDED | 15.5 | 96 | 6 | 0 (0/2) | 14 | 6 | 5 | 0 | 3 | 0.170 | 0/15 | 0 | 0 | 0 (-) | 0 | 0 |
| FollowPathMPPI_G_settle_A3_d | 6 | SUCCEEDED | 15.5 | 92 | 7 | 0 (0/2) | 14 | 8 | 3 | 0 | 3 | 0.142 | 0/15 | 0 | 0 | 0 (-) | 0 | 0 |
| FollowPathMPPI_G_settle_A3_d | 7 | SUCCEEDED | 17.2 | 109 | 20 | 0 (0/5) | 17 | 8 | 2 | 3 | 4 | 0.186 | 0/17 | 0 | 0 | 0 (-) | 0 | 0 |
| FollowPathMPPI_G_settle_A3_d | 8 | SUCCEEDED | 17.0 | 107 | 10 | 0 (0/4) | 16 | 4 | 5 | 4 | 3 | 0.185 | 0/17 | 0 | 0 | 0 (-) | 0 | 0 |
| FollowPathMPPI_G_settle_A3_d | 9 | SUCCEEDED | 16.2 | 115 | 11 | 0 (0/3) | 15 | 8 | 2 | 2 | 3 | 0.132 | 0/16 | 0 | 0 | 0 (-) | 0 | 0 |

## V4s_wide_d

- 풀림 문턱 0.15: FollowPathMPPI_G_settle_A3_d (걸림 0.25는 같다)

### controller별 합

| controller | 판 수 | 판 시간 합(s) | shim 회전 | MPPI 회전 | 한 주기 끼어듦 (길이1/조각) | 각도 n | ≤0.15 | 0.15~0.25 | 0.25~0.3925 | >0.3925 | 가운데값 | 길 바꿈/판단 | 막힘 | 지킨 길 지움 | 그 밖 (verdict/why) | 통로 바뀜 | abort |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| FollowPathMPPI_G_settle_A3_d | 10 | 151.2 | 930 | 112 | 0 (0/29) | 139 | 74 | 24 | 10 | 31 | 0.142 | 0/148 | 0 | 0 | 0 (-) | 0 | 0 |

### 판별

| controller | 판 | status | 판 시간(s) | shim 회전 | MPPI 회전 | 한 주기 끼어듦 (길이1/조각) | 각도 n | ≤0.15 | 0.15~0.25 | 0.25~0.3925 | >0.3925 | 가운데값 | 길 바꿈/판단 | 막힘 | 지킨 길 지움 | 그 밖 (verdict/why) | 통로 바뀜 | abort |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| FollowPathMPPI_G_settle_A3_d | 0 | SUCCEEDED | 13.5 | 67 | 7 | 0 (0/2) | 12 | 6 | 3 | 0 | 3 | 0.146 | 0/13 | 0 | 0 | 0 (-) | 0 | 0 |
| FollowPathMPPI_G_settle_A3_d | 1 | SUCCEEDED | 14.2 | 83 | 8 | 0 (0/2) | 13 | 7 | 3 | 0 | 3 | 0.133 | 0/14 | 0 | 0 | 0 (-) | 0 | 0 |
| FollowPathMPPI_G_settle_A3_d | 2 | SUCCEEDED | 16.2 | 111 | 14 | 0 (0/4) | 15 | 7 | 4 | 1 | 3 | 0.199 | 0/16 | 0 | 0 | 0 (-) | 0 | 0 |
| FollowPathMPPI_G_settle_A3_d | 3 | SUCCEEDED | 16.1 | 108 | 18 | 0 (0/4) | 15 | 8 | 1 | 2 | 4 | 0.144 | 0/16 | 0 | 0 | 0 (-) | 0 | 0 |
| FollowPathMPPI_G_settle_A3_d | 4 | SUCCEEDED | 15.4 | 93 | 10 | 0 (0/3) | 14 | 7 | 2 | 2 | 3 | 0.153 | 0/15 | 0 | 0 | 0 (-) | 0 | 0 |
| FollowPathMPPI_G_settle_A3_d | 5 | SUCCEEDED | 15.5 | 108 | 8 | 0 (0/2) | 13 | 7 | 2 | 1 | 3 | 0.123 | 0/15 | 0 | 0 | 0 (-) | 0 | 0 |
| FollowPathMPPI_G_settle_A3_d | 6 | SUCCEEDED | 14.2 | 79 | 7 | 0 (0/2) | 13 | 9 | 1 | 0 | 3 | 0.120 | 0/14 | 0 | 0 | 0 (-) | 0 | 0 |
| FollowPathMPPI_G_settle_A3_d | 7 | SUCCEEDED | 13.6 | 77 | 7 | 0 (0/2) | 13 | 8 | 2 | 0 | 3 | 0.144 | 0/13 | 0 | 0 | 0 (-) | 0 | 0 |
| FollowPathMPPI_G_settle_A3_d | 8 | SUCCEEDED | 16.5 | 109 | 22 | 0 (0/5) | 16 | 8 | 2 | 3 | 3 | 0.131 | 0/16 | 0 | 0 | 0 (-) | 0 | 0 |
| FollowPathMPPI_G_settle_A3_d | 9 | SUCCEEDED | 16.1 | 95 | 11 | 0 (0/3) | 15 | 7 | 4 | 1 | 3 | 0.174 | 0/16 | 0 | 0 | 0 (-) | 0 | 0 |

## V4s_two

- keeper 판단: v4s_two: 기록 없음 (/pode1/plan_keep/decision 토픽 없음 또는 bag 못 읽음)

### controller별 합

| controller | 판 수 | 판 시간 합(s) | shim 회전 | MPPI 회전 | 한 주기 끼어듦 (길이1/조각) | 각도 n | ≤0.15 | 0.15~0.25 | 0.25~0.3925 | >0.3925 | 가운데값 | 길 바꿈/판단 | 막힘 | 지킨 길 지움 | 그 밖 (verdict/why) | 통로 바뀜 | abort |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| FollowPathGoal | 10 | 144.4 | 해당 없음 | 해당 없음 | 해당 없음 | 135 | 64 | 24 | 13 | 34 | 0.154 | 기록 없음 |  |  |  |  |  |
| FollowPathMPPI_G_settle_A3 | 10 | 225.0 | 988 | 119 | 31 (34/58) | 208 | 79 | 51 | 36 | 42 | 0.199 | 기록 없음 |  |  |  |  |  |

### 판별

| controller | 판 | status | 판 시간(s) | shim 회전 | MPPI 회전 | 한 주기 끼어듦 (길이1/조각) | 각도 n | ≤0.15 | 0.15~0.25 | 0.25~0.3925 | >0.3925 | 가운데값 | 길 바꿈/판단 | 막힘 | 지킨 길 지움 | 그 밖 (verdict/why) | 통로 바뀜 | abort |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| FollowPathGoal | 0 | SUCCEEDED | 14.2 | 해당 없음 | 해당 없음 | 해당 없음 | 13 | 4 | 6 | 0 | 3 | 0.156 | 기록 없음 |  |  |  |  |  |
| FollowPathGoal | 1 | SUCCEEDED | 14.9 | 해당 없음 | 해당 없음 | 해당 없음 | 14 | 3 | 4 | 3 | 4 | 0.239 | 기록 없음 |  |  |  |  |  |
| FollowPathGoal | 2 | SUCCEEDED | 14.9 | 해당 없음 | 해당 없음 | 해당 없음 | 14 | 7 | 3 | 0 | 4 | 0.139 | 기록 없음 |  |  |  |  |  |
| FollowPathGoal | 3 | SUCCEEDED | 14.3 | 해당 없음 | 해당 없음 | 해당 없음 | 13 | 8 | 1 | 0 | 4 | 0.052 | 기록 없음 |  |  |  |  |  |
| FollowPathGoal | 4 | SUCCEEDED | 14.0 | 해당 없음 | 해당 없음 | 해당 없음 | 13 | 7 | 1 | 2 | 3 | 0.109 | 기록 없음 |  |  |  |  |  |
| FollowPathGoal | 5 | SUCCEEDED | 14.5 | 해당 없음 | 해당 없음 | 해당 없음 | 14 | 5 | 3 | 2 | 4 | 0.218 | 기록 없음 |  |  |  |  |  |
| FollowPathGoal | 6 | SUCCEEDED | 15.4 | 해당 없음 | 해당 없음 | 해당 없음 | 14 | 7 | 3 | 1 | 3 | 0.122 | 기록 없음 |  |  |  |  |  |
| FollowPathGoal | 7 | SUCCEEDED | 14.1 | 해당 없음 | 해당 없음 | 해당 없음 | 14 | 7 | 1 | 3 | 3 | 0.180 | 기록 없음 |  |  |  |  |  |
| FollowPathGoal | 8 | SUCCEEDED | 14.3 | 해당 없음 | 해당 없음 | 해당 없음 | 13 | 9 | 0 | 1 | 3 | 0.125 | 기록 없음 |  |  |  |  |  |
| FollowPathGoal | 9 | SUCCEEDED | 13.8 | 해당 없음 | 해당 없음 | 해당 없음 | 13 | 7 | 2 | 1 | 3 | 0.149 | 기록 없음 |  |  |  |  |  |
| FollowPathMPPI_G_settle_A3 | 0 | SUCCEEDED | 15.7 | 88 | 12 | 1 (1/3) | 14 | 3 | 5 | 3 | 3 | 0.223 | 기록 없음 |  |  |  |  |  |
| FollowPathMPPI_G_settle_A3 | 1 | SUCCEEDED | 14.1 | 71 | 8 | 0 (0/2) | 13 | 9 | 1 | 0 | 3 | 0.104 | 기록 없음 |  |  |  |  |  |
| FollowPathMPPI_G_settle_A3 | 2 | SUCCEEDED | 15.2 | 77 | 11 | 2 (2/4) | 14 | 7 | 3 | 1 | 3 | 0.159 | 기록 없음 |  |  |  |  |  |
| FollowPathMPPI_G_settle_A3 | 3 | SUCCEEDED | 15.0 | 77 | 11 | 1 (1/3) | 14 | 7 | 3 | 1 | 3 | 0.155 | 기록 없음 |  |  |  |  |  |
| FollowPathMPPI_G_settle_A3 | 4 | SUCCEEDED | 14.7 | 80 | 8 | 1 (1/3) | 13 | 4 | 4 | 2 | 3 | 0.176 | 기록 없음 |  |  |  |  |  |
| FollowPathMPPI_G_settle_A3 | 5 | SUCCEEDED | 14.8 | 84 | 8 | 0 (0/2) | 13 | 8 | 2 | 0 | 3 | 0.107 | 기록 없음 |  |  |  |  |  |
| FollowPathMPPI_G_settle_A3 | 6 | SUCCEEDED | 13.8 | 68 | 9 | 0 (0/2) | 13 | 6 | 4 | 0 | 3 | 0.162 | 기록 없음 |  |  |  |  |  |
| FollowPathMPPI_G_settle_A3 | 7 | SUCCEEDED | 14.3 | 65 | 9 | 0 (0/2) | 14 | 8 | 2 | 1 | 3 | 0.115 | 기록 없음 |  |  |  |  |  |
| FollowPathMPPI_G_settle_A3 | 8 | SUCCEEDED | 87.0 | 194 | 27 | 26 (29/34) | 80 | 19 | 25 | 28 | 8 | 0.232 | 기록 없음 |  |  |  |  |  |
| FollowPathMPPI_G_settle_A3 | 9 | SUCCEEDED | 20.6 | 184 | 16 | 0 (0/3) | 20 | 8 | 2 | 0 | 10 | 0.329 | 기록 없음 |  |  |  |  |  |

## V4s_wide

- keeper 판단: v4s_wide: 기록 없음 (/pode1/plan_keep/decision 토픽 없음 또는 bag 못 읽음)

### controller별 합

| controller | 판 수 | 판 시간 합(s) | shim 회전 | MPPI 회전 | 한 주기 끼어듦 (길이1/조각) | 각도 n | ≤0.15 | 0.15~0.25 | 0.25~0.3925 | >0.3925 | 가운데값 | 길 바꿈/판단 | 막힘 | 지킨 길 지움 | 그 밖 (verdict/why) | 통로 바뀜 | abort |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| FollowPathGoal | 10 | 137.1 | 해당 없음 | 해당 없음 | 해당 없음 | 130 | 57 | 32 | 17 | 24 | 0.166 | 기록 없음 |  |  |  |  |  |
| FollowPathMPPI_G_settle_A3 | 10 | 146.4 | 896 | 82 | 4 (4/24) | 125 | 74 | 15 | 6 | 30 | 0.108 | 기록 없음 |  |  |  |  |  |

### 판별

| controller | 판 | status | 판 시간(s) | shim 회전 | MPPI 회전 | 한 주기 끼어듦 (길이1/조각) | 각도 n | ≤0.15 | 0.15~0.25 | 0.25~0.3925 | >0.3925 | 가운데값 | 길 바꿈/판단 | 막힘 | 지킨 길 지움 | 그 밖 (verdict/why) | 통로 바뀜 | abort |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| FollowPathGoal | 0 | SUCCEEDED | 14.9 | 해당 없음 | 해당 없음 | 해당 없음 | 13 | 5 | 2 | 4 | 2 | 0.160 | 기록 없음 |  |  |  |  |  |
| FollowPathGoal | 1 | SUCCEEDED | 13.4 | 해당 없음 | 해당 없음 | 해당 없음 | 13 | 6 | 3 | 2 | 2 | 0.155 | 기록 없음 |  |  |  |  |  |
| FollowPathGoal | 2 | SUCCEEDED | 13.7 | 해당 없음 | 해당 없음 | 해당 없음 | 13 | 6 | 3 | 1 | 3 | 0.197 | 기록 없음 |  |  |  |  |  |
| FollowPathGoal | 3 | SUCCEEDED | 13.1 | 해당 없음 | 해당 없음 | 해당 없음 | 13 | 6 | 4 | 0 | 3 | 0.151 | 기록 없음 |  |  |  |  |  |
| FollowPathGoal | 4 | SUCCEEDED | 13.8 | 해당 없음 | 해당 없음 | 해당 없음 | 13 | 5 | 3 | 2 | 3 | 0.169 | 기록 없음 |  |  |  |  |  |
| FollowPathGoal | 5 | SUCCEEDED | 14.3 | 해당 없음 | 해당 없음 | 해당 없음 | 13 | 4 | 6 | 0 | 3 | 0.189 | 기록 없음 |  |  |  |  |  |
| FollowPathGoal | 6 | SUCCEEDED | 13.5 | 해당 없음 | 해당 없음 | 해당 없음 | 13 | 6 | 4 | 1 | 2 | 0.170 | 기록 없음 |  |  |  |  |  |
| FollowPathGoal | 7 | SUCCEEDED | 13.6 | 해당 없음 | 해당 없음 | 해당 없음 | 13 | 7 | 2 | 2 | 2 | 0.133 | 기록 없음 |  |  |  |  |  |
| FollowPathGoal | 8 | SUCCEEDED | 13.5 | 해당 없음 | 해당 없음 | 해당 없음 | 13 | 6 | 2 | 3 | 2 | 0.163 | 기록 없음 |  |  |  |  |  |
| FollowPathGoal | 9 | SUCCEEDED | 13.4 | 해당 없음 | 해당 없음 | 해당 없음 | 13 | 6 | 3 | 2 | 2 | 0.164 | 기록 없음 |  |  |  |  |  |
| FollowPathMPPI_G_settle_A3 | 0 | SUCCEEDED | 14.6 | 92 | 8 | 0 (0/2) | 12 | 5 | 3 | 1 | 3 | 0.205 | 기록 없음 |  |  |  |  |  |
| FollowPathMPPI_G_settle_A3 | 1 | SUCCEEDED | 16.1 | 118 | 8 | 1 (1/3) | 13 | 4 | 4 | 2 | 3 | 0.173 | 기록 없음 |  |  |  |  |  |
| FollowPathMPPI_G_settle_A3 | 2 | SUCCEEDED | 14.9 | 93 | 8 | 0 (0/2) | 13 | 8 | 2 | 0 | 3 | 0.094 | 기록 없음 |  |  |  |  |  |
| FollowPathMPPI_G_settle_A3 | 3 | SUCCEEDED | 14.6 | 85 | 8 | 0 (0/2) | 13 | 8 | 2 | 0 | 3 | 0.123 | 기록 없음 |  |  |  |  |  |
| FollowPathMPPI_G_settle_A3 | 4 | SUCCEEDED | 14.1 | 79 | 8 | 1 (1/3) | 12 | 7 | 1 | 1 | 3 | 0.095 | 기록 없음 |  |  |  |  |  |
| FollowPathMPPI_G_settle_A3 | 5 | SUCCEEDED | 14.7 | 92 | 8 | 1 (1/3) | 12 | 8 | 0 | 1 | 3 | 0.061 | 기록 없음 |  |  |  |  |  |
| FollowPathMPPI_G_settle_A3 | 6 | SUCCEEDED | 14.7 | 89 | 8 | 0 (0/2) | 12 | 8 | 1 | 0 | 3 | 0.110 | 기록 없음 |  |  |  |  |  |
| FollowPathMPPI_G_settle_A3 | 7 | SUCCEEDED | 14.2 | 82 | 8 | 0 (0/2) | 12 | 8 | 1 | 0 | 3 | 0.091 | 기록 없음 |  |  |  |  |  |
| FollowPathMPPI_G_settle_A3 | 8 | SUCCEEDED | 14.1 | 79 | 9 | 1 (1/3) | 13 | 8 | 1 | 1 | 3 | 0.110 | 기록 없음 |  |  |  |  |  |
| FollowPathMPPI_G_settle_A3 | 9 | SUCCEEDED | 14.5 | 87 | 9 | 0 (0/2) | 13 | 10 | 0 | 0 | 3 | 0.044 | 기록 없음 |  |  |  |  |  |
