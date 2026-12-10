# MPPI v2 멈춤 원인 기록

- 제자리 회전 명령 = v == 0, |w| >= 0.02. shim = label rot, MPPI = label mppi. 한 주기 끼어듦 = 길이 1 rot 조각 가운데 앞뒤가 mppi인 것. compute 없는 controller는 해당 없음.
- shim 각도 = kept 항목마다 |shim_angle(길, 도착 + 0.05 s 참값 자세)|, goal 0.05 m 안 뺌. 걸림 0.25, 풀림 0.3925 (controller 이름에 A3_d가 있으면 0.15, A3_e가 있으면 0.2).
- 길 바꿈 = took_new 참, verdict != same, 판 첫 판단 아님. 지킨 길 지움 = fresh/no_kept이고 바로 앞 판단이 abort(planner_down · rejected · planner_failed). 통로 = 0.6 < x < 1.6 점의 최소 y < 0.364이면 남쪽, 아니면 가운데.

## V4s_wide_e

- 풀림 문턱 0.2: FollowPathMPPI_G_settle_A3_e (걸림 0.25는 같다)

### controller별 합

| controller | 판 수 | 판 시간 합(s) | shim 회전 | MPPI 회전 | 한 주기 끼어듦 (길이1/조각) | 각도 n | ≤0.15 | 0.15~0.20 | 0.20~0.25 | 0.25~0.3925 | >0.3925 | 가운데값 | 길 바꿈/판단 | 막힘 | 지킨 길 지움 | 그 밖 (verdict/why) | 통로 바뀜 | abort |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| FollowPathMPPI_G_settle_A3_e | 10 | 150.5 | 938 | 110 | 0 (0/29) | 140 | 82 | 13 | 4 | 8 | 33 | 0.130 | 1/151 | 0 | 0 | 1 (fresh/short_rest 1) | 0 | 0 |

### 판별

| controller | 판 | status | 판 시간(s) | shim 회전 | MPPI 회전 | 한 주기 끼어듦 (길이1/조각) | 각도 n | ≤0.15 | 0.15~0.20 | 0.20~0.25 | 0.25~0.3925 | >0.3925 | 가운데값 | 길 바꿈/판단 | 막힘 | 지킨 길 지움 | 그 밖 (verdict/why) | 통로 바뀜 | abort |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| FollowPathMPPI_G_settle_A3_e | 0 | SUCCEEDED | 14.7 | 90 | 7 | 0 (0/2) | 13 | 8 | 0 | 2 | 0 | 3 | 0.131 | 0/15 | 0 | 0 | 0 (-) | 0 | 0 |
| FollowPathMPPI_G_settle_A3_e | 1 | SUCCEEDED | 14.2 | 83 | 8 | 0 (0/2) | 13 | 8 | 1 | 1 | 0 | 3 | 0.139 | 0/14 | 0 | 0 | 0 (-) | 0 | 0 |
| FollowPathMPPI_G_settle_A3_e | 2 | SUCCEEDED | 14.0 | 77 | 8 | 0 (0/2) | 13 | 9 | 1 | 0 | 0 | 3 | 0.116 | 1/14 | 0 | 0 | 1 (fresh/short_rest 1) | 0 | 0 |
| FollowPathMPPI_G_settle_A3_e | 3 | SUCCEEDED | 13.8 | 74 | 7 | 0 (0/2) | 13 | 7 | 3 | 0 | 0 | 3 | 0.145 | 0/14 | 0 | 0 | 0 (-) | 0 | 0 |
| FollowPathMPPI_G_settle_A3_e | 4 | SUCCEEDED | 16.9 | 115 | 19 | 0 (0/5) | 16 | 8 | 1 | 0 | 4 | 3 | 0.173 | 0/17 | 0 | 0 | 0 (-) | 0 | 0 |
| FollowPathMPPI_G_settle_A3_e | 5 | SUCCEEDED | 16.0 | 104 | 12 | 0 (0/4) | 15 | 8 | 2 | 0 | 2 | 3 | 0.145 | 0/16 | 0 | 0 | 0 (-) | 0 | 0 |
| FollowPathMPPI_G_settle_A3_e | 6 | SUCCEEDED | 15.7 | 103 | 16 | 0 (0/4) | 15 | 7 | 2 | 1 | 1 | 4 | 0.157 | 0/16 | 0 | 0 | 0 (-) | 0 | 0 |
| FollowPathMPPI_G_settle_A3_e | 7 | SUCCEEDED | 14.4 | 85 | 8 | 0 (0/2) | 13 | 8 | 2 | 0 | 0 | 3 | 0.107 | 0/14 | 0 | 0 | 0 (-) | 0 | 0 |
| FollowPathMPPI_G_settle_A3_e | 8 | SUCCEEDED | 14.6 | 93 | 8 | 0 (0/2) | 13 | 10 | 0 | 0 | 0 | 3 | 0.085 | 0/15 | 0 | 0 | 0 (-) | 0 | 0 |
| FollowPathMPPI_G_settle_A3_e | 9 | SUCCEEDED | 16.4 | 114 | 17 | 0 (0/4) | 16 | 9 | 1 | 0 | 1 | 5 | 0.124 | 0/16 | 0 | 0 | 0 (-) | 0 | 0 |

## V4s_two_e

- 풀림 문턱 0.2: FollowPathMPPI_G_settle_A3_e (걸림 0.25는 같다)

### controller별 합

| controller | 판 수 | 판 시간 합(s) | shim 회전 | MPPI 회전 | 한 주기 끼어듦 (길이1/조각) | 각도 n | ≤0.15 | 0.15~0.20 | 0.20~0.25 | 0.25~0.3925 | >0.3925 | 가운데값 | 길 바꿈/판단 | 막힘 | 지킨 길 지움 | 그 밖 (verdict/why) | 통로 바뀜 | abort |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| FollowPathMPPI_G_settle_A3_e | 10 | 156.3 | 932 | 98 | 0 (1/27) | 143 | 63 | 19 | 17 | 13 | 31 | 0.164 | 1/156 | 0 | 0 | 1 (fresh/short_rest 1) | 0 | 0 |

### 판별

| controller | 판 | status | 판 시간(s) | shim 회전 | MPPI 회전 | 한 주기 끼어듦 (길이1/조각) | 각도 n | ≤0.15 | 0.15~0.20 | 0.20~0.25 | 0.25~0.3925 | >0.3925 | 가운데값 | 길 바꿈/판단 | 막힘 | 지킨 길 지움 | 그 밖 (verdict/why) | 통로 바뀜 | abort |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| FollowPathMPPI_G_settle_A3_e | 0 | SUCCEEDED | 15.1 | 81 | 8 | 0 (0/2) | 14 | 4 | 1 | 5 | 1 | 3 | 0.218 | 1/15 | 0 | 0 | 1 (fresh/short_rest 1) | 0 | 0 |
| FollowPathMPPI_G_settle_A3_e | 1 | SUCCEEDED | 16.2 | 102 | 11 | 0 (0/3) | 14 | 5 | 2 | 2 | 2 | 3 | 0.209 | 0/16 | 0 | 0 | 0 (-) | 0 | 0 |
| FollowPathMPPI_G_settle_A3_e | 2 | SUCCEEDED | 16.0 | 91 | 11 | 0 (0/3) | 15 | 7 | 3 | 1 | 1 | 3 | 0.157 | 0/16 | 0 | 0 | 0 (-) | 0 | 0 |
| FollowPathMPPI_G_settle_A3_e | 3 | SUCCEEDED | 16.6 | 106 | 8 | 0 (0/2) | 14 | 5 | 2 | 3 | 1 | 3 | 0.193 | 0/17 | 0 | 0 | 0 (-) | 0 | 0 |
| FollowPathMPPI_G_settle_A3_e | 4 | SUCCEEDED | 15.9 | 100 | 12 | 0 (0/4) | 15 | 7 | 1 | 2 | 2 | 3 | 0.183 | 0/16 | 0 | 0 | 0 (-) | 0 | 0 |
| FollowPathMPPI_G_settle_A3_e | 5 | SUCCEEDED | 15.0 | 82 | 7 | 0 (0/2) | 14 | 5 | 4 | 2 | 0 | 3 | 0.169 | 0/15 | 0 | 0 | 0 (-) | 0 | 0 |
| FollowPathMPPI_G_settle_A3_e | 6 | SUCCEEDED | 15.2 | 90 | 10 | 0 (0/3) | 14 | 8 | 1 | 0 | 2 | 3 | 0.149 | 0/15 | 0 | 0 | 0 (-) | 0 | 0 |
| FollowPathMPPI_G_settle_A3_e | 7 | SUCCEEDED | 15.7 | 98 | 11 | 0 (0/3) | 14 | 7 | 2 | 0 | 1 | 4 | 0.147 | 0/16 | 0 | 0 | 0 (-) | 0 | 0 |
| FollowPathMPPI_G_settle_A3_e | 8 | SUCCEEDED | 15.5 | 88 | 8 | 0 (0/2) | 14 | 7 | 3 | 1 | 0 | 3 | 0.150 | 0/15 | 0 | 0 | 0 (-) | 0 | 0 |
| FollowPathMPPI_G_settle_A3_e | 9 | SUCCEEDED | 15.2 | 94 | 12 | 0 (1/3) | 15 | 8 | 0 | 1 | 3 | 3 | 0.137 | 0/15 | 0 | 0 | 0 (-) | 0 | 0 |

## V4s_hall_e

- 풀림 문턱 0.2: FollowPathMPPI_G_settle_A3_e (걸림 0.25는 같다)

### controller별 합

| controller | 판 수 | 판 시간 합(s) | shim 회전 | MPPI 회전 | 한 주기 끼어듦 (길이1/조각) | 각도 n | ≤0.15 | 0.15~0.20 | 0.20~0.25 | 0.25~0.3925 | >0.3925 | 가운데값 | 길 바꿈/판단 | 막힘 | 지킨 길 지움 | 그 밖 (verdict/why) | 통로 바뀜 | abort |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| FollowPathMPPI_G_settle_A3_e | 10 | 225.9 | 1662 | 171 | 0 (0/43) | 204 | 82 | 18 | 22 | 24 | 58 | 0.202 | 12/223 | 6 | 0 | 6 (fresh/short_rest 3, shorter/the new plan is clearly shorter 3) | 9 | 0 |

### 판별

| controller | 판 | status | 판 시간(s) | shim 회전 | MPPI 회전 | 한 주기 끼어듦 (길이1/조각) | 각도 n | ≤0.15 | 0.15~0.20 | 0.20~0.25 | 0.25~0.3925 | >0.3925 | 가운데값 | 길 바꿈/판단 | 막힘 | 지킨 길 지움 | 그 밖 (verdict/why) | 통로 바뀜 | abort |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| FollowPathMPPI_G_settle_A3_e | 0 | SUCCEEDED | 29.3 | 205 | 22 | 0 (0/5) | 26 | 9 | 2 | 4 | 4 | 7 | 0.226 | 1/29 | 1 | 0 | 0 (-) | 1 | 0 |
| FollowPathMPPI_G_settle_A3_e | 1 | SUCCEEDED | 27.2 | 201 | 23 | 0 (0/5) | 23 | 7 | 1 | 2 | 5 | 8 | 0.287 | 1/27 | 1 | 0 | 0 (-) | 1 | 0 |
| FollowPathMPPI_G_settle_A3_e | 2 | SUCCEEDED | 14.8 | 82 | 7 | 0 (0/2) | 14 | 8 | 2 | 1 | 0 | 3 | 0.096 | 0/15 | 0 | 0 | 0 (-) | 0 | 0 |
| FollowPathMPPI_G_settle_A3_e | 3 | SUCCEEDED | 16.5 | 103 | 13 | 0 (0/4) | 15 | 6 | 2 | 1 | 3 | 3 | 0.173 | 0/16 | 0 | 0 | 0 (-) | 0 | 0 |
| FollowPathMPPI_G_settle_A3_e | 4 | SUCCEEDED | 19.7 | 182 | 8 | 0 (0/2) | 19 | 9 | 1 | 0 | 1 | 8 | 0.158 | 2/19 | 1 | 0 | 1 (shorter/the new plan is clearly shorter 1) | 2 | 0 |
| FollowPathMPPI_G_settle_A3_e | 5 | SUCCEEDED | 28.0 | 193 | 33 | 0 (0/7) | 24 | 9 | 2 | 3 | 4 | 6 | 0.204 | 1/27 | 1 | 0 | 0 (-) | 1 | 0 |
| FollowPathMPPI_G_settle_A3_e | 6 | SUCCEEDED | 17.9 | 139 | 14 | 0 (0/4) | 17 | 5 | 3 | 2 | 1 | 6 | 0.200 | 2/18 | 0 | 0 | 2 (fresh/short_rest 1, shorter/the new plan is clearly shorter 1) | 1 | 0 |
| FollowPathMPPI_G_settle_A3_e | 7 | SUCCEEDED | 17.0 | 118 | 13 | 0 (0/4) | 16 | 5 | 1 | 4 | 3 | 3 | 0.212 | 1/17 | 0 | 0 | 1 (fresh/short_rest 1) | 0 | 0 |
| FollowPathMPPI_G_settle_A3_e | 8 | SUCCEEDED | 22.9 | 223 | 12 | 0 (0/4) | 21 | 8 | 2 | 2 | 2 | 7 | 0.233 | 3/23 | 1 | 0 | 2 (fresh/short_rest 1, shorter/the new plan is clearly shorter 1) | 2 | 0 |
| FollowPathMPPI_G_settle_A3_e | 9 | SUCCEEDED | 32.7 | 216 | 26 | 0 (0/6) | 29 | 16 | 2 | 3 | 1 | 7 | 0.138 | 1/32 | 1 | 0 | 0 (-) | 1 | 0 |
