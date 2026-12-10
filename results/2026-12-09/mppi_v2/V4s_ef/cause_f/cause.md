# MPPI v2 멈춤 원인 기록

- 제자리 회전 명령 = v == 0, |w| >= 0.02. shim = label rot, MPPI = label mppi. 한 주기 끼어듦 = 길이 1 rot 조각 가운데 앞뒤가 mppi인 것. compute 없는 controller는 해당 없음.
- shim 각도 = kept 항목마다 |shim_angle(길, 도착 + 0.05 s 참값 자세)|, goal 0.05 m 안 뺌. 걸림 0.25, 풀림 0.3925 (controller 이름에 A3_d가 있으면 0.15, A3_e가 있으면 0.2).
- 길 바꿈 = took_new 참, verdict != same, 판 첫 판단 아님. 지킨 길 지움 = fresh/no_kept이고 바로 앞 판단이 abort(planner_down · rejected · planner_failed). 통로 = 0.6 < x < 1.6 점의 최소 y < 0.364이면 남쪽, 아니면 가운데.

## V4s_wide_f

- 풀림 문턱 0.2: FollowPathMPPI_G_settle_A3_e_f (걸림 0.25는 같다)

### controller별 합

| controller | 판 수 | 판 시간 합(s) | shim 회전 | MPPI 회전 | 한 주기 끼어듦 (길이1/조각) | 각도 n | ≤0.15 | 0.15~0.20 | 0.20~0.25 | 0.25~0.3925 | >0.3925 | 가운데값 | 길 바꿈/판단 | 막힘 | 지킨 길 지움 | 그 밖 (verdict/why) | 통로 바뀜 | abort |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| FollowPathMPPI_G_settle_A3_e_f | 10 | 142.0 | 709 | 114 | 0 (0/26) | 132 | 64 | 16 | 10 | 10 | 32 | 0.153 | 0/141 | 0 | 0 | 0 (-) | 0 | 0 |

### 판별

| controller | 판 | status | 판 시간(s) | shim 회전 | MPPI 회전 | 한 주기 끼어듦 (길이1/조각) | 각도 n | ≤0.15 | 0.15~0.20 | 0.20~0.25 | 0.25~0.3925 | >0.3925 | 가운데값 | 길 바꿈/판단 | 막힘 | 지킨 길 지움 | 그 밖 (verdict/why) | 통로 바뀜 | abort |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| FollowPathMPPI_G_settle_A3_e_f | 0 | SUCCEEDED | 16.0 | 93 | 21 | 0 (0/4) | 15 | 5 | 4 | 1 | 1 | 4 | 0.189 | 0/16 | 0 | 0 | 0 (-) | 0 | 0 |
| FollowPathMPPI_G_settle_A3_e_f | 1 | SUCCEEDED | 12.7 | 57 | 8 | 0 (0/2) | 12 | 3 | 2 | 2 | 2 | 3 | 0.228 | 0/13 | 0 | 0 | 0 (-) | 0 | 0 |
| FollowPathMPPI_G_settle_A3_e_f | 2 | SUCCEEDED | 16.0 | 87 | 19 | 0 (0/4) | 15 | 8 | 2 | 0 | 1 | 4 | 0.149 | 0/16 | 0 | 0 | 0 (-) | 0 | 0 |
| FollowPathMPPI_G_settle_A3_e_f | 3 | SUCCEEDED | 14.2 | 75 | 11 | 0 (0/3) | 13 | 7 | 1 | 1 | 1 | 3 | 0.126 | 0/14 | 0 | 0 | 0 (-) | 0 | 0 |
| FollowPathMPPI_G_settle_A3_e_f | 4 | SUCCEEDED | 13.3 | 69 | 8 | 0 (0/2) | 12 | 4 | 2 | 3 | 0 | 3 | 0.200 | 0/13 | 0 | 0 | 0 (-) | 0 | 0 |
| FollowPathMPPI_G_settle_A3_e_f | 5 | SUCCEEDED | 15.3 | 75 | 11 | 0 (0/3) | 14 | 9 | 1 | 0 | 1 | 3 | 0.090 | 0/15 | 0 | 0 | 0 (-) | 0 | 0 |
| FollowPathMPPI_G_settle_A3_e_f | 6 | SUCCEEDED | 12.8 | 58 | 8 | 0 (0/2) | 12 | 7 | 1 | 1 | 0 | 3 | 0.103 | 0/13 | 0 | 0 | 0 (-) | 0 | 0 |
| FollowPathMPPI_G_settle_A3_e_f | 7 | SUCCEEDED | 13.3 | 65 | 8 | 0 (0/2) | 12 | 6 | 1 | 1 | 1 | 3 | 0.129 | 0/13 | 0 | 0 | 0 (-) | 0 | 0 |
| FollowPathMPPI_G_settle_A3_e_f | 8 | SUCCEEDED | 14.0 | 49 | 8 | 0 (0/1) | 14 | 8 | 1 | 0 | 2 | 3 | 0.116 | 0/14 | 0 | 0 | 0 (-) | 0 | 0 |
| FollowPathMPPI_G_settle_A3_e_f | 9 | SUCCEEDED | 14.5 | 81 | 12 | 0 (0/3) | 13 | 7 | 1 | 1 | 1 | 3 | 0.093 | 0/14 | 0 | 0 | 0 (-) | 0 | 0 |

## V4s_two_f

- 풀림 문턱 0.2: FollowPathMPPI_G_settle_A3_e_f (걸림 0.25는 같다)

### controller별 합

| controller | 판 수 | 판 시간 합(s) | shim 회전 | MPPI 회전 | 한 주기 끼어듦 (길이1/조각) | 각도 n | ≤0.15 | 0.15~0.20 | 0.20~0.25 | 0.25~0.3925 | >0.3925 | 가운데값 | 길 바꿈/판단 | 막힘 | 지킨 길 지움 | 그 밖 (verdict/why) | 통로 바뀜 | abort |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| FollowPathMPPI_G_settle_A3_e_f | 10 | 149.0 | 752 | 114 | 0 (1/26) | 141 | 78 | 11 | 8 | 13 | 31 | 0.135 | 0/147 | 0 | 0 | 0 (-) | 0 | 0 |

### 판별

| controller | 판 | status | 판 시간(s) | shim 회전 | MPPI 회전 | 한 주기 끼어듦 (길이1/조각) | 각도 n | ≤0.15 | 0.15~0.20 | 0.20~0.25 | 0.25~0.3925 | >0.3925 | 가운데값 | 길 바꿈/판단 | 막힘 | 지킨 길 지움 | 그 밖 (verdict/why) | 통로 바뀜 | abort |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| FollowPathMPPI_G_settle_A3_e_f | 0 | SUCCEEDED | 14.4 | 77 | 9 | 0 (0/2) | 13 | 5 | 1 | 2 | 2 | 3 | 0.234 | 0/14 | 0 | 0 | 0 (-) | 0 | 0 |
| FollowPathMPPI_G_settle_A3_e_f | 1 | SUCCEEDED | 15.6 | 91 | 19 | 0 (0/4) | 15 | 7 | 0 | 3 | 2 | 3 | 0.203 | 0/15 | 0 | 0 | 0 (-) | 0 | 0 |
| FollowPathMPPI_G_settle_A3_e_f | 2 | SUCCEEDED | 15.4 | 70 | 9 | 0 (0/2) | 14 | 9 | 1 | 1 | 0 | 3 | 0.113 | 0/15 | 0 | 0 | 0 (-) | 0 | 0 |
| FollowPathMPPI_G_settle_A3_e_f | 3 | SUCCEEDED | 14.4 | 67 | 9 | 0 (0/2) | 14 | 11 | 0 | 0 | 0 | 3 | 0.110 | 0/14 | 0 | 0 | 0 (-) | 0 | 0 |
| FollowPathMPPI_G_settle_A3_e_f | 4 | SUCCEEDED | 15.1 | 85 | 12 | 0 (0/3) | 14 | 6 | 1 | 1 | 3 | 3 | 0.194 | 0/15 | 0 | 0 | 0 (-) | 0 | 0 |
| FollowPathMPPI_G_settle_A3_e_f | 5 | SUCCEEDED | 14.7 | 74 | 11 | 0 (0/3) | 14 | 7 | 3 | 0 | 1 | 3 | 0.135 | 0/15 | 0 | 0 | 0 (-) | 0 | 0 |
| FollowPathMPPI_G_settle_A3_e_f | 6 | SUCCEEDED | 14.2 | 71 | 13 | 0 (1/3) | 14 | 10 | 0 | 0 | 1 | 3 | 0.093 | 0/14 | 0 | 0 | 0 (-) | 0 | 0 |
| FollowPathMPPI_G_settle_A3_e_f | 7 | SUCCEEDED | 14.8 | 72 | 8 | 0 (0/2) | 14 | 8 | 1 | 1 | 1 | 3 | 0.101 | 0/15 | 0 | 0 | 0 (-) | 0 | 0 |
| FollowPathMPPI_G_settle_A3_e_f | 8 | SUCCEEDED | 15.6 | 67 | 13 | 0 (0/2) | 15 | 8 | 2 | 0 | 2 | 3 | 0.135 | 0/15 | 0 | 0 | 0 (-) | 0 | 0 |
| FollowPathMPPI_G_settle_A3_e_f | 9 | SUCCEEDED | 14.8 | 78 | 11 | 0 (0/3) | 14 | 7 | 2 | 0 | 1 | 4 | 0.132 | 0/15 | 0 | 0 | 0 (-) | 0 | 0 |

## V4s_hall_f

- 풀림 문턱 0.2: FollowPathMPPI_G_settle_A3_e_f (걸림 0.25는 같다)

### controller별 합

| controller | 판 수 | 판 시간 합(s) | shim 회전 | MPPI 회전 | 한 주기 끼어듦 (길이1/조각) | 각도 n | ≤0.15 | 0.15~0.20 | 0.20~0.25 | 0.25~0.3925 | >0.3925 | 가운데값 | 길 바꿈/판단 | 막힘 | 지킨 길 지움 | 그 밖 (verdict/why) | 통로 바뀜 | abort |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| FollowPathMPPI_G_settle_A3_e_f | 10 | 257.6 | 1631 | 266 | 0 (0/52) | 228 | 116 | 21 | 14 | 21 | 56 | 0.145 | 10/250 | 8 | 0 | 2 (shorter/the new plan is clearly shorter 2) | 10 | 0 |

### 판별

| controller | 판 | status | 판 시간(s) | shim 회전 | MPPI 회전 | 한 주기 끼어듦 (길이1/조각) | 각도 n | ≤0.15 | 0.15~0.20 | 0.20~0.25 | 0.25~0.3925 | >0.3925 | 가운데값 | 길 바꿈/판단 | 막힘 | 지킨 길 지움 | 그 밖 (verdict/why) | 통로 바뀜 | abort |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| FollowPathMPPI_G_settle_A3_e_f | 0 | SUCCEEDED | 28.7 | 193 | 39 | 0 (0/7) | 25 | 12 | 0 | 2 | 4 | 7 | 0.219 | 1/28 | 1 | 0 | 0 (-) | 1 | 0 |
| FollowPathMPPI_G_settle_A3_e_f | 1 | SUCCEEDED | 25.5 | 172 | 22 | 0 (0/4) | 21 | 11 | 4 | 1 | 0 | 5 | 0.135 | 1/25 | 1 | 0 | 0 (-) | 1 | 0 |
| FollowPathMPPI_G_settle_A3_e_f | 2 | SUCCEEDED | 17.8 | 143 | 13 | 0 (0/3) | 17 | 7 | 2 | 1 | 0 | 7 | 0.175 | 2/17 | 1 | 0 | 1 (shorter/the new plan is clearly shorter 1) | 2 | 0 |
| FollowPathMPPI_G_settle_A3_e_f | 3 | SUCCEEDED | 26.4 | 159 | 22 | 0 (0/5) | 23 | 14 | 2 | 1 | 2 | 4 | 0.081 | 1/26 | 1 | 0 | 0 (-) | 1 | 0 |
| FollowPathMPPI_G_settle_A3_e_f | 4 | SUCCEEDED | 29.9 | 199 | 29 | 0 (0/6) | 25 | 7 | 3 | 3 | 6 | 6 | 0.224 | 1/29 | 1 | 0 | 0 (-) | 1 | 0 |
| FollowPathMPPI_G_settle_A3_e_f | 5 | SUCCEEDED | 15.4 | 73 | 14 | 0 (0/3) | 15 | 9 | 2 | 0 | 1 | 3 | 0.119 | 0/15 | 0 | 0 | 0 (-) | 0 | 0 |
| FollowPathMPPI_G_settle_A3_e_f | 6 | SUCCEEDED | 30.4 | 202 | 47 | 0 (0/8) | 27 | 14 | 2 | 2 | 1 | 8 | 0.142 | 1/29 | 1 | 0 | 0 (-) | 1 | 0 |
| FollowPathMPPI_G_settle_A3_e_f | 7 | SUCCEEDED | 36.3 | 196 | 36 | 0 (0/7) | 33 | 18 | 3 | 2 | 3 | 7 | 0.145 | 1/35 | 1 | 0 | 0 (-) | 1 | 0 |
| FollowPathMPPI_G_settle_A3_e_f | 8 | SUCCEEDED | 28.8 | 169 | 27 | 0 (0/5) | 25 | 16 | 1 | 2 | 1 | 5 | 0.082 | 1/28 | 1 | 0 | 0 (-) | 1 | 0 |
| FollowPathMPPI_G_settle_A3_e_f | 9 | SUCCEEDED | 18.6 | 125 | 17 | 0 (0/4) | 17 | 8 | 2 | 0 | 3 | 4 | 0.154 | 1/18 | 0 | 0 | 1 (shorter/the new plan is clearly shorter 1) | 1 | 0 |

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

## V4s_hall

- keeper 판단: v4s_hall: 기록 없음 (/pode1/plan_keep/decision 토픽 없음 또는 bag 못 읽음)

### controller별 합

| controller | 판 수 | 판 시간 합(s) | shim 회전 | MPPI 회전 | 한 주기 끼어듦 (길이1/조각) | 각도 n | ≤0.15 | 0.15~0.20 | 0.20~0.25 | 0.25~0.3925 | >0.3925 | 가운데값 | 길 바꿈/판단 | 막힘 | 지킨 길 지움 | 그 밖 (verdict/why) | 통로 바뀜 | abort |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| FollowPathGoal | 10 | 188.0 | 해당 없음 | 해당 없음 | 해당 없음 | 170 | 71 | 17 | 13 | 25 | 44 | 0.189 | 기록 없음 |  |  |  |  |  |
| FollowPathMPPI_G_settle_A2_40 | 10 | 215.5 | 1181 | 130 | 13 (14/41) | 199 | 84 | 30 | 14 | 16 | 55 | 0.178 | 기록 없음 |  |  |  |  |  |
| FollowPathMPPI_G_settle_A3 | 10 | 227.9 | 1491 | 187 | 18 (18/54) | 202 | 93 | 19 | 8 | 22 | 60 | 0.174 | 기록 없음 |  |  |  |  |  |

### 판별

| controller | 판 | status | 판 시간(s) | shim 회전 | MPPI 회전 | 한 주기 끼어듦 (길이1/조각) | 각도 n | ≤0.15 | 0.15~0.20 | 0.20~0.25 | 0.25~0.3925 | >0.3925 | 가운데값 | 길 바꿈/판단 | 막힘 | 지킨 길 지움 | 그 밖 (verdict/why) | 통로 바뀜 | abort |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| FollowPathGoal | 0 | SUCCEEDED | 16.1 | 해당 없음 | 해당 없음 | 해당 없음 | 15 | 7 | 0 | 2 | 2 | 4 | 0.219 | 기록 없음 |  |  |  |  |  |
| FollowPathGoal | 1 | SUCCEEDED | 24.5 | 해당 없음 | 해당 없음 | 해당 없음 | 21 | 8 | 2 | 3 | 3 | 5 | 0.202 | 기록 없음 |  |  |  |  |  |
| FollowPathGoal | 2 | SUCCEEDED | 18.4 | 해당 없음 | 해당 없음 | 해당 없음 | 18 | 7 | 1 | 1 | 3 | 6 | 0.255 | 기록 없음 |  |  |  |  |  |
| FollowPathGoal | 3 | SUCCEEDED | 16.4 | 해당 없음 | 해당 없음 | 해당 없음 | 15 | 7 | 1 | 0 | 3 | 4 | 0.161 | 기록 없음 |  |  |  |  |  |
| FollowPathGoal | 4 | SUCCEEDED | 15.7 | 해당 없음 | 해당 없음 | 해당 없음 | 15 | 4 | 3 | 1 | 3 | 4 | 0.234 | 기록 없음 |  |  |  |  |  |
| FollowPathGoal | 5 | SUCCEEDED | 16.2 | 해당 없음 | 해당 없음 | 해당 없음 | 15 | 4 | 2 | 2 | 3 | 4 | 0.242 | 기록 없음 |  |  |  |  |  |
| FollowPathGoal | 6 | SUCCEEDED | 16.3 | 해당 없음 | 해당 없음 | 해당 없음 | 15 | 6 | 4 | 1 | 1 | 3 | 0.171 | 기록 없음 |  |  |  |  |  |
| FollowPathGoal | 7 | SUCCEEDED | 24.7 | 해당 없음 | 해당 없음 | 해당 없음 | 21 | 8 | 3 | 1 | 4 | 5 | 0.195 | 기록 없음 |  |  |  |  |  |
| FollowPathGoal | 8 | SUCCEEDED | 14.6 | 해당 없음 | 해당 없음 | 해당 없음 | 14 | 9 | 0 | 0 | 2 | 3 | 0.125 | 기록 없음 |  |  |  |  |  |
| FollowPathGoal | 9 | SUCCEEDED | 25.2 | 해당 없음 | 해당 없음 | 해당 없음 | 21 | 11 | 1 | 2 | 1 | 6 | 0.136 | 기록 없음 |  |  |  |  |  |
| FollowPathMPPI_G_settle_A2_40 | 0 | SUCCEEDED | 15.1 | 69 | 8 | 2 (2/4) | 15 | 7 | 1 | 1 | 3 | 3 | 0.153 | 기록 없음 |  |  |  |  |  |
| FollowPathMPPI_G_settle_A2_40 | 1 | SUCCEEDED | 14.8 | 94 | 8 | 0 (0/2) | 14 | 3 | 4 | 1 | 1 | 5 | 0.223 | 기록 없음 |  |  |  |  |  |
| FollowPathMPPI_G_settle_A2_40 | 2 | SUCCEEDED | 17.0 | 120 | 10 | 1 (1/4) | 15 | 8 | 1 | 0 | 0 | 6 | 0.136 | 기록 없음 |  |  |  |  |  |
| FollowPathMPPI_G_settle_A2_40 | 3 | SUCCEEDED | 14.4 | 61 | 9 | 1 (2/3) | 14 | 8 | 1 | 1 | 1 | 3 | 0.138 | 기록 없음 |  |  |  |  |  |
| FollowPathMPPI_G_settle_A2_40 | 4 | SUCCEEDED | 20.2 | 151 | 20 | 3 (3/6) | 19 | 9 | 1 | 0 | 1 | 8 | 0.167 | 기록 없음 |  |  |  |  |  |
| FollowPathMPPI_G_settle_A2_40 | 5 | SUCCEEDED | 14.2 | 60 | 8 | 2 (2/3) | 14 | 6 | 1 | 2 | 2 | 3 | 0.186 | 기록 없음 |  |  |  |  |  |
| FollowPathMPPI_G_settle_A2_40 | 6 | SUCCEEDED | 17.4 | 132 | 12 | 0 (0/3) | 15 | 2 | 4 | 2 | 1 | 6 | 0.236 | 기록 없음 |  |  |  |  |  |
| FollowPathMPPI_G_settle_A2_40 | 7 | SUCCEEDED | 14.7 | 70 | 11 | 1 (1/3) | 14 | 5 | 2 | 2 | 1 | 4 | 0.208 | 기록 없음 |  |  |  |  |  |
| FollowPathMPPI_G_settle_A2_40 | 8 | SUCCEEDED | 53.7 | 176 | 18 | 2 (2/6) | 50 | 24 | 13 | 3 | 3 | 7 | 0.151 | 기록 없음 |  |  |  |  |  |
| FollowPathMPPI_G_settle_A2_40 | 9 | SUCCEEDED | 34.2 | 248 | 26 | 1 (1/7) | 29 | 12 | 2 | 2 | 3 | 10 | 0.205 | 기록 없음 |  |  |  |  |  |
| FollowPathMPPI_G_settle_A3 | 0 | SUCCEEDED | 15.7 | 96 | 8 | 1 (1/3) | 14 | 3 | 2 | 1 | 5 | 3 | 0.253 | 기록 없음 |  |  |  |  |  |
| FollowPathMPPI_G_settle_A3 | 1 | SUCCEEDED | 25.2 | 164 | 23 | 2 (2/6) | 21 | 10 | 1 | 1 | 3 | 6 | 0.159 | 기록 없음 |  |  |  |  |  |
| FollowPathMPPI_G_settle_A3 | 2 | SUCCEEDED | 31.6 | 200 | 18 | 1 (1/5) | 27 | 16 | 3 | 0 | 1 | 7 | 0.118 | 기록 없음 |  |  |  |  |  |
| FollowPathMPPI_G_settle_A3 | 3 | SUCCEEDED | 17.4 | 104 | 12 | 1 (1/4) | 16 | 9 | 0 | 1 | 1 | 5 | 0.135 | 기록 없음 |  |  |  |  |  |
| FollowPathMPPI_G_settle_A3 | 4 | SUCCEEDED | 27.3 | 193 | 23 | 2 (2/8) | 23 | 9 | 3 | 1 | 2 | 8 | 0.192 | 기록 없음 |  |  |  |  |  |
| FollowPathMPPI_G_settle_A3 | 5 | SUCCEEDED | 15.5 | 74 | 13 | 2 (2/4) | 15 | 6 | 2 | 1 | 3 | 3 | 0.181 | 기록 없음 |  |  |  |  |  |
| FollowPathMPPI_G_settle_A3 | 6 | SUCCEEDED | 32.1 | 221 | 29 | 3 (3/9) | 28 | 13 | 4 | 1 | 2 | 8 | 0.166 | 기록 없음 |  |  |  |  |  |
| FollowPathMPPI_G_settle_A3 | 7 | SUCCEEDED | 28.6 | 209 | 25 | 4 (4/8) | 25 | 12 | 1 | 1 | 3 | 8 | 0.154 | 기록 없음 |  |  |  |  |  |
| FollowPathMPPI_G_settle_A3 | 8 | SUCCEEDED | 16.0 | 87 | 16 | 1 (1/3) | 16 | 7 | 2 | 1 | 1 | 5 | 0.184 | 기록 없음 |  |  |  |  |  |
| FollowPathMPPI_G_settle_A3 | 9 | SUCCEEDED | 18.6 | 143 | 20 | 1 (1/4) | 17 | 8 | 1 | 0 | 1 | 7 | 0.167 | 기록 없음 |  |  |  |  |  |
