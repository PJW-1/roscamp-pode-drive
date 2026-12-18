| 판 | 칸 | 되풀이(경로 다리 보내기 포함) | 세운 수 | 세워 둔 시간(s, CLEAN_SENT까지) | 집 가다 섬 | 집 가다 만남이 이어진 시간(s) | 오래 서서 다시 감 | ORDER_SENT |
|---|---|---|---|---|---|---|---|---|
| run1 | 바탕 | 3 | 4 | 0.5 | 0 | 0.0 | 0 | 3 |
| run1 | 집 만남 켬 | 9 | 13 | 584.9 | 13 | 31.3 | 1 | 16 |
| run1 | 되풀이 켬 | 0 | 2 | 2.5 | 0 | 0.0 | 0 | 1 |
| run1 | 켤 설정 | 0 | 4 | 48.1 | 4 | 22.9 | 2 | 7 |
| box3_1 | 바탕 | 4 | 6 | 0.6 | 0 | 0.0 | 0 | 6 |
| box3_1 | 집 만남 켬 | 3 | 8 | 41.6 | 8 | 61.8 | 1 | 11 |
| box3_1 | 되풀이 켬 | 0 | 2 | 3.4 | 0 | 0.0 | 0 | 3 |
| box3_1 | 켤 설정 | 0 | 5 | 21.0 | 5 | 106.6 | 1 | 7 |
| box3_2 | 바탕 | 3 | 4 | 0.4 | 0 | 0.0 | 0 | 3 |
| box3_2 | 집 만남 켬 | 0 | 1 | 8.1 | 1 | 8.1 | 0 | 1 |
| box3_2 | 되풀이 켬 | 0 | 4 | 10.8 | 0 | 0.0 | 0 | 5 |
| box3_2 | 켤 설정 | 0 | 1 | 5.1 | 1 | 10.0 | 1 | 4 |
| box3_3 | 바탕 | 7 | 9 | 0.8 | 0 | 0.0 | 0 | 4 |
| box3_3 | 집 만남 켬 | 5 | 9 | 614.8 | 9 | 47.0 | 0 | 11 |
| box3_3 | 되풀이 켬 | 0 | 2 | 2.4 | 0 | 0.0 | 0 | 3 |
| box3_3 | 켤 설정 | 0 | 4 | 614.8 | 4 | 48.0 | 0 | 6 |
- run1 바탕 되풀이 보낸 시각: [149.9, 150.1, 150.4]
- run1 집 만남 켬 되풀이 보낸 시각: [86.6, 86.8, 87.02, 87.21, 87.4, 87.6, 133.5, 133.7, 133.9]
- run1 켤 설정 집 가다 섬: 30.5 s stops for pode2 on the way home: stands in pode2's way, 35.5 s stops for pode2 on the way home: stands in pode2's way, 69.3 s stops for pode2 on the way home: stands in pode2's way, 78.55 s stops for pode2 on the way home: stands in pode2's way
  끝 상태 [['pode3', 'back', True, '', None]], 마지막 사건 [(192.71, 'NO_START', 'move goal 17 to E-1: moved less than 0.02 m in 5 s'), (199.61, 'GOAL_STALLED', 'move goal 17 open, no movement for 12 s'), (199.61, 'GOAL_FAILED', 'STALLED after 3 attempts'), (199.61, 'ROBOT_ISOLATED', "STALLED; holds ['HALL']"), (485.2, 'MOVE_PLAN_STALE', 'path of order pode3-110 seq 1 dropped, robot holds order none'), (618.41, 'MOVE_PLAN_STALE', 'path of order pode3-116 seq 1 dropped, robot holds order none')]
- box3_1 바탕 되풀이 보낸 시각: [128.2, 128.4, 128.6, 139.01]
- box3_1 집 만남 켬 되풀이 보낸 시각: [128.2, 128.4, 128.6]
- box3_1 켤 설정 집 가다 섬: 29.7 s stops for pode2 on the way home: stands in pode2's way, 34.8 s stops for pode2 on the way home: stands in pode2's way, 92.7 s stops for pode2 on the way home: stands in pode2's way, 128.1 s stops for pode1 on the way home: pode1 closes in (0.28 m), 138.51 s stops for pode2 on the way home: stands in pode2's way
  끝 상태 [['pode3', 'back', True, '', 'yield']], 마지막 사건 [(194.3, 'MOVE_PLAN_STALE', 'path of order pode3-75 seq 1 dropped, robot holds order none'), (494.01, 'MOVE_PLAN_STALE', 'path of order pode3-113 seq 1 dropped, robot holds order none'), (514.4, 'MOVE_PLAN_STALE', 'path of order pode3-114 seq 1 dropped, robot holds order none'), (521.6, 'MOVE_PLAN_STALE', 'path of order pode3-114 seq 2 dropped, robot holds order none'), (745.2, 'MOVE_PLAN_STALE', 'path of order pode3-136 seq 1 dropped, robot holds order none'), (759.7, 'MOVE_PLAN_STALE', 'path of order pode3-137 seq 1 dropped, robot holds order none')]
- box3_2 바탕 되풀이 보낸 시각: [132.4, 132.6, 132.8]
- box3_2 켤 설정 집 가다 섬: 26.81 s stops for pode2 on the way home: stands in pode2's way
  끝 상태 [['pode3', 'back', True, '', 'yield']], 마지막 사건 [(169.9, 'GOAL_RETRY', 'STALLED, attempt 2'), (171.9, 'ORDER_SENT', 'pode3-19: base to E-1'), (191.61, 'GOAL_STALLED', 'move goal 19 open, no movement for 12 s'), (191.61, 'GOAL_FAILED', 'STALLED after 3 attempts'), (191.61, 'ROBOT_ISOLATED', "STALLED; holds ['HALL']"), (712.29, 'MOVE_PLAN_STALE', 'path of order pode3-133 seq 1 dropped, robot holds order none')]
- box3_3 바탕 되풀이 보낸 시각: [230.6, 230.8, 231.0, 264.4, 264.6, 264.8, 265.0]
- box3_3 집 만남 켬 되풀이 보낸 시각: [117.2, 117.4, 117.6, 117.8, 118.0]
- box3_3 켤 설정 집 가다 섬: 36.29 s stops for pode2 on the way home: stands in pode2's way, 53.3 s stops for pode1 on the way home: stands in pode1's way, 81.9 s stops for pode1 on the way home: stands in pode1's way, 117.1 s stops for pode2 on the way home: pode2 closes in (0.30 m)
  끝 상태 [['pode3', 'back', True, '', None]], 마지막 사건 [(156.52, 'MOVE_PLAN_STALE', 'path of order pode3-59 seq 1 dropped, robot holds order none'), (156.52, 'ORDER_SENT', 'pode3-26: base to E-1'), (185.4, 'GOAL_STALLED', 'move goal 26 open, no movement for 12 s'), (185.4, 'GOAL_FAILED', 'STALLED after 3 attempts'), (185.4, 'ROBOT_ISOLATED', "STALLED; holds ['HALL']"), (708.41, 'MOVE_PLAN_STALE', 'path of order pode3-149 seq 1 dropped, robot holds order none')]
