| controller | 성공 | 끝 ≤ 0.05 m | 10 s 멈춤 구간 | 끝 yaw 오차 ° (평균, 최대; ≤ 6.9) | 시간 s | 세 출발점 10판 | 통과 |
|---|---|---|---|---|---|---|---|
| FollowPathMPPI_G_angle010 | 30/30 | 30/30 | 0 | 4.1, 5.5 | 5.9 | O | O |
| FollowPathMPPI_G_angle1 | 30/30 | 30/30 | 0 | 4.2, 6.8 | 6.1 | O | O |
| FollowPathMPPI_G_noangle | 30/30 | 30/30 | 1 | 4.1, 6.6 | 6.2 | O | X |
| FollowPathMPPI_L1 | 30/30 | 30/30 | 0 | 4.6, 6.3 | 5.9 | O | O |
| FollowPathMPPI_G_noangle_S_once | 25/30 | 21/30 | 11 | 12.4, 86.7 | 15.4 | O | X |
| FollowPathMPPI_S_once | 3/30 | 5/30 | 27 | 1.5, 3.9 | 6.9 | O | X |
| FollowPathMPPI_G_angle010_S_once | 8/30 | 12/30 | 24 | 3.2, 22.1 | 11.3 | O | X |
| FollowPathMPPI_G_angle1_S_once | 1/30 | 4/30 | 29 | 5.7, 50.1 | 2.1 | O | X |

- FollowPathMPPI_G_angle010 (once 짝 FollowPathMPPI_G_angle010_S_once): 두 모드 탈락, 끝 yaw 평균 3.7°, 시간 8.6 s
- FollowPathMPPI_G_angle1 (once 짝 FollowPathMPPI_G_angle1_S_once): 두 모드 탈락, 끝 yaw 평균 5.0°, 시간 4.1 s
- FollowPathMPPI_G_noangle (once 짝 FollowPathMPPI_G_noangle_S_once): 두 모드 탈락, 끝 yaw 평균 8.2°, 시간 10.8 s
- FollowPathMPPI_L1 (once 짝 FollowPathMPPI_S_once): 두 모드 탈락, 끝 yaw 평균 3.0°, 시간 6.4 s

통과(끝 yaw 평균 작은 순, 그다음 시간): 없음 → 고름: 없음
