## 칸 rpp_navfn 구간별 요약

| idx | kind | 구간 | controller | 상태 CSV/bag | 끝 거리 m | 성공 | turn_s | 10 s 멈춤 | 지나침 평균 (잰 수) | keeper 바꿈 (출발 직후) | 카트 최소 거리 m | 카트 옆 통과 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 5 | trip | O_OUT→E-3 | FollowPathGoal | SUCCEEDED/SUCCEEDED | 0.013 | 예 | 5.3 | 아니오 | 9.0° (3) | 0 (0) | 0.104 |  |
| 6 | cart | E-3→Q2 | FollowPathGoal | SUCCEEDED/SUCCEEDED | 0.046 | 예 | 3.6 | 아니오 | 3.2° (3) | 0 (0) | 0.086 | 예 |
| 7 | return | Q2→E-3 | FollowPathGoal | SUCCEEDED/SUCCEEDED | 0.017 | 예 | 5.6 | 아니오 | 9.0° (5) | 0 (0) | 0.049 |  |
| 8 | trip | E-3→O_OUT | FollowPathGoal | SUCCEEDED/SUCCEEDED | 0.046 | 예 | 1.5 | 아니오 | 0.5° (2) | 0 (0) | 0.086 |  |
| 9 | trip | O_OUT→E-3 | FollowPathGoal | SUCCEEDED/SUCCEEDED | 0.017 | 예 | 5.6 | 아니오 | 12.4° (2) | 0 (0) | 0.102 |  |
| 10 | cart | E-3→Q2 | FollowPathGoal | SUCCEEDED/SUCCEEDED | 0.041 | 예 | 3.2 | 아니오 | 10.2° (3) | 0 (0) | 0.067 | 예 |
| 11 | return | Q2→E-3 | FollowPathGoal | SUCCEEDED/SUCCEEDED | 0.034 | 예 | 5.8 | 아니오 | 8.7° (7) | 2 (1) | 0.097 |  |
| 12 | trip | E-3→O_OUT | FollowPathGoal | SUCCEEDED/SUCCEEDED | 0.019 | 예 | 5.9 | 아니오 | 9.5° (8) | 0 (0) | 0.117 |  |

- 끝 거리 · 멈춤 · 카트 거리 · 옆 통과는 AMCL 자세(tf map→odom ∘ odom)다. 지나침은 도(°)다.
- return(Q2 → E-3, FollowPathGoal)은 판정 밖이다. 장면 합계에 넣지 않는다.

### keeper 길 바꿈

- 구간 11 return Q2→E-3: blocked (the kept route is blocked at (0.83, 0.16) cost 99), goal 뒤 4.2 s **출발 직후**
- 구간 11 return Q2→E-3: shorter (the new plan is clearly shorter), goal 뒤 7.2 s

### 장면 합계

| 장면 | 구간 수 | 성공 | turn_s 평균 | 10 s 멈춤 수 | 지나침 평균 (잰 수) | keeper 바꿈 합 / 출발 직후 |
|---|---|---|---|---|---|---|
| trip | 4 | 4/4 | 4.56 | 0 | 8.6° (15) | 0 / 0 |
| cart | 2 | 2/2 | 3.40 | 0 | 6.7° (6) | 0 / 0 |

- 4번(회전 대 RPP)과 5번은 여기서 판정하지 않는다. 평균만 적는다.
