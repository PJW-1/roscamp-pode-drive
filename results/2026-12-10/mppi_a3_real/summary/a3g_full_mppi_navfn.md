## 칸 mppi_navfn 구간별 요약

| idx | kind | 구간 | controller | 상태 CSV/bag | 끝 거리 m | 성공 | turn_s | 10 s 멈춤 | 지나침 평균 (잰 수) | keeper 바꿈 (출발 직후) | 카트 최소 거리 m | 카트 옆 통과 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 0 | trip | O_OUT→E-3 | FollowPathMPPI_G_settle_A3_e_f_g | SUCCEEDED/SUCCEEDED | 0.016 | 예 | 5.4 | 아니오 | 0.0° (1) | 0 (0) | 0.091 |  |
| 1 | cart | E-3→Q2 | FollowPathMPPI_G_settle_A3_e_f_g | SUCCEEDED/SUCCEEDED | 0.021 | 예 | 8.7 | 아니오 | 0.0° (5) | 1 (0) | 0.089 | 아니오(횡단 표본이 띠 밖) |
| 2 | return | Q2→E-3 | FollowPathMPPI_G_settle_A3_e_f_g | SUCCEEDED/SUCCEEDED | 0.034 | 예 | 4.6 | 아니오 | 0.0° (1) | 0 (0) | 0.074 |  |
| 3 | trip | E-3→O_OUT | FollowPathMPPI_G_settle_A3_e_f_g | SUCCEEDED/SUCCEEDED | 0.030 | 예 | 6.9 | 아니오 | 6.1° (4) | 0 (0) | 0.073 |  |

- 끝 거리 · 멈춤 · 카트 거리 · 옆 통과는 AMCL 자세(tf map→odom ∘ odom)다. 지나침은 도(°)다.
- return(Q2 → E-3, FollowPathMPPI_G_settle_A3_e_f_g)은 판정 밖이다. 장면 합계에 넣지 않는다.

### keeper 길 바꿈

- 구간 1 cart E-3→Q2: blocked (the kept route is blocked at (1.09, 0.50) cost 99), goal 뒤 13.5 s

### 장면 합계

| 장면 | 구간 수 | 성공 | turn_s 평균 | 10 s 멈춤 수 | 지나침 평균 (잰 수) | keeper 바꿈 합 / 출발 직후 |
|---|---|---|---|---|---|---|
| trip | 2 | 2/2 | 6.16 | 0 | 4.9° (5) | 0 / 0 |
| cart | 1 | 1/1 | 8.69 | 0 | 0.0° (5) | 1 / 0 |

- 4번(회전 대 RPP)과 5번은 여기서 판정하지 않는다. 평균만 적는다.
