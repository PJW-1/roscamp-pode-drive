## 칸 mppi_navfn 구간별 요약

| idx | kind | 구간 | controller | 상태 CSV/bag | 끝 거리 m | 성공 | turn_s | 10 s 멈춤 | 지나침 평균 (잰 수) | keeper 바꿈 (출발 직후) | 카트 최소 거리 m | 카트 옆 통과 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 | trip | O_OUT→E-3 | FollowPathMPPI_G_settle_A3_e_f_g | SUCCEEDED/SUCCEEDED | 0.025 | 예 | 4.8 | 아니오 | 0.0° (1) | 0 (0) | 0.115 |  |
| 2 | cart | E-3→Q2 | FollowPathMPPI_G_settle_A3_e_f_g | SUCCEEDED/SUCCEEDED | 0.050 | 예 | 2.9 | 아니오 | 0.0° (1) | 0 (0) | 0.061 | 예 |
| 3 | return | Q2→E-3 | FollowPathGoal | SUCCEEDED/SUCCEEDED | 0.018 | 예 | 5.0 | 아니오 | 48.5° (4) | 0 (0) | 0.052 |  |
| 4 | trip | E-3→O_OUT | FollowPathMPPI_G_settle_A3_e_f_g | SUCCEEDED/SUCCEEDED | 0.039 | 예 | 1.6 | 아니오 | 0.0° (1) | 0 (0) | 0.082 |  |
| 13 | trip | O_OUT→E-3 | FollowPathMPPI_G_settle_A3_e_f_g | SUCCEEDED/SUCCEEDED | 0.022 | 예 | 5.4 | 아니오 | 2.8° (1) | 0 (0) | 0.112 |  |
| 14 | cart | E-3→Q2 | FollowPathMPPI_G_settle_A3_e_f_g | SUCCEEDED/SUCCEEDED | 0.042 | 예 | 3.1 | 아니오 | 0.0° (1) | 0 (0) | 0.077 | 예 |
| 15 | return | Q2→E-3 | FollowPathGoal | SUCCEEDED/SUCCEEDED | 0.033 | 예 | 5.1 | 아니오 | 45.0° (4) | 0 (0) | 0.054 |  |
| 16 | trip | E-3→O_OUT | FollowPathMPPI_G_settle_A3_e_f_g | SUCCEEDED/SUCCEEDED | 0.042 | 예 | 1.6 | 아니오 | 0.0° (1) | 0 (0) | 0.069 |  |

- 끝 거리 · 멈춤 · 카트 거리 · 옆 통과는 AMCL 자세(tf map→odom ∘ odom)다. 지나침은 도(°)다.
- return(Q2 → E-3, FollowPathGoal)은 판정 밖이다. 장면 합계에 넣지 않는다.

### 장면 합계

| 장면 | 구간 수 | 성공 | turn_s 평균 | 10 s 멈춤 수 | 지나침 평균 (잰 수) | keeper 바꿈 합 / 출발 직후 |
|---|---|---|---|---|---|---|
| trip | 4 | 4/4 | 3.33 | 0 | 0.7° (4) | 0 / 0 |
| cart | 2 | 2/2 | 3.02 | 0 | 0.0° (2) | 0 / 0 |

- 4번(회전 대 RPP)과 5번은 여기서 판정하지 않는다. 평균만 적는다.
