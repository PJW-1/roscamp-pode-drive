> DRY RUN on other runs (narrow-gap H4 regression ngc1211/h4, build c66b51f0): tool check only, NOT a calibration result

## 판

| 판 | 재생 | nav_goal 조각 | 깨끗한 조각 | 끝 회전 조각(회전 재기) |
|---|---|---|---|---|
| 1_on | same | 12 | 12 | 4 (2) |
| 2_on | same | 12 | 12 | 4 (2) |
| 3_on | same | 12 | 12 | 4 (3) |

## 잰 값

| 값 | 지금 | 잰 값(모든 판) | 95 % 구간(조각 bootstrap) | 판마다 | 조각 수 | 제안 | 까닭 |
|---|---|---|---|---|---|---|---|
| nav_eta_speed_ratio (ETA 거리 / 움직인 시간) | 1.0 | 0.861 | 0.794 ~ 0.912 | 1_on: 0.828, 2_on: 0.884, 3_on: 0.875 | 36 | 0.86 | pooled 0.861 -> 0.86 |
| (참고) 달린 거리 / 움직인 시간 / nav_speed | - | 0.864 | - | - | 36 | - | 판정에 안 씀 |
| nav_turn_rps (끝 회전 각 / 시간) | 1.0 | 0.847 | 0.818 ~ 0.887 | 1_on: 0.825, 2_on: 0.884, 3_on: 0.845 | 7 | 0.85 | pooled 0.847 rad/s -> 0.85 |
| nav_goal_tolerance_m | 0.05 | yaml 0.05 | - | - | - | 0.05 | yaml general_goal_checker xy_goal_tolerance 0.05 (same) |

- nav_speed_mps 0.12, yaml FollowPathGoal rotate_to_heading_angular_vel 1.0, general_goal_checker xy_goal_tolerance 0.05.
- (참고) 끝 회전 시작에서 끝난 순간 자리까지 거리 가운데 값: 0.017 m (7 조각). 판정에 안 씀.
- 기다림 있는 조각(서 있던 시간 ≥ 2.0 s): 0개, 빼고 쟀다.

## ETA 오차 (예측 − 실제 조각 끝(SEGMENT_DONE)까지 시간, s, 0.5 s마다 표본)

- 판단 ETA: `_eta_left_s(로봇, route, 조각 끝, PASS)`(관제가 조각 넘기기 · 구역 요청에 쓰는 값). 판정은 이것의 깨끗한 조각 MAE다.
- leg_left done_s: 12-02 도구(gz_eta.py)의 기록용 값. 다음 조각을 보내기 전에는 넘어갈 조각에도 끝 회전을 더한다(참고).

| 프로필 | 값 | 예측 | 묶음 | 표본 | 평균 오차 | MAE | 90 % 절대 |
|---|---|---|---|---|---|---|---|
| current | 1.0 / 1.0 / 0.05 | 판단 ETA | 깨끗한 조각(판정) | 773 | -0.374 | 0.484 | 0.964 |
| current | 1.0 / 1.0 / 0.05 | 판단 ETA | 깨끗한 조각, 조각 첫 표본(참고) | 36 | -1.161 | 1.168 | 1.729 |
| current | 1.0 / 1.0 / 0.05 | 판단 ETA | nav_goal 전부(참고) | 773 | -0.374 | 0.484 | 0.964 |
| current | 1.0 / 1.0 / 0.05 | leg_left done_s | nav_goal 전부(참고) | 773 | +0.348 | 0.748 | 1.141 |
| proposed | 0.86 / 0.85 / 0.05 | 판단 ETA | 깨끗한 조각(판정) | 773 | +0.613 | 0.829 | 1.729 |
| proposed | 0.86 / 0.85 / 0.05 | 판단 ETA | 깨끗한 조각, 조각 첫 표본(참고) | 36 | +0.503 | 1.209 | 2.131 |
| proposed | 0.86 / 0.85 / 0.05 | 판단 ETA | nav_goal 전부(참고) | 773 | +0.613 | 0.829 | 1.729 |
| proposed | 0.86 / 0.85 / 0.05 | leg_left done_s | nav_goal 전부(참고) | 773 | +1.453 | 1.617 | 2.941 |

판 하나 빼고 맞추기(나머지 판으로 낸 제안을 뺀 판의 깨끗한 조각에서 잼):

| 뺀 판 | 나머지로 낸 값 | 지금 MAE | 그 값 MAE |
|---|---|---|---|
| 1_on | 0.88 / 0.85 / 0.05 | 0.692 | 0.880 |
| 2_on | 0.85 / 0.85 / 0.05 | 0.274 | 0.859 |
| 3_on | 0.85 / 1.0 / 0.05 | 0.466 | 0.714 |

참고(판정에 안 씀): 값 하나만 바꾸고 나머지는 지금 값일 때 판단 ETA의 깨끗한 조각 MAE / 평균 오차(s):

| 값 | 바꾼 값 | MAE | 평균 오차 |
|---|---|---|---|
| nav_eta_speed_ratio | 0.8 | 1.188 | +1.009 |
| nav_eta_speed_ratio | 0.84 | 0.900 | +0.680 |
| nav_eta_speed_ratio | 0.88 | 0.666 | +0.380 |
| nav_eta_speed_ratio | 0.92 | 0.507 | +0.107 |
| nav_eta_speed_ratio | 0.96 | 0.427 | -0.144 |
| nav_eta_speed_ratio | 1.0 | 0.484 | -0.374 |
| nav_turn_rps | 0.7 | 0.577 | -0.165 |
| nav_turn_rps | 0.8 | 0.498 | -0.252 |
| nav_turn_rps | 0.9 | 0.474 | -0.320 |
| nav_turn_rps | 1.0 | 0.484 | -0.374 |
| nav_turn_rps | 1.1 | 0.502 | -0.419 |
| nav_turn_rps | 1.2 | 0.521 | -0.456 |

늘리기 조건(criteria.md 2절, 3판일 때): 해당 없음

**판정: KEEP 1.0 / 1.0 / 0.05: proposal 0.86 / 0.85 / 0.05 does not cut clean MAE by 5% (0.484 -> 0.829 s)**

