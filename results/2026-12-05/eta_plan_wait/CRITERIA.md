# 경로 ETA · 출고 대기 자리 기다리기 헤드리스 판정 기준 (판 전, 2026-12-05)

브랜치 `feat/eta-plan-wait-2026-12-05`(main `b5b850d8` 위), 코드 커밋 `36807776`. 이 문서는 판을 돌리기 전에 커밋한다. 결과를 본 뒤 고치지 않는다.
판 도구는 같은 폴더의 `run_compare.py`다. 바꾸는 것은 두 플래그다(둘 다 기본 끔).

- `eta_from_plan`: 관제 ETA(`_left_s`)의 nav_goal 첫 사슬 남은 거리를 곧은 선 대신 로봇이 보고한 경로(move_plan) 길이로 잰다.
- `queue_spot_wait`(`queue_spot_soon_s` 10 s, `queue_spot_wait_max_s` 20 s): 줄 아닌 스테이션(v7 출고 O_X · O_IN, d2 출고 O_Q)의 가장 싼 대기 자리를 지나가는 로봇이 곧 비우면 선 자리(W)에서 기다렸다 잡는다.

## 1. 판 조건

- 판 하나: `tools/cleaner_defer_sweep.py`의 조건으로 `ZoneWorld`를 만든다. 조건 4개, seed 1~20, 조건마다 20판.
  - `default`: v7, 운반 pode1 · pode2 + 청소 pode3.
  - `no_cleaner`: v7, 운반 2대.
  - `d2_default`: d2, 운반 2 + 청소 1.
  - `d2_no_cleaner`: d2, 운반 2대.
- 판 끝: 운반 주문이 모두 끝남, 90 s 동안 관제 사건 없음(멈춤), 900 s(상한) 가운데 먼저 오는 것. `results/2026-12-02/eta_from_plan/headless_eta.py`와 같다.
- 갈래 5개(각 80판):
  - `main`: main `b5b850d8` 작업 폴더(`git worktree add --detach`).
  - `off`: 이 브랜치, 두 플래그 끔(기본값).
  - `eta`: `eta_from_plan: true`.
  - `wait`: `queue_spot_wait: true`(문턱 10 s, 상한 20 s 기본값).
  - `both`: 둘 다 켬.
- 표본: 0.5 s마다 운반 로봇의 지금 조각(받은 cut 가운데 `route.done`을 담은 것)에 대해 관제 ETA `_left_s(m, route, 조각 끝)`를 읽는다. 이 브랜치 갈래는 `leg_left()`의 곧은 선 · 쓴 거리 · 끝 보정 거리도 읽는다. 읽기만 한다.

## 2. 잴 것

- ETA 시간 오차(12-02 보고서 5절의 정의): 예측에서 실제를 뺀 값. 실제는 표본 시각부터 그 조각의 `SEGMENT_DONE`까지의 시간이다. 조각이 끝나지 않은 표본은 뺀다.
  묶음: nav_goal 표본 전체, nav_goal 가운데 보고 경로가 곧은 선보다 0.1 m 넘게 긴 표본(12-02 표와 같은 나눔), 고정 경로(follow_path · retreat) 표본.
  값: 평균 오차(치우침), 평균 절대 오차(MAE), 90 % 절대 오차. 0.05 s 칸으로 모은 분포에서 계산한다.
- 거리 오차(참고): `leg_left`의 곧은 선 · 쓴 거리(경로) · 끝 보정 거리(`done_m`)에서 표본 시각부터 `SEGMENT_DONE`까지 참 자리로 달린 거리를 뺀 값.
- 주문 완료 시간 `orders_end`(모든 운반 주문이 끝난 시각).
- 안전: 멈춤 판 수, 900 s 넘긴 판 수, 실패 사건 수(`ROBOT_ISOLATED`, `GOAL_FAILED`, `DOCK_FAILED`, `RETREAT_FAILED`, `ROBOT_TIMEOUT`, `DEADLOCK_SEEN`), 불변식 위반 수(`ZoneWorld.violations`), `guard_stops`(참고).
  `SILENT_STALL` · `ROBOT_IDLE` 경고 수는 참고로 적는다.
- 기다림: `QUEUE_SPOT_WAIT` 횟수, 기다린 시간(`QUEUE_SPOT_WAIT_END`의 "after X s"), 끝난 까닭(비어서 · 상한 · 그 밖).
- 회귀: 판마다 모든 관제 사건(시각, 로봇, 코드, 내용)의 SHA-1.

## 3. 판정

- R1 회귀: `main` 대 `off` 80판 모두 사건 해시, `orders_end`, 멈춤 시각이 같아야 한다. 하나라도 다르면 불합격이다(끈 상태가 지금 동작과 다르다).
- S 안전(켬 갈래 `eta` · `wait` · `both` 각각 대 `off`): 멈춤 판 수, 900 s 넘긴 판 수, 실패 사건 합, 불변식 위반 수 가운데 하나라도 `off`보다 많으면 그 갈래는 불합격이다.
- E1 ETA(`eta` 대 `off`): nav_goal 표본의 시간 MAE. `eta`가 5 % 넘게 작으면 "나아짐", 5 % 넘게 크면 "나빠짐", 아니면 "같음".
  0.1 m 넘게 긴 표본 묶음도 같은 방식으로 따로 판정한다. 같은 판정을 `both` 대 `wait`에도 적는다.
- T 주문 완료(켬 갈래 각각 대 `off`): 조건별로, 두 갈래 모두 주문이 끝난 seed끼리 짝지어 `orders_end` 차이의 평균과 표준오차를 낸다.
  평균 차이가 `off` 평균의 2 %를 넘어 길면 "나빠짐", 2 %를 넘어 짧으면 "나아짐", 아니면 "같음". 표준오차 2배 안이면 "차이 확인 못 함"을 같이 적는다.
- W 기다림(`wait` · `both`): 횟수, 기다린 시간 평균 · 최대, 끝난 까닭을 적는다. 따로 판정하지 않는다.
  상한(20 s)으로 끝난 기다림이 절반을 넘으면 "문턱 10 s가 맞지 않는다"고 적는다.
- 거리 오차와 끝 보정: 참고로만 적는다. 헤드리스의 가짜 로봇은 조각 끝 점 0.005 m 앞에서 끝을 알리므로(12-02 보고서 1절) `nav_pass_m` 끝 보정이 맞는지는 헤드리스로 판정하지 않는다.
- 종합: R1과 S를 통과한 켬 갈래만 "켤 후보"로 적는다. 켤지는 사용자가 정한다. Gazebo · 실물 확인 전에는 기본값을 바꾸지 않는다.
