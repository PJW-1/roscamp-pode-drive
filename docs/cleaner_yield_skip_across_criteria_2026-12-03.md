# 청소 로봇 비킬 점 고르기 고침 후보 2 (`clean_yield_skip_across`) 판정 기준 (2026-12-03)

비교를 돌리기 전에 정해 올린 기준이다. 결과를 본 뒤 바꾸지 않는다.

## 바꾼 것

- `_clean_yield_leg`(pc/fleet_core/fleet_core/traffic/zone/cleaning.py): 새 플래그
  `clean_yield_skip_across`가 참이고 운반 로봇 앞 길(`ahead`)이 두 점 이상이면, 후보 점을 세기(`tries += 1`)
  전에 청소 로봇 자리(`here`)에서 그 점까지 곧은 선이 `ahead`의 어느 구간과 가로지르는 점을 건너뛴다.
  건너뛴 점은 세지도 A*로 찾지도 않는다. 나머지는 그대로다.
- 기본값은 거짓(끔). 끔은 바꾸기 전과 같은 동작이다.
- 근거: d2 분석(exp/cleaner-d2-stuck-2026-12-03, docs/report_2026-12-03_cleaner_d2_stuck.md 4.7절)에서
  띠 밖 후보의 약 75 %가 A* 뒤 "운반 로봇 앞을 가로지름" 검사로 버려져 40개 예산이 건너편 점에 쓰였다.

## 조건

- 헤드리스만(ROS · Gazebo 없음): `tools/cleaner_defer_sweep.py`의 `run_one`.
- 조건 `default`(지도 v7)과 `d2_default`(지도 d2), seed 1~120씩.
- 끔 = 모든 기본값(`clean_band_from_plan` 기본값은 참). 켬 = 같은 것에 `clean_yield_skip_across: true`만 더한다.
- 2 지도 × 2(끔 · 켬) × 120 seed = 480판. 같은 seed는 같은 주문과 출발 자리다.
- 실행: `results/2026-12-03/cleaner_yield_skip_across/run_compare.py`, `nice -n 19`, 일꾼 프로세스 3개 이하
  (같은 PC에서 Gazebo 기준 판이 실시간으로 돈다). 판마다 JSON과 요약 md, 쓴 코드 커밋 해시를 남긴다.

## 재는 값(지도 × 끔/켬마다)

- CLEAN_STUCK 합, CLEAN_HOME 합(청소 로봇 사건 수).
- 청소 로봇 접촉: 청소 로봇과 운반 로봇의 참 중심 거리 최솟값(`min_gap`)이 몸 지름 0.17 m(2 × `footprint_radius_m`)
  아래인 판 수, 그리고 `min_gap`의 최솟값.
- 위반: 전체 위반 합과 청소 로봇 위반(`violations_cleaner`) 합.
- 멈춘 판(`stalled_at` 있음), 주문을 못 끝낸 판(`orders_end` 없음).
- 첫 바퀴 시간(`lap_s`) 평균 · 중앙값(끝낸 판만, 못 끝낸 판 수도 적는다).
- `covered_planned` 평균, 끝낸 줄(`lines_done`) 합과 평균.

## 켬의 안전 기준(모두 지켜야 한다)

- 두 지도 모두 위반 0, 멈춘 판 0, 주문 못 끝낸 판 0.
- 끔 자체가 0이 아니면, 켬이 끔보다 많지 않아야 한다.

## "나아짐" 판정

다음을 모두 만족하면 나아졌다고 한다.

1. d2의 CLEAN_HOME 합과 CLEAN_STUCK 합이 둘 다 끔보다 작다.
2. v7의 CLEAN_HOME 합과 CLEAN_STUCK 합이 끔보다 크지 않다.
3. 바퀴 시간 평균이 끔보다 2 % 넘게 나빠지지 않는다(지도마다).
4. `covered_planned` 평균이 끔보다 0.005 넘게 낮아지지 않는다(지도마다).

효과는 숫자로 적고, 잰 판 밖으로 넓혀 말하지 않는다.
