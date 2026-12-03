# 청소 로봇 비킬 점 고르기 고침 후보 2 (`clean_yield_skip_across`) 헤드리스 비교 (2026-12-03)

## 한 줄

기준 문서(docs/cleaner_yield_skip_across_criteria_2026-12-03.md, 결과 전에 올림)대로 480판을 돌렸다. 켬은 안전 기준을
지키고 "나아짐" 네 조건을 모두 만족한다. 다만 d2에서 줄어든 양은 CLEAN_STUCK 84 → 81, CLEAN_HOME 127 → 124로 작고,
결과가 바뀐 판은 지도마다 120판 가운데 10판이다. 플래그 기본값은 끔 그대로다.

## 바꾼 것

- `pc/fleet_core/fleet_core/traffic/zone/cleaning.py` `_clean_yield_leg`: `clean_yield_skip_across`가 참이고 운반 로봇 앞
  길(`ahead`)이 두 점 이상이면, 청소 로봇 자리에서 후보 점까지 곧은 선이 `ahead`를 가로지르는 후보는 `tries`로 세지도
  A*로 찾지도 않는다. 나머지 검사는 그대로다.
- `pc/fleet_core/fleet_core/common/params.py`, `pc/fleet_core/fleet_core/data/fleet_params.yaml`,
  `docs/plan_flip_2026-11-24/fleet_params_plan_split.yaml`(기본 파일과 스위치 하나만 달라야 하는 비교 파일): 새 키, 기본 끔.
- `docs/청소_로봇.md`: 한 문장.
- 시험 `pc/fleet_core/test/test_zone_clean_yield.py`: 끔이면 가까운 40개가 모두 길 건너편이라 예산을 다 쓰는 자리에서,
  켬이면 건너편 점을 A*로 찾지 않고 40개보다 적게 찾는 것. fleet_core 전체 `python3 -m pytest -q test`(pc/fleet_core에서):
  `1980 passed, 7 xfailed`.

## 조건

- 헤드리스 `tools/cleaner_defer_sweep.py` `run_one`, 조건 `default`(v7)과 `d2_default`(d2), seed 1~120씩.
- 끔 = 모든 기본값(`clean_band_from_plan` 참), 켬 = 같은 것 + `clean_yield_skip_across: true`. 480판.
- 실행 `results/2026-12-03/cleaner_yield_skip_across/run_compare.py --seeds 1-120 --jobs 3`, `nice -n 19`.
  코드 커밋 ee4c35f8(코드는 7920218b와 같고, 그 위에 기준 문서와 스크립트만 더함). 벽시계 1208 s(20분 8초).
- 판마다 JSON은 `results/2026-12-03/cleaner_yield_skip_across/runs/`, 요약은 같은 폴더 `summary.md` · `summary.json`,
  판별 차이는 `per_seed.py` → `per_seed.txt`.

## 결과

| 값 | v7 끔 | v7 켬 | d2 끔 | d2 켬 |
|---|---|---|---|---|
| CLEAN_STUCK 합 | 24 | 16 | 84 | 81 |
| CLEAN_HOME 합 | 137 | 137 | 127 | 124 |
| 접촉 판(중심 거리 < 0.17 m) | 13 | 13 | 50 | 42 |
| 최소 중심 거리(m) | 0.1637 | 0.1637 | 0.1537 | 0.1537 |
| 위반 합 | 0 | 0 | 1 | 1 |
| 청소 로봇 위반 | 0 | 0 | 0 | 0 |
| 멈춘 판 | 0 | 0 | 0 | 0 |
| 주문 못 끝낸 판 | 0 | 0 | 0 | 0 |
| 첫 바퀴 못 끝낸 판 | 0 | 0 | 0 | 0 |
| 바퀴 시간 평균(s) | 287.9 | 286.5 | 462.6 | 461.6 |
| 바퀴 시간 중앙값(s) | 260.8 | 260.8 | 473.4 | 473.4 |
| covered_planned 평균 | 0.8766 | 0.8761 | 0.8606 | 0.8598 |
| 끝낸 줄 합 | 1617 | 1617 | 1954 | 1954 |
| 끝낸 줄 평균 | 13.47 | 13.47 | 16.28 | 16.28 |
| 줄 수 | 14 | 14 | 18 | 18 |

판별(per_seed.txt):

- 결과가 하나라도 달라진 판: v7 10/120, d2 10/120. 나머지 판은 끔과 켬의 결과 JSON이 같다.
- CLEAN_STUCK · CLEAN_HOME이 바뀐 판: v7 10판(seed 68은 나빠짐: STUCK 0 → 1, HOME 0 → 2. seed 105는 HOME 3 → 4),
  d2 4판(51, 79, 109, 111, 모두 줄거나 같음).
- d2 위반 1건은 끔 · 켬 모두 seed 4의 `I5_STANDING pode1 93.4`로 같다(청소 로봇 위반 아님).

## 기준에 맞춘 판정

안전 기준:

- 위반: v7 0 · 0, d2 끔 1 · 켬 1. d2는 끔이 0이 아니므로 "켬이 끔보다 많지 않음"을 본다: 1 ≤ 1, 통과.
- 멈춘 판 0, 주문 못 끝낸 판 0(두 지도, 끔 · 켬 모두): 통과.

"나아짐":

1. d2 CLEAN_HOME 124 < 127, CLEAN_STUCK 81 < 84: 만족.
2. v7 CLEAN_HOME 137 ≤ 137, CLEAN_STUCK 16 ≤ 24: 만족.
3. 바퀴 시간 평균: v7 −0.5 %(287.9 → 286.5), d2 −0.2 %(462.6 → 461.6). 2 % 넘게 나빠지지 않음: 만족.
4. covered_planned 평균: v7 −0.0005, d2 −0.0008. 0.005 넘게 낮아지지 않음: 만족.

판정: 기준상 "나아짐". 이 판정은 이 480판(헤드리스, 두 지도, seed 1~120)에 대한 것이다. d2 감소는 120판 가운데
4판에서 온 각 3건이고, 통계 검정은 하지 않았다(기준에 없음). Gazebo와 실물은 재지 않았다.

참고(기준 밖): 접촉 판(헤드리스 중심 거리 < 0.17 m)은 d2 50 → 42, v7 13 → 13. 최소 거리는 두 지도 모두 같다.

## 계획과 다른 점

- 기준 문서와 실행 스크립트를 같은 커밋(ee4c35f8)으로 올렸다. 결과를 본 뒤 스크립트와 기준은 바꾸지 않았다.
- 판별 차이를 보는 `per_seed.py`는 결과를 본 뒤 더했다(판정에는 쓰지 않음).
- `docs/plan_flip_2026-11-24/fleet_params_plan_split.yaml`에도 키를 더했다(그 파일이 기본 파일과 스위치 하나만 다르다는
  시험 때문).
- 새 키는 `params.py`의 `OPTIONAL`에 넣지 않았다(다른 키처럼 모든 파라미터 파일에 있어야 한다). 이 키가 없는 옛
  파라미터 파일은 이 코드로 읽으면 `missing keys` 오류로 멈춘다.
