# 붙어 서는 틈 clean_tuck_clear_m 0.03 → 0.05 (2026-12-12)

브랜치 `fix/clean-tuck-clear-1212`(바탕 main a3b81e005). 사용자 결정 (가) 0.05.

## 왜

팀 dev H4 2판: 청소 로봇이 운반 로봇에게 비켜 남쪽 진열대 쪽에 붙어 섰다가(clean_tuck) 떠나며 제자리로 돌 때,
FOOTPRINT 뒤 모서리(회전 중심 `base_footprint`에서 0.0845 m)가 남쪽 진열대 면에 최대 2.0 mm 겹쳤다.
붙어 서는 자리는 면에서 clear + 몸 반폭 0.056 m라, 0.03이면 계획 자리에서도 회전 여유가 0.086 − 0.0845 = 1.5 mm다.
0.05면 0.106 − 0.0845 = 21.5 mm다.

## 바꾼 값

| 파일 | 0.03 → 0.05 |
|---|---|
| `pc/fleet_core/fleet_core/common/params.py:150` | 기본값 |
| `pc/fleet_core/fleet_core/data/fleet_params.yaml:122` | 시뮬 |
| `pc/fleet_core/fleet_core/data/fleet_params_real.yaml:132` | 실물 |
| `docs/plan_flip_2026-11-24/fleet_params_plan_split.yaml:122` | 해결안 B 비교 판. `test_zone_plan_split`이 기본 파일과 plan_split 한 줄만 다르기를 요구한다 |

시뮬과 실물은 같은 값(0.05)을 쓴다(`test_the_sim_and_real_params_tuck_with_the_same_gap`).
`git grep clean_tuck_clear_m`로 본 나머지 0.03은 `results/2026-12-02/cleaner_h4/gz/fleet_params_h4_*.yaml`뿐이다.
지난 판의 기록이라 고치지 않았다. launch에는 따로 박힌 값이 없다(tuck.py는 `clear` 인자로만 받는다). Gazebo 시연 도구 `tools/aisle_pass_stage.py`의 기본 자리 y 0.278과 `docs/청소_로봇.md`의 3 cm · 0.278 안내는 0.258 · 5 cm로 고쳤다(Codex 검토 지적).

## 시험

새 파일 `pc/fleet_core/test/test_tuck_turn_clear.py`.

- `test_a_tucked_cleaner_turns_in_place_clear_of_both_aisle_faces[v7|d2_shelf × sim|real]`
  바닥 전체에서 0.05 m 간격으로 고른 시작 자리, 두 통로 방향(x, y), 두 몸 방향마다 `tuck.plan`이 내는 붙어 설 자리에서
  0 ~ 359도(1도 간격)로 돌 때 FOOTPRINT 꼭짓점과 통로 양쪽 면 사이 가장 작은 거리가 0.02 m 이상이어야 한다.
  기하: 계획이 쓰는 site 기하. 지도 bounds와 `shelves` · `sim_shelves`를 합친 사각형(`CleanPlan.solids`와 같다)에서
  `tuck.faces(..., AISLE_LOOK_M)`가 내는 통로 양쪽 면(계획이 붙을 면과 맞은편 면). 반경은 cleaning.py가 넘기는
  `coverage.Params().robot_radius_m`(0.083), 줄 수는 `clean_tuck_rows`(3).
  지도: 청소 계획(`CleanPlan`)이 서고 붙어 설 자리가 나는 v7과 d2_shelf. d2는 붙어 설 자리가 0개, c · d는 `HALL` 구역이 없어
  `CleanPlan`이 KeyError로 서지 않는다.
- `test_the_south_aisle_still_has_a_tuck_with_the_set_gap`: H4 2판 자리(남쪽 통로 (1.30, 0.2375), 동쪽)에서 설정값으로도 붙어 선다.
- `test_the_sim_and_real_params_tuck_with_the_same_gap`.

0.03에서 첫 시험은 실패했다(가장 작은 여유 0.0015 m, 자리 (0.533, 0.278)). 0.05에서 통과한다. 실제 출력은 보고에 적었다.

기존 시험 고침(값 바꿈의 직접 결과만):
- `test_zone_clean_tuck.py:17` `TUCK_Y` 0.278 → 0.258(= 0.364 − 0.05 − 0.056). 주석 "3 cm" → "5 cm".
- 같은 파일 `test_the_skipped_stretch_near_the_tuck_line_counts_as_cleaned` 문서 줄 "4.9 cm" → "2.05 cm"(0.258 − 0.2375).

## 남는 통로 폭

셈: 붙을 면이 hi, 맞은편 면이 lo일 때 설 줄 `line = hi − clear − 0.056`.
남는 폭 = `line − 0.056 − lo`(붙어 선 청소 로봇 바깥쪽 몸 옆면에서 맞은편 면까지, 운반 로봇이 지나는 쪽).
지날 칸 = `tuck.pass_rows(lo, hi, line − 0.075, line + 0.075)`(tuck.py의 운반 로봇 global costmap 모형: 2.5 cm 칸,
inscribed 0.07, 선 몸이 찍히는 반폭 MARK_HALF_M 0.075).
자리 수는 위 시험과 같은 방법(0.02 m 간격 시작 자리)으로 셈한 서로 다른 계획 자리 수다.

| 지도 · 통로 | 면 lo ~ hi (m) | 0.03: 줄 · 남는 폭 · 지날 칸 | 0.05: 줄 · 남는 폭 · 지날 칸 |
|---|---|---|---|
| v7 남쪽 통로(x 방향) | 0.000 ~ 0.364 | 0.278 · 0.222 · 4 | 0.258 · **0.202** · **3** |
| v7 동쪽 끝(y 방향) | 1.574 ~ 1.980 | 1.894 · 0.264 · 5 | 1.874 · 0.244 · 4 |
| v7 가운데 통로(x 방향) | 0.404 ~ 0.754 | 0.668 · 0.208 · 2 (붙지 않음) | 0.648 · 0.188 · 1 (붙지 않음) |
| d2_shelf 남쪽 통로 | 0.000 ~ 0.380 | 0.294 · 0.238 · 4 | 0.274 · 0.218 · 3 |
| d2_shelf 가운데 통로 | 0.395 ~ 0.775 | 0.689 · 0.238 · 4 | 0.669 · 0.218 · 3 |

기준과 견줌:
- 계획기 기준(tuck.plan, cleaning.py `_clean_tuck_leg`): 지날 칸 ≥ `clean_tuck_rows` 3. 0.05에서 붙어 서는 모든 통로가
  3칸 이상이다. 가장 좁은 곳은 v7 남쪽 통로와 d2_shelf 두 통로로 정확히 3칸, 기준과 같다(여유 0칸).
  tuck.py 머리 주석: 이 모형에서 2칸 이상이면 지금 costmap(1 cm 지도, 발자국 0.056 + 0.01)에도 지날 칸이 있다.
- 운반 로봇 몸: `footprint_radius_m` 0.085(지름 0.170). v7 남쪽 통로 남는 폭 0.202에서 0.032 남는다.
- v7 가운데 통로는 0.03에서도 2칸이라 `clean_tuck_rows` 3에서 붙지 않았다. 바뀌지 않는다.
- `clean_tuck_lane_m`(띠)와 노드 조건은 자리마다 운반 로봇 위치에 따라 cleaning.py가 거른다. 줄 위치가 2 cm 낮아질 뿐이라
  여기서 따로 세지 않았다.

막히는 통로: 없다(모든 붙어 서는 통로가 0.05에서도 3칸 이상).

v7 계획 자리 수(0.05 m 간격 시작 자리, sim 값): 0.03에서 282, 0.05에서 291.
0.02 m 간격으로 시작 자리를 바꿔 보면 0.03에서는 붙었고 0.05에서는 tuck.plan이 버리는 시작 자리가 8개 있다:
v7 남쪽 통로 동쪽 끝, 동쪽으로 가는 (1.70 ~ 1.84, 0.28 ~ 0.36). 줄이 2 cm 내려가 옆 이동 거리(lead)가 길어지고,
가는 길 끝이 동쪽 벽에서 0.083 m 안에 들어 `tuck.clear`가 거절한다. 이 자리에서는 붙지 않고 붙지 않는 비키기로 간다.
반대로 0.05에서 새로 붙는 시작 자리도 54개 있다(50개는 x 1.58 이상 동쪽 끝, 4개는 남쪽 진열대 틈 근처 x 1.08 ~ 1.20).

## 알려진 남은 문제: 통로 끝 벽

시험은 통로 양쪽 면만 본다. 같은 자리에서 모든 벽 · 진열대 사각형(진열대 끝, 통로 끝 벽 포함)까지 다각형 거리로 재면
(0.02 m 간격 시작 자리, 1도 간격):

- 0.03: 0.02 m 미만 자리 359개(대부분 남쪽 진열대 면 1.5 mm).
- 0.05: 0.02 m 미만 자리 12개, 모두 통로 끝 벽 때문이다.
  - v7 남쪽 통로 동쪽 끝 (1.877 ~ 1.897, 0.258) 6개: 동쪽 벽(x 1.98)까지 최소 −0.0015 m(겹침), 1.893에서 0.0025.
  - v7 동쪽 끝 y 방향 통로 (1.874, 0.089 ~ 0.099)와 (1.874, 0.881 ~ 0.891) 6개: 남 · 북 벽까지 최소 0.0045 m.

clear와 상관없는 문제다(설 자리가 통로 방향으로 벽에 가깝다). 값만 바꾸는 이번 일에서는 고치지 않았다.
고치려면 tuck.plan이 설 자리에서 통로 방향 벽 · 진열대 끝까지 회전 여유를 보는 조건을 더해야 한다(결정 거리).
