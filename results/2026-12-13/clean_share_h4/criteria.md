# clean_share Gazebo H4 3판 판 전 기준 (2026-12-13, 집 창 3)

사용자 12-12 21:50 지시의 "Gazebo H4 3판"이다. 판을 돌기 전에 이 파일을 커밋하고, 결과를 본 뒤에는 바꾸지 않는다. 기능 설계는 `docs/clean_share_design_2026-12-13.md`에 있다.

## 1. 판

- 트리: `feat/clean-share-1213`. 판을 돌 때의 끝 커밋을 판 폴더에 남긴다.
- 관제 파라미터: 기본 `pc/fleet_core/fleet_core/data/fleet_params.yaml`에서 `clean_share: true`만 바꾼다. 나머지 `clean_share_*` 값은 기본값(폭 0.45, 띠 0.20, 앞 0.30)이다.
- Nav2: `cleaner_plan_keep:=false`. 나머지 launch 인자는 H4 실행기 기본값이다.
- 시나리오: H4 그대로다(운반 2 + 청소 1, v7, 출고 8, 청소 한 바퀴).
- 3판을 돈다. 칸 1(`~/ros2camp/.heavy_run.lock`) 차례는 창 1 clean_avoid 판 다음, 창 2 최종 회귀 앞이다.
- 무효 판: 기존 H4 실행기의 무효 정의(`h4_judge.py --check`: fleet_record 없음, 가드 멈춤(MEMSTOP), RTF < 0.9 또는 없음)를 쓴다. 무효 판은 같은 번호로 다시 돈다.

## 2. 합격 조건 (세 판 모두)

1. H4 기능 항목 여덟을 모두 채운다. 항목은 기존 판정기의 이름과 정의를 그대로 쓴다.
   - 출고 8/8 (`orders_8_of_8`)
   - CLEAN_STUCK 0 (`clean_stuck_sum_0`)
   - 벽 · 진열대 최소 틈 > 0 (`wall_shelf_gap_over_0`)
   - 로봇 사이 접촉 0 (`whole_run_touch_0`)
   - 만남 접촉 0 (`contact_0_in_meetings`)
   - 만남 최소 틈 > 0.034 m (`meeting_gap_over_0.034`)
   - 모든 로봇 IDLE (`all_robots_idle`)
   - pode_fsm 죽음 0 (`pode_fsm_deaths_0`)
2. D1 ~ D3를 채운다(`results/2026-12-11/team_dev_sync/g4/dock_check.py`의 정의).
   - D1: WORK · OUTBOUND DOCKED 바로 앞에 W_F→W 또는 O_F→O DOCK_FRONT가 있다.
   - D2: DOCK_FAILED 0, 도크 GOAL_RETRY 0, DOCK_REAPPROACH 0, ROBOT_ISOLATED 0.
   - D3: WORK DOCKED ≥ 8, OUTBOUND DOCKED ≥ 8.
3. 청소 로봇이 O_IN 앞에서 막히지 않는다: O_IN에서 0.40 m 안에 서 있던 시간이 191.6 s를 넘으면 막힘이다(`g4_judge.py`의 `h4:cleaner_o_in_blocked_gt_191.6`, 245 s 판 시각까지 셈).

## 3. 기능 확인 (3판 중 2판 이상)

넓은 곳에서 운반 로봇이 청소 로봇 옆을 지나간 일이 3판 중 2판 이상 있어야 한다. 없는 판은 "기능을 못 본 판"으로 적는다. 2판 미만이면 불합격이다.

"옆을 지나감" 사건은 참 자세(Gazebo)로 센다. 청소 로봇과 운반 로봇 한 대의 중심 거리가 극소인 순간에 다섯 조건을 모두 채우면 한 건이다.
- (a) 중심 거리 ≤ 0.40 m.
- (b) 두 중심 모두 진열대 서쪽 넓은 곳 상자 안: x 0.0 ~ 0.654, y 0.20 ~ 0.754.
- (c) 청소 로봇 중심이 넓은 곳 청소 줄 넷 가운데 하나에서 0.03 m 안이다(v7 줄 0 · 1 · 3 · 4).
  - (0.138, 0.312)–(0.588, 0.312)
  - (0.138, 0.413)–(0.588, 0.413)
  - (0.138, 0.588)–(0.638, 0.588)
  - (0.138, 0.663)–(0.588, 0.663)
  - 고침(2026-12-12 23시, H4 판을 하나도 돌리기 전): 처음 적은 다섯 줄에서 줄 2 (0.138, 0.488)–(0.613, 0.488)를 뺐다. Codex 검토 뒤 넓은 곳 판정을 "넓은 쪽 빈 거리 + 띠 반폭 ≥ 0.45"로 바꾸면서 줄 2가 좁은 곳이 되었기 때문이다(설계 메모 2절 · 8절). 셀 수 있는 줄이 줄어드는 조이기다.
- (d) 운반 로봇 속도 ≥ 0.03 m/s, 청소 로봇 속도 ≥ 0.02 m/s(줄을 닦으며 달리는 중).
- (e) 그 운반 로봇 이름이 든 CLEAN_YIELD 관제 사건이 ±2 s 안에 없다.

## 4. 기록만

- 시간 항목: 청소 로봇 O_IN 앞 시간 합(`cleaner_o_in_sum_le_274.5`), 판별 O_IN 앞 시간(≤ 95.8 s), 판 시간.
- CLEAN_YIELD 수, 운반 로봇 ZONE_WAIT 가운데 `band` 기다림 수, 청소 로봇 만남 까닭별 수(`is in its band ahead`, `its band ahead meets`, `its band ahead reaches`).
- 옆을 지나감 사건의 최소 중심 거리와 그때 몸 틈.

## 5. 관문과 멈춤

- 관문은 일요일(12-13) 20:00이다.
  - 합격이면 브랜치 끝 커밋과 스위치 이름(`clean_share`)을 창 2에 넘긴다. 창 2가 `release/demo-1214b`에 합쳐 최종 회귀에서 켠다.
  - 불합격이거나 20:00까지 판이 끝나지 않으면 디벨롭 목록에 적고, 월요일에는 끈다.
- 불합격은 기록하고 나머지 일은 계속한다. 멈춤은 같은 도구 실패나 같은 안전 실패가 두 번일 때뿐이다.
- main 병합, 팀 저장소 push, 배포는 하지 않는다.
