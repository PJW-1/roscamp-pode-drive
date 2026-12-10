# Smac 2D 대 NavFn 비교: 판 전 기준 (2026-12-10)

- 사용자 결정(12-10 밤): 계획기 후보로 Smac 2D(`nav2_smac_planner/SmacPlanner2D`)를 NavFn과 비교한다. 컨트롤러는 시연 컨트롤러 RPP로 고정한다.
- 까닭(사용자): Smac 2D는 NavFn처럼 방향을 따지지 않는 계획기라 제자리 회전 로봇과 맞는다. 길 다듬기와 비용 반영도 NavFn보다 낫다. 오늘 참고 칸에서 좁은 통로 멈춤의 원인은 두 가지였다. costmap이 카트를 2.3 ~ 3.4 cm 크게 칠했고, NavFn 길이 카트 쪽으로 2.6 cm 붙었다.
- 브랜치 `exp/smac2d-2026-12-10`(실물 키트 c9defb04에서 갈라짐). 이 문서는 판 전에 커밋하고, 결과를 본 뒤 바꾸지 않는다.
- main 병합, 실물, 배포는 하지 않는다.

## 1. 조건: 실물 키트의 좁은 틈 설정을 시뮬에 그대로 쓴다

| 항목 | 값 | 어디서 |
|---|---|---|
| local costmap | 칸 1.25 cm, 창 2 m × 2 m | `nav2_params.yaml`(c9defb04). 시뮬도 같은 파일을 읽고 costmap 값을 덮지 않는다 |
| 전역 지도 | `arena_v7_a1`(1 cm) | 시뮬 `nav_map_variant:=a1`, 헤드리스 `tools/real_pode/maps/arena_v7_a1.yaml` |
| 전역 발자국 | 실제 폭 11.2 cm 정사각형 `[[0.056, 0.056], …]` + `footprint_padding` 0.01 | `nav2_params.yaml` 기본(`global_footprint:=box`) |
| 전역 inflation | 15.0 / 0.15 | `nav2_params.yaml` |
| 컨트롤러 | RPP(`FollowPathGoal`) | 장면 `controllers: [FollowPathGoal]` |

- NavFn과 Smac 2D는 계획기 블록만 다르다(`global_planner:=navfn|smac2d`). 나머지 값은 같다.
- 4차 판(2.5 cm 전역 지도)의 NavFn 기록은 참고로만 쓴다. 비교와 합계에는 섞지 않는다.

## 2. Smac 2D 설정과 정한 까닭

코드: `pode/pode_nav_config/launch/pode_nav_params.py`의 `SMAC2D`. 시험: `test_nav_config.py`.

| 항목 | 값 | 까닭 |
|---|---|---|
| 8방향 | Jazzy `SmacPlanner2D`는 8방향 탐색으로 고정돼 있다(값 없음) | 사용자 지시와 같다. 따로 넣을 값이 없다 |
| 길 다듬기 | 켬. 2D는 늘 다듬기를 거친다. `smoother`는 Nav2 기본(`max_iterations` 1000, `w_smooth` 0.3, `w_data` 0.2, `tolerance` 1e-10, `do_refinement` true, `refinement_num` 2) | 기본값으로 먼저 본다. 값을 고르는 판은 이번 일이 아니다 |
| 장애물 비용 `cost_travel_multiplier` | 2.0(Nav2 설정 안내의 예시 값) | 통로 가운데를 고르는 일은 전역 inflation(15.0 / 0.15)이 비용 기울기로 이미 한다. 값을 더 키우면 빈 곳에서 길이 늘고 좁은 틈에서는 차이가 작다. 카트 쪽으로 붙는 문제는 이 값이 아니라 비용을 따라가는 탐색 방식으로 줄이려는 것이다. **고침(판 전 검토 뒤, 값은 그대로):** 처음에 "Nav2 기본"이라고 적었으나, Jazzy 코드의 선언 기본값은 1.0이다(`ros2 param get`으로 확인). 2.0은 1.0보다 비싼 칸을 더 피하므로, 장애물에서 떨어지게 한다는 목적과 맞는다 |
| 목표 허용치 `tolerance` | 0.05 m(NavFn과 같음) | 막힌 goal을 대체점으로 바꾸는 범위를 NavFn과 같게 두어야 계획기만 비교된다 |
| `allow_unknown` | NavFn과 같음 | 같은 까닭 |
| `downsample_costmap` | false(`downsampling_factor` 1) | 1 cm 전역 지도를 그대로 쓴다. 좁은 틈 때문에 1 cm로 바꾼 것을 성기게 만들면 뜻이 없다 |
| `use_final_approach_orientation` | false | 도착 방향은 RPP와 제자리 회전이 맞춘다. NavFn도 방향을 보지 않는다 |
| `max_planning_time` | 2.0 s | Nav2 기본. 넘으면 실패로 남고, 헤드리스 판이 잡는다 |
| `max_iterations` · `max_on_approach_iterations` · `terminal_checking_interval` | 1000000 · 1000 · 5000 | Nav2 기본 |

## 3. 단계와 까닭

| 단계 | 무엇 | 왜 이 단계인가 |
|---|---|---|
| (가) 헤드리스 | 계획기 출력만 비교: 25 다리 × 20회, 두 계획기 | 계획기 출력은 Gazebo 없이 같은 지도에서 잴 수 있고, 가장 싸다 |
| (나) Gazebo | 다섯 장면 × 두 계획기 × 5판 | 몸 접촉과 RPP 추종이 결과를 바꾼다 |

판 수 5는 사용자 지시다.

### (가) 헤드리스 계획 비교

- 도구: `results/2026-12-10/smac2d/headless/`(`run.sh`, `bench.launch.py`, `bench_params.py`, `plan_compare.py`, `summarize.py`, `geometry.py`). 라티스 때와 같은 25 다리(관제 지도 v7 `nav:` 이음), 다리마다 20회.
- 헤드리스 판은 map_server, keepout, planner_server만 띄운다. 라이다가 없으므로 전역 costmap에서 obstacle_layer만 뺀다.
- 비교 값(기록만):
  - 계획 시간 p50 · p95 · 최대(서버 쪽 planning_time)
  - 길 길이
  - 장애물까지 최소 거리: 길 점에서 a1 지도의 막힌 칸 가장자리까지
  - 꺾임 수와 꺾임 각 합. 길을 Douglas–Peucker(허용 1 cm)로 줄인 뒤 꼭짓점의 방향 변화를 본다.
    - 각 합은 모든 꼭짓점 |방향 변화|의 합이다.
    - 수는 5° 이상인 꼭짓점 가운데 같은 쪽으로 10 cm 안에 이어진 것을 한 묶음으로 보고, 묶음 합이 15° 이상인 묶음을 센다.
  - 다리 값은 성공한 호출의 중앙값이다.
- 판정(관문): Smac 2D의 실패 다리가 0이면 (나)로 간다. 실패 다리는 20회 가운데 성공이 하나도 없는 다리다.
  - Smac 2D 실패 다리가 있으면 (나)로 가지 않고 멈춘다. 결론은 NavFn 그대로다.
  - 갈래가 끝까지 못 돌면 판정 불가로 멈춘다.
  - NavFn의 실패는 기록만 한다.
- 조기 종료: 한 다리의 첫 두 호출이 같은 코드로 실패하면 그 다리를 멈추고 기록한다(`plan_compare.py`. 계획기는 입력이 같으면 답도 같다).

### (나) Gazebo

- 장면(사슬 차례): `e3q2_cart_aisle`(3차 통로 카트), `me_q2`, `e3q2_cart_side`, `oo_oi`, `oi_me`. 기하는 4차(`results/2026-12-10/lattice_gz4/scenes`)와 같다.
- 장면마다 NavFn 5판과 Smac 2D 5판을 돈다. 칸 차례는 장면마다 번갈아 정한다(첫 장면은 Smac 2D 먼저).
- launch 인자: `nav_map_variant:=a1 global_planner:=<navfn|smac2d> plan_keep_log_level:=info`. 라이다 잡음은 0.003으로 고정한다.
- 유효 판: 시작 자리가 맞고(`start_ok`), RTF ≥ 0.8이고, truth가 구간을 덮고, 자세 오류가 0인 판이다.
- 깨끗한 판: 성공하고, 접촉 0이고, 10 s 멈춤 0인 판이다.
- 칸 판정:
  - 유효 판 5개가 모두 깨끗하면 **통과**다.
  - 유효 판 가운데 깨끗하지 않은 판이 하나라도 있으면 **실패**다.
  - 그 밖은 **판정 불가**다.
- 장면 통과: Smac 2D 칸이 통과면 그 장면은 통과다. NavFn 칸의 결과는 비교 합계에만 쓴다.
- 바꾸는 조건(셋 다 맞아야 함):
  1. Smac 2D 칸 다섯이 모두 통과한다.
  2. 구간 시간 합(Smac 2D) ≤ 구간 시간 합(NavFn).
  3. 제자리 회전 합(Smac 2D) ≤ 제자리 회전 합(NavFn).
- 합계 계산:
  - 장면마다 그 칸의 성공한 유효 판으로 평균을 낸 뒤, 장면 평균을 더한다.
  - NavFn 칸에 성공한 판이 없는 장면은 두 합에서 모두 뺀다. 이때 뺀 장면을 적고, 그 장면에서도 Smac 2D 칸은 통과해야 한다.
  - NavFn 칸이 돌지 않았거나 판정 불가면 그 장면을 빼지 않고 전체를 판정 불가로 둔다(판 전 검토 뒤에 조인 규칙). 빼는 것은 NavFn 칸이 끝까지 돌아 판정이 난 경우뿐이다.
  - "나쁘지 않다"는 같거나 작다는 뜻이고, 허용 폭은 두지 않는다.
- 결론:
  - 바꾸는 조건이 모두 맞으면 Smac 2D를 월요일 실물 후보로 올린다.
  - 하나라도 어긋나면 NavFn 그대로 간다.
- 멈춤 규칙:
  - Smac 2D 칸이 실패하면 사슬을 멈춘다. 결론은 NavFn 그대로다.
  - 판정 불가 칸이 나오면 사슬을 멈춘다. 그 칸은 한 번 다시 돌 수 있고, 두 번째도 판정 불가면 멈추고 기록한다.
  - launch가 깨지면 한 번 다시 돈다. 두 번째도 깨지면 멈춘다(같은 실패 두 번). 깨진 launch는 사슬 전체에서 센다(4차와 같음). 그래서 다른 칸에서 한 번씩 깨져도 두 번째에 멈춘다. (판 전 검토 뒤에 적어 둔 설명이고, 도구는 처음부터 이렇게 돈다.)
  - NavFn 칸의 실패로는 멈추지 않는다. 기준선이므로 기록만 한다.

### 기록만(판정 안 함)

- 장면별 구간 시간, 제자리 회전(도)
- 몸 최소 거리: 카트까지, 선반 모서리까지
- RPP "앞에 충돌"(`detected collision ahead`) 멈춤 수. 0.3 s 안에 이어진 줄을 한 번으로 센다.
- 길이 바뀐 수: 길 유지 노드의 "changed the route" 줄 수
- `e3q2_cart_aisle`에서 첫 계획 길(카트 옆 통로인지, 북쪽 가운데 통로인지)

## 4. 잠금 차례(사용자 지시)

- 헤드리스 (가)는 잠금 없이 바로 돈다.
- Gazebo (나)는 사람 모형 Gazebo가 준비돼 있으면 그다음에, 아니면 지금 도는 청소 판이 끝나는 대로 두 잠금(`~/ros2camp/.heavy_run.lock`, `~/ros2camp/academy_1207_pm/gz.lock`)을 잡는다. 청소 남은 판은 맨 마지막이다.
- 잡을 때와 놓을 때 한 줄씩 알린다. 판이나 빌드를 중간에 끊지 않는다.
- 학원 PC는 오늘 밤이 이번 주 마지막이다. 다 못 끝내면 그때까지를 push하고, README에 집 PC에서 이어 돌리는 법을 적는다.
