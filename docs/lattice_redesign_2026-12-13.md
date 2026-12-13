# Smac State Lattice 다시 설계 메모 (2026-12-13, 문서 · 분석만)

목적: Pode(작은 차동 구동 로봇)의 전역 계획기를 Smac State Lattice로 다시 볼 때, S자 길이 나오지 않고 실제 몸 모양으로 계획하도록 무엇을 바꿀지 정하는 데 쓴다. 이 메모는 값을 제안만 한다. 헤드리스 · Gazebo 판은 다음 단계이고, 이 메모를 쓰면서 ROS · Gazebo · 빌드는 돌리지 않았다.

인용 표기: `브랜치:경로:줄`. 브랜치는 모두 `PJW-1/roscamp-pode-drive`의 `origin/` 아래다(이 PC 사본 `C:\Users\pjw\ros2camp\pode-drive`에서 `git show`로 읽음, fetch는 하지 않음). `[추측]`은 기록으로 확인하지 못한 짐작이다. `[계산]`은 기록의 숫자로 이 메모에서 셈한 값이다.

브랜치를 적지 않은 `results/2026-12-09/…` · `results/2026-12-10/…` · `docs/lattice_마무리_2026-12-10.md` 인용은 모두 `origin/feat/lattice-hall-2026-12-09`에 있다(12-13 Codex 검토 뒤 `git cat-file`로 확인).

## 0. 한 줄 요약

- 지난 Lattice(1 ~ 4차, 12-09 ~ 12-10)는 S자 길이 진열대 모서리에 닿아 미달로 닫혔다(`feat/lattice-hall-2026-12-09:docs/lattice_마무리_2026-12-10.md:8-9`).
- 지난 설정에도 제자리 회전 조각은 이미 있었다(방향마다 한 칸씩 왼쪽 · 오른쪽). 그래서 "제자리 회전 조각 넣기"는 새로 할 일이 아니고, **회전 값, 도착 방향 조건, 몸 모양, 칸 크기**를 바꿀 일이다.
- 가장 큰 변화 둘: (1) 도착 방향을 계획기에서 풀고 끝 방향은 RPP의 제자리 맞추기에 맡긴다. (2) 지금 main의 전역 costmap이 1 cm 칸이므로 조각도 1 cm로 다시 만들고, 전역 몸을 14점 다각형으로 둔다.

## 1. 전에 설정한 것

### 1.1 움직임 조각(생성 도구 설정)

생성 도구는 navigation2 `jazzy` 브랜치 `c704655`의 `nav2_smac_planner/lattice_primitives/generate_motion_primitives.py`다(`feat/lattice-hall-2026-12-09:docs/lattice_prep_2026-12-09.md:24`).

| 키 | 1 · 2차(r015) | 3 · 4차 · MPPI 실험(r005) | 근거 |
|---|---|---|---|
| `motion_model` | `diff` | `diff` | `feat/lattice-hall-2026-12-09:pode/pode_nav_config/params/lattice/diff_r015_res0025_config.json:2`, `.../diff_r005_res0025_config.json:2` |
| `turning_radius` | 0.15 m | 0.05 m | 같은 파일 `:3` |
| `grid_resolution` | 0.025 m | 0.025 m | 같은 파일 `:4` |
| `num_of_headings` | 16 | 16 | 같은 파일 `:6` |
| `stopping_threshold` | 5 | 5 | 같은 파일 `:5` |
| 조각 수 | 88(제자리 회전 32, 이동 56) | 112(제자리 회전 32, 이동 80) | [계산] 각 `.json`의 `primitives`에서 `trajectory_length` 0인 것을 셈 |
| 이동 조각 길이 | 0.050 ~ 0.191 m | 0.025 ~ 0.214 m | [계산] 같은 파일 |
| 제자리 회전 | 있음, 한 조각 = 이웃 방향 한 칸(22.5° 안팎) | 같음 | [계산] 회전 조각의 시작 · 끝 방향 번호 차가 모두 1 또는 15. 문서도 "방향마다 왼쪽 · 오른쪽 한 칸"(`docs/lattice_prep_2026-12-09.md:36`) |
| 후진 | 없음 | 없음 | `docs/lattice_prep_2026-12-09.md:37` |

- 16방향은 고르게 나뉜 각이 아니다. 0°, 26.57°, 45°, 63.43°, 90° ... 이다(`diff_r005_res0025.json`의 `lattice_metadata.heading_angles`). 90°를 돌려면 회전 조각 4개가 든다.
- 조각 파일은 패키지 `pode/pode_nav_config/params/lattice/`에 두었고, 기본 파일은 r015, 3차부터 판에는 r005를 썼다(`docs/lattice_prep_2026-12-09.md:16`, `results/2026-12-10/lattice_gz3/README.md:3`).

### 1.2 계획기 파라미터

Lattice 블록은 `with_planner`가 만든다(`feat/lattice-hall-2026-12-09:pode/pode_nav_config/launch/pode_nav_params.py:128-164`). 준 값은 아래뿐이고 나머지는 Nav2 기본이다(`docs/lattice_prep_2026-12-09.md:41`).

| 파라미터 | 값 | 근거 |
|---|---|---|
| `plugin` | `nav2_smac_planner::SmacPlannerLattice` | `pode_nav_params.py:131` |
| `lattice_filepath` | 위 조각 파일 | `pode_nav_params.py:157` |
| `allow_reverse_expansion` | false | `pode_nav_params.py:158` |
| `rotation_penalty` | 0.5(Nav2 기본 5.0) | `pode_nav_params.py:135` |
| `tolerance` | 0.05(NavFn 값을 옮김, Nav2 기본 0.25) | `pode_nav_params.py:133`, `nav2_params.yaml:399` |
| `allow_unknown` | true | `pode_nav_params.py:133`, `nav2_params.yaml:401` |
| `analytic_expansion_max_length` | 2차부터 0.0(해석적 확장 끔), 1차는 기본 3.0 | `pode_nav_params.py:137`, `docs/lattice_prep_2026-12-09.md:72` |
| `change_penalty` · `non_straight_penalty` · `cost_penalty` · `reverse_penalty` · `retrospective_penalty` | 주지 않음 → Nav2 기본 0.05 · 1.05 · 2.0 · 2.0 · 0.015 | Nav2 `jazzy` `smac_planner_lattice.cpp`의 `configure()` 선언값(아래 1.4) |
| `smooth_path` | 주지 않음 → 기본 true | 같음 |
| `lookup_table_size` | 주지 않음 → 기본 20.0 | 같음 |
| `max_planning_time` | 주지 않음 → 기본 5.0 s | 같음 |
| 도착 방향 조건 | 따로 없음. Jazzy Lattice는 goal 방향을 가장 가까운 방향 칸으로 맞춰 도착한다 | 아래 1.4 |

### 1.3 충돌 검사 몸과 costmap

| 항목 | 지난 판 값 | 근거 |
|---|---|---|
| 전역 몸 | 판에서는 `global_footprint:=poly`(local과 같은 14점 다각형). 파일 기본은 0.06 정사각형 | `pode_nav_params.py:167-184`, `feat/lattice-hall-2026-12-09:pode/pode_nav_config/params/nav2_params.yaml:357` |
| 전역 padding | 2 · 3차 0, 4차 0.01 | `docs/lattice_마무리_2026-12-10.md:20-22` |
| 전역 costmap 칸 | 0.025 m(지도 `arena_v7_a`, 2.5 cm) | `feat/lattice-hall-2026-12-09:pode/pode_nav_config/params/nav2_params.yaml:360` |
| 전역 inflation | `inflation_radius` 0.15, `cost_scaling_factor` 15.0 | 같은 파일 `:385-386` |
| local costmap 칸 | 0.025 m(그때) | 같은 파일 `:320` |

- Smac은 중심 칸 값이 "몸 외접원 비용"보다 낮으면 외곽선을 보지 않고 통과시키고, 높으면 다각형 외곽선 칸을 본다. 지난 판 진단 도구는 이 생략 없이 늘 외곽선 칸을 보는 근사 검사다(`results/2026-12-09/lattice_prep/diag_detour.py:7-9`). 그래서 자세 하나하나의 판정은 Smac과 다를 수 있다고 그 판이 적었다(`results/2026-12-09/lattice_prep/README.md:95`). Nav2 `jazzy` 코드에서는 `setFootprint(..., costmap_ros->getUseRadius(), findCircumscribedCost(...))`이고, 다각형인지 원인지는 costmap의 `getUseRadius()`가 정한다. 방향은 72칸으로 미리 계산한 몸을 쓴다(`GridCollisionChecker(_costmap_ros, 72u, node)`).

### 1.4 이 메모에서 확인한 Nav2 Jazzy 이름

2026-12-13에 GitHub `ros-navigation/navigation2` `jazzy` 브랜치의 `nav2_smac_planner/src/smac_planner_lattice.cpp`를 읽었다. `configure()`가 선언하는 Lattice 파라미터는 22개다: `tolerance`(0.25), `allow_unknown`(true), `max_iterations`(1000000), `max_on_approach_iterations`(1000), `terminal_checking_interval`(5000), `smooth_path`(true), `lattice_filepath`, `cache_obstacle_heuristic`(false), `reverse_penalty`(2.0), `change_penalty`(0.05), `non_straight_penalty`(1.05), `cost_penalty`(2.0), `retrospective_penalty`(0.015), `rotation_penalty`(5.0), `analytic_expansion_ratio`(3.5), `analytic_expansion_max_cost`(200.0), `analytic_expansion_max_cost_override`(false), `analytic_expansion_max_length`(3.0), `max_planning_time`(5.0), `lookup_table_size`(20.0), `allow_reverse_expansion`(false), `debug_visualizations`(false).

- **`goal_heading_mode`, `allow_primitive_interpolation`, `coarse_search_resolution`, `cost_travel_multiplier`는 이 파일에 없다.** `cost_travel_multiplier`는 Smac 2D 파라미터다(12-12 Smac 2D 판이 2.0으로 씀, `exp/a3g-smac2d-gz-2026-12-12:results/2026-12-12/a3g_smac2d/README.md:12`). `goal_heading_mode`와 `allow_primitive_interpolation`은 Jazzy 뒤 판(Kilted · Rolling)에 있는 것으로 안다. [추측] 로봇과 PC에 깔린 Jazzy 바이너리 판이 GitHub 브랜치 끝과 같은지는 보지 않았다. 확인 방법: `ros2 param list /pode1/planner_server | grep GridBased`.
- 같은 날 `node_lattice.cpp`(jazzy)에서 비용 계산을 읽었다:
  - 제자리 회전 조각(`trajectory_length < 1e-4`): `rotation_penalty * (1.0 + cost_penalty * normalized_cost)`.
  - 이동 조각: 길이를 칸 수로 바꾼 값(`trajectory_length / grid_resolution`) × (`travel_distance_reward` + `cost_penalty * normalized_cost`). `normalized_cost` = 칸 값 / 252. `travel_distance_reward`는 `1 - retrospective_penalty`로 본다([추측], 이 식의 정의 줄은 보지 않음). 곧은 조각은 이 값 그대로이고, 굽는 조각은 앞 조각과 같은 쪽으로 돌면 `non_straight_penalty`(1.05)를, 반대쪽이면 `non_straight_penalty + change_penalty`를 곱한다. 후진이면 `reverse_penalty`를 더 곱한다(12-13 Codex 검토 뒤 jazzy `node_lattice.cpp` `getTraversalCost` 299 ~ 344줄로 확인). 아래 2.2 계산은 곧은 조각과 제자리 회전만 쓴다.
  - 해석적 확장은 후진이 없으면 Dubins다(지난 판도 같은 것을 적음, `results/2026-12-09/lattice_prep/README.md:116`).
- 운용 제약(지난 판에서 확인): 한 planner_server에 Lattice를 둘 이상 올리면 움직임 표가 `static`이라 값이 섞이고, 실행 중 `lattice_filepath`를 바꾸면 옛 조각이 남는다(`results/2026-12-09/lattice_prep/README.md:146-147`). 갈래마다 새로 띄워야 한다.

## 2. 왜 S자가 나왔나

### 2.1 기록이 보여 주는 것

1. **S자가 난 다리는 M_E→Q2다.** M_E (1.645, 0.55), 방향 값 없음 → 출발 방향은 다리 방향(약 −88°, 남쪽). Q2 (1.66, 0.15), `yaw_deg: 0`(동쪽)(`origin/main:pc/fleet_core/fleet_core/data/fleet_map_v7.yaml:93,98`, 출발 방향 규칙은 `exp/a3g-smac2d-gz-2026-12-12:results/2026-12-11/narrow_gap_costmap/headless/plan_compare.py`의 `legs()`, 출발 −88°는 `results/2026-12-10/lattice_gz3/README.md:65`).
2. **길 모양:** "동쪽으로 나갔다가 남서쪽으로 꺾인 뒤, 도착 방향 0°에 맞추려고 다시 동쪽으로 감아 들어간다"(`feat/lattice-hall-2026-12-09:results/2026-12-10/lattice_gz3/README.md:35`). 4차 판 1의 첫 계획 점은 (1.697, 0.416) → (1.659, 0.287) → (1.598, 0.232) → (1.593, 0.178) → Q2 0°였고, 로봇은 −161° 쪽으로 돌며 내려가다 남동 모서리 (1.574, 0.364)에 닿았다(`results/2026-12-10/lattice_gz4/README.md:40`).
3. **S자 접촉은 반지름 0.05 조각에서 났다.** 같은 장면을 반지름 0.15 조각(해석적 확장 끔, padding 0)으로 돈 2차는 접촉 0, 5판 통과였다. 다만 기록은 접촉이 없었다고만 하고, 그때 길이 S자였는지는 적지 않았다(`results/2026-12-09/lattice_gz/summary.md`의 M_E→Q2 행, `results/2026-12-10/lattice_gz3/README.md:37`).
4. **padding을 0 → 0.01로 올려도 막지 못했다**(`docs/lattice_마무리_2026-12-10.md:22,109`). 컨트롤러를 MPPI A3f로 바꾸면 5판 중 3판이 북동 모서리 (1.574, 0.404)에 닿았다(`exp/lattice-mppi-a3f-2026-12-10`, `docs/lattice_마무리_2026-12-10.md:83-93`).
5. **회전 값:** Nav2 기본 `rotation_penalty` 5.0에서는 다섯 다리가 제자리에서 돌지 않고 크게 돌았다(E-2→E-3이 동쪽 0.98 m까지 갔다 옴). 0.5로 낮추자 다섯이 NavFn 수준이 됐다(`results/2026-12-09/lattice_prep/README.md:192`).
6. **최소 회전 반지름:** O_OUT→O_IN의 U자 고리는 벌점 넷을 바꿔도 줄지 않고 반지름 0.05 조각에서만 사라졌다(`results/2026-12-09/lattice_prep/README.md:112`, Gazebo 3차 `results/2026-12-10/lattice_gz3/README.md:29`).
7. **M_E→Q2 옆 공간:** NavFn 길을 다각형 몸으로 근사 검사하면 28 자세 중 12가 x 1.738 m 벽 칸(254)에 닿고, "제자리 회전 → 직진 → 제자리 회전" 길은 41 자세 중 0이었다(`results/2026-12-09/lattice_prep/README.md:93`). 같은 다리의 1차 길이는 `rotation_penalty`, `non_straight_penalty`, 해석적 확장, 반지름 여러 값에 흔들렸다(`:104-114`).
8. **제자리 회전은 줄지 않았다.** M_E→Q2에서 누적 회전 NavFn 142° · Lattice 202°(3차), 147° · 164°(4차)(`docs/lattice_마무리_2026-12-10.md:112-118`).

### 2.2 계산으로 본 것

- [계산] 1.4의 비용식으로 빈 곳(칸 값 0)에서 90° 제자리 회전 = 회전 조각 4개 × `rotation_penalty`. 0.5이면 2.0이고, 이동 1칸 값이 0.985이므로 직진 약 2칸이다. 2.5 cm 칸에서 약 5 cm, **1 cm 칸에서 약 2 cm** 값이다. 같은 `rotation_penalty`라도 칸이 작아지면 실제 이동 거리에 견준 회전 값이 **싸진다**(12-13 Codex 검토로 방향을 고침). 3.2의 칸별 값(1 cm 0.5, 2.5 cm 0.2)은 이 둘을 실제 거리로 비슷하게 맞추려는 것이다.
- [계산] 5.0이면 90°가 약 20칸(2.5 cm 칸에서 0.51 m), 180°가 약 1.0 m 값이다. 기록 5의 "동쪽 0.98 m까지 갔다 옴"과 크기가 맞는다.
- [계산] 칸 값이 높은 곳(벽 · 진열대 가까이)에서는 회전 값에 최대 `1 + 2.0 × 1` = 3배가 붙는다. Q2는 x 1.66이고 기록 7의 벽 칸 x 1.738까지 0.078 m라 inflation 안이다.
- [계산] Q2에서 남쪽(−90°) → 동쪽(0°)으로 제자리에서 돌면 14점 몸의 x 최대는 1.723 m, y 최소는 0.087 m다. 벽 칸 x 1.738보다 1.5 cm 안쪽이다. 이것은 그 벽 하나에 대한 계산이다: 회전하는 동안의 다른 장애물, 지도 칸 면적, padding은 넣지 않았으므로 Q2에서 돌 수 있다고 확정하지 않는다([추측], D2 헤드리스 표의 몸 다각형 최소 거리로 확인할 것).

### 2.3 원인 짐작

- [추측] 주된 원인은 "도착 방향 0° 칸을 꼭 맞춰야 한다"는 조건과 Q2 주변의 높은 칸 값이 겹친 것이다. Q2에서 제자리로 돌면 inflation 속 회전 값(최대 3배)을 치르고, 반지름 0.05 조각이면 서쪽 빈 곳으로 호를 그려 돌아 들어오는 값이 그보다 싸거나 비슷해진다. 반지름 0.15에서는 그 호가 너무 커서 이 S자가 나오지 않았을 수 있다(기록 3은 접촉이 없었다는 것만 말하므로 길 모양은 모른다). 탐색이 실제로 두 길에 매긴 값은 재지 않았다.
- [추측] `smooth_path`(기본 true)의 다듬기가 제자리 회전 꺾임을 호로 펴서 S자를 키웠을 수 있다. 지난 판은 다듬기 전 길을 남기지 않았다.
- [추측] 16방향 칸이 고르지 않아(26.57°, 63.43° 등) 다리 방향과 칸이 어긋나면 지그재그가 생길 수 있다. M_E→Q2(거의 −90°)에는 크게 해당하지 않는다.
- 위 셋을 가르는 진단은 4절 3번이다.
- 확인한 것: 접촉은 S자의 서쪽으로 꺾이는 자리에서 났다(기록 2). RPP 판(3차)은 계획이 padding 0으로 모서리에 1 cm까지 붙어 RPP가 몇 mm만 벗어나도 한계 아래로 들어갔다(`results/2026-12-10/lattice_gz3/README.md:36`). 4차 성공 판도 모서리를 0.5 ~ 2.6 cm로 스쳤다(`docs/lattice_마무리_2026-12-10.md:98`). MPPI 판의 실패는 다르다: 계획의 동쪽 볼록한 부분을 따르지 않고 곧장 남쪽 · 남서쪽으로 내려가 북동 모서리에 닿았고, 그 판들의 첫 계획은 모서리에서 9 ~ 12 cm 떨어져 있었다(`docs/lattice_마무리_2026-12-10.md:93`).

## 3. 무엇을 바꾸나 (제안값과 까닭)

갈래 이름은 판에서 쓰기 쉽게 붙였다. 값은 모두 사용자 결정 전 제안이다.

### 3.1 칸 크기와 움직임 조각

| 키 | 제안 | 까닭 |
|---|---|---|
| `grid_resolution` | **0.01**(갈래 L1). 비교 갈래 L2는 0.025 | 지금 main의 전역 costmap 칸은 정적 지도 해상도가 이긴다. 기본 지도 `arena_v7_a1`이 1 cm다(`origin/main:pode/pode_nav_config/params/nav2_params.yaml:362-363`, `origin/main:tools/real_pode/maps/arena_v7_a1.yaml` `resolution: 0.01`). 조각 칸은 costmap 칸과 같아야 한다(`docs/lattice_prep_2026-12-09.md:30`). 0.19 m 틈에서 몸 양옆 여유는 3.9 cm 안팎이라 2.5 cm 칸은 한 칸 반밖에 안 된다. L2는 지난 판 숫자(Pi 4 p95 45.0 ms)와 견주는 기준이고, 전역 지도를 `arena_v7_a`(2.5 cm)로 바꿔야 한다 |
| `motion_model` | `diff` 그대로 | 차동 구동이고, 생성 도구가 제자리 회전 조각을 넣는다 |
| `turning_radius` | **0.05** 그대로 | 0.15는 O_OUT→O_IN U자 고리를 냈다(2.1의 6). 몸 외접 반지름 0.0845 m보다 작지만, 호 조각의 곡률만 정하고 제자리 회전은 따로 있다(`docs/lattice_prep_2026-12-09.md:31`) |
| `num_of_headings` | **16** 그대로(첫 판). 32는 다음 갈래 | 32로 늘리면 회전 조각 하나가 11.25°가 되어, 같은 회전 값을 유지하려면 `rotation_penalty`를 반으로 줄여야 한다. 탐색도 무거워진다. 먼저 16에서 S자가 없어지는지 본다 |
| `stopping_threshold` | 5 그대로 | 생성 도구 기본 |
| 조각 길이 | 생성 도구가 정함. 1 cm · 반지름 0.05면 대략 1 ~ 9 cm로 예상 [추측] | 길이는 따로 주는 키가 없다. 만든 뒤 2.5 cm 판처럼 길이 범위와 회전 조각 수를 시험으로 고정한다(지난 시험 이름 `test_the_primitive_file_is_diff_drive_at_2_5_cm_with_in_place_turns_and_no_reverse`, `docs/lattice_prep_2026-12-09.md:37`) |
| 제자리 회전 조각 | 생성 도구가 넣는 한 칸 회전 그대로 | 이미 있었다(1.1). 따로 손으로 더 넣을 필요는 없다 |

### 3.2 계획기 파라미터

| 파라미터(Jazzy 이름) | 제안 | 까닭 |
|---|---|---|
| `rotation_penalty` | **L1(1 cm): 0.5, L2(2.5 cm): 0.2** | 목표: 빈 곳 90° 제자리 회전 = 직진 약 2 cm 값(2.2의 계산). 식: `rotation_penalty ≈ 0.02 m ÷ grid_resolution ÷ 4`. 지난 0.5 @ 2.5 cm(5 cm 값)보다 회전을 싸게 해서 "돌고 곧게 가기"를 고르게 한다. 너무 낮추면 길 가운데 불필요한 회전이 늘 수 있어 갈래로 0.25 @ 1 cm도 본다 |
| `cost_penalty` | 2.0 그대로(첫 판), 갈래 1.0 | 모서리에서 떨어지게 하는 값이다. 낮추면 모서리로 붙고, 높이면 Q2 같은 벽 옆에서 회전이 비싸진다(2.2). 4절 표로 정한다 |
| `non_straight_penalty` · `change_penalty` | 1.05 · 0.05 그대로 | 1차 진단에서 이 둘만 바꾼 효과는 다리마다 엇갈렸다(`results/2026-12-09/lattice_prep/README.md:104-113`) |
| `analytic_expansion_max_length` | **0.0** 그대로(끔) | 해석적 확장의 Dubins 곡선이 우회를 만들었다는 짐작이 있고(`docs/lattice_마무리_2026-12-10.md:125`), 끈 판이 실패 0 · p95 11.6 ms였다 |
| `smooth_path` | **true와 false 둘 다 헤드리스에서** | 2.3의 둘째 짐작을 가른다. false가 S자를 없애면 false로 둔다 |
| `allow_reverse_expansion` | false 그대로 | 후진 조각이 없다 |
| `tolerance` | 0.05 그대로 | 관제의 막힌 goal 처리와 맞춘다(`docs/lattice_prep_2026-12-09.md:47`) |
| `lookup_table_size` | **3.0**(기본 20.0) [추측] | 경기장이 2 m 안팎이다. 1 cm 칸에서 기본 20 m 표는 2.5 cm일 때보다 크고, 켤 때 이미 PC에서 4.6 ~ 6.7 s였다(`docs/lattice_prep_2026-12-09.md:52`). 켜는 시간과 메모리를 재서 정한다 |
| `max_planning_time` | 5.0 그대로 | Pi 4 측정에서 다시 본다 |
| `goal_heading_mode` · `allow_primitive_interpolation` | **Jazzy에 없음**(1.4) | 쓰려면 Nav2를 소스로 새 판을 빌드해야 한다. 이 메모는 Jazzy 안에서 푸는 길(3.3)을 먼저 제안한다 |

### 3.3 도착 방향 조건 풀기

- 사실: 모든 Nav2 goal은 행동 트리의 FollowPath가 `general_goal_checker`(위치 0.05 m, 방향 0.12 rad)로 끝낸다(`origin/main:pode/pode_nav_config/bt/navigate_to_pose_w_replanning_and_recovery_goal.xml:35`, `origin/main:pode/pode_nav_config/params/nav2_params.yaml:97-101`). Nav2 goal 컨트롤러 `FollowPathGoal`(RPP)은 `use_rotate_to_heading: true`라 끝에서 제자리로 방향을 맞춘다(`origin/main:pode/pode_avoidance/params/avoidance.yaml:7-8,27`, 이름은 `nav2_params.yaml:219`). NavFn은 방향 없는 길을 주고 이 동작으로 끝 방향을 맞춰 왔다(`docs/lattice_마무리_2026-12-10.md:13`). 그래서 계획기가 도착 방향을 맞추지 않아도 끝 방향은 맞는다.
- 방향이 필요한 goal(관제 지도 v7의 `yaw_deg`가 있는 노드, `origin/main:pc/fleet_core/fleet_core/data/fleet_map_v7.yaml:88-104`):

  | 노드 | 방향 | 종류 | 기록이 말하는 까닭 |
  |---|---|---|---|
  | E-1 · E-2 · E-3 | 90° | 충전 칸 입구(`through: true`) | 다음이 주차 마커 도킹이다(`:99-101`) |
  | Q2 | 0° | 대기 줄 입구 | 흐름 Q2 → Q1 → W(`:96`) |
  | Q1 | 69.3° | 대기 줄 앞자리 | W로 드는 원호 위(`:96`) |
  | O_IN | 110° | 출고 대기 | out_in 첫 구간 방향(`:87`) |
  | O_X | 180° | 급행 서쪽 끝 대기 | `:89` |
  | GAP_S | −7.4° | 나눈 goal 중간점(`via: true`) | `:94` |

  방향이 없는 노드(O_OUT, M_E, W_X 등)는 헤드리스 도구가 다리 방향을 쓴다(`plan_compare.py`의 `_yaw`). 실물 관제가 이 노드에 어떤 방향을 보내는지는 이 메모에서 확인하지 못했다(5절 질문 3).
- 제안 G1(첫 판): **Lattice로 계획할 때만, 계획에 넣는 goal 방향을 "출발점 → 도착점 방향"(다리 방향)으로 바꾸고, 받은 길의 마지막 자세에 원래 goal 방향을 다시 적는다.** 그러면 계획기는 도착 방향 때문에 S자를 그릴 까닭이 없고, RPP는 길 끝 자세의 방향으로 제자리에서 맞춘다. 코드가 든다: 행동 트리의 ComputePathToPose 앞뒤에 붙는 작은 노드나 planner 감싸개 중 하나. [추측] RPP가 끝에서 맞추는 방향은 받은 길 마지막 자세의 방향이다(지난 판 기록에는 없음, 코드로 확인할 것). 12-13 D3 · D4 Gazebo 판의 controller는 사용자 지시대로 A3g다(RotationShim → MPPI 사슬). A3g가 끝 방향을 맞추는지도 판에서 확인한다. **G1의 한계(12-13 Codex 검토):** G1은 방향을 푸는 것이 아니라 다른 도착 방향(다리 방향)을 강제한다. 그래서 S자가 없어져도 원래 도착 방향만이 원인이었다고 단정할 수 없다. 또 끝 자세의 방향만 다시 적으면, 그 방향까지의 제자리 회전은 전역 계획의 충돌 검사에 들어가지 않는다. 끝 회전 자리의 몸 다각형 여유를 따로 재야 한다(D2 표의 몸 최소 거리에 끝 회전을 넣는다).
- 제안 G2(갈래): G1에서 E-1 ~ E-3만 원래 방향으로 계획한다. 도킹 입구는 다음 동작이 마커 도킹이라, 곧게 들어오는 길이 도킹에 유리한지 본다. 다만 RPP가 어차피 끝에서 맞추므로 꼭 필요한 근거는 기록에 없다.
- 헤드리스 진단은 코드 없이 할 수 있다: 판 도구에서 goal 방향을 다리 방향으로 바꿔 ComputePathToPose를 부르면 G1의 길을 그대로 본다.

### 3.4 실제 몸으로 충돌 검사

| 항목 | 제안 | 까닭 |
|---|---|---|
| 전역 몸 | **14점 다각형**(`global_footprint:=poly`, 지난 브랜치 함수 그대로). 판에서 실제로 들어간 footprint와 `inflation_radius`를 읽어 남긴다(다각형으로 보는지는 costmap의 `getUseRadius()`와 중심 칸 값이 정한다, 1.3) | main 전역 몸은 0.056 정사각형 + padding 0.01 = 반변 0.066 m다(`origin/main:pode/pode_nav_config/params/nav2_params.yaml:359,361`). 실제 몸 뒤쪽은 x −0.076이라([계산] 뒤 모서리 (−0.076, ±0.037)) 이 정사각형이 뒤 1 cm를 덮지 못하고, 앞(실제 +0.040)은 2.6 cm 넘게 덮는다. Lattice는 몸을 돌려 가며 보므로 실제 모양이 맞다 |
| 전역 padding | **0.005**(첫 판), 갈래 0과 0.01 | 0.186 m 급행 띠에서 몸 폭 0.112 + 2 × padding이 남는 여유: 0.005면 한쪽 3.2 cm, 0.01이면 2.7 cm([계산], 몸 폭 방향만 본 어림). padding은 다각형을 모든 방향으로 같은 거리만큼 평행으로 넓히지 않고 꼭짓점을 x · y 부호 쪽으로 옮긴다(`results/2026-12-09/lattice_prep/diag_detour.py:53-56`의 근사와 같은 뜻으로 봄, [추측]). 4차 0.01도 S자 접촉은 못 막았으니(2.1의 4), padding으로 모서리를 막기보다 S자 자체를 없애는 쪽이 먼저다 |
| inflation | `inflation_radius` 0.15 그대로 | Smac은 중심 칸 값이 외접원 비용 이상일 때만 다각형을 본다(1.3). 외접 반지름(padding 없이 0.0845, padding을 넣으면 꼭짓점 이동에 따라 조금 커짐)보다 inflation이 커야 그 비용이 0보다 크다. 0.15면 맞는다 |
| 충돌 판정 칸 | L1 1 cm | 2.5 cm 칸에서는 모서리가 한 칸 가까이 부풀거나 덜 칠해졌다(`docs/lattice_마무리_2026-12-10.md:120,127`) |

### 3.5 이번에 바꾸지 않는 것

- 컨트롤러와 local costmap. 계획기만 바꿔서 원인을 가른다. 지난 판은 RPP(1 ~ 4차)와 MPPI A3f였고, 12-13 D3 · D4 Gazebo 판은 사용자 지시대로 A3g로 고정한다.
- 청소 로봇은 Lattice 대상에서 빠진다(지난 브랜치가 거절, `pode_nav_params.py:150-152`).

## 4. 다음 단계 확인 목록

### 4.1 헤드리스 길 비교 표

갈래: NavFn(main 그대로), L1 × {G0 원래 방향, G1 다리 방향} × `smooth_path` {true, false}, 필요하면 L2와 padding 갈래. 갈래마다 planner_server를 새로 띄운다(1.4 운용 제약).

| 열 | 정의(판 전에 고정할 것) |
|---|---|
| S자 수 | Douglas-Peucker(1 cm)로 줄인 꼭짓점에서 15° 이상 꺾임 묶음을 세고, 0.30 m 안에서 왼쪽 · 오른쪽이 바뀌는 쌍을 하나로 센다. 꺾임 묶음은 기존 `geometry.bends()` 정의를 그대로 쓰고 부호만 더한다 |
| 몸 다각형 최소 거리 | 길 자세마다(제자리 회전은 조각 자세 간격으로) 14점 다각형을 놓고 1 cm 지도 점유 칸까지 최소 거리. 지금 `geometry.min_obstacle_distance()`는 길 점(로봇 가운데)만 보므로 다각형 판을 더해야 한다 |
| 길이 | 길 점 사이 거리 합(제자리 회전은 0) |
| 꺾임 각 합 | `geometry.bends()`의 각 합, 그리고 따로 제자리 회전 각 합 |
| 끝 방향 | 길 마지막 자세 방향과 goal 방향의 차(G1은 다시 적은 뒤) |
| 실패 · 계획 시간 | 실패 호출 수, p50 · p95(서버 `planning_time`) |

대표 다리(관제 지도 `nav:` 25개 전부 + 좁은 곳 장면):

- M_E→Q2(S자 접촉 다리), O_OUT→O_IN(U자 고리 다리), O_IN→M_E, Q2→E-3, E-3→Q2.
- E-3→Q2 옆면 카트 지도(카트 칠한 사본, `plan_check.py make`)와 3차 통로 카트(통로 0.1765 m).
- 좁은 틈 넷: 카트 틈 0.191 m, 급행 띠 0.186 m, W_F 옆 0.200 m, 남쪽 진열대 틈 0.25 m(GAP_S 다리). 앞 셋은 지금 지도 다리에 없으면 장면 지도를 만들어야 한다(어느 다리인지 5절 질문 6).

제안 관문(판 전에 사용자가 정함): 실패 0, S자 0, 몸 최소 거리 ≥ 0.015 m, 다리 길이 ≤ NavFn + 0.10 m, PC p95 ≤ 250 ms(지난 1차 관문, `results/2026-12-09/lattice_prep/criteria.md`).

### 4.2 S자 원인 진단(2.3 짐작 가르기)

1. 같은 M_E→Q2를 `smooth_path` true · false로 계획해 다듬기 전후 길을 견준다.
2. G0과 G1을 견준다. G1에서 S자가 없어지면 도착 방향 조건이 원인이다.
3. 두 후보 길(S자, "남쪽 직진 → Q2 제자리 회전")의 Smac 비용을 1.4 식으로 costmap 칸 값에서 직접 계산한다(코드 없이 `costmap_raw`로). 어느 쪽이 싸게 매겨졌는지 숫자로 본다.
4. 필요하면 `debug_visualizations: true`로 펼친 노드를 본다.

### 4.3 다시 쓸 수 있는 헤드리스 도구

| 도구 | 위치 | 쓸 곳 |
|---|---|---|
| `plan_compare.py` | `exp/a3g-smac2d-gz-2026-12-12:results/2026-12-11/narrow_gap_costmap/headless/plan_compare.py`(같은 파일이 `docs/home-2026-12-13-win1` 등 여러 브랜치에 있음) | 25 다리 × N회 ComputePathToPose, 길 점을 `paths.jsonl`로 남김. goal 방향 바꾸기(G1)만 더하면 된다 |
| `geometry.py` | 같은 폴더 | 꺾임 수 · 각 합, 장애물까지 거리(점 기준). 다각형 거리와 S자 부호를 더한다 |
| `summarize.py` | 같은 폴더 | 갈래 표 · 다리 표. 갈래 이름(`old`, `new`)을 Lattice 갈래로 바꾼다 |
| `bench_params.py` · `bench.launch.py` · `run.sh` | 같은 폴더 | 1 cm 지도 헤드리스 판(map_server + keepout + planner_server + global_costmap) |
| `bench_params.py`(Lattice 갈래판) | `feat/lattice-hall-2026-12-09:results/2026-12-09/lattice_prep/bench_params.py` | `with_planner` · `with_global_footprint`로 Lattice 갈래 파라미터를 냄. 1 cm 지도 기본은 위 판과 합쳐야 한다 |
| `bench.launch.py` · `run.sh` · `summarize.py` · `pick_candidate.py` | `feat/lattice-hall-2026-12-09:results/2026-12-09/lattice_prep/` | 지난 Lattice 헤드리스 판과 판 전 규칙으로 갈래 고르기 |
| `path_dump.py` | 같은 폴더 | 다리 하나의 길 점 내기(S자 그림용) |
| `diag_detour.py` | 같은 폴더 | `costmap_raw`로 후보 길의 Smac 충돌 규칙 근사 검사, 벌점을 하나씩 바꿔 다시 계획. 4.2의 3번에 비용 계산을 더해 쓴다 |
| `diag_ab.py` | 같은 폴더 | 한 판 안에서 두 값을 다리마다 번갈아 재기(같은 부하 비교) |
| `plan_check.py` | `feat/lattice-hall-2026-12-09:results/2026-12-10/lattice_gz4/plan_check.py` | 카트를 칠한 지도 사본으로 E-3→Q2 첫 계획 확인 |
| `ref_costmap.py` | `feat/lattice-hall-2026-12-09:results/2026-12-10/lattice_gz4/ref_costmap.py` | Gazebo 판 뒤 local costmap 치사 칸과 몸 거리(Gazebo 단계용) |
| `plan_time.py` | `feat/lattice-hall-2026-12-09:tools/real_pode/plan_time.py` | Pi 4 계획 시간 측정(`exp/lattice-pi4-real-2026-12-10:results/2026-12-10/lattice_pi4/README.md`가 쓴 방법) |
| 조각 생성 | navigation2 `jazzy` `nav2_smac_planner/lattice_primitives/generate_motion_primitives.py` | 1 cm 조각 만들기(numpy, matplotlib, Rtree, 저장소 밖 venv, `docs/lattice_prep_2026-12-09.md:24`) |

### 4.4 헤드리스 뒤

- Pi 4 계획 시간과 켜는 시간: 1 cm 조각은 탐색 칸이 2.5 cm의 6배 남짓이다([계산] (2.5/1)² = 6.25). 지난 r005 @ 2.5 cm p95 45.0 ms(`docs/lattice_마무리_2026-12-10.md:49`)에서 얼마나 느는지 잰다.
- Gazebo: 지난 판 장면(me_q2, oo_oi, oi_me, e3q2_cart_side, 통로 카트)과 관문(성공, 접촉 0(0.005 m), 10 s 멈춤 0, `results/2026-12-09/lattice_gz/criteria_gz.md:44-45`). Gazebo 바퀴 모형 폭이 실물과 달랐던 점(사용자 메모: 옛 Gazebo 바퀴 폭 15.3 cm, 실물 11.2 cm, 12-13 원판 바퀴로 고침)이 고쳐진 판에서 돈다. 12-12 Smac 2D가 "후보 아님"이었던 판(`exp/a3g-smac2d-gz-2026-12-12:results/2026-12-12/a3g_smac2d/README.md:3`)도 그 모형이었는지는 이 메모에서 확인하지 않았다. [추측] 바퀴 폭 탓이 컸다면 Smac 2D도 다시 볼 값이 있다.

## 5. 사용자에게 물을 것

1. **칸 크기:** Lattice를 main 지도 그대로 1 cm(L1)로 볼지, 2.5 cm 지도(L2)로 바꿔 볼지, 둘 다 볼지.
2. **도착 방향:** Lattice 계획에서 goal 방향을 다리 방향으로 바꾸고 끝 방향은 RPP 제자리 맞추기에 맡겨도 되는지(G1). 도킹 입구 E-1 ~ E-3만은 원래 방향으로 계획할지(G2). G1은 작은 코드(행동 트리 노드나 감싸개)가 든다. Nav2를 소스로 새 판(`goal_heading_mode`)을 빌드하는 길은 Pi 4 빌드 부담이 커서 이 메모는 권하지 않는다.
3. **방향 없는 노드:** 실물 관제가 O_OUT · M_E 같은 방향 없는 노드에 보내는 goal 방향이 무엇인지(헤드리스 도구는 다리 방향을 쓴다).
4. **padding:** 첫 판 0.005로 할지(갈래 0 · 0.01).
5. **관문 값:** 헤드리스 몸 최소 거리 0.015 m, 길이 NavFn + 0.10 m, S자 0을 판 전 관문으로 둘지.
6. **좁은 틈 장면:** 카트 틈 0.191, 급행 띠 0.186, W_F 옆 0.200이 어느 다리 · 장면인지. 지금 `nav:` 25 다리에 없으면 장면 지도를 새로 만들어야 한다.
7. **범위:** 12-10에 닫은 Lattice를 다시 여는 범위가 운반 로봇 헤드리스까지인지, Gazebo · 실물까지인지. Smac 2D를 바퀴 모형을 고친 Gazebo에서 다시 볼지도 함께.

## 6. 이 메모에서 찾지 못한 것

- Q2 제자리 회전 길과 S자 길에 Smac이 실제로 매긴 비용(재지 않음, 4.2의 3번).
- 다듬기 전 Lattice 길(지난 판이 남기지 않음).
- 실물 관제가 방향 없는 노드에 보내는 goal 방향.
- 설치된 Jazzy 바이너리의 정확한 판(GitHub `jazzy` 브랜치 끝을 읽었음).
- 지난 기록에서 "포트폴리오 3.12"라는 이름은 찾지 못했다. 같은 내용은 마무리 문서의 "요약 (포트폴리오용)" 절(`docs/lattice_마무리_2026-12-10.md:3-9`)과 `origin/main:docs/STATUS.md:44`에 있다.
