# Lattice 다시 보기 헤드리스 길 비교 (2026-12-13, D2)

사용자 지시(12-13 18:30, D2): "v7 지도의 대표 goal 쌍(운반 경로, 카트 장면)마다 NavFn 길과 새 라티스 길을 그려
S자 수 · 몸 다각형 최소 틈 · 길이 · 회전 각 합을 표로 만든다." 결과로 뒤 Gazebo 판이 쓸 Lattice 설정을 고른다.
설계 근거는 `docs/lattice_redesign_2026-12-13.md`(1.4, 3, 4절). Gazebo는 쓰지 않는다(map_server + keepout + planner_server만).
제품 코드는 바꾸지 않는 개발 기록이다.

## 1. 판 전에 정한 것 (이 절은 판 전에 커밋했고, 결과를 본 뒤 고치지 않는다)

### 1.1 갈래

갈래마다 planner_server를 새로 띄운다(Lattice 움직임 표가 static이라 섞인다, 메모 1.4). 지도가 다른 장면(카트 둘)도 갈래마다 새로 띄운다.

| 갈래 | 계획기 | 전역 costmap 몸 | goal 방향 |
|---|---|---|---|
| NavFn | 설치된 `nav2_params.yaml` 그대로(NavFn, tolerance 0.05, use_astar false, allow_unknown true) | 파일 그대로: 정사각형 0.056 + padding 0.01 | 원래 방향 |
| L1 | `nav2_smac_planner::SmacPlannerLattice`, 조각 `primitives/diff_r005_res001.json`(아래), `rotation_penalty` 0.5, `analytic_expansion_max_length` 0.0, `allow_reverse_expansion` false, `tolerance` 0.05, `allow_unknown` true, `smooth_path` true. 나머지는 Nav2 기본(주지 않음) | `nav2_params.yaml` local_costmap의 14점 다각형, `footprint_padding` 0.005 | G2 |
| L1s | L1 + `smooth_path` false | L1과 같음 | G2 |
| L1r | L1 + `rotation_penalty` 0.25 | L1과 같음 | G2 |
| L1g0 | L1과 같음 | L1과 같음 | 원래 방향(G0) |

- 공통: 전역 지도 `tools/real_pode/maps/arena_v7_a1.yaml`(1 cm, 정적 지도 해상도가 costmap 0.025를 이긴다), keepout은 `keepout.yaml` + `arena_v7_keepout.yaml`, 라이다가 없으므로 global_costmap에서 obstacle_layer만 뺀다(static + keepout + inflation). 그 밖의 global_costmap 값은 파일 그대로.
- 조각 생성: navigation2 `jazzy` 브랜치 `nav2_smac_planner/lattice_primitives/generate_motion_primitives.py`, 설정 `primitives/diff_r005_res001_config.json`(motion_model diff, turning_radius 0.05, grid_resolution 0.01, num_of_headings 16, stopping_threshold 5). 생성 도구가 넣는 제자리 회전 조각(방향마다 왼쪽 · 오른쪽 한 칸)의 수와 이동 조각 길이 범위를 결과에 적는다.
- 원래 방향: `legs()`(아래 1.2) 규칙의 goal 방향 = 노드 `yaw_deg`, 없으면 출발→도착 방향.
- G2: goal이 E-1 · E-2 · E-3이면 원래 방향, 그 밖의 goal은 출발→도착 방향을 계획기에 보낸다(Jazzy Lattice는 goal 방향 칸에 맞춰 도착하므로, 판 도구가 보내는 방향을 바꾼다). 끝 방향 오차는 원래 방향과 견준다.

### 1.2 goal 쌍과 호출 수

- 관제 지도 `pc/fleet_core/fleet_core/data/fleet_map_v7.yaml`의 `nav:` 다리 전부(25개). 쌍 만들기와 출발 방향 규칙은 `results/2026-12-11/narrow_gap_costmap/headless/plan_compare.py`의 `legs()` 그대로다(사슬은 양방향, `leave_dock`은 한 방향, 출발 방향 = 노드 `yaw_deg`, 없으면 다리 방향). 지금 지도는 도크 노드(W 등)를 `dock_markers`로 만들므로 노드 좌표는 fleet_core의 `read_dock_markers`로 더한다.
- 카트 장면 둘: E-3 → Q2를 카트를 칠한 지도 사본에서 계획한다.
  - `cart_side`: `results/2026-12-12/a3g_smac2d/scenes/e3q2_cart_side.yaml`의 `side_cart`(가운데 (0.859, 0.314), 0.12 × 0.10 → x 0.799 ~ 0.919, y 0.264 ~ 0.364).
  - `cart_aisle`: `e3q2_cart_aisle.yaml`의 `demo_cart`(가운데 (0.86, 0.1375), 0.12 × 0.10 → x 0.80 ~ 0.92, y 0.0875 ~ 0.1875).
  - 칠하기: 1 cm 지도에서 카트 사각형과 겹치는 칸을 막힘(0)으로(`feat/lattice-hall-2026-12-09:results/2026-12-10/lattice_gz4/plan_check.py`의 `cart_cells` 규칙). 이 두 장면의 몸 틈은 칠한 지도로 잰다.
- 다리(27개) × 갈래(5개)마다 3번 부른다. 계획 시간은 planner_server가 돌려준 `planning_time`이다.

### 1.3 열 정의 (다리마다, 성공한 호출 값의 중앙값)

길 = 계획기가 준 자세 목록 (x, y, yaw).

- **실패**: 실패한 호출 수(error_code ≠ 0이거나 자세 2개 미만, 시간 초과 포함).
- **S자 수**: 길 (x, y)를 Douglas–Peucker(허용 1 cm)로 줄이고, `geometry.bends()`와 똑같이 꺾임 묶음을 만든다(5° 미만 꼭짓점은 건너뜀, 같은 쪽으로 0.10 m 안에 이어진 꼭짓점은 한 묶음, 묶음 합 15° 이상만 센다). 센 묶음마다 부호(왼쪽 +)를 붙이고, 길 순서로 이웃한 두 센 묶음의 부호가 다르고 둘 사이 길 거리(앞 묶음 마지막 꼭짓점 → 뒤 묶음 첫 꼭짓점)가 0.30 m 이하이면 S자 하나로 센다(부호가 바뀌는 자리마다 하나, 왼-오-왼이 다 가까우면 2).
- **몸 최소 틈**: 14점 다각형(padding 없음, `nav2_params.yaml` local_costmap 값)을 길을 따라 놓고, 1 cm 지도(카트 장면은 칠한 사본)의 막힌 칸(`occupied_thresh` 0.65 초과, 칸은 1 cm 정사각형)까지 최소 거리. 칸이 다각형 안에 들면 0. 다각형을 놓는 자세(따라가는 로봇 모형, 갈래 모두 같은 규칙):
  - 방향은 Douglas–Peucker(1 cm)로 줄인 길의 구간 방향이다. 원래 길의 각 점에 그 점이 속한 줄인 구간 방향으로 놓는다(NavFn은 중간 자세 방향을 주지 않으므로 계획기 yaw는 쓰지 않는다).
  - 줄인 길의 꼭짓점마다 들어오는 방향 → 나가는 방향으로 짧은 쪽으로 5° 이하 간격으로 돌려 놓는다(제자리 회전 단계).
  - 출발점에서 출발 방향 → 첫 구간 방향, 도착점에서 마지막 구간 방향 → 원래 goal 방향으로도 같은 식으로 돌려 놓는다(RotationShim · RPP 끝 맞추기).
  - 다각형 중심 0.39 m 안의 칸만 본다. 그 안에 막힌 칸이 없으면 그 자세의 틈은 0.30 m로 적는다(상한).
  - 참고 열(판정에 쓰지 않음): 양 끝 0.10 m(길 거리) 안의 점과 출발 · 도착 회전을 뺀 틈 `gap_mid`, 그리고 기존 `geometry.min_obstacle_distance`(가운데 점 기준) 값.
- **길이**: 자세 사이 (x, y) 거리 합(제자리 회전은 0).
- **꺾임 각 합**: `geometry.bends()`의 각 합(줄인 길의 모든 꼭짓점 |방향 변화| 합, 도).
- **제자리 회전 합**: 이웃한 두 자세의 (x, y) 거리가 1 mm 미만인 쌍의 |yaw 차|(계획기 yaw) 합, 도. NavFn은 같은 자리 자세가 없으면 0.
- **끝 방향 오차**: 길 마지막 자세의 계획기 yaw와 원래 goal 방향의 차, 도(0 ~ 180).
- **계획 시간**: 갈래 전체 성공 호출의 `planning_time` p50 · p95(선형 보간 백분위), 다리 표에는 다리별 p50.
- **NavFn 대비 길이 차**: 같은 다리의 (갈래 길이 중앙값 − NavFn 길이 중앙값).

갈래 합계 표: 실패 호출 수, S자 합(다리 값 합), 몸 틈 최솟값과 몸 틈 < 0.015 m 다리 수, 길이 합, NavFn 대비 길이 차 합(두 갈래 모두 성공한 다리만)과 > 0.10 m 다리 수, 꺾임 각 합, 제자리 회전 합, 끝 방향 오차 최대, 계획 시간 p50 · p95, planner_server 켜는 데 걸린 시간과 메모리(RSS, 기록만).

### 1.4 Gazebo에 쓸 갈래 고르기 규칙

1. Lattice 갈래(L1, L1s, L1r, L1g0) 가운데 실패 호출 0인 갈래만 후보. 하나도 없으면 실패 호출이 가장 적은 갈래들을 후보로 두고 그 사실을 적는다.
2. 후보 가운데 S자 합이 가장 적은 갈래.
3. 같으면 몸 틈 < 0.015 m 다리 수가 적은 갈래.
4. 같으면 NavFn 대비 길이 차 합이 작은 갈래. 그래도 같으면 표 순서(L1, L1s, L1r, L1g0)에서 앞의 것.

고른 갈래가 메모 4.1의 제안 관문을 채우는지 적는다(못 채워도 기록만 하고 멈추지 않는다): 실패 0, S자 합 0, 모든 다리 몸 틈 ≥ 0.015 m, 모든 다리 길이 ≤ NavFn + 0.10 m, PC p95 ≤ 250 ms.

고른 갈래의 planner_server `GridBased` 블록과 global_costmap `footprint` · `footprint_padding`을 `chosen_lattice.yaml`에 적는다.

### 1.5 환경

집 PC WSL Ubuntu, ROS 2 Jazzy 바이너리(nav2 1.3.13), 설치본 `~/gg_build/smacreal/install`(이 worktree와 같은 `nav2_params.yaml`), `ROS_DOMAIN_ID=95`, LOCALHOST. 판 전체를 `HEAVY_SLOT_ONLY=2 heavy_slot.sh`(무거운 칸 2) 안에서 돈다.

## 2. 결과

**멈춘 자리(paused at, 12-13 19:1x 사용자 지시 "무거운 일 멈춤")**: 본 판 한 번(5 갈래 × 3 장면 × 다리마다 3번)은 19:08:07 ~ 19:12:47에 끝까지 돌았고(15판 모두 rc 0), 결과를 이 절에 적었다. 그 뒤 새 판 · 빌드는 하지 않았다. 원인 진단(아래 2.4)과 Codex 검토는 하지 않았다.

### 2.1 판과 조각

- 명령(WSL): `source /mnt/c/Users/pjw/ros2camp/wt/w6_env.sh; source ~/gg_build/smacreal/install/local_setup.bash; export ROS_DOMAIN_ID=95; cd <이 폴더>; HEAVY_SLOT_ONLY=2 bash ~/ros2camp/heavy_slot.sh bash run.sh 3`. 콘솔 줄은 `runs/bench_console.log`, 원자료는 `runs/<갈래>.<장면>.*`, 다리 표는 `per_leg.csv`, 요약은 `runs/summary.md`(`python3 summarize.py runs`로 다시 만든다).
- 끝 코드 1 = 15판 모두 돌았고 고른 갈래가 관문을 못 채움(기록만).
- 조각(`primitives/diff_r005_res001.json`, navigation2 `jazzy` 362ed55e 생성 도구): 104개 = 제자리 회전 32(방향마다 왼쪽 · 오른쪽 한 칸, 방향 번호 차 1 또는 15, 조각마다 자세 3 ~ 4개) + 이동 72(길이 0.020 ~ 0.0726 m). 방향 16개는 0°, 26.57°, 45°, 63.43°, 90° ... 로 고르지 않다.
- 켜는 시간은 Lattice 5.4 ~ 8.9 s, RSS 77 ~ 78 MB(`lookup_table_size` 기본 20.0에서도 작았다).
- 스모크 뒤 더한 것(판 전 정의 아님, 고르기에 쓰지 않음): 길 끝과 goal 위치 차 열. Lattice 길은 `tolerance` 0.05 안에서 goal 0 ~ 3.6 cm 앞에서 끝난다.

### 2.2 갈래 합계 (`runs/summary.md`에서 옮김)

| 갈래 | 실패 호출 | S자 합 (S 다리) | 몸 틈 최소 m | 틈 < 0.015 다리 | 길이 합 m | NavFn 대비 길이 차 합 m (> 0.10 다리) | 꺾임 각 합 ° | 제자리 회전 합 ° | 끝 방향 오차 최대 ° | p50 / p95 ms |
|---|---|---|---|---|---|---|---|---|---|---|
| NavFn | 0 | 10 (7) | 0.0055 | 1 | 15.559 | 0 (0) | 1845 | 0 | 0.0 | 0.3 / 1.1 |
| L1 | 2 | 11 (10) | 0.0207 | 0 | 14.920 | −0.380 (0) | 1467 | 2679 | 172.6 | 3.6 / 19.0 |
| L1s | 2 | 13 (11) | 0.0207 | 0 | 14.955 | −0.345 (0) | 1616 | 2983 | 172.6 | 3.7 / 18.6 |
| L1r | 2 | 12 (11) | 0.0207 | 0 | 14.901 | −0.399 (0) | 1460 | 3199 | 172.6 | 4.4 / 19.9 |
| L1g0 | 2 | 11 (10) | 0.0207 | 0 | 14.974 | −0.326 (0) | 1569 | 2585 | 116.6 | 4.0 / 19.3 |

- 실패 2는 네 Lattice 갈래 모두 **W→M_E**다: 두 호출 모두 error_code 205(START_OCCUPIED)라 셋째 호출은 하지 않았다(`stop_leg`). [추측] 도크 끝 자리 W (1.887, 0.495)에서 14점 다각형 + padding 0.005가 동쪽 벽 칸에 걸린 것으로 보인다. 로그가 보여 주는 것은 START_OCCUPIED뿐이고, Lattice가 시작 충돌 검사에 쓴 costmap과 자세는 확인하지 않았다. NavFn은 같은 다리를 계획했다. NavFn 전체 최소 몸 틈 0.0055 m는 이 다리에서 나왔지만, W 좌표 그대로가 아니라 NavFn 길의 첫 점 (1.890, 0.500)과 그 앞뒤 회전 모형에서 잰 값이다. Lattice 길이 · S자 합 등은 W→M_E를 뺀 26다리 합이다.
- 끝 방향 오차 172.6°는 G2 갈래(L1 · L1s · L1r)의 Q2→GAP_S다(보낸 방향은 다리 방향 172.6°, 원래 GAP_S −7.4°). G2에서는 계획기에 다리 방향을 보내므로 길 끝 방향이 원래 방향과 다른 것은 설계에서 예상한 것이다. 원래 방향은 설계 메모대로 길 마지막 자세에 다시 쓰는 코드(goal relax 플러그인)와 컨트롤러의 끝 회전이 맞출 몫인데, 이 판은 계획기만 돌렸으므로 그 동작은 확인하지 않았다. 이 열의 값은 모두 **계획 길 마지막 자세의 방향 오차**이고, 로봇이 그 방향으로 멈춘다는 측정이 아니다. 또 **원래 방향(90°)을 보낸 E-n goal에서도 길 끝 방향이 116.6° 어긋난 다리가 있다**: O_OUT→E-3, O_IN→E-2(네 갈래 모두, L1r은 O_OUT→E-2도). 이 다리들의 길은 goal 3.4 ~ 3.6 cm 앞에서 끝난다(끝 위치 차 열). [추측] `tolerance` 0.05 안의 다른 자세 칸으로 끝맺은 것이다. 확인하지 않았다.

### 2.3 고른 갈래와 관문

- 1.4 규칙: 실패 0인 Lattice 갈래가 없어(모두 W→M_E 2) 실패가 가장 적은 네 갈래 모두 후보 → S자 합 L1 = L1g0 = 11 → 틈 < 0.015 다리 둘 다 0 → NavFn 대비 길이 차 합 L1 −0.380 < L1g0 −0.326 → **L1**. `chosen_lattice.yaml`에 적었다.
- 관문(메모 4.1): 실패 0 **아니오**(2, W→M_E), S자 합 0 **아니오**(11), 모든 다리 몸 틈 ≥ 0.015 **판정 못 함**(길 있는 26다리는 모두 채움, 최소 0.0207, E-3→Q2 @cart_aisle. W→M_E는 길이 없어 재지 못함), 모든 다리 길이 ≤ NavFn + 0.10 **판정 못 함**(길 있는 26다리는 모두 채움, 가장 긴 차 +0.020. W→M_E는 재지 못함), p95 ≤ 250 ms 예(19.0). **관문 미달**. (처음 판에는 두 "모든 다리" 관문을 '예'로 적었으나, 길 없는 다리를 통과로 센 것이라 summarize.py를 고쳐 '판정 못 함'으로 바꿨다.)

### 2.4 읽은 것과 남은 것 (진단은 하지 않음)

- Lattice는 S자를 없애지 못했다. NavFn에 있던 S자(E-n 사이, M_E→Q2 2, Q2→M_E 3)는 대부분 없어졌지만, NavFn에는 없던 S자가 L1에 생긴 다리가 일곱 있다: E-1→O_OUT, O_OUT→E-2, E-2→O_OUT, O_IN→E-1, O_IN→E-2, O_IN→M_E, Q2→GAP_S(각 1). 두 쪽 모두 S자가 있는 다리는 M_E→Q2(NavFn 2 · L1 1), E-3→Q2 @cart_side(1 · 1), E-3→Q2 @cart_aisle(1 · 2)이다. G0(L1g0)와 G2(L1)의 S자 합은 같지만(11), 다리별로는 O_OUT→O_IN이 L1 0 · L1g0 1, Q2→GAP_S가 L1 1 · L1g0 0으로 서로 상쇄되고, 원래 방향과 다리 방향이 같은 다리도 합에 들어 있다. 그래서 이 표만으로는 도착 방향이 S자에 주는 영향을 가를 수 없다. `smooth_path` false(L1s)는 S자가 2 늘었다.
- [추측] 스모크 길(L1, E-3→Q2 @cart_side) 끝은 제자리 회전 뒤 짧은 호 S로 −26.57° 칸에 들어가며 goal 2.2 cm 앞에서 끝났다. 고르지 않은 16방향 칸과 `tolerance` 끝맺음이 끝 부분 S자를 만드는지는 재지 않았다. 다리별 S자 자리를 보는 것이 다음 진단이다.
- 제자리 회전 합은 Lattice가 2585 ~ 3199°(NavFn 0, NavFn은 회전을 길에 넣지 않으므로 같은 잣대가 아니다). 꺾임 각 합은 Lattice가 작다(1460 ~ 1616° vs 1845°).
- 그림(이 판 뒤 더함): `plot_paths.py`가 다리마다 NavFn과 L1의 첫 성공 길을 지도 위에 겹쳐 그린다(`runs/paths_map.png`, `runs/paths_cart_side.png`, `runs/paths_cart_aisle.png`). 그림에서 L1 길이 E-n goal 2 ~ 4 cm 앞(남쪽)에서 끝나는 다리가 많이 보인다(`tolerance` 0.05 안 끝맺음, 위 끝 위치 차 열과 같은 내용).
- 몸 틈 계산(body.py)은 처음에 칸 표본점 9개와 다각형 꼭짓점만으로 겹침을 보아, 다각형 변만 칸을 지나가는 겹침을 놓칠 수 있었다. 변과 칸이 만나는지 보는 검사를 더하고(시험 `test_a_thin_wedge_through_a_cell_counts_as_overlap`) 표를 다시 만들었는데, 몸 틈 값은 하나도 바뀌지 않았다.
- 남은 일: (1) W→M_E START_OCCUPIED를 어떻게 다룰지(도크 출발은 Lattice에서 빼거나 출발 자세를 앞 자리로, 사용자 결정), (2) Lattice S자 다리 진단(S자 자리 · 끝 부분 · 방향 칸), (3) Codex 검토, (4) 관문 미달이므로 Gazebo로 넘길지는 사용자 결정.
