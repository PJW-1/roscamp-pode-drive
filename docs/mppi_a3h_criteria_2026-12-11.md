# MPPI A3h 시뮬 기준: 장애물 옆 감속 줄이기 (2026-12-11, 판을 돌리기 전)

이 문서는 판 전에 고정한다. 판 결과를 본 뒤에는 고치지 않는다. 실행 방법이 바뀌면 끝의 "덧붙임" 절에만 적는다.

- 브랜치 `exp/mppi-a3h-2026-12-11`(바탕 `exp/mppi-v2-2026-12-09` `ac39d51b`). main · 배포 · 실물은 건드리지 않았다.
- 판(Gazebo)은 12-11에 돌리지 않았다. 도는 조건은 5절이다.

## 0. 왜

A3g(블록 `FollowPathMPPI_G_settle_A3_e_f_g`, RotationShim 걸림 문턱 0.5)는 12-10 pode2 실물에서 시연 기준 다섯을 채웠다. 사용자가 본 문제는 "장애물 옆을 지날 때 감속"이다. 12-10 첫 확인은 가까운 것이 10 ~ 15 cm일 때 A3g 0.086 m/s, RPP 0.108 m/s(20 % 느림)였다. A3h는 이 감속을 줄이는 후보 둘이다.

## 1. 후보 (기본 끔, 지금 기본 controller는 바꾸지 않음)

| 후보 | id(`tools/nav_bench/mppi_tune.py`) | controller | 바꾸는 것 | 덮어쓰기 파일 |
|---|---|---|---|---|
| A3g(기준) | `G+settle+A3+e+f+g` | `FollowPathMPPI_G_settle_A3_e_f_g` | 없음. 실물 블록(`exp/mppi-a3-real-2026-12-10` `pode/pode_nav_config/params/mppi_a3.yaml`)과 키 · 값이 모두 같다(12-11 비교, 다른 키 0개) | `sim/fleet_gz_sim/nav_overrides/mppi_a3h.yaml` |
| A3h1 | `G+settle+A3+e+f+g+h1` | `..._g_h1` | MPPI `CostCritic.cost_weight` 1.0 → 0.5 | 같은 파일 |
| A3h2 | `G+settle+A3+e+f+g+h2` | `..._g_h2` | controller는 A3g와 같고, local costmap `inflation_layer.cost_scaling_factor` 3.0 → 15.0(3절) | `sim/fleet_gz_sim/nav_overrides/mppi_a3h2.yaml`(이 후보만) |

- 시험(`tools/test/test_mppi_tune.py`): A3g는 A3f와 `angular_dist_threshold`만, A3h1은 A3g와 `CostCritic.cost_weight`만 다르다. A3h2의 controller 블록은 A3g와 같고, 파일이 덮는 costmap 키는 local 기울기 하나다. costmap 후보는 다른 후보와 한 파일에 넣지 못한다(costmap은 로봇마다 하나라 그 판의 모든 controller가 본다). 두 덮어쓰기 파일은 도구 출력과 같다.
- 실물 키트에는 아직 넣지 않았다. 판에서 고른 후보만 실물 블록으로 옮긴다(6절).

## 2. 원인 확인 (12-11, bag 없이 push된 움직임 CSV만)

### 2.1 확인한 것 (숫자)

도구 `results/2026-12-11/mppi_a3h/scripts/clearance_speed.py`, 자료 `exp/mppi-a3-real-2026-12-10`의 `motion/1210_navfn_a3g_abba` · `motion/1210_navfn_a3g_full`(cmd_vel · odom · 라이다 구역 최솟값)과 `summary/a3g_abba_*.csv` · `a3g_full_mppi_navfn.csv`(구간 창). ABBA 3바퀴째(구간 9 ~ 12, 장애물을 하나 더 둔 바퀴)는 그 판의 판정처럼 뺐다. 거리는 라이다 원점에서 잰 최솟값(전 방향), 속도는 명령 vx(> 0.01만). 표 전체는 `results/2026-12-11/mppi_a3h/real_1210_speed/`.

(가) 12-10 표 다시 내기(구간 창 안만): 10 ~ 15 cm에서 A3g 0.086 (630), RPP 0.109 (244). 12-10 값(0.086 · 0.108)과 같다.

(나) 같은 구간 종류끼리(구간 창 안, 10 ~ 15 cm):

| 구간 | A3g | RPP |
|---|---|---|
| trip(O_OUT ↔ E-3) | 0.072 (264) | 0.089 (36) |
| cart(E-3 → Q2) | 0.093 (316) | 0.117 (86) |
| return(Q2 → E-3) | 0.120 (50, 한 바퀴 판만) | 0.109 (122) |

12-10 합친 표의 RPP 줄에는 RPP만 돈 return 구간이 섞여 있다(ABBA의 return은 모두 RPP).

(다) goal 앞 감속을 뺀 값(구간 끝 자리에서 0.3 m 안 표본 뺌, 10 ~ 15 cm): trip A3g 0.064 (199) · RPP 0.117 (21), cart A3g 0.091 (284) · RPP 0.117 (86). 합치면 A3g 0.081 (503) · RPP 0.118 (170). odom vx로 재도 같은 방향이다(합쳐서 0.079 · 0.110). RPP는 goal 앞을 빼면 거리와 상관없이 0.117 ~ 0.120이다.

(라) A3g trip 10 ~ 15 cm 표본(goal 앞 뺌)의 명령 |w| 평균은 0.16 rad/s이고 0.3 넘는 표본은 16 %, 0.08 m/s 아래 표본은 78 %다. 같은 거리 RPP trip은 |w| 0.35, 0.08 아래 0 %다. A3g는 그 거리에서 크게 돌지 않으면서 느리다.

### 2.2 추측 (확인하지 않음)

- 사용자 추측: local 팽창(반경 0.15 m, 기울기 3.0)이 장애물 둘레를 거의 평평하게 비싸게 칠하고(3절 표: 19 cm 틈 가운데 218 · 210, 반경 끝 181), CostCritic이 예측 점마다 그 비용을 더해 비싼 칸에 덜 들어가는 느린 궤적이 이긴다. 2.1 (라)는 "돌아서 느린 것이 아니다"까지만 말하고, 비용이 원인인지는 말하지 않는다.
- 다른 후보(가르지 않음): PathAlign · PathFollow 점수와의 균형, DelayCompShim 도착 · 정착 단계(goal 0.3 m 밖도 영향이 있는지 모름), 라이다 최솟값이 벽 · 진열대를 포함한 전 방향 값이라 "장애물 옆"만 고른 것이 아님, 10 ~ 15 cm 표본이 특정 자리(E-3 주변)에 몰렸을 가능성.
- 한계: RPP 표본 수가 작다(trip 21). 배터리가 낮은 판이다(40.9 → 14.7 %). costmap 비용 재계산은 bag이 있는 학원 PC에서 월요일(12-14)로 미룬다.

### 2.3 시뮬에서 거리별 속도 · CostCritic 비용을 남기는 방법 (준비만)

- 토픽: 판 bag(`BENCH_BAG_REGEX`, `run_a3h.sh`)에 `local_costmap/costmap` · `global_costmap/costmap` · `scan_filtered`를 더했다(기존 cmd_vel · odom · sim/truth · plan · compute_ms 등은 그대로).
- 거리별 속도: 구간 기록(`legs/*.json`의 `cmd` · `scan_min` · `truth`)으로 `a3h_judge.py`의 `speed_samples`가 실물과 같은 정의(라이다 최솟값 구간, 명령 vx > 0.01, goal 0.3 m 안 뺌)로 낸다.
- CostCritic 비용: `scripts/costcritic_along.py`가 명령마다 "그 뒤 실제로 간 길"(odom, 2.8 s, 0.1 s마다)에 CostCritic 식(253 이상 300, goal 0.3 m 안 더하지 않음, 254 충돌, × cost_weight / 점 수)을 local costmap(OccupancyGrid를 비용으로 되돌림, ±3)으로 대어 CSV로 낸다. MPPI가 고른 궤적의 점수가 아니라 근사다. 고른 궤적은 `visualize: true`가 필요해 부하 때문에 쓰지 않는다. 순수 함수만 시험했고 실제 bag에는 아직 돌려 보지 않았다.
- 바꾼 코드: `tools/nav_bench/bench_node.py`(아래 4.1절 cart_seen), `tools/nav_bench/tune_cell.sh`(`TUNE_LAUNCH_EXTRA`), `results/2026-12-09/mppi_v2/scripts/v2_chain.sh`(`LOCK_B` · `PRECHECK`를 환경 변수로, 기본값은 그대로).

## 3. A3h2 값: local 팽창 기울기 15.0

계산 `results/2026-12-11/mppi_a3h/scripts/gap_cost_table.py`(Nav2 Jazzy `InflationLayer::computeCost` 식: 거리 ≤ inscribed → 253, 그 밖 252 · exp(−k (d − inscribed)), 칸 거리 × 칸 크기). local 다각형 발자국의 inscribed는 0.040 m(앞 변), 회전 반지름은 0.0845 m, 반경 0.15 m, 칸 0.0125 m. 19 cm 틈 가운데 칸은 가까운 장애물 칸에서 7칸 또는 8칸이다(라이다 점이 든 칸의 중심이 면에서 ±칸/2).

| 기울기 k | 틈 가운데 칸 비용(7칸 · 8칸) | 그 칸 OccupancyGrid 값 | 몸 반폭 0.056 m 거리 | 회전 반지름 0.0845 m(CostCritic 발자국 검사 시작 비용) | 0.15 m(반경 끝) | inscribed 안 칸 |
|---|---|---|---|---|---|---|
| 3 (지금) | 218 · 210 | 84 · 81 | 240 | 220 | 181 | 253 (→ 99) |
| 5 | 198 · 186 | 77 · 72 | 232 | 201 | 145 | 253 (→ 99) |
| 10 | 156 · 138 | 60 · 53 | 214 | 161 | 83 | 253 (→ 99) |
| **15 (A3h2)** | **123 · 102** | 48 · 40 | 198 | 129 | 48 | 253 (→ 99) |
| 20 | 97 · 75 | 38 · 29 | 182 | 103 | 27 | 253 (→ 99) |

- 15를 고른 까닭: 틈 가운데 비용이 지금의 약 절반(218 · 210 → 123 · 102)이고, 몸 반폭 거리(198)는 아직 높게 남는다. 전역 costmap이 이미 15.0이라 계획기와 controller가 같은 모양의 팽창을 본다. 20은 반폭 거리까지 낮아져 벽에 더 붙을 위험이 커 보여 고르지 않았다(판단, 판으로 확인하지 않음).
- 바뀌지 않는 것: 기울기는 inscribed 밖(1 ~ 252) 칸만 바꾼다. 253(inscribed 안) · 254(장애물) 칸의 자리는 같다.

### 3.1 local costmap 하나를 같이 쓰는 것들 (코드로 확인)

| 쓰는 곳 | 쓰는 문턱 | 기울기 15의 영향 | 근거 |
|---|---|---|---|
| pode_fsm BLOCKED | OccupancyGrid ≥ 99(= 비용 253 이상) | 없음. 팽창 칸은 최대 252 → 98 | `pode/pode_fsm/pode_fsm/costmap.py:8` `INSCRIBED = 99`, `:40` `obstacle_on`, `pode/pode_fsm/pode_fsm/node.py:97` 토픽 `local_costmap/costmap`, `:425`. 변환표는 Nav2 Jazzy `costmap_2d_publisher.cpp`(253 → 99, 254 → 100, 1 ~ 252 → 1 + 97 · (i − 1) / 251) |
| RPP 충돌 검사(FollowPath · Through · Reverse · Goal) | 발자국 비용 ≥ 254(LETHAL) | 없음 | Nav2 Jazzy `nav2_regulated_pure_pursuit_controller/src/collision_checker.cpp` `inCollision`: `return footprint_cost >= LETHAL_OBSTACLE`(다각형 발자국) |
| RPP 비용 감속(`use_cost_regulated_linear_velocity_scaling: true`) | 비용으로 거리를 되짚어 거리 < `cost_scaling_dist` 0.05면 속도 × 1.5 · 거리 / 0.05 | 없음. 되짚은 거리는 비용 ≤ 253이면 inscribed(0.040) 이상이라 배율이 늘 1.2 이상(속도를 줄이지 않음). RPP의 `inflation_cost_scaling_factor: 3.0`은 15와 어긋나지만 이 결론은 같다 | `/opt/ros/jazzy/include/nav2_regulated_pure_pursuit_controller/regulation_functions.hpp:61-82`, `pode/pode_nav_config/params/nav2_params.yaml:128-145`(FollowPath, Through · Reverse 같음), `pode/pode_avoidance/params/avoidance.yaml:19-34`(FollowPathGoal) |
| DelayCompShim 정착 · 도착 충돌 검사 | 발자국 비용 ≥ 254 | 없음 | `pode/pode_delay_comp/src/delay_comp_shim.cpp:597` · `:621` · `:747` |
| 관제 장애물 보고 | OccupancyGrid ≥ 100 | 없음 | `pode/pode_fsm/pode_fsm/obstacle_report.py:9` · `:55` |
| keeper(`pode_plan_keep`) | 전역 costmap ≥ 99 | 없음(전역은 바꾸지 않음) | `pode/pode_plan_keep/pode_plan_keep/node.py:42` · `:68` |
| 같은 판의 다른 MPPI 블록 | 비용 값 그대로 | **있음**: 같은 costmap을 보므로 A3g 비교값이 바뀐다 | 그래서 A3h2는 자기 파일 · 자기 Gazebo 판으로만 돈다(4.2절, `render`가 섞기를 막음) |

- 판단: A3h2의 기울기는 RPP 충돌 검사 · pode_fsm BLOCKED · 다른 RPP FollowPath 셋의 판단을 바꾸지 않는다. 바꾸는 것은 비용 값을 그대로 쓰는 MPPI CostCritic(같은 판의 모든 MPPI 블록)과 RViz 색이다.
- 그래도 실물에서 A3h2를 A3h 판에서만 켜는 방법(제안, 만들지 않음): `pode_nav_params.py`에 launch 인자 `local_inflation_k`(기본 빈 값 = 3.0 그대로)를 더해 local costmap `inflation_layer.cost_scaling_factor`만 덮고, `start.sh`의 `MPPI_A3=h2`일 때만 그 인자를 준다. 시뮬은 이미 덮어쓰기 파일(`nav_overrides`)이 그 역할을 한다.

## 4. 판과 판정 (돌리기 전 고정)

### 4.1 조건

- **좁은 틈 costmap**: local 칸 0.0125 m · 창 2 m, 전역 발자국 실제 폭 0.112 m 정사각형(`exp/mppi-a3-real-2026-12-10` fb28a2e2 · c9defb04), 전역 지도 1 cm(시뮬 `nav_map_variant:=a1`). local · 발자국은 개인 main에 들어간 값을 이 브랜치에 합쳐 빌드한 뒤 `check_setup.py`가 설치본에서 확인한다. 1 cm 지도 인자는 칸 기록(`cell.txt`의 `launch_extra nav_map_variant:=a1`)으로 확인하고, 없으면 그 칸은 판정 못 함이다.
- **카트가 costmap에 보인 뒤 goal**: 장면 파일 `cart_seen_wait_s: 10.0`. 카트를 놓은 뒤 받은 전역 costmap에서 카트 상자(한 칸 넓힘) 안에 장애물 칸(100)이 하나라도 있을 때 goal을 보낸다(진열대 · 벽에서 0.03 m 안 칸은 세지 않음, `tools/nav_bench/movers.py` `seen_in_grid`). 10 s 안에 안 보이면 그대로 돌고 구간 기록에 `cart_seen: false`를 남기며, 그 controller · 장면은 판정 못 함이다. 이 줄이 없는 장면 파일은 예전과 똑같이 돈다.
- 응답 모형 · 각가속도 · odom 30 Hz는 v2 칸과 같다(`v2_chain.sh`의 `RESP` · `ANGULAR_ACCEL=20` · `ODOM_HZ=30`). 돌아가기(재지 않음)는 늘 RPP(`back_controller: FollowPathGoal`).
- **장면**(`results/2026-12-11/mppi_a3h/scenes/`): V4s_wide · V4s_hall(`v4s_a3h.yaml`), V4s_two(`v4s_two_a3h.yaml`)는 12-10 장면 파일에 위 두 줄만 더한 사본이다(시험이 확인). **옆면 카트 장면** `v4s_side`(`v4s_side_a3h.yaml`)은 12-10 실물 카트 다리를 옮긴 것이다: E-3 (0.64, 0.24, 북쪽) → Q2 (1.66, 0.15, 동쪽), 시연 카트 0.12 × 0.10 × 0.25 m를 x 0.799 ~ 0.919, y 0.264 ~ 0.364에 두어 진열대 W 남쪽 면에 붙인다(남쪽 벽까지 0.264 m 틈). "옆면 카트 장면"을 이렇게 읽은 것은 이 세션의 해석이다.

### 4.2 칸 (`results/2026-12-11/mppi_a3h/plan_a3h.txt`)

장면마다 차례로: `A3h_<장면>` = RPP · A3g · A3h1을 한 Gazebo에서 번갈아 각 5판(덮어쓰기 `mppi_a3h.yaml`), 그다음 `A3h2_<장면>` = A3h2 5판(덮어쓰기 `mppi_a3h2.yaml`, 다른 controller 없음). 장면 차례는 V4s_wide → V4s_two → V4s_hall → v4s_side. A3h2 칸의 RPP(4번 회전 한도) · A3g(안전 · 바꿀 이유) 비교값은 같은 장면 `A3h_<장면>` 칸의 것이다. RPP 5판은 4번 판정에 필요해 더했다.

### 4.3 판정 (후보마다, 허용 오차는 아래에 적은 것만)

꼭 채울 것: `docs/mppi_v2_criteria_2026-12-09.md` 10.2절 시연 기준 다섯을 그대로 옮긴다(장면마다, 같은 칸 RPP와 견줌).
1. 성공 전부(장면마다 5/5).
2. 접촉 구간 0(몸 다각형과 장애물 면 거리 ≤ 0.005 m).
3. 10 s 멈춤 구간 0.
4. 제자리 회전 시간 평균 ≤ 같은 장면 RPP 평균 + 1.0 s.
5. 지나침 평균 ≤ 15°.
- 카트 옆 통과 판(V4s_two, v4s_side): controller마다 4/5 이상(11.3절 8/10과 같은 비율, v4s_side 띠는 남쪽 y 0 ~ 0.364). 못 채우면 판정 못 함.

더해서(이번 판):
6. **안전 조건**: 장면마다 장애물(벽 · 진열대 · 카트)까지 몸 최소 거리(참값, 구간들의 최솟값)가 같은 장면 A3g보다 줄지 않는다. 0.005 m 안의 차이는 같음으로 본다(후보 ≥ A3g − 0.005 m).
7. **바꿀 이유**: 네 장면을 합쳐, 라이다 최솟값 0.10 ~ 0.15 m 구간의 평균 명령 속도(vx > 0.01, 참값이 goal에서 0.3 m 안인 명령은 뺌)가 A3g의 1.10배를 넘는다. 후보 · A3g 표본이 각 50개 아래면 판정 못 함.

- 등급: 1 ~ 5 미달이나 6 미달이면 **미달**, 7이 거짓이면 **바꿀 이유 없음**, 모르는 값이 있으면 **판정 못 함**, 모두 채우면 **통과**. 본 실패(실패 · 접촉 · 멈춤)는 모르는 값이 있어도 미달이다.
- 판 수가 모자라면(실시간 비 0.9 미만 등) 12-09 기준 10.2절대로 보충 칸(`<칸>_r1`)을 돈다. 보충 뒤에도 판정 못 함이면 통과로 치지 않는다.
- 도구: `results/2026-12-11/mppi_a3h/scripts/a3h_judge.py`(v2_analyze.py의 지표 · 시연 기준 판정을 그대로 쓰고 판 수 5 · 통과 문턱 4/5 · 장면 파일만 바꿈). 휘청임 · 구간 시간 · 계산 시간은 적기만 한다.

### 4.4 고르기

둘 다(6 · 7) 채운 후보, 곧 "통과" 후보 가운데 네 장면 성공 구간 시간 평균이 짧은 하나만 월요일 후보다. 같으면 회전 평균이 짧은 것, 그래도 같으면 A3h1(controller만 바꿈). 통과 후보가 없으면 월요일 후보는 A3g다.

### 4.5 멈추는 규칙

- **같은 실패가 두 번 나면 그 일은 멈춘다.** (가) 같은 후보가 같은 꼭 채울 항목(1 성공 · 2 접촉 · 3 10 s 멈춤)을 두 장면에서 못 채우면 사슬을 멈추고 보고한다(칸마다 `a3h_judge.py --gate`, 0이 아니면 `v2_chain.sh`가 뒤 칸을 돌지 않음). (나) 같은 칸이 환경 문제로 두 번 끝나지 못하면 멈추고 보고한다(`v2_chain.sh` 그대로, 다시 풀지 않음).
- 칸 안 모든 controller가 앞 3판을 같은 실패로 끝내면 그 칸을 일찍 끝낸다(`v2_chain.sh` 그대로).

## 5. 판 명령 (집 PC, WSL, 준비만 · 12-11에 돌리지 않음)

돌리는 조건: (1) 좁은 틈 costmap이 개인 main에 들어갔고 그 main을 이 브랜치에 합쳤다, (2) 다른 창들과 나눠 쓰는 무거운 작업 잠금 순서(5번)에서 이 일 차례다.

```bash
# Git Bash(Windows): 커밋 값(WSL git은 Windows worktree를 못 읽는다)
C=$(git -C C:/Users/pjw/ros2camp/wt/a3h-1211 rev-parse --short HEAD)
# WSL: 스크립트 파일로 돌린다(MSYS_NO_PATHCONV=1 wsl -e bash <스크립트>). 스크립트 안:
S=/mnt/c/Users/pjw/ros2camp/wt/a3h-1211/results/2026-12-11/mppi_a3h/scripts
bash $S/run_a3h.sh build                 # flock ~/ros2camp/.heavy_run.lock 안에서 colcon build → ~/gg_build/a3h/install
bash $S/run_a3h.sh check                 # check_setup.py(좁은 틈 · a1 지도 · 덮어쓰기 합친 값) + 칸 목록 --dry
A3H_COMMIT=$C bash $S/run_a3h.sh run     # check 통과 뒤 사슬. ~/ros2camp/.heavy_run.lock을 차례대로 기다려 쥐고 끝날 때까지 놓지 않음
bash $S/run_a3h.sh judge                 # 판정 표 → results/2026-12-11/mppi_a3h/judge/summary.md
# 원인 기록(판 뒤, 기록만): python3 $S/costcritic_along.py --cell ~/gz_runs/mppi_a3h_2026-12-11/sim/A3h_side --ctl FollowPathMPPI_G_settle_A3_e_f_g --out cc.csv
```

- 도메인 84(`A3H_DOMAIN`), 원자료 `~/gz_runs/mppi_a3h_2026-12-11/`(git 밖). 칸 앞마다 `precheck_home.sh`가 그 도메인에 노드가 없는지 본다. 메모리 안전장치는 `v2_chain.sh`의 `gz_guard.sh` 그대로다.
- 사슬 · 칸 도구는 12-09 ~ 12-10 학원 PC 것(`v2_chain.sh` · `tune_cell.sh` · `run_bench.sh`)을 집 PC 값(환경 · 잠금 · 확인 스크립트 경로)으로 돌린다. 집 PC에서 이 사슬을 돌린 적은 없다.

## 6. 월요일(12-14) 계획

1. **A3g 재확인을 먼저** 한다(실물 세션 `exp/mppi-a3-real-2026-12-10` README "남은 일" 1번 그대로: `scripts/wrappers/run_a3g.sh`, P-1, ABBA, 2바퀴 이상, 같은 장애물 3개, 판정 기준 그대로). 통과하면 시연 controller를 그 규칙대로 정하고, 미달이면 MPPI는 시연 후보에서 닫는다. A3h는 하지 않는다.
2. A3g가 통과하고 시간이 남으면 **A3h 한 칸**: 4.4절에서 고른 후보 하나(없으면 하지 않음)를 같은 다리 · 같은 장애물에서 ABBA 한 칸(RPP와 번갈아). 판정은 실물 기준 다섯 + 4.3절 6 · 7(실물은 몸 최소 거리를 못 재므로 6은 사용자 눈의 접촉 0으로 대신). 그 전에 고른 블록을 실물 키트(`mppi_a3.yaml`, `MPPI_A3=h1|h2`)에 넣고 배포해야 하며, 배포는 사용자 말이 있어야 한다. A3h2면 3.1절 제안(`local_inflation_k`)을 먼저 만든다.
3. 학원 PC bag으로 2.2절 원인 확인(costmap 비용과 cmd_vel 맞추기, `costcritic_along.py` 같은 식)을 한다.

## 7. 덧붙임

(판을 돌리는 도중 실행 방법이 바뀌면 여기에 적는다.)
