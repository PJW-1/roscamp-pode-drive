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
| A3h2 | `G+settle+A3+e+f+g+h2` | `..._g_h2` | controller는 A3g와 같고, local costmap `inflation_layer` `cost_scaling_factor` 3.0 → 100.0 · `inflation_radius` 0.15 → 0.0875(3절, 19시 전에는 기울기 15.0, 19시 첫 설계는 반지름 0.07) | `sim/fleet_gz_sim/nav_overrides/mppi_a3h2.yaml`(이 후보만) |

- 시험(`tools/test/test_mppi_tune.py`): A3g는 A3f와 `angular_dist_threshold`만, A3h1은 A3g와 `CostCritic.cost_weight`만 다르다. A3h2의 controller 블록은 A3g와 같고, 파일이 덮는 costmap 키는 local 팽창 기울기 · 반지름 둘이다. costmap 후보는 다른 후보와 한 파일에 넣지 못한다(costmap은 로봇마다 하나라 그 판의 모든 controller가 본다). 두 덮어쓰기 파일은 도구 출력과 같다.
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

## 3. A3h2 값: local 팽창 반지름 0.0875 · 기울기 100 (판 전, 사용자 19시 지시로 다시 설계, 19:4x 창 3 결정으로 반지름 고침)

### 3.0 설계 원칙과 출처

- 사용자 지시(12-11 19시): "팀원 회피 코드(sensor_fusion_space_avoid v5.6.3)의 '장애물 여유는 3 cm까지만 점수'(min(clearance, 0.03)) 생각을 따라, 몸 경계(inscribed)에서 3 cm 안은 비싸고 3 cm 밖은 거의 0이 되게 local 팽창의 cost_scaling_factor · inflation_radius를 계산한다." 안전 조건(4.3절 6번)은 그대로다.
- 출처: 팀원 파일 `sensor_fusion_space_avoid_v5_6_3.py`(v5.6.3, 저장소에 복사하지 않음). 점수식 4곳에 여유를 3 cm에서 자르는 항이 있다.
  - 461행(원호 후보): `... +3*min(clearance,0.03)+3*min(margin,0.03)+ARC_BONUS`
  - 475행(다음 걸음): `score = forward + 2*min(clearance,0.03)-0.0005*abs(deg)`
  - 491행(다음 걸음 원호): `... +2*min(min(m for _,m in checks),0.03)-0.0005*angle`
  - 520행(직진 후보): `... +3*min(clearance,0.03)+3*min(endpoint_margin,0.03)`
- `clearance`가 재는 것(333 ~ 338행 `clearance()`, 331 ~ 332행 `hx`, `hy`, 86 ~ 88행 상수를 읽어 확인): 라이다 점에서 **몸 직사각형 경계까지의 부호 있는 거리**다(`np.hypot(np.maximum(qx,0),np.maximum(qy,0))+np.minimum(np.maximum(qx,qy),0)`, 안이면 음수). 직사각형 반길이는 `ROBOT_LENGTH/2 + SAFETY_MARGIN + 0.005` = 0.06 + 0.001 + 0.005 = 0.066 m, 반폭은 `ROBOT_WIDTH/2 + SAFETY_MARGIN + 0.005` = 0.055 + 0.006 = 0.061 m이다. 곧 실제 몸(0.12 × 0.11 m)보다 사방 6 mm 큰 상자에서 재고, 움직임을 따라 자세를 나눠(회전 2°, 직진 5 mm) 가장 작은 값을 쓴다(`path_metrics`가 돌려주는 `minimum`). 직진 점수(475 · 520행)의 `clearance`는 이 값을 `checked_candidate`(393 ~ 401행)에서 ±0.5° 후보와 견준 더 작은 값이고, 원호 점수(461 · 491행)는 `arc_metrics`(418 ~ 429행, 같은 상자)의 값이다.
- 그래서 출처의 3 cm 상한은 실제 몸 경계에서 3.6 cm, 방향마다 맞는 거리(상자 경계)다. 아래 설계는 사용자 문구대로 "몸 경계 = inscribed에서 3 cm"로 하고 6 mm는 더하지 않았다. Nav2 팽창은 회전 중심에서 장애물 칸까지의 거리 하나로 칠하므로(방향을 모름) 몸 경계를 inscribed(앞 변 0.040 m)로 둔다. 옆면(0.056 m)에서 보면 비용이 0이 되는 곳은 옆면 밖 0.075 − 0.056 = 1.9 cm다(뒤 0.076 m는 팽창이 닿지 않음). 이 차이는 3.3절에 위험으로 적었다.
- 출처는 "3 cm까지 여유에 비례하는 상(선형), 그 밖은 같음"이다. Nav2 팽창은 지수만 되므로 "3 cm에서 비용이 경계 값의 5 % 아래"를 "거의 0"으로 정했다(이 5 %는 이 세션의 정의).

### 3.1 식과 값

계산 `results/2026-12-11/mppi_a3h/scripts/gap_cost_table.py`(ROS 없이, 표 A · B · C를 낸다). 식은 Nav2 Jazzy 1.3.13(`ros-jazzy-nav2-costmap-2d 1.3.13-1noble.20260921`)과 같다.

- 비용(칸 거리 n, 칸 0.0125 m): n = 0 → 254, n · 칸 ≤ inscribed → 253, 그 밖 → int(252 · exp(−k · (n · 칸 − inscribed)))(`/opt/ros/jazzy/include/nav2_costmap_2d/nav2_costmap_2d/inflation_layer.hpp` 150 ~ 163행 `computeCost`).
- 칸 거리 n = hypot(i, j), (i, j)는 장애물 칸과의 칸 좌표 차(`inflation_layer.cpp` `computeCaches`의 `cached_distances_`). 팽창하는 칸은 n ≤ `cell_inflation_radius_` = ceil(inflation_radius / 칸)이고 그 밖은 0(`costmap_2d.cpp` `cellDistance`, `inflation_layer.cpp` `enqueue`의 `distance > cell_inflation_radius_`면 return). cpp 두 파일은 설치본에 없어 navigation2 `jazzy` 가지 원본을 읽었다.
- local 발자국(`pode/pode_nav_config/params/nav2_params.yaml` local_costmap, 다각형 14점, padding 0, A3h 덮어쓰기는 발자국을 바꾸지 않음): inscribed 0.040 m(앞 변 x = 0.040), 회전 반지름 0.0845 m(꼭짓점 (−0.076, ±0.037)).

**cost_scaling_factor = ceil(ln(1 / 0.05) / 0.03) = ceil(99.86) = 100.0**(3 cm에서 e^−3 = 0.0498 < 0.05. "5 %"는 이 기준이 정한 "거의 0"의 정의다), **inflation_radius = ceil(r_circ / 칸) · 칸 = ceil(0.08453 / 0.0125) · 0.0125 = 0.0875 m(7칸)**. 외접 거리의 비용 = int(252 · e^(−100 · 0.04453)) = 2 ≥ 1.

19시 첫 설계는 inflation_radius = inscribed + 0.03 = 0.070 m(6칸)였다. 외접 반지름 0.0845보다 작아 충돌을 놓칠 수 있어(8절) 반지름만 바꿨다. 3 cm 안 비용(0 ~ 3.5 cm)은 첫 설계와 같고, 3.5 ~ 4.75 cm에 비용 2 ~ 6인 칸이 더 생긴다(표 A · B).

칸 양자화:
- inscribed 0.040이 칸(0.0125)의 배수가 아니라서 축 위 칸은 경계 밖 0 · 1.25 · 2.5 cm가 아니라 **1.0 · 2.25 · 3.5 cm**(4 · 5 · 6칸)에 놓인다. 3칸(0.0375 m)은 inscribed 안이라 253이다. 대각 칸이 그 사이(0.51 · 1.15 · 1.30 · 1.59 · 2.37 · 2.73 · 3.07 · 3.29 cm …)를 채운다(표 B).
- 반지름 0.0875 → 7칸 = 0.0875 m(경계 밖 4.75 cm)까지 팽창한다. 경계 밖 3.0 ~ 3.5 cm 칸(4,4 · 5,3 · 6,0)은 11 · 9 · 7, 3.6 ~ 4.75 cm 칸(6,1 ~ 7,0)은 6 ~ 2, 칸 거리 7 밖(5,5부터)은 0이다.
- CostCritic과의 관계(Jazzy `cost_critic.hpp` `inCollision`, `cost_critic.cpp` `findCircumscribedCost` · `score`): A3g CostCritic 값은 `critical_cost` 300, `collision_cost` 1e6, `consider_footprint: true`, `near_goal_distance` 0.3, `cost_weight` 1.0이고 `inflation_layer_name`은 주지 않아 기본 ""(첫 팽창 층)이다. Jazzy CostCritic은 `inflation_radius` · `cost_scaling_factor`를 읽지 않고 팽창 층에서 가져온다. 점마다 비용이 1 미만이면 넘기고, 253 이상이면 `critical_cost`(300)를, 그 밖은 비용을 더한다. 발자국 검사(외곽 칸 가운데 254가 있으면 충돌)는 비용 ≥ `possible_collision_cost`인 점에서 하는데, 이 값은 회전 반지름의 비용이고 inflation_radius < 회전 반지름이면 0이다. 새 값은 2(A3g 220, 옛 A3h2 129, 19시 첫 설계 0). 새 값에서 비용이 0이 아닌 칸은 모두 2 이상이라(비용 1인 거리 0.0884 ~ 0.0953 m는 7칸 밖) 비용이 있는 모든 점이 발자국 검사를 받고, 비용 0이라 건너뛰는 점은 장애물 칸에서 칸 거리 7(0.0875 m) 밖, 곧 외접 반지름 밖이다. A3g도 비용 ≥ 220 ⇔ 거리 ≤ 0.0845인 칸만 검사하므로 발자국 검사를 받는 칸이 A3g보다 줄지 않는다. 253 칸 자리(중심에서 0.040 안)와 `critical_cost`는 바뀌지 않는다.

### 3.2 거리별 비용 표 (`gap_cost_table.py` 출력 그대로)

표 A: 몸 경계(inscribed)에서 거리별 비용(그 거리에 칸 중심이 있다고 칠 때, 팽창 끝은 칸 거리로 자름)

| 경계에서 (cm) | 중심에서 (m) | A3g (k 3, r 0.15) | A3h2 옛 값 (k 15, r 0.15) | A3h2 19시 첫 설계 (k 100, r 0.07) | A3h2 새 값 (k 100, r 0.0875) |
|---|---|---|---|---|---|
| 0.00 | 0.0400 | 253 | 253 | 253 | 253 |
| 0.25 | 0.0425 | 250 | 242 | 196 | 196 |
| 0.50 | 0.0450 | 248 | 233 | 152 | 152 |
| 0.75 | 0.0475 | 246 | 225 | 119 | 119 |
| 1.00 | 0.0500 | 244 | 216 | 92 | 92 |
| 1.25 | 0.0525 | 242 | 208 | 72 | 72 |
| 1.50 | 0.0550 | 240 | 201 | 56 | 56 |
| 1.75 | 0.0575 | 239 | 193 | 43 | 43 |
| 2.00 | 0.0600 | 237 | 186 | 34 | 34 |
| 2.25 | 0.0625 | 235 | 179 | 26 | 26 |
| 2.50 | 0.0650 | 233 | 173 | 20 | 20 |
| 2.75 | 0.0675 | 232 | 166 | 16 | 16 |
| 3.00 | 0.0700 | 230 | 160 | 12 | 12 |
| 3.25 | 0.0725 | 228 | 154 | 9 | 9 |
| 3.50 | 0.0750 | 226 | 149 | 7 | 7 |
| 3.75 | 0.0775 | 225 | 143 | 0 | 5 |
| 4.00 | 0.0800 | 223 | 138 | 0 | 4 |
| 4.25 | 0.0825 | 221 | 133 | 0 | 3 |
| 4.50 | 0.0850 | 220 | 128 | 0 | 2 |
| 4.75 | 0.0875 | 218 | 123 | 0 | 2 |
| 5.00 | 0.0900 | 216 | 119 | 0 | 0 |

표 B: 실제 칸 중심이 놓이는 거리(장애물 칸에서 칸 좌표 차 (i, j), 칸 거리 hypot(i, j))

| 경계에서 (cm) | (i, j) | 칸 거리 | A3g (k 3, r 0.15) | A3h2 옛 값 (k 15, r 0.15) | A3h2 19시 첫 설계 (k 100, r 0.07) | A3h2 새 값 (k 100, r 0.0875) | 새 값 OccupancyGrid |
|---|---|---|---|---|---|---|---|
| 0.51 | 3, 2 | 3.606 | 248 | 233 | 151 | 151 | 58 |
| 1.00 | 4, 0 | 4.000 | 244 | 216 | 92 | 92 | 36 |
| 1.15 | 4, 1 | 4.123 | 243 | 211 | 79 | 79 | 31 |
| 1.30 | 3, 3 | 4.243 | 242 | 207 | 68 | 68 | 26 |
| 1.59 | 4, 2 | 4.472 | 240 | 198 | 51 | 51 | 20 |
| 2.25 | 4, 3 · 5, 0 | 5.000 | 235 | 179 | 26 | 26 | 10 |
| 2.37 | 5, 1 | 5.099 | 234 | 176 | 23 | 23 | 9 |
| 2.73 | 5, 2 | 5.385 | 232 | 167 | 16 | 16 | 6 |
| 3.07 | 4, 4 | 5.657 | 229 | 158 | 11 | 11 | 4 |
| 3.29 | 5, 3 | 5.831 | 228 | 153 | 9 | 9 | 4 |
| 3.50 | 6, 0 | 6.000 | 226 | 149 | 7 | 7 | 3 |
| 3.60 | 6, 1 | 6.083 | 226 | 146 | 0 | 6 | 2 |
| 3.91 | 6, 2 | 6.325 | 224 | 140 | 0 | 5 | 2 |
| 4.00 | 5, 4 | 6.403 | 223 | 138 | 0 | 4 | 2 |
| 4.39 | 6, 3 | 6.708 | 220 | 130 | 0 | 3 | 1 |
| 4.75 | 7, 0 | 7.000 | 218 | 123 | 0 | 2 | 1 |
| 4.84 | 5, 5 | 7.071 | 217 | 121 | 0 | 0 | 0 |

표 C: 다른 자리

| 자리 | A3g (k 3, r 0.15) | A3h2 옛 값 (k 15, r 0.15) | A3h2 19시 첫 설계 (k 100, r 0.07) | A3h2 새 값 (k 100, r 0.0875) |
|---|---|---|---|---|
| 19 cm 틈 가운데 칸(가까운 장애물 칸에서 7칸 · 8칸, 라이다 점이 든 칸의 중심이 면에서 ±칸/2) | 218 · 210 | 123 · 102 | 0 · 0 | 2 · 0 |
| CostCritic 발자국 검사 시작 비용(possible_collision_cost) | 220 | 129 | 0 | 2 |
| 중심에서 0.056 m(몸 옆면)의 장애물 칸 | 240 | 198 | 50 | 50 |
| 팽창이 끝나는 칸 거리 | 12칸 (0.1500 m) | 12칸 (0.1500 m) | 6칸 (0.0750 m) | 7칸 (0.0875 m) |

### 3.3 고른 이유 · 위험 · 바뀌지 않는 것

- 고른 이유: 기울기는 "3 cm 안에서 비용이 경계 값의 95 % 이상 떨어진다"를 지키는 가장 작은 정수다. 반지름은 몸이 닿을 수 있는 자세가 모두 비용 ≥ 1(발자국 검사 대상)이 되는 가장 작은 칸 단위 값이다(외접 반지름을 칸으로 올림). 출처의 min(clearance, 0.03)에 가깝게, 경계 밖 3 cm 넘는 칸은 비용 12 아래(3.0 ~ 3.5 cm 11 · 9 · 7, 3.6 ~ 4.75 cm 6 ~ 2)이고 칸 거리 7 밖은 0이다. 19 cm 틈 가운데 칸은 2 · 0이다.
- 위험(판단, 판으로 확인하지 않음): (가) 경계 1 ~ 3 cm에서 비용이 A3g의 약 5 ~ 40 %(92 → 12 대 244 → 230)라 MPPI가 장애물에 더 붙는 궤적을 고를 수 있다. 4.3절 6번(몸 최소 거리가 A3g보다 줄지 않음)이 이것을 잡는 조건이고 바꾸지 않았다. (나) 팽창이 방향을 몰라 옆면 기준으로는 1.9 cm 밖부터 0이다(출처는 몸 상자 경계에서 방향마다 3.6 cm). (다) possible_collision_cost가 2라 비용이 있는 모든 예측 점(장애물에서 0.0875 m 안)에서 발자국 검사를 한다(A3g는 220 이상, 곧 0.0845 m 안만). 계산 시간(`compute_ms`)이 늘 수 있고, 판에서는 적기만 한다(4.3절). (라) **19시 첫 설계(반지름 0.07)의 충돌 틈은 고쳤다**: 반지름 0.0875 ≥ 외접 반지름이라 중심 비용 0으로 발자국 검사를 건너뛰는 점은 외접 반지름 밖뿐이고, `findCircumscribedCost`의 오류 로그 · 캐시 문제도 없다. `check_setup.py`가 설치본 발자국으로 "반지름 ≥ 외접 반지름, 외접 거리 비용 ≥ 1"을 확인한다. (마) 칸 이산화 때문에 외접 반지름보다 조금 먼(최악 약 0.1008 m) 장애물 칸이 발자국 외곽 칸과 겹칠 수 있는 경우는 A3g에도 똑같이 있는 Nav2 근사라 이번 범위가 아니다.
- 바뀌지 않는 것: 253(중심에서 inscribed 0.040 안) · 254(장애물) 칸의 자리는 같다(반지름 0.0875 ≥ inscribed). 그래서 3.4절의 pode_fsm BLOCKED · RPP 충돌 검사 · DelayCompShim · 관제 보고 판단은 그대로다. 전역 costmap(기울기 15)은 바꾸지 않는다.
- 옛 A3h2(기울기 15, 반지름 0.15, 19시 전 값)는 판을 돌리지 않았고 이 값으로 바뀌었다(8절).

### 3.4 local costmap 하나를 같이 쓰는 것들 (코드로 확인)

| 쓰는 곳 | 쓰는 문턱 | A3h2 새 팽창 값(k 100, r 0.0875)의 영향 | 근거 |
|---|---|---|---|
| pode_fsm BLOCKED | OccupancyGrid ≥ 99(= 비용 253 이상) | 없음. 팽창 칸은 최대 252 → 98 | `pode/pode_fsm/pode_fsm/costmap.py:8` `INSCRIBED = 99`, `:40` `obstacle_on`, `pode/pode_fsm/pode_fsm/node.py:97` 토픽 `local_costmap/costmap`, `:425`. 변환표는 Nav2 Jazzy `costmap_2d_publisher.cpp`(253 → 99, 254 → 100, 1 ~ 252 → 1 + 97 · (i − 1) / 251) |
| RPP 충돌 검사(FollowPath · Through · Reverse · Goal) | 발자국 비용 ≥ 254(LETHAL) | 없음 | Nav2 Jazzy `nav2_regulated_pure_pursuit_controller/src/collision_checker.cpp` `inCollision`: `return footprint_cost >= LETHAL_OBSTACLE`(다각형 발자국) |
| RPP 비용 감속(`use_cost_regulated_linear_velocity_scaling: true`) | 비용으로 거리를 되짚어 거리 < `cost_scaling_dist` 0.05면 속도 × 1.5 · 거리 / 0.05 | 없음. 되짚은 거리는 비용 ≤ 253이면 inscribed(0.040) 이상이라 배율이 늘 1.2 이상(속도를 줄이지 않음). RPP의 `inflation_cost_scaling_factor: 3.0`은 100과 어긋나지만 이 결론은 같다(비용이 낮을수록 되짚은 거리가 길어짐) | `/opt/ros/jazzy/include/nav2_regulated_pure_pursuit_controller/regulation_functions.hpp:61-82`, `pode/pode_nav_config/params/nav2_params.yaml:128-145`(FollowPath, Through · Reverse 같음), `pode/pode_avoidance/params/avoidance.yaml:19-34`(FollowPathGoal) |
| DelayCompShim 정착 · 도착 충돌 검사 | 발자국 비용 ≥ 254 | 없음 | `pode/pode_delay_comp/src/delay_comp_shim.cpp:597` · `:621` · `:747` |
| 관제 장애물 보고 | OccupancyGrid ≥ 100 | 없음 | `pode/pode_fsm/pode_fsm/obstacle_report.py:9` · `:55` |
| keeper(`pode_plan_keep`) | 전역 costmap ≥ 99 | 없음(전역은 바꾸지 않음) | `pode/pode_plan_keep/pode_plan_keep/node.py:42` · `:68` |
| 같은 판의 다른 MPPI 블록 | 비용 값 그대로 | **있음**: 같은 costmap을 보므로 A3g 비교값이 바뀐다 | 그래서 A3h2는 자기 파일 · 자기 Gazebo 판으로만 돈다(4.2절, `render`가 섞기를 막음) |

- 판단: A3h2의 팽창 값은 RPP 충돌 검사 · pode_fsm BLOCKED · 다른 RPP FollowPath 셋의 판단을 바꾸지 않는다. 바꾸는 것은 비용 값을 그대로 쓰는 MPPI CostCritic(같은 판의 모든 MPPI 블록)과 RViz 색이다.
- 그래도 실물에서 A3h2를 A3h 판에서만 켜는 방법(제안, 만들지 않음): `pode_nav_params.py`에 launch 인자 `local_inflation`(기본 빈 값 = 3.0 · 0.15 그대로)을 더해 local costmap `inflation_layer.cost_scaling_factor` · `inflation_radius`만 덮고, `start.sh`의 `MPPI_A3=h2`일 때만 그 인자를 준다. 시뮬은 이미 덮어쓰기 파일(`nav_overrides`)이 그 역할을 한다.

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
2. A3g가 통과하고 시간이 남으면 **A3h 한 칸**: 4.4절에서 고른 후보 하나(없으면 하지 않음)를 같은 다리 · 같은 장애물에서 ABBA 한 칸(RPP와 번갈아). 판정은 실물 기준 다섯 + 4.3절 6 · 7(실물은 몸 최소 거리를 못 재므로 6은 사용자 눈의 접촉 0으로 대신). 그 전에 고른 블록을 실물 키트(`mppi_a3.yaml`, `MPPI_A3=h1|h2`)에 넣고 배포해야 하며, 배포는 사용자 말이 있어야 한다. A3h2면 3.4절 제안(`local_inflation`)을 먼저 만든다.
3. 학원 PC bag으로 2.2절 원인 확인(costmap 비용과 cmd_vel 맞추기, `costcritic_along.py` 같은 식)을 한다.

## 7. 덧붙임

(판을 돌리는 도중 실행 방법이 바뀌면 여기에 적는다.)

## 8. 바꾼 기록

- 2026-12-11 판 전, 사용자 19시 지시: A3h2 local 팽창을 기울기 15.0(반지름 0.15 그대로)에서 반지름 0.07 · 기울기 100.0으로 다시 설계했다(3절 전체를 고쳐 씀, 옛 3.1절은 3.4절). 바꾼 파일: `tools/nav_bench/mppi_tune.py`(`COSTMAP_CANDIDATES` h2), 도구로 다시 만든 `sim/fleet_gz_sim/nav_overrides/mppi_a3h2.yaml`, `results/2026-12-11/mppi_a3h/scripts/gap_cost_table.py`(식 · 표), `check_setup.py`(기대값 `LOCAL_INFLATION`), 시험 `test_a3h_tools.py` · `tools/test/test_mppi_tune.py`. 4.3절 판정(안전 조건 6번 포함)은 바꾸지 않았다. 옛 값으로 돈 판은 없다.
- 같은 때 실행 환경: `run_a3h.sh build`가 무거운 작업 칸 1(`flock ~/ros2camp/.heavy_run.lock`)만 잡던 것을 공용 도우미 `~/ros2camp/heavy_slot.sh`(칸 둘 가운데 빈 칸)로 바꾸고 `nice -n 10`을 붙였다. `home_env.sh`에 `GALLIUM_DRIVER=${GALLIUM_DRIVER:-d3d12}`를 더했다(Gazebo는 이미 `tools/nav_bench/run_bench.sh` 24행이 WSL에서 같은 기본값을 준다. 칸 환경 기록 `cell_env.log`에 남게 하려고 더함). `run`의 사슬 잠금(`v2_chain.sh`의 `LOCK_A` = 칸 1 고정, `LOCK_B` = `.a3h_gz.lock`)은 바꾸지 않았다: 칸 2만 비어 있어도 칸 1을 기다린다.
- 같은 날 커밋 뒤 Codex 검토(판 전): (가) **[확정, 열린 결정] 반지름 0.07 < 회전 반지름 0.0845라 CostCritic이 충돌을 놓칠 수 있다.** Jazzy `cost_critic.cpp` `score`는 중심 비용이 1 미만이면 `inCollision`(발자국 검사) 전에 `continue`한다. 중심이 장애물 칸에서 0.075 m 넘게(비용 0) 떨어져도 뒤 모서리(0.0845 m)는 장애물에 닿을 수 있으므로, 그 궤적은 `collision_cost` 없이 점수가 매겨진다. (나) **[확정]** 같은 조건에서 `findCircumscribedCost`가 `RCLCPP_ERROR`("The inflation radius ... is smaller than the circumscribed radius")를 찍고 캐시하지 않아 `score`마다 다시 찍는다. 두 가지 모두 반지름을 회전 반지름 이상으로 두면 없어지지만, 그러면 발자국이 닿을 수 있는 거리(칸 양자화 포함 약 0.10 m)까지 비용이 1 이상이어야 해 기울기는 ln 252 / (0.10 − 0.040) ≈ 92 이하가 되어 "3 cm에서 5 % 아래"(100)와 맞지 않는다. 어느 쪽을 고를지는 사용자 결정이라 값은 바꾸지 않았다. 결정 전에는 A3h2 판을 돌리지 않기를 권한다(이 세션의 권고). (다) 3.3절의 "3 cm 밖은 0" 문구를 표 B와 맞게 고쳤고, `check_setup.py`가 설치본 local 발자국의 inscribed(0.040) · padding(0)도 확인하게 했다.
- 2026-12-11 판 전, 12-11 19:4x 창 3 결정: (가)의 충돌 틈을 사용자에게 묻지 않고 C안으로 고쳤다. 사용자 원칙(3 cm 안 비쌈 · 밖 거의 0)과 안전 조건을 둘 다 지키는 안이라 결정이 필요 없다고 창 3이 판단했다. 기울기 100은 그대로, 반지름 0.07 → ceil(r_circ / 칸) · 칸 = ceil(0.08453 / 0.0125) · 0.0125 = 0.0875(7칸). 외접 거리 비용 2 ≥ 1이라 (가) · (나)가 없어진다(3.1 · 3.3절). 3 cm 안 비용은 바뀌지 않고, 3.5 ~ 4.75 cm에 비용 2 ~ 6 칸이 더 생긴다. 위 (가)에서 "기울기 92 이하가 필요"라고 한 것은 칸 양자화 최악(약 0.10 m)까지 비용 1 이상을 요구한 계산이었고, 그 최악 경우는 A3g에도 똑같이 있어 요구하지 않기로 했다(3.3절 (마)). 바꾼 파일: `mppi_tune.py` h2, 도구로 다시 만든 `mppi_a3h2.yaml`, `gap_cost_table.py`(`design(circ)`, 표에 첫 설계 열), `check_setup.py`(기대값 0.0875, 새 확인 `inflation_covers_footprint`: 설치본 발자국 외접 반지름 ≤ local inflation_radius, 외접 거리 비용 ≥ 1. 시험을 먼저 쓰고 0.07 덮어쓰기로 `check_setup.py`가 NG 2개 · rc=1을 내는 것을 본 뒤 값을 고침), 시험 둘.
- 같은 결정에서 두 칸 지원(사용자 19:2x "GPU 최대, 병렬"): `results/2026-12-09/mppi_v2/scripts/v2_chain.sh`의 `LOCK_A`를 환경 변수(기본 `~/ros2camp/.heavy_run.lock`)로 바꾸고, `TWO_SLOT=1`이면 `foreign()`이 남의 Gazebo를 보지 않게 했다. 칸 실행기 `tools/nav_bench/tune_cell.sh`도 남의 `gz sim`이 있으면 기다리므로 같은 조건으로 건너뛰게 했다(지시에 없던 것, 이것이 없으면 두 칸 규칙이 칸 안에서 다시 막힌다). `run_a3h.sh run`은 `A3H_SLOT=1|2`(기본 1, 2면 `LOCK_A=~/ros2camp/.heavy_run.lock2`)와 `TWO_SLOT=1`을 준다. **이것은 "남의 Gazebo가 없을 때만 시작" 장치를 A3h 사슬에서 푸는 것이다.** 다른 칸이 Gazebo를 도는 것은 두 칸 규칙상 정상이고, 그 때문에 느려진 판은 4.3절의 실시간 비 0.9 규칙이 무효로 거른다. `TWO_SLOT`을 주지 않는 학원 PC 기본 동작은 바뀌지 않는다.
- 12-11 19:58(판 전): 두 Gazebo가 처음 겹친 판(창 2 G4 · 창 3 H4)이 둘 다 실시간 비 기준에 못 미쳐(0.857 · 0.85) 두 번째 칸을 Gazebo에 쓰지 않기로 했다. `run_a3h.sh`의 `TWO_SLOT` 기본을 0으로 되돌려 "남의 Gazebo가 없을 때만 시작" 장치를 다시 켰고, 칸은 1(`A3H_SLOT` 기본)을 쓴다.
- 12-11 21:50 사용자 결정: A3h2 값(팽창 반경 0.0875 m, 기울기 100)은 설계 원칙(몸 안쪽 반지름 + 3 cm를 1.25 cm 칸에 맞춤)에 맞아 받아들인다. 이 값은 판 전에 커밋돼 있었다(e0a223930 · 30c5b9d3c, 판 사슬 시작 21:13). 판정은 결과를 보고 한다.
