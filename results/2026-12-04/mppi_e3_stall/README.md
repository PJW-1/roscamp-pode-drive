# E-3 목표 앞 10 s 멈춤 원인 조사 (2026-12-04, 학원 PC, 기록 분석)

- 브랜치 `exp/mppi-e3-stall-2026-12-04`(바탕 `origin/exp/mppi-settle-2026-12-04` `eb6b6da3`). Gazebo · launch · 로봇 접속은 하지 않았다.
- 숫자는 모두 `scripts/`의 출력(같은 폴더의 `*.txt` · `*.json`)에서 옮겼다. 출처가 다른 숫자는 그 자리에 출처를 적었다.
- [확정] = 기록이나 소스로 확인. [추측] = 확인하지 못한 판단. 모형(numpy 재구현) 결과는 Nav2 바이너리가 아니므로 근거로만 쓰고 [추측]으로 둔다.

## 0. 결론 먼저

1. **멈춤은 두 꼴이다.** 둘 다 목표에서 6~19 cm, 명령 vx ≈ 0이다(2절 표).
   - **앞 꼴(시뮬, once 아님):** 목표가 거의 정면(몸 기준 방향 −0.29 ~ +0.44 rad, 옆 오프셋 ≤ 3 cm), 머리도 goal 방향(오차 ≤ 0.09 rad)인데 선다. `S_oe3`의 `G`(to_oout) · `G_d066`(to_e3), `G_oe3`의 `L1` 둘, `N_e3box`의 `N04`, 정착 칸의 `G` · `G_settle`이 이 꼴이다 [확정]. 10 s 뒤 progress checker가 끊고(멈춤 수와 "Failed to make progress" 줄 수가 같음) 다시 움직여 도착한다 [확정]. 가장 긴 정지 창이 끝난 뒤 0.02~0.11 s 안에 움직였지만, 이 시간은 checker 실패 시각과 맞춘 값이 아니다.
   - **옆 꼴(12-02 실물, e3_side once 칸):** 머리는 goal 방향인데 목표가 몸 왼쪽 옆~뒤(+0.68 ~ +2.4 rad), 옆으로 4~10 cm 비켜 있다. 끊겨도 다시 움직이지 못하고 시간 초과로 끝난다 [확정].
2. **E-3 칸막이 탓으로 보기 어렵다** [추측: 월드 거리와 라이다로는 확정, local costmap은 기록이 없어 그 비용이 궤적에 준 영향은 배제하지 못함]. 앞 꼴 멈춤 자리에서 가장 가까운 장애물은 칸막이(`shelf_5`, x 0.50~0.52, y 0~0.10)가 아니라 `shelf_2` 서쪽 끝(몸 중심에서 0.13~0.21 m)이고, 칸막이는 0.18~0.27 m 떨어져 있다. `S_oe3` `G`의 멈춤은 E-3가 아니라 O_OUT 앞(가장 가까운 장애물은 서쪽 벽 0.25 m)에서 났다. 옆 꼴은 칸막이에서 0.09~0.15 m지만 실물 12-02 분석은 이미 장애물 국소 최소를 낮게 봤다(`results/2026-12-02/mppi_pi4_real/analysis/ab_analysis.md` B3 · B5).
3. **멈춘 거리는 critic이 거의 다 꺼지는 띠 안이다** [확정, 소스 + 설정. 단 옆 꼴 한 판(`FG_e3side_once` `G_S_once` side5 3번)은 참값 0.049 m로 띠 바로 안쪽이다. 거리는 모두 참값이고 controller가 보는 AMCL 거리와는 1~2 cm 다를 수 있다(`stall_belief_0b6.txt`)]. 0.05 m < 목표 거리 < 0.25 m에서 켜져 있는 것은 GoalCritic(5 × 궤적 평균 거리) · GoalAngleCritic(3 × 평균 yaw 오차) · ConstraintCritic뿐이고 CostCritic은 충돌 · 치명 근처만 센다. 이 띠에서는 도착(0.05 m)도, RotationShim의 끝 방향 회전(0.05 m 안에서만)도 열리지 않는다.
4. **옆 꼴의 원인은 0.25 m 안 goal critic만으로는 차동 구동이 옆 목표로 갈 궤적을 고르지 못하는 국소 최소다** [추측, 강함]. 모형에서 옆 7 cm 자세는 잡음 고정 · 매번 새로 뽑기 모두 20/20 멈췄고, GoalAngle 문턱을 0.06으로 낮춰도 0.05 m 안에 든 것은 2/10 · 0/10이었다(5절). 12-02 분석은 GoalAngle이 GoalCritic을 누른다고 봤는데, 모형으로는 GoalAngle만의 탓이 아니다. once가 아닐 때는 shim이 빼내 준다.
5. **앞 꼴의 원인은 고정 잡음 행렬의 0 고정점이 가장 유력하지만 확정하지 못했다.** 기록으로 확인된 차이는 "멈춘 구간은 이미 느리게 다가왔다"는 것이다(to_e3 vx 가운데: 0.10 m에서 0.052 대 0.096 m/s) [확정]. 모형(critic · 잡음 · 가속 제한 · SG 필터를 옮김, 월드 상자로 CostCritic 근사)에서는 같은 자세 · 속도에서 시작해도 거의 모두 도착했다 (고정 잡음 450판 중 10판만 멈춤). 단서 셋:
   - [확정] `regenerate_noises: false`라 잡음 행렬은 controller reset 때만 새로 뽑고, 뽑는 난수 엔진(xtensor 기본 `std::mt19937`)은 시드를 따로 주지 않는다. 그래서 같은 칸 구성 · 같은 순서면 판마다 같은 잡음 행렬을 쓸 수 있다. 멈춘 동안 명령은 매끈하게 0으로 줄었다(고정 잡음의 고정점 꼴).
   - [확정] 정착 칸 셋(`ST_oe3` v1 · v2, `ST_e3box` v2)에서 `G` to_e3 **5번 판**이 모두 섰다(칸마다 `G` 멈춤은 그 하나). [추측] 우연이면 약 1 %(10판 중 같은 판이 두 번 더) — 판마다 정해지는 조건(잡음 행렬, 또는 시뮬 결정성)이 멈춤을 정한다는 단서다.
   - [추측] 모형에서 기록 자세로 시작한 450판 중 고정 잡음은 10판(2.2 %) 멈췄고, 매번 새로 뽑으면 0판이었다(5절). 기록의 앞 꼴 비율과 크기가 비슷하다.
6. **고칠 후보**(6절): ① `regenerate_noises: true`(앞 꼴), ② once를 쓰지 않거나 진행이 없을 때 shim이 다시 돌게 함(옆 꼴), ③ goal 근처 마무리 처리(코드, 두 꼴), ④ (기준 완화) MPPI 전용 goal checker 허용치 키우기. GoalAngleCritic 문턱만 낮추는 것은 모형에서 옆 꼴을 풀지 못했다. **판 전에 기준을 따로 커밋**하고 7절 칸으로 가린다.

## 1. 자료

| 자료 | 이 PC | 쓴 것 |
|---|---|---|
| 0b-6 칸 원자료 `~/ros2camp/podedrive_ws/mppi_0b6_2026-12-03/sim/<칸>/`(legs json, bag, launch 로그) | 있음 | `S_oe3` `G_oe3` `G_e3box` `N_oe3` `N_e3box` `M_odom30` `FG_e3box` `FG_e3side` `FG_e3side_once`의 MPPI 465구간 |
| 정착 칸(집 PC, `/mnt/c/...`) bag | **없음** | 커밋된 `settle_legs.csv`(멈춤 판 번호), README 6절 표의 멈춤 자리 |
| noshim 칸(집 PC) bag | **없음** | `origin/exp/mppi-noshim-2026-12-03`(`ed9bb18e`)의 `noshim_legs.csv`를 `git show`로 읽음(병합 안 함). 멈춤 자리 기록 없음 |
| 12-02 실물 | bag 있음(`~/ros2camp/podedrive_ws/mppi_pi4_2026-12-02`) | 다시 읽지 않고 커밋된 분석(`results/2026-12-02/mppi_pi4_real/analysis/stall_e3.txt`, `ab_analysis.md` B)을 옮김 |
| critic별 비용 | **없음** | Jazzy `nav2_mppi_controller` 1.3.13에는 critic별 비용을 내는 기능이 없다 [확정, 설치 헤더 grep]. `visualize: true`는 표본 궤적 · 최적 궤적 · 변환 경로만 낸다(`trajectory_visualizer.hpp:105-108`). local costmap도 bag에 없다(`cell.txt`의 bag 주제 목록) |

- 설치본: `ros-jazzy-nav2-mppi-controller` · `ros-jazzy-nav2-rotation-shim-controller` 1.3.13. 소스는 공개 저장소 태그 1.3.13에서 받았고, 받은 `path_align_critic.hpp` · `utils.hpp`가 설치 헤더와 같음을 `diff`로 확인했다.
- 다른 세션의 `~/gz_runs/mppi_settle_v3_2026-12-04`(정착 v3 연기 판, 14:34)는 읽지 않았다.

## 2. 판별 멈춤 표

### 2.1 앞 꼴 (`stall_table_0b6.txt`, `stall_belief_0b6.txt`, `settle_positions.txt`)

목표 · 장애물 거리는 참값(시뮬 `sim/truth`) 기준. "믿은 거리"는 map→odom ∘ odom(controller가 보는 자세) 기준. 칸막이 = `shelf_5`.

| 칸 | controller · 구간 · 판 | 목표까지 m (믿은) | 몸 기준 목표 방향 rad | yaw 오차 rad | 몸 중심-칸막이 m | 가장 가까운 장애물(중심 · 몸) m | 멈춘 s | vx 평균 · \|vx\| · \|w\| | 끝 |
|---|---|---|---|---|---|---|---|---|---|
| `S_oe3` | `G_d066` to_e3 3 | 0.085 (0.098) | −0.003 | 0.068 | 0.197 | shelf_2 0.152 · 0.089 | 10.55 | 0.0046 · 0.0062 · 0.013 | 도착 |
| `S_oe3` | `G` **to_oout** 0 | 0.074 (0.057) | 0.439 | −0.029 | 0.558 | wall_west 0.251 · 0.193 | 10.66 | 0.0046 · 0.0055 · 0.0174 | 도착 |
| `G_oe3` | `L1` to_e3 1 | 0.081 (0.069) | −0.152 | −0.048 | 0.214 | shelf_2 0.130 · 0.068 | 11.02 | 0.0033 · 0.0101 · 0.0443 | 도착 |
| `G_oe3` | `L1` to_e3 3 | 0.060 (0.073) | 0.078 | 0.072 | 0.184 | shelf_2 0.149 · 0.088 | 11.02 | 0.0046 · 0.0055 · 0.013 | 도착 |
| `N_e3box` | `N04` to_e3 5 | 0.167 (0.182) | 0.184 | −0.005 | 0.222 | post_ne 0.177 · 0.118 | 11.05 | 0.0048 · 0.0068 · 0.0045 | 도착 |
| v2 `ST_oe3` | `G` to_e3 5 | 0.192 | 0.083 | −0.09 | 0.263 | shelf_2 0.211 · 0.151 | 10.9 | vx≈0 145/216, \|w\| 0.02 | 도착 |
| v2 `ST_oe3` | `G_settle` to_e3 9 | 0.096 | −0.285 | 0.05 | 0.226 | shelf_2 0.131 · 0.068 | 10.9 | vx≈0 176/217, \|w\| 0.01 | 도착 |
| v1 `ST_oe3` | `G` to_e3 5 | 0.188 | 0.05 | −0.085 | 0.265 | shelf_2 0.205 · 0.145 | 10.5 | vx≈0 158/211, \|w\| 0.02 | 도착 |
| v1 `ST_oe3` | `G_settle` to_e3 9 | 0.098 | −0.078 | 0.055 | 0.209 | shelf_2 0.150 · 0.088 | 11.1 | vx≈0 180/223, \|w\| 0.00 | 도착 |
| v2 `ST_e3box` | `G` to_e3 5 | 자리 기록 없음 | | | | | 11.41 (`stall_far_s`) | | 도착 |

- 정착 칸 넉 줄의 자리 · yaw 범위 · 명령은 `results/2026-12-04/mppi_settle/README.md` 6절 표를 옮겨 다시 잰 것이다(bag이 이 PC에 없어 다시 뽑지 못함). yaw는 범위 가운데를 썼다.
- [확정] 정착 README 0.1절은 `G_settle` 멈춤을 "목표 0.19 m 앞"이라 적었지만, 같은 README 6절의 자리로 재면 0.19 m는 `G` 5번 판, `G_settle` 9번 판은 0.096 m다.
- [확정] v1 `G_settle` 9번 판은 README 6절에 11.1 s 멈춤으로 있지만 v1 `settle_legs.csv`에는 `stall_far_s` 0이고 `blocked`는 1이다(그래서 `stall_far_s` > 10만 고른 `stall_repeats.txt`에는 없다). BLOCKED 사건은 있었으나 csv의 goal 밖 멈춤 시간과 README의 멈춤 시간이 다르다. 두 셈의 차이는 bag이 없어 가리지 못했다.
- noshim 칸(`G_noshim` · `L1_noshim`)의 멈춤 25구간은 끝 오차 0.034~0.114 m로 같은 거리대지만 자리 · 방향 기록이 없어 꼴을 나누지 못했다(`stall_repeats.txt`). 같은 칸의 `G`(shim 있음)는 `NS_e3box`·`NS_oe3` 모두 `stall_far_s` > 10 구간이 0이다. noshim 문서 0.0절은 `G` e3_box에 10 s 멈춤 1구간을 적었는데, csv의 `stall_far_s`로는 0이다. 셈 기준이 다른 것으로 보인다 [추측].

### 2.2 옆 꼴

| 기록 | 구간 | 목표까지 m | 옆 m | 몸 기준 목표 방향 rad | 멈춘 s | 끝 |
|---|---|---|---|---|---|---|
| 12-02 실물 `1202_l1_once` 2B (`stall_e3.txt` B1) | to E-3 | 0.069~0.100 | (그림상 왼쪽 약 7 cm) | +1.33 ~ +2.42 | 103.6 | 120 s 클라이언트 시간 초과 |
| `FG_e3side_once` `S_once` · `G_S_once` (side5 · 7 · 9, 42구간) | to E-3 | 0.049~0.117 (가운데 0.072) | −0.097 ~ −0.040 | +0.68 ~ +2.23 (가운데 1.52) | 13.4~39.0 (가운데 30.5) | 모두 TIMEOUT |

- 옆 꼴은 once(`rotate_to_heading_once: true`)일 때만 나왔다. 같은 장면의 once 아닌 `FG_e3side`에는 10 s 멈춤이 없다(`stall_table_0b6.txt`에 없음) [확정].
- 12-02 실물 명령은 \|v\| 가운데 0.0015 m/s에 부호가 번갈았고(1060 + / 819 −), 시뮬 앞 꼴은 매끈하게 0으로 줄었다(예: `S_oe3` `G_d066` 3번 판 legs json의 cmd, 구간 시작 뒤 11.0 s 0.002 → 15.0 s −0.0002 → 19.4 s 0.0; scratchpad에서 읽음, 스크립트로 남기지 않음) [확정].

### 2.3 표에서 뺀 것

- `N_oe3` `N04`/`N06`, `M_odom30` `L1`의 to_oout 7구간은 구간 시작부터(목표 0.56~0.57 m) 제자리에서 느리게 돈 것(\|w\| 0.15~0.57)이 10 s · 5 cm 정의에 걸린 것이다. 목표 앞 멈춤이 아니다 [확정, `compare.txt` "출발"].

## 3. 견준 결과

### 3.1 critic 문턱 대 멈춘 거리 (멈춤 0.06~0.19 m)

설정은 `pode/pode_nav_config/params/nav2_params.yaml:223-308`(`FollowPathMPPI`)과 같은 값을 `sim/fleet_gz_sim/nav_overrides/mppi_0b6.yaml:295-390`(`G`), `mppi_settle.yaml`(`G` · `G_settle`)이 쓴다. 소스 줄은 nav2 1.3.13.

| 항목 | 값 | 멈춘 거리와 | 동작 (소스) |
|---|---|---|---|
| GoalCritic `threshold_to_consider` | 0.5 | 안쪽 → **켜짐** | `goal_critic.cpp:38`: 거리 < 문턱일 때만 5 × 궤적 평균 거리 |
| GoalAngleCritic `threshold_to_consider` | 0.25 | 안쪽 → **켜짐** | `goal_angle_critic.cpp:39`: 3 × 궤적 평균 \|yaw − 경로 끝 yaw\| |
| PathAlign · PathAngle · PreferForward `threshold_to_consider` | 0.25 | 안쪽 → 꺼짐 | `path_align_critic.cpp:46`, `path_angle_critic.cpp:67`, `prefer_forward_critic.cpp:36` |
| PathFollow `threshold_to_consider` | 0.5 | 안쪽 → 꺼짐 | `path_follow_critic.cpp:38` |
| `offset_from_furthest`(20 · 5 · 4) | - | 위 critic이 꺼져 상관없음 | |
| CostCritic `near_goal_distance` | 0.3 | 안쪽 → 반발 비용 꺼짐 | `cost_critic.cpp:152, 191, 200-201`: 충돌 1e6과 중심 비용 ≥ 253의 300만 더함 |
| ObstaclesCritic · TwirlingCritic | 목록에 없음 | - | |
| goal checker `xy_goal_tolerance` · `yaw_goal_tolerance` | 0.05 · 0.12 (`general_goal_checker`, bt가 지정) | **바깥** → 도착 아님 | |
| RotationShim 끝 방향 회전 | goal checker 허용치(0.05) 안에서만 | 바깥 → 안 열림 | `nav2_rotation_shim_controller.cpp:191` |
| progress checker | 0.05 m / 10 s | 10 s에 끊음 → 멈춤 10.5~11 s | `nav2_params.yaml:95-96` |

- 덮어쓰기 파일들(`mppi_0b6.yaml`, `mppi_settle.yaml`)은 goal checker를 바꾸지 않는다 [확정, grep].
- [확정] 0.05~0.25 m 띠에서 MPPI를 움직이는 항은 GoalCritic · GoalAngleCritic · ConstraintCritic과 충돌 · 치명 근처 비용뿐이다.

### 3.2 장애물 거리

- [확정] 앞 꼴 9줄 모두 몸 중심이 장애물에서 0.13 m 넘게, 몸(다각형 발자국)이 0.068 m 넘게 떨어져 있다. 목표 자리 자체도 중심 0.14 m · 발자국 0.08 m(`goal_center_obst_m` · `goal_body_obst_m`, oe3)라 정면으로 가도 월드 상자와는 부딪히지 않는다.
- [확정] 멈춘 동안 라이다 최소 거리는 0.12~0.18 m(`S_oe3` `G_d066` 3: 0.150~0.178, `G_oe3` `L1` 1: 0.122~0.155, 3: 0.144~0.159)로 월드 거리와 맞는다. 가까운 헛 장애물은 보이지 않는다(scratchpad 확인, 스크립트로 남기지 않음).
- local costmap 자체는 기록되지 않아, 실제 costmap에 내접(≥ 253) 칸이 있었는지는 확인하지 못했다.

### 3.3 멈춘 구간 대 안 멈춘 구간 (`compare.txt`, oe3 · e3_box, N04 · N06 뺌)

| | n | 0.25 m 들 때 \|방향\| · \|yaw 오차\| · \|옆\| | vx@0.15 · 0.12 · 0.10 m (가운데) | 0.06~0.20 m 띠 시간 가운데 · 5 s 넘음 · 최대 |
|---|---|---|---|---|
| to_e3 멈춤 | 3 | 0.115 · 0.099 · 0.035 m | 0.073 · 0.064 · 0.052 | 11.52 s · 3 · 11.7 s |
| to_e3 안 멈춤 | 147 | 0.18 · 0.188 · 0.024 m | 0.115 · 0.103 · 0.096 | 2.27 s · 8 · 10.8 s |
| to_oout 멈춤 | 2 | 0.147 · 0.128 · 0.016 m | 0.092 · 0.079 · 0.067 | 6.5 s · 1 · 11.8 s |
| to_oout 안 멈춤 | 148 | 0.124 · 0.119 · 0.017 m | 0.118 · 0.111 · 0.101 | 1.46 s · 7 · 6.7 s |

- [확정] 0.25 m에 들 때의 자세(방향 · yaw · 옆)는 멈춘 구간과 안 멈춘 구간이 비슷하다. 다른 것은 속도다: 멈춘 구간은 0.15 m 전부터 이미 느렸다.
- [확정] 안 멈춘 구간에도 띠에 5 s 넘게 머문 것이 15개 있다(to_e3 8, to_oout 7). controller별로는 `L1` 140구간 중 16, `G` 80구간 중 2다. 10 s 멈춤은 이 "goal 앞 머뭇거림"의 끝자락이다 [추측].
- [확정] 앞 꼴 멈춤은 progress checker가 끊은 뒤(`launch_1.out`의 "Failed to make progress", `S_oe3` 2줄 · `G_oe3` 2줄 = 이 칸의 멈춤 수와 같음) 다시 움직였다. 가장 긴 정지 창이 끝난 뒤 0.02~0.11 s 안에 \|vx\| > 0.03을 냈다(`resume_after_s`. 정지 창 끝 기준이고 checker 실패 시각과 맞춘 값이 아니라, 끊긴 것이 다시 움직인 까닭이라는 것은 [추측]이다. `G_oe3` `L1` 1은 그 뒤 0.03을 넘지 않고 천천히 도착). 끊기면 controller_server가 모든 controller를 reset하고(`controller_server.cpp:797`) 행동 트리가 local costmap을 지운 뒤 다시 보낸다(`navigate_to_pose_w_replanning_and_recovery_goal.xml` FollowPath 복구). 둘 중 무엇이 다시 움직이게 했는지는 기록으로 가를 수 없다.

### 3.4 같은 판 번호에서 반복 (`stall_repeats.txt`)

- [확정] `FollowPathMPPI_G` to_e3 5번 판이 `ST_oe3` v1 · `ST_oe3` v2 · `ST_e3box` v2에서 모두 섰다. 세 칸은 controller 목록(`mppi_settle.yaml`)과 칸 안 순서가 같고, 칸마다 `G` 멈춤은 이 하나다.
- noshim 두 칸에서도 `G_noshim` to_e3 3 · 5 · 9, `L1_noshim` to_e3 6 · to_oout 4가 겹쳤지만, noshim은 멈춤이 많아(`NS_e3box` `G_noshim` 20구간 중 11) 겹침이 단서가 되지 못한다.
- [확정, 소스] `regenerate_noises: false`면 잡음은 initialize · reset 때만 뽑는다(`noise_generator.cpp:35-41, 90-94`). reset은 매 작업 끝에 모든 controller에 불린다(`controller_server.cpp:797` → `controller.cpp:74` → `optimizer.cpp:158`). 뽑는 엔진은 `xt::random::get_default_random_engine()`의 `static std::mt19937`(시드 지정 없음, `/usr/include/xtensor/xrandom.hpp:254`)다. 그러므로 controller 목록 · 작업 순서가 같으면 같은 판이 같은 잡음 행렬을 받는다 [추측: 작업 끝 수가 칸마다 같다는 전제. 끊긴 구간(멈춤)이 있으면 그 뒤부터 어긋난다].
- [추측] 판 번호가 같아서 반복된 까닭이 잡음 행렬인지, 시뮬 자체의 결정성(순간 이동 출발, 라이다 잡음 씨앗)인지는 가르지 못했다. 다만 `ST_e3box`는 기둥 둘이 더 있는 다른 장면이다.

## 4. 원인 판단

### 4.1 [확정]
1. 멈춤은 한 판(옆 꼴, 참값 0.049 m)을 빼면 모두 0.05 m(도착) < 목표 거리 < 0.25 m의 띠에서 났다(거리는 참값. controller가 본 거리로 그 한 판이 띠 안이었는지는 가리지 못했다). 이 띠에서는 경로 critic 넷과 CostCritic 반발 비용이 꺼지고, 도착도 shim 끝 방향 회전도 열리지 않는다(3.1절).
2. 10 s라는 길이는 progress checker(0.05 m / 10 s)가 정한다. 앞 꼴은 끊긴 뒤 다시 움직였고, 옆 꼴(once)은 끊겨도 다시 서서 시간 초과로 끝났다.
3. 칸막이(`shelf_5`)나 다른 월드 장애물은 앞 꼴 멈춤 자리에서 몸 0.068 m 넘게 떨어져 있고 목표 자리와도 겹치지 않는다. O_OUT 앞에서도 같은 멈춤이 났다. 다만 local costmap이 기록되지 않아, 장애물 비용이 원인이 아니라는 것은 [추측]이다(3.2절).
4. 멈춘 구간은 0.15 m 전부터 느리게 다가왔다(3.3절).
5. 같은 controller 목록 · 순서의 칸 셋에서 `G` to_e3 5번 판이 반복해 섰다(3.4절).

### 4.2 [추측]
1. **옆 꼴 = GoalAngleCritic 국소 최소.** 목표가 옆 7 cm에 있으면 그쪽으로 가려면 1.4 rad쯤 돌아야 하고, 0.25 m 안에서 GoalAngle(3 × 평균 yaw 오차)이 GoalCritic(5 × 평균 거리, 최대 이득 ≈ 5 × 0.07)보다 커서 서 있기가 최적이다(12-02 B5 계산: 서 있기 0.381, 돌고-가고-되돌기 3.164). 모형도 잡음 방식과 관계없이 20/20 멈췄다(5절). once가 아니면 shim이 새 경로마다 0.15 m 앞 점 쪽으로 돌려 빠져나온다(12-02 B5 (라), `FG_e3side` 멈춤 0).
2. **앞 꼴 = 느리게 다가온 뒤 고정 잡음 행렬의 0 고정점에 빠짐.** GoalCritic만으로는 정면 6~10 cm 목표로 가는 쪽이 낫다(모형에서 정지 상태 시작도 1 s 안팎에 도착). 기록의 멈춤은 명령이 매끈하게 0으로 줄어 고정점에 수렴한 꼴이고, 판 번호가 반복된다. 모형은 이 고정점을 드물게 재현했다(5절). 다만 모형에서 잘 멈춘 자세가 기록에서 멈춘 자세와 같지 않아, 모형 밖의 요인(실제 local costmap의 높은 비용 칸, TimingShim · DelayCompShim 경로, Gazebo 바퀴의 작은 속도 응답)이 더 있을 수 있다. 모형에서는 기록 자세 450판 중 고정 잡음 10 · 매번 0판이 멈췄다(5절). 이 판단은 critic별 비용이나 최적 궤적 기록 없이는 확정할 수 없다.
3. 멈춤 직전의 이른 감속이 무엇에서 오는지(0.25~0.5 m 띠의 PathAlign · PathAngle · PreferForward와 GoalCritic의 교대, 또는 잡음 행렬)는 모른다.

### 4.3 확정하려면 무엇이 있어야 하나
- critic별 비용: Jazzy 1.3.13에 없다. 우리 쪽 critic 감싸개(각 critic의 `score()` 앞뒤 `data.costs` 차이를 주제로 내기) 또는 `CriticManager` 파생이 필요하다.
- `visualize: true`(최적 궤적 `optimal_path`, 표본 궤적 MarkerArray)와 local costmap(`/pode1/local_costmap/costmap`)을 bag에 넣는다. 시뮬에서만, 멈춤 판 전후 창만.
- 잡음 행렬 결정성: 같은 칸을 순서만 바꿔(또는 `regenerate_noises: true`로) 다시 돌려 5번 판 반복이 사라지는지 본다.

## 5. 모형 결과 (`scripts/mppi_goal_model.py`, numpy, 기록 아님)

- 옮긴 것: 고정 · 매번 잡음, 가속 제한 predict(속도 한계는 critic만, `motion_models.hpp:98-100`), 적분, gamma 항, softmax(온도 0.3), clip(`optimizer.cpp:279`), Savitzky-Golay, offset 1 명령, shift, GoalCritic · GoalAngleCritic · ConstraintCritic, CostCritic(월드 상자 연속 거리 근사). 값은 `G`(배치 500, 56 × 0.05 s).
- 뺀 것: 0.25 m 밖 경로 critic(그래서 0.25 m 안에서 시작), RotationShim · DelayCompShim, 실제 costmap, 라이다 잡음, 갱신 뒤 제어 시퀀스의 이웃 원소 사이 가속 제한(Nav2 1.3.13 `applyControlSequenceConstraints()`, 모형은 속도만 자름). numpy 난수라 실제 잡음 행렬과는 다르다. 이 빠진 가속 제한 때문에 모형의 멈춤 빈도와 고정 · 새로 뽑기 비교는 실제와 다를 수 있다.

출력: `model_summary.txt`(묶음), `model_synthetic.txt`, `model_states50.txt`, `model_gang025_xy.txt`, `model_gang006_xy.txt`.

| 시작 | 잡음 | 판 | 도착(0.05 m · yaw 0.12) | 10 s 멈춤 | 도착 최대 s |
|---|---|---|---|---|---|
| 합성 앞 꼴(정면 0.20 m · 0.06 m/s, 정면 0.085 m · 정지) × 20 시드 | 고정 | 40 | 40 | 0 | 2.45 |
| 〃 | 매번 | 40 | 40 | 0 | 1.85 |
| 기록 자세(oe3 to_e3가 0.25 m에 든 자세 · 명령, 멈춘 3 + 안 멈춘 6구간) × 50 시드 | 고정 | 450 | 440 | **10** (멈춘 끝 0.051~0.073 m) | 5.85 |
| 〃 | 매번 | 450 | 450 | **0** | 3.4 |
| 합성 옆 꼴(옆 7 cm, 머리 goal 방향, 정지) × 20 | 고정 | 20 | 0 | 20 | - |
| 〃 | 매번 | 20 | 0 | 20 | - |
| 옆 7 cm, 0.05 m 안이면 도착(끝 방향은 shim 몫), GoalAngle 문턱 0.25 × 10 | 고정 · 매번 | 10 · 10 | 0 · 0 | 10 · 10 | - |
| 〃, GoalAngle 문턱 0.06 | 고정 · 매번 | 10 · 10 | 2 · 0 | 4 · 10 | 12.7 · - |

- [추측] 고정 잡음 멈춤 10은 9가 `S_oe3` `G` 1번 판의 자세(기록에서는 안 멈춘 구간: 0.25 m에서 방향 0.262 · yaw 오차 −0.254 rad, 띠 시간 2.92 s), 1이 `G_oe3` `L1` 3번 판의 자세에서 났다. 기록에서 멈춘 자세가 모형에서도 잘 멈추는 것은 아니다. 모형이 보여 주는 것은 "고정 잡음이면 정면 목표 앞 0.05~0.07 m에서 명령 0의 고정점이 드물게(이 모형 2.2 %) 생기고, 매번 뽑으면 없어진다"는 것까지다. 기록의 앞 꼴 비율(`G` 계열 oe3 · e3_box 구간에서 0~1/20)과 크기는 비슷하다.
- [추측] 매번 뽑기는 도착 시각의 꼬리도 줄였다(최대 5.85 → 3.4 s).
- [추측] 옆 꼴은 잡음 방식과 관계없이 멈추고, GoalAngle 문턱을 낮춰도 거의 풀리지 않는다(GoalCritic만으로도 차동 구동은 옆 목표로 가는 "돌고-가기" 궤적을 거의 뽑지 못함).

## 6. 고칠 후보

| # | 후보 | 기대 효과 | 위험 |
|---|---|---|---|
| ① | `regenerate_noises: true` (G 칸) | 고정 잡음의 0 고정점에 머물지 않게 한다(앞 꼴). 판 번호 결정성도 없어져 칸 결과가 덜 치우친다 | 잡음 스레드가 하나 더 돈다(Pi 4 CPU, compute ms 재야 함). 명령이 조금 더 떨릴 수 있다. 옆 꼴에는 효과 없음(모형 20/20 멈춤) |
| ② | 옆 꼴: once를 쓰지 않는다(새 경로마다 shim이 다시 돌 수 있게), 또는 once라도 진행이 없으면 shim이 한 번 더 돌게 한다(코드) | once 아닌 `FG_e3side`는 같은 출발점에서 10 s 멈춤 0이었다(2.2절). 12-02 실물 once 아닌 판도 shim 회전으로 빠져나왔다 | once 아닌 설정은 12-02 실물에서 새 경로마다 끼어드는 제자리 회전(재개입)이 잦았다. 그 문제를 다시 가져온다 |
| (②') | GoalAngleCritic `threshold_to_consider` 0.25 → 0.06 | **모형에서 효과가 거의 없다**: 옆 7 cm에서 0.05 m 안에 든 것이 고정 잡음 2/10, 매번 잡음 0/10(0.25일 때 0/10 · 0/10, 5절). GoalCritic만으로도 차동 구동은 옆 목표로 가는 "돌고-가기" 궤적을 거의 뽑지 못한다 [추측] | 끝 방향 맞춤이 shim(0.05 m 안)에만 남는다. 권하지 않는다 |
| ③ | goal 근처 마무리(코드): DelayCompShim 또는 새 shim에서 목표 0.15 m 안 · 진행 없음 0.5 s면 RPP식 최소 접근(0.05 m/s, 충돌 검사 포함)으로 넘긴다 | 두 꼴 모두. RPP는 같은 자리에 3/3 도착했다(12-02 B1) | 새 코드 경로(충돌 검사 · 넘김 판정), 시험 범위가 넓어진다 |
| ④ | (기준 완화) MPPI 전용 goal checker를 두고 `xy_goal_tolerance` 0.05 → 0.08~0.10 | 6~10 cm 멈춤 대부분을 도착으로 끝낸다 | **허용치 완화**다. E-3 정지 정확도가 떨어진다(관제 허용 0.15 m보다는 작음). 0.19 m 멈춤은 못 막는다. 원인을 덮는다 |
| ⑤ | (완화책) progress checker `movement_time_allowance` 10 → 3 s | 앞 꼴은 끊기면 바로 다시 움직였으므로 멈춤이 10 s → 3 s로 줄 수 있다 | 원인은 그대로. 제자리 회전이 3 s 넘으면 끊긴다(회전은 0.05 m 움직임이 아님). 옆 꼴은 그대로 |

## 7. 시험 칸 초안 (기준은 판 전에 따로 커밋)

- 장면: `oe3`(O_OUT ↔ E-3, 앞 꼴), `e3_side`(옆 5 · 7 · 9 cm, once와 once 아님 둘 다, 옆 꼴).
- 비교 줄: `oe3`는 `G`(지금), `G_regen`(①), RPP(`FollowPathGoal`, 기준). `e3_side`는 `G_S_once`(지금 once), `G`(once 아님, ②), `G_S_once_regen`(① 효과가 옆 꼴에 없는지 확인). ③은 구현 뒤 따로.
- 판 수: `oe3` 줄마다 30판(60구간). 지금 `G`의 앞 꼴 멈춤이 칸마다 20구간 중 0~1이라 20구간으로는 0과 1을 가르지 못한다. `e3_side` 줄마다 10판 × 출발 3(30구간).
- 판 번호 결정성 대책: 줄 순서를 칸마다 섞거나(두 칸, 순서 반대), 칸 사이에 controller 목록을 바꾸지 않는다. 판정은 두 칸 합산.
- 지표: 10 s 넘는 멈춤 수(`stall_far_s` > 10 또는 BLOCKED), 0.06~0.20 m 띠 시간(가운데 · p95 · 5 s 넘는 수), 구간 시간, 끝 위치 · yaw 오차, 끝 제자리 회전 시간, 접촉, compute ms p50 · p95 · > 50 ms 수, 시간 초과.
- 기록 추가: local costmap, `optimal_path`(visualize), 멈춘 구간만 critic별 비용(4.3절 감싸개가 있으면).
- 판정 문턱 후보: 10 s 멈춤 0(두 장면 합산), 띠 시간 p95 ≤ 3 s, 구간 시간 평균 ≤ `G` + 2 SE, 끝 yaw 오차 ≤ 0.12 rad 비율 100 %, 접촉 0, compute p95 ≤ `G` × 1.2.

## 8. 못 한 것

- 정착 · noshim 칸의 bag은 집 PC에만 있어 멈춤 창 명령 · 믿은 자세를 다시 뽑지 못했다(정착은 README 6절 표만 씀, noshim은 판 번호 · 끝 오차만).
- critic별 비용, local costmap, 최적 궤적은 기록에 없다(1절, 4.3절).
- 12-02 실물 bag은 다시 읽지 않고 커밋된 분석을 옮겼다.
- 모형은 0.25 m 밖 경로 critic과 shim을 옮기지 않았고, 잡음은 numpy 난수라 실제 판의 잡음 행렬을 재현하지 않는다.

## 9. 다시 만들기

```bash
R=results/2026-12-04/mppi_e3_stall; S=~/ros2camp/podedrive_ws/mppi_0b6_2026-12-03/sim; W=sim/fleet_gz_sim/worlds/arena_v7.sdf
D=docs/mppi_sim_tune_2026-12-02
python3 $R/scripts/e3_stall_table.py --root $S --cells S_oe3 G_oe3 G_e3box N_oe3 N_e3box M_odom30 FG_e3box FG_e3side FG_e3side_once \
  --world $W --scen oe3=$D/oe3.yaml e3_box=$D/e3_box.yaml e3_side=$D/e3_side.yaml --out $R/stall_table_0b6.json > $R/stall_table_0b6.txt
python3 $R/scripts/compare.py $R/stall_table_0b6.json > $R/compare.txt
# ROS 환경(source /opt/ros/jazzy/setup.bash)에서
python3 $R/scripts/stall_belief.py --table $R/stall_table_0b6.json --root $S --cells S_oe3 G_oe3 N_e3box --out $R/stall_belief_0b6.json
python3 $R/scripts/settle_positions.py --world $W > $R/settle_positions.txt
# noshim csv는 git show origin/exp/mppi-noshim-2026-12-03:results/2026-12-03/mppi_noshim/sim/<칸>/noshim_legs.csv 로 꺼내 넘긴다
python3 $R/scripts/stall_repeats.py ST_oe3_v1=results/2026-12-04/mppi_settle/sim_v1/ST_oe3/settle_legs.csv \
  ST_oe3_v2=results/2026-12-04/mppi_settle/sim_v2/ST_oe3/settle_legs.csv ST_e3box_v2=results/2026-12-04/mppi_settle/sim_v2/ST_e3box/settle_legs.csv \
  NS_oe3=<꺼낸 csv> NS_e3box=<꺼낸 csv> S_oe3=results/2026-12-03/mppi_0b6/sim/S_oe3/tune_legs.csv \
  G_oe3=results/2026-12-03/mppi_0b6/sim/G_oe3/tune_legs.csv G_e3box=results/2026-12-03/mppi_0b6/sim/G_e3box/tune_legs.csv \
  FG_e3box=results/2026-12-03/mppi_0b6/final/FG_e3box/tune_legs.csv > $R/stall_repeats.txt
W=sim/fleet_gz_sim/worlds/arena_v7.sdf
python3 $R/scripts/mppi_goal_model.py --world $W --seeds 20 --cost --out $R/model_synthetic.json > $R/model_synthetic.txt
python3 $R/scripts/mppi_goal_model.py --world $W --seeds 50 --cost --states $R/stall_table_0b6.json --ok_n 6 --out $R/model_states50.json > $R/model_states50.txt
python3 $R/scripts/mppi_goal_model.py --world $W --seeds 10 --cost --gang_th 0.25 --xy_only --out $R/model_gang025_xy.json > $R/model_gang025_xy.txt
python3 $R/scripts/mppi_goal_model.py --world $W --seeds 10 --cost --gang_th 0.06 --xy_only --out $R/model_gang006_xy.json > $R/model_gang006_xy.txt
python3 $R/scripts/model_summary.py $R/model_synthetic.json $R/model_states50.json $R/model_gang025_xy.json $R/model_gang006_xy.json > $R/model_summary.txt
```
