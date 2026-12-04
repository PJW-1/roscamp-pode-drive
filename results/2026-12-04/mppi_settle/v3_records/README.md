# 정착 v3 기록 분석 (12-04 저녁, 학원 PC 세션 ros2camp-f7, 새 Gazebo 판 없음)

- 일: 저녁 계획 3번의 두 번째 부분. (a) `ST_oe3` to_oout 2번 판의 22 s 멈춤이 정착 중 MPPI 출력을 버려 warm start가 어긋난 탓인가. (b) 주기 놓침(`G_settle_v3` 15 / 20, `G` 5 / 20)이 compute 50 ms 안인데 controller 주기의 어디에서 늦나.
- 브랜치 `exp/mppi-settle-v3-2026-12-04`. 판정 기준 문서 `docs/mppi_settle_v3_criteria_2026-12-04.md`는 건드리지 않았다. 새 판이 없으므로 판정도 없다. v3 판정(**미달**)은 `../README_v3.md` 그대로다.
- 자료(git 밖, 학원 PC): v3 칸 `~/gz_runs/mppi_settle_v3_2026-12-04/sim/`(구간 json, bag, launch 로그). 비교용으로 [다] G_fwd 칸 `~/ros2camp/podedrive_ws/mppi_fwd_2026-12-04/sim/`을 읽기만 했다.
- 도구: `v3_records.py`(이 폴더). 숫자는 모두 그 출력 `v3_records.json`에서 왔다. 다시 내려면 `python3 v3_records.py --extra-root ~/ros2camp/podedrive_ws/mppi_fwd_2026-12-04/sim`.
- 소스: Nav2 Jazzy 1.3.13(설치 `ros-jazzy-nav2-controller 1.3.13`, 소스 사본 `/tmp/claude-1000/s/505263020901/scratchpad/nav2src/nav2`, 태그 1.3.13). 아래 `파일:줄`은 그 사본 기준이다.

## 0. 결론

- **(a)** [확정] 22 s 멈춤은 MPPI가 reset된 뒤에도 정착 없이 10 s 더 이어졌다. 정착이 버린 MPPI 출력이 남긴 warm start 어긋남(제어열)은 reset으로 지워진다. 그러니 그 어긋남 자체가 뒤 10 s를 이어 간 것은 아니다. 다만 정착이 첫 멈춤을 촉발했고, 그 사이 생긴 다른 상태(로봇 자리, 받은 경로)가 reset 뒤 멈춤을 이어 갔을 가능성은 배제하지 못한다 [추측, 2.4절]. 넘김 전체로 보면, 정착 뒤 느린 출발은 정착한 넘김 42개 가운데 이 판 1개였다. `G`의 넘김에서는 86개 가운데 2개였다.
- **(b)** 놓친 주기 24개를 경고 직전 명령의 갈래로 가르면 RotationShim 회전 20, MPPI 4다. 벽시계 → sim 변환 오차 창 안에서 갈래가 하나로 갈리는 것만 세면 14개이고, 그중 13개가 구간 시작의 RotationShim 회전 주기다(구간 시작 0.37 ~ 3.24 s, 그 구간의 첫 넘김보다 0.5 s 넘게 앞) [확정, 변환 오차 가정 아래, 3.2절]. 회전 주기에는 RotationShim이 안쪽 controller를 부르지 않으므로 TimingShim · DelayCompShim(정착 코드) · MPPI가 돌지 않는다 [확정, 소스]. 그러니 적어도 이 13개는 정착 계산 때문에 늦은 것이 아니다. RotationShim이 없는 RPP는 오늘 이 PC의 네 칸 80구간에서 놓침이 0이다 [확정]. 무엇이 늦는지는 새 판 없이 가를 수 없다. 후보는 RotationShim이 "지금" 시각으로 찍은 점을 tf로 변환하며 기다리는 시간이다 [추측, 3.4절].
- `G_settle_v3`이 `G`보다 놓침이 많은 까닭은 모른다. oe3 회전 주기만 세면 13 대 4이고(갈래가 분명한 것만 8 대 4), 회전 노출 시간 비로 본 한쪽 이항 확률은 0.004(갈래 분명한 것만, 같은 선택의 노출로 0.16)다 [확정, `rot_test`]. 갈래 분명한 사건만 보면 우연으로도 설명된다. 같은 PC에서 뒤에 돈 [다] 칸에서는 MPPI 80구간에 놓침이 5개뿐이었고 회전 주기 몰림도 없었다 [확정, 3.3절].

## 1. 판 조건 (원 칸, 새로 돌리지 않음)

- 학원 PC, 도메인 77, 칸 시작 14:45(판정에 쓴 세 번째 시작, 코드 `d6f1a0a9`). 칸마다 controller당 20구간이다. 120구간 모두 실시간 비 ≥ 0.9였고 버린 판 · 보충 판은 없다(`../README_v3.md` 2절).
- 같은 시각에 이 PC에서 실물 판(관제 · RViz)이 함께 돌았다(계획 4번 조건).

## 2. (a) oe3 to_oout 2번 판의 22 s 멈춤

### 2.1 시간 순서

구간: 출발 E-3 (0.612, 0.249, yaw −0.70)에서 이어 달림(`chained`, 순간 이동 없음), goal O_OUT (0.18, 0.62). 시각은 구간 시작부터의 sim 시간이다.

| 시각 s | 일 | 근거 |
|---|---|---|
| 0.0 ~ 3.6 | RotationShim 제자리 회전, 명령 75개, vx 0, \|w\| 평균 0.761 | [확정] `segments.정착 전 회전` |
| 3.69 ~ 4.06 | 정착 1번(0.37 s). yaw 2.919 → 2.668, 자리 그대로 (0.612, 0.249) | [확정] `stall_leg.settles` |
| 4.07 ~ 5.07 | 정착 직후 1 s: vx 평균 0.010, 최대 0.026, 0.009 m 움직임 | [확정] `segments.정착 직후 1 s` |
| 5.0 ~ 10.0 | vx 평균 −0.005, 최대 0.020, 0.026 m | [확정] `segments.첫 멈춤` |
| 10.15 | progress checker "Failed to make progress" → FollowPath 실패 1 | [확정] launch 로그 85행, `stall_leg.events` |
| 10.5 ~ 20.0 | 다시 받은 goal에서도 vx 평균 −0.003, 최대 0.012, 0.028 m. 그 사이 정착 없음(이 구간의 정착은 1번) | [확정] `segments.reset 뒤 멈춤`, `sim_v3/ST_oe3/settle_legs.csv` `settle_n` 1 |
| 20.29 | 실패 2 | [확정] 89행 |
| 20.36 | 전역 costmap의 "KeepoutFilter: New filter mask arrived"(이 칸 로그에 이 한 줄뿐) | [확정] 91행 |
| 22.08 | 새 경로: 첫 점 (0.55, 0.275), 로봇 앞에서 시작(`behind_m` +0.008) | [확정] `stall_leg.plans` |
| 21.0 ~ 25.0 | vx 평균 0.118, 0.448 m 달림 | [확정] `segments.둘째 reset 뒤` |

### 2.2 실패 뒤에 무엇이 지워지나 (소스 · 행동 트리)

- [확정] goal이 끝나면(성공 · 실패) controller_server가 `publishZeroVelocity()`에서 로드된 모든 controller의 `reset()`을 부른다(`nav2_controller/src/controller_server.cpp:779-799`).
- reset은 RotationShim(`nav2_rotation_shim_controller.cpp:406-411`) → TimingShim(`pode/pode_timing_shim/src/timing_shim.cpp:155`) → DelayCompShim(`pode/pode_delay_comp/src/delay_comp_shim.cpp:358`) → MPPI로 넘어간다.
- MPPI는 `Optimizer::reset`(`nav2_mppi_controller/src/optimizer.cpp:138-160`)에서 제어열을 0으로 만들고, 잡음을 새로 뽑는다(`noise_generator.cpp:76-95`). reset은 goal 끝 말고도 optimizer fallback(모든 궤적이 실패한 주기)에서 불린다(`optimizer.cpp:212`, 53 세션이 짚음). 이 판의 launch 로그에는 "Optimizer fail" 줄이 없다.
- [확정] 행동 트리(`pode/pode_nav_config/bt/navigate_to_pose_w_replanning_and_recovery_goal.xml`)에서 FollowPath 첫 실패 뒤에는 국소 costmap만 지우고 다시 따른다(34-40행). 두 번째 실패 뒤에는 복구 가지에서 국소 · 전역 costmap을 함께 지운다(52-53행).
- 그러니 10.15 s 실패 뒤에는 MPPI 제어열 · 잡음 · 국소 costmap이 모두 새것이었는데도 10 s를 더 섰다 [확정]. 20.29 s 실패 뒤 전역 costmap까지 지우고 새 경로를 받자 곧바로 달렸다 [확정].

### 2.3 정착 뒤 느린 출발이 흔한가 (넘김 전체)

넘김 = RotationShim 회전 · 정착 명령 다음 첫 MPPI 명령. goal에서 0.25 m보다 먼 넘김만 세고, 넘김 뒤 vx ≥ 0.05 m/s 명령이 나올 때까지 걸린 시간을 쟀다.

| 칸 / controller | 정착한 넘김 (수, 2 s 넘게 느린 출발) | 정착 없는 넘김 (수, 느린 출발) |
|---|---|---|
| `ST_oe3` `G_settle_v3` | 20, **1**(to_oout 2번 판) | 3, 3(모두 같은 2번 판, 멈춘 동안의 재개입) |
| `ST_oe3` `G` | - | 47, 2(to_oout 7번 4.46 s, 8번 3.14 s) |
| `ST_e3box` `G_settle_v3` | 22, 0 | 5, 0 |
| `ST_e3box` `G` | - | 39, 0 |

- [확정] 정착 뒤 느린 출발은 42개 가운데 1개다(`start_delay`). 정착이 출발을 자주 늦춘다는 근거는 이 칸에 없다.

### 2.4 경로 모양

- [확정] 멈춘 동안 컨트롤러가 들고 있던 경로(7.08 s 도착, 22.08 s까지 바뀌지 않음)는 로봇 뒤 0.031 m에서 시작한다. 첫 점이 (0.625, 0.225)이고 남쪽 (0.612, 0.192)까지 내려갔다가 북서쪽으로 돈다. 5.02 s 경로도 0.032 m 뒤에서 시작했다. 첫 경로(0.01 s)는 0.021 m 뒤였고, 첫 몇 점이 (0.58, 0.24)와 (0.59, 0.24) 사이를 오간다.
- [확정] 하지만 "앞쪽 0.15 m 안의 경로 점이 로봇 진행 방향으로 0.025 m 넘게 뒤에 있는 경로"는 서지 않은 구간에도 흔하다. 넘김 뒤에 그런 경로를 받은 구간은 `ST_oe3` `G` 9, `G_settle_v3` 10, `ST_e3box` `G` 9, `G_settle_v3` 11이다(`back_plan`, 대부분 to_e3 끝 접근). 그래서 경로 모양만으로 이 멈춤을 설명할 수 없다.
- [추측] 정착 → 첫 머뭇거림 → 그 사이 받은 경로(5.02 · 7.08 s, 로봇 뒤에서 시작)와 뒤로 밀린 자리(0.612 → 0.624 m) 같은 간접 사슬은 이 기록으로 배제하지 못한다. warm start 어긋남 자체(제어열)는 reset에서 지워졌다는 것만 확정이다.
- [추측] 이 자리와 이 경로에서 MPPI가 거의 0인 명령에 머무는 국소 최솟값에 빠졌다. `G`의 목표 앞 멈춤과 같은 꼴이다. 국소 costmap · 제어열 · 잡음을 바꿔도 풀리지 않았고, 전역 costmap을 지우고 다시 계획한 새 경로에서 풀렸다. 전역 costmap에 남은 무엇이 경로를 바꿨는지는 이 기록으로 알 수 없다.

### 2.5 못 한 것

- MPPI 안의 제어열은 기록하지 않았다. 그래서 정착이 끝난 순간 warm start가 실제 명령과 얼마나 어긋났는지는 재지 못했다.

## 3. (b) 주기 놓침이 어디서 나나

### 3.1 경고가 뜻하는 것 (소스)

- [확정] controller_server의 주기 대기는 벽시계 `rclcpp::WallRate`다(`controller_server.cpp:503`). 놓침 경고에 찍히는 "Current loop rate"는 sim 시간 `this->now()`로 잰 그 주기의 계산 시간에서 나온다(543-548행). 그 계산 시간에는 `isCurrent` 대기(525-532행), `updateGlobalPath`, `isGoalReached`, `computeAndPublishVelocity`가 들어간다. 경고는 계산과 명령 발행이 끝난 뒤 주기 대기에서 찍힌다.
- [확정] 놓친 주기 24개 가운데 22개의 sim 계산 시간은 24 ~ 48 ms다. 나머지 둘(148 · 192 ms)은 progress 실패 직후 주기다(`events`). ±0.15 s 안에 compute 기록(TimingShim, 벽시계)이 있던 8개 주기에서 compute 최대는 1.87 ~ 9.42 ms였다. sim 계산 시간과 벽시계 compute는 다른 시계이므로, 그 차이는 그 주기의 실시간 비가 1 이하이고, ±0.15 s 안에서 고른 compute에 그 주기의 것이 들어 있을 때만 TimingShim 바깥 시간의 하한이다(`cyc_minus_compute_ms`) [추측].

### 3.2 단계별 사건

- 벽시계 경고 시각을 구간의 `wall_t0` · `wall_t1`과 `t_start` · `t_end` 사이 비례로 sim 시간에 옮기고, 그 시각 직전 마지막 명령(그 주기가 낸 명령)의 갈래를 단계로 삼았다.
- 구간 안 실시간 비가 구간 평균에서 ±10 % 안이라고 보고, 오차 창 ±max(0.1 s, 0.1 × 구간 시작부터 지난 시간)에서 실제 경고 시각이 어디든 직전 명령의 갈래가 같을 때(창 왼쪽 끝 직전 명령부터 오른쪽 끝까지 갈래가 하나)만 "갈래 분명"으로 셌다. 이 ±10 %는 가정이다(bag이 sim 시간으로 기록돼 벽시계와 맞출 근거가 없음).

| 칸 | controller | 구간 판 | 시각 s | 첫 넘김 s | sim 주기 ms | 단계 | 갈래 분명 | compute 최대 ms |
|---|---|---|---|---|---|---|---|---|
| `ST_oe3` | `G_settle_v3` | to_e3 0 | 1.69 | 4.15 | 24.0 | RotationShim 회전 | 예 | - |
| `ST_oe3` | `G_settle_v3` | to_oout 1 | 0.55 | 4.16 | 40.0 | RotationShim 회전 | 예 | - |
| `ST_oe3` | `G_settle_v3` | to_e3 2 | 2.74 | 4.22 | 48.0 | RotationShim 회전 | 예 | - |
| `ST_oe3` | `G_settle_v3` | to_e3 2 | 3.08 | 4.22 | 40.0 | RotationShim 회전 | 예 | - |
| `ST_oe3` | `G_settle_v3` | to_oout 2 | 1.45 | 4.09 | 44.0 | RotationShim 회전 | 예 | - |
| `ST_oe3` | `G_settle_v3` | to_oout 2 | 10.33 | 4.09 | 148.0 | MPPI | 아니오 | 6.8 |
| `ST_oe3` | `G` | to_oout 2 | 1.56 | 3.76 | 40.0 | RotationShim 회전 | 예 | - |
| `ST_oe3` | `G_settle_v3` | to_e3 4 | 9.63 | 4.15 | 44.0 | RotationShim 회전 | 아니오 | - |
| `ST_oe3` | `G_settle_v3` | to_oout 4 | 3.75 | 4.19 | 32.0 | RotationShim 회전 | 아니오 | 9.42 |
| `ST_oe3` | `G` | to_oout 4 | 18.62 | 3.7 | 192.0 | MPPI | 아니오 | 2.46 |
| `ST_oe3` | `G_settle_v3` | to_oout 5 | 0.52 | 4.34 | 40.0 | RotationShim 회전 | 예 | - |
| `ST_oe3` | `G` | to_oout 6 | 0.37 | 3.78 | 40.0 | RotationShim 회전 | 예 | - |
| `ST_oe3` | `G` | to_oout 6 | 2.03 | 3.78 | 44.0 | RotationShim 회전 | 예 | - |
| `ST_oe3` | `G_settle_v3` | to_e3 6 | 2.59 | 4.26 | 40.0 | RotationShim 회전 | 예 | - |
| `ST_oe3` | `G_settle_v3` | to_oout 6 | 0.44 | 4.22 | 36.0 | RotationShim 회전 | 예 | - |
| `ST_oe3` | `G` | to_oout 7 | 3.24 | 3.78 | 32.0 | RotationShim 회전 | 예 | - |
| `ST_oe3` | `G_settle_v3` | to_oout 7 | 13.59 | 4.24 | 44.0 | RotationShim 회전 | 아니오 | - |
| `ST_oe3` | `G_settle_v3` | to_oout 7 | 19.12 | 4.24 | 48.0 | RotationShim 회전 | 아니오 | 4.59 |
| `ST_oe3` | `G_settle_v3` | to_oout 8 | 3.61 | 4.12 | 40.0 | RotationShim 회전 | 아니오 | 1.87 |
| `ST_oe3` | `G_settle_v3` | to_e3 9 | 4.23 | 4.22 | 48.0 | MPPI | 아니오 | 4.67 |
| `ST_e3box` | `G_settle_v3` | to_e3 4 | 9.91 | 4.26 | 48.0 | RotationShim 회전 | 아니오 | - |
| `ST_e3box` | `G` | to_oout 4 | 3.53 | 3.56 | 44.0 | RotationShim 회전 | 아니오 | 3.3 |
| `ST_e3box` | `G_settle_v3` | to_oout 8 | 1.48 | 3.91 | 40.0 | RotationShim 회전 | 예 | - |
| `ST_e3box` | `G_settle_v3` | to_oout 8 | 6.31 | 3.91 | 48.0 | MPPI | 예 | 3.17 |

- [확정, 위 가정 아래] 갈래가 분명한 14개 가운데 13개가 RotationShim 회전이고, 모두 구간 시작 0.37 ~ 3.24 s, 곧 그 구간의 첫 넘김(3.56 ~ 4.34 s)보다 앞이다. 회전 주기에서는 RotationShim이 안쪽 controller를 부르지 않는다. 회전 명령은 `nav2_rotation_shim_controller.cpp:210-238`에서 내고 돌아가며, 안쪽 controller는 257행에서만 부른다. 회전하는 동안 `path_updated_`가 참으로 남아 매 주기 경로 점을 다시 고르고 변환한다(243 · 251행에서만 거짓이 됨). 정착 코드는 DelayCompShim 안에 있으니 이 13개 주기에서 돌지 않았다.
- 갈래가 분명하지 않은 10개(구간 중간 재개입 회전 근처, 넘김 경계, 실패 직후)는 단계를 확정하지 않는다.
- 회전 명령은 구간 시간의 39 ~ 51 %, 정착 명령은 `G_settle_v3`에서 4 ~ 5 %다(`baseline.rot_frac` · `settle_frac`).

### 3.3 다른 칸과 견줌

| 원자료 | 칸 | controller | 구간 | 구간 s | 회전 s | 놓침 (단계별) | 그중 갈래 분명 |
|---|---|---|---|---|---|---|---|
| 정착 v3 | `ST_e3box` | `FollowPathGoal`(RPP) | 20 | 206.1 | 0.0 | 0 | 0 |
| 정착 v3 | `ST_e3box` | `FollowPathMPPI_G` | 20 | 236.0 | 119.9 | RotationShim 회전 1 | 0 |
| 정착 v3 | `ST_e3box` | `FollowPathMPPI_G_settle` | 20 | 228.3 | 100.4 | RotationShim 회전 2, MPPI 1 | RotationShim 회전 1, MPPI 1 |
| 정착 v3 | `ST_oe3` | `FollowPathGoal`(RPP) | 20 | 197.5 | 0.0 | 0 | 0 |
| 정착 v3 | `ST_oe3` | `FollowPathMPPI_G` | 20 | 242.1 | 118.5 | RotationShim 회전 4, MPPI 1 | RotationShim 회전 4 |
| 정착 v3 | `ST_oe3` | `FollowPathMPPI_G_settle` | 20 | 221.0 | 86.6 | RotationShim 회전 13, MPPI 2 | RotationShim 회전 8 |
| [다] G_fwd | `FW_e3box` | `FollowPathGoal`(RPP) | 20 | 209.3 | 0.0 | 0 | 0 |
| [다] G_fwd | `FW_e3box` | `FollowPathMPPI_G` | 20 | 262.8 | 129.7 | 0 명령 1 | 0 |
| [다] G_fwd | `FW_e3box` | `FollowPathMPPI_G_fwd` | 20 | 244.3 | 128.1 | 0 | 0 |
| [다] G_fwd | `FW_oe3` | `FollowPathGoal`(RPP) | 20 | 195.4 | 0.0 | 0 | 0 |
| [다] G_fwd | `FW_oe3` | `FollowPathMPPI_G` | 20 | 255.4 | 116.2 | 0 명령 2, MPPI 1 | 0 |
| [다] G_fwd | `FW_oe3` | `FollowPathMPPI_G_fwd` | 20 | 226.0 | 106.1 | 0 명령 1 | 0 |

- [확정] RPP(`FollowPathGoal`, RotationShim 없이 RPP 바로, `pode/pode_nav_config/README.md:20`)는 네 칸 80구간에서 0이다. RPP도 제자리 회전을 하므로, 제자리 회전 자체가 놓침을 부르는 것은 아니다.
- [확정] oe3 회전 주기의 13 대 4는 회전 노출 시간(86.6 대 118.5 s) 비로 본 한쪽 이항 확률 0.004다. 갈래 분명한 8 대 4는 같은 선택의 노출(그 시각에 경고가 나면 갈래 분명한 회전으로 갈릴 회전 명령 시간, 69.5 대 74.9 s)로 0.16이다. e3_box는 2 대 1이 0.434, 1 대 0이 0.489다(`rot_test`). 회전 주기에는 정착 코드가 돌지 않으므로 정착 계산 탓으로는 설명되지 않는다.
- [확정] 같은 PC에서 뒤에 돈 [다] 칸에서는 MPPI 80구간에 놓침이 5개이고, 갈래가 분명한 것은 없다.
- [추측] 칸이 돈 시각의 PC 부하(실물 판이 함께 돈 시간대) 차이가 놓침 수를 좌우했을 수 있다. 구간 순서(ABBA)와 부하가 겹친 정도는 기록이 없어 가르지 못했다.

### 3.4 RotationShim 바깥 시간의 후보 (확인 못 함)

- [확정, 소스] RotationShim은 새 경로를 받았을 때와 회전 중에 경로 점을 고르고, 그 점에 `clock_->now()`(sim 시간)를 찍는다(`nav2_rotation_shim_controller.cpp` `getSampledPathPt`). 그리고 `nav2_util::transformPoseInTargetFrame`으로 기본 제한 시간 0.1 s를 주고 base 좌표로 바꾼다(`nav2_util/include/nav2_util/robot_utils.hpp:59-63`, `robot_utils.cpp:42-53`).
- [추측] 그 시각의 tf가 아직 버퍼에 없으면 tf2가 제한 시간 안에서 기다린다. sim의 odom · tf는 30 Hz(`sim_odom_hz 30`, `sim_v3` 칸 인자)이므로 한 번 기다리면 최대 약 33 ms다. 놓친 주기의 sim 계산 시간 24 ~ 48 ms와 맞는다. RPP는 이 변환을 하지 않는다. 확인하려면 새 판이 필요하다(5절).

## 4. 2번 일(regenerate_noises)과 이어지는 사실 (f8 세션에 전함)

- [확정, 소스] MPPI 잡음은 xtensor의 기본 엔진으로 뽑는다. 그 엔진은 `static std::mt19937 mt;`이고 시드를 주지 않는다(`/usr/include/xtensor/xrandom.hpp:252-256`). nav2_mppi_controller 안에 시드 호출은 없다. regenerate_noises false여도 reset 때마다(2.2절) 잡음을 새로 뽑는다.
- [추측] 그래서 한 controller_server 프로세스에서 k번째 goal이 받는 잡음은 그 앞에 끝난 goal 수로 정해진다. 같은 controller 목록 · 순서와 같은 앞선 실패 수라면 같은 판 번호가 같은 잡음을 받는다. v1 · v2 `ST_oe3`의 `G` 5번 · `G_settle` 9번 판, v2 `ST_e3box`의 `G` to_e3 5번 판(`sim_v2/ST_e3box/settle_legs.csv` `stall_far_s` 11.41)이 같은 판 번호에서 선 것과 맞는다. v3 `ST_oe3`는 to_oout 2번 판의 실패 두 번으로 뒤 판의 잡음이 밀렸고, `G` 5번 판은 서지 않았다.
- 53 세션의 관측 [53 확정, 그쪽 stall_table.txt · fwd_legs.csv]: [다] `FW_oe3` · `FW_e3box`는 controller 목록과 순서(RPP, G, G_fwd)가 같고 두 칸 모두 실패 구간이 0이었다. `G`는 두 칸 모두 to_oout 3 · 8번에서 섰고, `G_fwd`도 `FW_oe3` to_oout 8번에서 섰다. "같은 판 번호 = 같은 잡음" 해석과 어긋나지 않는다 [추측]. 잡음이 다시 뽑히는 때에는 optimizer fallback reset(`optimizer.cpp:212`)도 있어, 로그로 세지 못하는 몫이 남는다.

## 5. 자리 비움 중 정한 것

- 경로 모양 판별식을 바꿨다. 처음에는 "경로 첫 0.05 m 방향과 0.30 m 방향의 각 차 > 90°"로 셌는데, 멈춘 판의 경로(69 ~ 85°)를 잡지 못했다. 그래서 "앞쪽 0.15 m 안의 점이 로봇 진행 방향으로 0.025 m 넘게 뒤"로 바꿨다. 바꾼 판별식도 서지 않은 구간에서 흔해 결론(2.4절)은 "경로 모양만으로 설명 못 함"이다. 이것은 탐색 분석의 정의다. 판정 기준은 바꾸지 않았다.
- 놓침 시각의 벽시계 → sim 변환은 구간 평균 비례로 했다. bag이 sim 시간으로 기록돼 더 나은 대응을 만들 수 없었다. 변환 오차는 "구간 안 실시간 비가 평균 ±10 % 안"이라고 가정했고, 그 창 안에서 단계가 하나로 갈리는 사건만 확정으로 셌다.
- Codex 검토(1회)에서 맞는 지적 다섯을 고쳤다: 단계 개수 합계, 단계 판정에 쓴 명령(경고 다음 명령 → 경고 직전 명령)과 변환 오차, 시계가 다른 값의 차를 하한이라 쓴 것, 이항 노출 시간(회전 + 정착 → 회전만), 간접 영향을 배제하지 못한다는 점. 고친 뒤 숫자는 모두 다시 낸 `v3_records.json`에서 왔다. 짧은 재검토(2회차)의 맞는 지적 넷도 고쳤다: 오차 창 왼쪽 끝 직전 명령, 갈래 분명 사건의 이항 노출, 하한 조건에 compute 포함 조건, 반올림한 값으로 낸 노출.
- [다] 칸 원자료는 다른 세션의 것이다. 읽기만 했고 아무것도 쓰지 않았다.

## 6. 사용자가 정할 것 (다음 판 제안, 돌리지 않음)

1. (b) 확인 판: TimingShim을 RotationShim 바깥에 한 겹 더 씌워 RotationShim을 포함한 시간을 재는 연기 판 한 칸(설정만 바꿈, 코드 변경 없음). 또는 sim odom을 50 Hz로 올려 놓침이 줄어드는지 본다. 두 가지 모두 판정에 쓰지 않는 확인 판이다.
2. (a): MPPI 제어열을 기록하는 디버그 출력이 있어야 warm start 어긋남 크기를 잴 수 있다. 정착 동안 MPPI를 부르지 않거나 정착 끝에 MPPI를 reset하는 안은 코드 변경이다. v3 미달의 주된 멈춤(목표 앞)과 관계가 확인되지 않았으므로 지금은 권하지 않는다.
3. 실물: 이 분석으로 `../README_v3.md` 0.4절 제안("오늘 저녁 실물에 올리지 않음")은 바뀌지 않는다.
