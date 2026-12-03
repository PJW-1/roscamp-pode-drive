# MPPI 0b-9 ①: RotationShim 없는 G (`G_noshim`) 시뮬 칸 기준 (2026-12-03 밤, 칸을 돌리기 전)

- 이 문서는 Gazebo 칸을 돌리기 전에 커밋한다. 결과를 본 뒤에는 3 · 4 · 5절(지표 정의, 판정, 칸)을 바꾸지 않는다. 돌리는 도중에 실행 방법이 달라지면 8절에 까닭과 함께 덧붙인다.
- 출처: Drive `MPPI_실물적용_계획` 0b-9 ①(사용자 21:02 "계획 작업에 추가"), 앞 기준 `docs/mppi_0b6_time_rule_2026-12-03.md`(5.3절 G 칸), 설계 `docs/mppi_delay_comp_design_2026-12-03.md`, 결과 `results/2026-12-03/mppi_0b6/delay_comp_G.md` · `real_plan/README.md` 9절(분석 A).
- 브랜치 `exp/mppi-noshim-2026-12-03`(바탕 `exp/mppi-0b6-2026-12-03` `642a6ac2`). main에 합치지 않는다. 실물 · 배포는 이 문서의 범위 밖이다.

## 1. 왜 하나

- [확정] `G`(RotationShim → TimingShim → DelayCompShim → MPPI)는 시뮬 `G_oe3`에서 재개입을 5.60 → 1.12 s/구간으로 줄였다(`results/2026-12-03/mppi_0b6/delay_comp_G.md` 2절). 실물 확인 판에서도 8.3 → 2.9 s/구간으로 줄었다. 그러나 실물 구간 평균은 RPP 12.3 s, `G` 16.4 s로 약 4 s 느리다(`real_plan/README.md` 2절).
- [확정] 실물 E-3 방향의 느린 몫은 가운데 재개입 · 멈춤과 끝 회전이다. 재개입이 시작될 때마다 로봇 방향과 앞 0.10 m 경로 방향이 0.25 rad 넘게 어긋났고, 부호가 번갈아 바뀌었다(`real_plan/README.md` 9절). 이 어긋남마다 RotationShim이 로봇을 세우고 제자리에서 돌렸다.
- [추측] RotationShim을 빼면 MPPI가 작은 어긋남을 달리면서 고치므로 멈춤이 사라진다. 11-21 · 12-02의 "MPPI 혼자서는 큰 방향 오차에서 거의 돌지 못한다"(`pode/pode_nav_config/params/nav2_params.yaml` `FollowPathMPPI` 주석)는 지연 보상이 없을 때의 관찰이다. 지연을 모르는 것이 그 실패의 원인 중 하나일 수 있다.
- 그래서 RotationShim만 뺀 `G_noshim`을 시험하고, 지연 보상까지 끈 `L1_noshim`을 대조로 둔다. 넘김이 없어지므로 재개입 대신 큰 회전 시간 · 회전 끝 지나침 · 경로 대비 방향 어긋남 · 멈춤 · 구간 시간 · 접촉을 본다.

## 2. 후보

| controller | 사슬 | 지연 보상 | 뜻 |
|---|---|---|---|
| `FollowPathMPPI_G_noshim` | TimingShim → DelayCompShim → MPPI L1 | 켬(d 0.055 s, τ 0.065 s, 나이 켬) | 시험 후보. `G`에서 RotationShim만 뺐다 |
| `FollowPathMPPI_L1_noshim` | TimingShim → DelayCompShim → MPPI L1 | 끔(`delay_comp_enabled: false`) | 대조. `G_noshim`과 이 한 값만 다르다 |
| `FollowPathMPPI_G` | RotationShim → TimingShim → DelayCompShim → MPPI L1 | 켬 | 0b-7 `G`와 같은 블록. 같은 칸에서 다시 돈다 |
| `FollowPathGoal` | RPP | - | 같은 칸에서 다시 돈다 |

- 설정 파일은 `sim/fleet_gz_sim/nav_overrides/mppi_noshim.yaml`이다. `tools/nav_bench/mppi_tune.py`가 `G G_noshim L1_noshim`으로 만든다. 기존 `mppi_0b6.yaml`은 바꾸지 않는다.
- `G_noshim`은 `G` 블록에서 `plugin`을 `pode_timing_shim::TimingShim`으로 바꾸고, RotationShim만 읽는 키 일곱 개(`primary_controller`, `angular_dist_threshold`, `forward_sampling_distance`, `rotate_to_heading_angular_vel`, `max_angular_accel`, `simulate_ahead_time`, `rotate_to_goal_heading`)를 지운 것이다. MPPI · critic · DelayCompShim · TimingShim 값은 `G`와 같다. `tools/test/test_mppi_tune.py`의 시험으로 확인한다.
- `L1_noshim`은 DelayCompShim을 빼지 않고 끄기만 한다. 끄면 넘겨받은 자세 · 속도를 그대로 넘긴다(설계 4.1절, 단위 시험 2번). 그래서 `G_noshim`과의 차이는 지연 보상 하나다. 이름의 "L1"은 MPPI 값이 L1이라는 뜻이다. TimingShim → MPPI만 둔 구성과는 DelayCompShim이 끼어 있다는 점만 다르고, 주행 값은 같다.
- goal에서 마지막 방향 맞추기는 RotationShim이 없으므로 MPPI(`GoalAngleCritic`)와 goal checker(`yaw_goal_tolerance` 0.12 rad)가 맡는다.

## 3. 지표 정의 (돌리기 전 고정)

자료는 bench 구간 기록(`legs/*.json`)이다. 자세는 `sim/truth`(참값), 경로는 그때까지 받은 최신 `plan_kept`(없으면 `plan`), 명령 시간 지표는 `cmd_vel`, 계산 시간은 `<controller>/compute_ms`다. 도구는 `results/2026-12-03/mppi_noshim/noshim_metrics.py`(계산)와 `noshim_analyze.py`(칸 표와 판정)다.

- **구간 시간 · 성공 · 접촉 · 10 s 멈춤:** 0b-7과 같은 도구 · 정의다(`tools/nav_bench/metrics.py` `leg_metrics`, `results/2026-12-03/mppi_0b6/sim/b6_analyze.py` `stalled`).
  - 성공: Nav2 SUCCEEDED이고 끝 거리 ≤ `arrive_m`(0.10 m).
  - 접촉: 몸 최소 거리 `body_min_m` ≤ 0.005 m인 구간.
  - 10 s 넘는 멈춤: BLOCKED 사건(10 s 안에 0.05 m 못 움직임)이 있거나, goal 밖 멈춤 `stall_far_s`가 10 s를 넘는 구간.
- **회전 조각:** 참값 yaw를 풀어(unwrap) 이웃 표본 사이 각속도를 구한다. |ω| ≥ 0.2 rad/s이고 부호가 같은 표본 사이를 잇는다. 같은 부호의 두 조각 사이가 0.2 s 이하이면 하나로 잇는다(그 사이에 반대 부호로 0.2 rad/s 넘게 돈 표본이 있으면 잇지 않는다). 조각의 회전량은 시작과 끝의 yaw 차이다. 선속도는 따지지 않는다(MPPI는 달리면서 돌 수 있다).
- **90° 넘는 회전 시간:** 회전량이 π/2 rad 이상인 조각의 길이 합(s/구간). 조각 수와 조각당 평균 길이도 적는다.
- **회전 끝 지나침(°):** 90° 넘는 회전 조각마다 잰다. 조각 끝 시각 t_e에 목표 방향 ψ*를 정한다. 참값이 goal에서 0.10 m 안이면 goal yaw, 아니면 아래 "앞 0.10 m 경로 방향"이다. 오차 e(t) = wrap(ψ(t) − ψ*), 회전 방향 부호 s다. 지나침 = max(0, [조각 시작, t_e + 0.5 s] 안의 s · e(t) 최댓값)을 도로 적는다. 평균, 가운데값, 최대, 5° 넘는 조각 수를 적는다.
- **앞 0.10 m 경로 방향:** 경로 점 가운데 로봇에서 가장 가까운 점 i에서, 경로를 따라 0.10 m 이상 간 첫 점 j까지의 방향 atan2(p_j − p_i)다. 경로가 0.10 m보다 짧게 남으면 마지막 점을 쓰고, i가 마지막 점이면 그 표본은 뺀다.
- **경로 대비 방향 어긋남:** 각 구간의 가운데 토막(출발 자리에서 0.03 m 벗어난 뒤 ~ goal 0.10 m 안에 들기 전, `real_plan/phase_split.py`와 같은 문턱)의 참값 표본마다 e = wrap(ψ − 앞 0.10 m 경로 방향)을 잰다.
  - |e| 평균, |e| p95, |e| > 0.25 rad인 시간(s/구간).
  - 부호 바뀜 횟수: e > +0.25면 "+", e < −0.25면 "−" 상태가 되고, 그 사이는 앞 상태를 유지한다. "+"와 "−" 사이를 오간 횟수를 구간마다 센다(분석 A의 "번갈아 바뀜"을 세는 것).
  - **E-3로 가는 방향(`to_e3`)과 오는 방향(`to_oout`)을 따로 적는다.** `e3_box`도 그 장면의 두 구간을 따로 적는다.
- **RPP 대비 시간:** 방향마다 성공 구간 시간 평균의 차이(후보 − RPP)와 Welch 표준오차, 비율(후보 / RPP).
- **주기 놓침:** 그 칸 launch 로그의 "Control loop missed its desired rate" 경고를 구간 벽시계 창으로 센다(`tools/nav_bench/tune_report.py` `cell_missed`와 같은 방식). 실시간 비 0.9 이상 구간만 더해 구간당 수로 적는다.
- **compute:** 구간 안 `compute_ms` 값의 p50 · p95 · 최대, 50 ms 초과 수(PC 값, Pi 4 판정에 쓰지 않는다). RPP는 TimingShim이 없어 값이 없다.

## 4. 판정 (돌리기 전 고정, 허용 오차 없음)

대상은 `G_noshim` 하나다. 비교는 모두 같은 칸에서 번갈아 돈 controller와 한다.

- **통과:** 아래를 모두 채운다.
  1. `NS_oe3` 20구간과 `NS_e3box` 20구간이 모두 성공이다.
  2. 두 칸 모두 10 s 넘는 멈춤 구간이 0이다.
  3. 두 칸 모두 접촉 구간이 0이다.
  4. `NS_oe3`에서 `G_noshim`의 구간 시간 평균(두 방향 20구간)이 같은 칸 `G`의 평균(20구간) 이하다.
- **미달:** 하나라도 못 채운다. 어느 항목인지 적는다. 본 실패(실패 구간 · 멈춤 · 접촉 · 느림)는 값을 모르는 구간이 있어도 미달이다.
- **판정 못 함:** 본 실패가 없는데, 구간이 모자라거나(controller마다 방향마다 10판), 몸 거리 · 시간을 모르는 구간이 있거나, `G` 구간이 모자라거나, 칸이 유효하지 않을 때(5절).
- 1번(성공 20/20)은 사용자 제안에 없던 항목이고 조이는 쪽이다. 실패 구간이 있으면 4번의 평균을 견줄 수 없어서 더했다.
- 숫자로만 적고 판정에 쓰지 않는 것: RPP 대비 시간, 90° 넘는 회전 시간, 회전 끝 지나침, 경로 대비 방향 어긋남(방향별), 주기 놓침, compute, 방향별 Welch 차이(`G_noshim` − `G`).
- `L1_noshim`은 판정하지 않는다. 옛 실패의 재현 여부를 낱말로 적는다: 실패 구간이나 10 s 넘는 멈춤이 하나라도 있거나, `NS_oe3` 구간 평균이 `G_noshim`보다 2 SE(Welch) 넘게 느리면 "옛 실패 재현", 아니면 "재현 안 됨"이다. 이 낱말은 `G_noshim`의 판정을 바꾸지 않는다.
- 통과는 "실물용 합격"이 아니다. 통과하면 `G_noshim`을 0b-9 ④(settle) 결과와 견줘 실물 판 후보로 올릴지 사용자가 정한다. 실물 판정 규칙(앞 기준 문서 2절 표의 "실물 판정" 줄)은 바꾸지 않았다.

## 5. 칸 (돌리기 전 고정)

| 칸 | 장면 | 설정 파일 | controller (각 10판, 칸 안에서 번갈아, 이 순서) | 구간 수 |
|---|---|---|---|---|
| `NS_smoke` | `oe3` 두 방향 1판 | `docs/mppi_sim_tune_2026-12-02/oe3.yaml` | `G_noshim`, `L1_noshim` | 4 (결과에 쓰지 않음) |
| `NS_oe3` | `oe3` 두 방향 | 같음 | `FollowPathGoal`, `FollowPathMPPI_G`, `FollowPathMPPI_G_noshim`, `FollowPathMPPI_L1_noshim` | 80 |
| `NS_e3box` | `e3_box` 두 구간 | `docs/mppi_sim_tune_2026-12-02/e3_box.yaml` | 같음 | 80 |

- 순서: `NS_smoke` → `NS_oe3` → `NS_e3box`. 한 도메인(74)에서 하나씩 돈다. 칸 사이에 75 s 쉰다(0b-7 `lane_g.sh`와 같다).
- 연기 판 `NS_smoke`는 설정이 먹는지(5절 유효 조건)만 본다. 유효하지 않으면 다음 칸을 돌지 않는다.
- 실시간 비: 구간의 실시간 비가 0.9 미만인 판(controller, 판 번호)은 버리고, 같은 조건의 보충 칸(`<칸>_r1`)에서 모자란 판만큼 붙인다(0b-7 5.3절, `results/2026-12-03/mppi_a4/sim/a4_analyze.py` `merge_cell`과 같은 규칙). 보충 칸은 모자란 controller만, 모자란 판 수만큼 돈다. 버린 판의 수와 까닭을 적는다.
- **칸이 유효한 조건:** bag의 odom 머리 시각 간격 가운데값이 0.03~0.04 s다. `G` · `G_noshim`은 요약 줄의 `predicted` ≥ `calls`의 90 %, `unknown_cmd` ≤ `calls`의 5 %다(0b-7과 같은 `g_valid.py`). `L1_noshim`은 요약 줄의 `calls` > 0이고 `predicted` = 0이다(지연 보상이 정말 꺼졌는지). 요약 줄이 없으면 "모름"이고 유효로 치지 않는다.
- 예상 시간 [추측]: 0b-7 `G_oe3`(60구간)가 18 분, `FG_e3box`(60구간)가 19 분 걸렸다(`results/2026-12-03/mppi_0b6/final/*/runs.txt`). 구간당 약 19 s다. 80구간이면 칸마다 약 25 분이다. `L1_noshim`이 옛 실패처럼 오래 돌면(구간 상한 90 s) 칸마다 최대 약 25 분이 더 든다. 연기 판 약 3 분, 칸 사이 쉼과 Gazebo 띄우기를 더해 모두 약 1 시간, 길면 약 2 시간이다. 보충 칸은 따로 든다.

### 5.1 0b-7 G 칸과 같은 것 · 다른 것

| 항목 | 0b-7 `G_oe3` · `G_e3box` | 이 칸 |
|---|---|---|
| PC | 학원 PC | 이 PC(집) |
| 브랜치 · 커밋 | `exp/mppi-0b6-2026-12-03` `9e07a5e5` | `exp/mppi-noshim-2026-12-03`(바탕 `642a6ac2`) |
| 설정 파일 | `mppi_0b6.yaml` | `mppi_noshim.yaml`(그 안의 `G` 블록은 `mppi_0b6.yaml`의 `G`와 같다, 시험으로 확인) |
| controller | `G_oe3`: L1 · G · RPP, `G_e3box`: L1 · G | 두 칸 모두 RPP · G · G_noshim · L1_noshim |
| 도메인 | 65 | 74 |
| 잠금 | `~/ros2camp/.heavy_run.lock`(학원 PC) | `TUNE_LOCK`로 준다(실행 스크립트 기본은 이 PC의 `/mnt/c/Users/pjw/ros2camp/.heavy_run.lock`) |
| 같은 것 | 응답 노드 D1(`v_delay=0.03,v_tau=0.065,w_delay=0.03,w_tau=0.072`), 각가속도 한계 20, `ODOM_HZ=30`, 라이다 잡음 0.003, `mppi_auto:=false`, headless, 판 수 10, 장면 파일, bag 토픽 정규식, 칸 사이 75 s | 같다 |

- [추측] PC가 다르면 같은 설정도 숫자가 다를 수 있다(0b-7: D1 L1 재개입이 집 PC 6.33, 학원 PC 4.69). 그래서 `G`와 RPP를 이 PC의 같은 칸에서 다시 돌고, 판정은 칸 안에서만 한다.

## 6. 하지 않는 것

- 실물 판, 배포, critic 값 다듬기(0b-9 ⑤), 경로 다듬기(⑧), MPPI 모델 안의 지연(⑥). `e3_side` · `c_moving` · `f_cart` 장면은 이번 칸에 넣지 않는다.

## 7. 파일

- 칸 실행: `results/2026-12-03/mppi_noshim/scripts/`(`run_noshim.sh`, `post_noshim.sh`).
- 플러그인 확인: `results/2026-12-03/mppi_noshim/scripts/check_plugins.py`.
- 분석: `results/2026-12-03/mppi_noshim/noshim_metrics.py`, `noshim_analyze.py`와 시험.
- 원자료(구간 json, bag, launch 로그)는 git에 넣지 않는다.

## 8. 덧붙임 (돌리는 도중에 실행 방법이 바뀌면 여기에 적는다)

- **12-03 23시대, 칸을 돌리기 전 · 결과 없음. Codex 검토 뒤 재는 법을 분명히 적는다(규칙은 그대로).**
  1. 회전 끝 지나침의 e(t): 표본마다 wrap하면 반 바퀴 가까운 회전의 시작 표본이 ±π 근처 값이 되어 지나침으로 잘못 잡힌다. 그래서 ψ*를 조각 끝 yaw에 가장 가까운 같은 각으로 한 번 풀고, 푼(unwrap) yaw와의 차이로 e(t)를 잰다. 숫자로만 적는 지표이고 판정에 쓰지 않는다.
  2. "칸 안에서 번갈아, 이 순서": `bench_node.py`는 판마다 controller 순서를 돌린다(`metrics.run_order`). 표의 순서는 첫 판의 순서다. 0b-7 칸과 같다.
  3. 판정 못 함의 "구간이 모자람"은 네 controller 모두(RPP 포함), 두 칸 모두에서 본다. `G_noshim` 구간이 모자라도 본 실패가 없으면 1번 · 4번은 "모름"이고 판정은 "판정 못 함"이다(4절 문구 그대로).
  4. 유효 조건은 보충 칸(`<칸>_r1`)에도 따로 적용한다.
