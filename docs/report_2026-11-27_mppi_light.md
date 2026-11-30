# MPPI 경량화 품질 거르기 (1단계, 2026-11-27 계획 · 11-30 실행)

계획: Drive `주행_컨트롤러_비교_계획_RL_RPP_MPPI경량_2026-11-27.md` 2판의 1단계(13절 지시문). Jira TT-52.
브랜치 `feat/mppi-light-2026-11-27`(origin/main 0b68db39에서 땀. 11-30 17:49에 main이 청소 브랜치 병합으로 209c2881에서 바뀌었고,
Pode 한 대 Gazebo 판의 바퀴 모양 기본값은 그대로다).

## 1. 무엇을 돌리나

| 이름 | plugin id | batch × time_steps, model_dt | 앞보기 | 주기 |
|---|---|---|---|---|
| RPP | `FollowPathGoal` | (avoidance.yaml 값 그대로) | - | 묶음 A 20 Hz, 묶음 B 10 Hz |
| MPPI L0 | `FollowPathMPPI_L0` | 1000 × 83, 0.05 | 4.15 s | 20 Hz |
| MPPI L1 | `FollowPathMPPI_L1` | 500 × 56, 0.05 | 2.8 s | 20 Hz |
| MPPI L2 | `FollowPathMPPI_L2` | 300 × 40, 0.05 | 2.0 s | 20 Hz |
| MPPI L3 | `FollowPathMPPI_L3` | 200 × 20, 0.1 | 2.0 s | 10 Hz |
| MPPI L4 | `FollowPathMPPI_L4` | 100 × 15, 0.1 | 1.5 s | 10 Hz |

- 각 id는 `FollowPathMPPI`(RotationShim + MPPI)를 그대로 베끼고 batch_size · time_steps · model_dt만 바꾼다. `vx_max`는 0.12로 직접 둔다.
  파일은 `tools/nav_bench/mppi_levels.py`가 만든다(`sim/fleet_gz_sim/nav_overrides/mppi_levels_20hz.yaml`, `_10hz.yaml`).
- 묶음 A: `BENCH_CONTROLLERS="FollowPathGoal FollowPathMPPI_L0 FollowPathMPPI_L1 FollowPathMPPI_L2"`, overrides `mppi_levels_20hz.yaml`.
- 묶음 B: `BENCH_CONTROLLERS="FollowPathGoal FollowPathMPPI_L3 FollowPathMPPI_L4"`, overrides `mppi_levels_10hz.yaml`
  (`controller_frequency` 10.0을 overrides로 덮음), launch 인자 `mppi_auto:=false`(dt 0.05인 `FollowPathMPPI` 자동 등록을 끔).
- 장면 셋 × 칸마다 5판(`BENCH_REPEATS=5`), 순서는 `run_order`(ABBA 계열).
  - Q2→E-3: `docs/mppi_light_2026-11-27/q2e3.yaml`(11-22 파일을 베끼고 시나리오 이름만 `q2e3`. 시작 · 목표는 v7 지도 값과 같음).
  - f_cart: `docs/mppi_light_2026-11-27/gz_demo.yaml`(rl-tracks에서 베낌), 통로 카트 하나(남쪽 0.24 m 남음).
  - c_moving: `tools/nav_bench/scenarios.yaml`(O_IN → M_E, 사람 + 카트).
- 공통: 속도 상한 0.12, 라이다 잡음 0.003(`run_bench.sh`가 이제 `lidar_noise:=0.003`을 넘김), 시뮬 AMCL, keeper(plan_keep) 기본 켬, headless.
- 도메인 71 · 72(동시 두 판), 잠금 폴더는 판마다 따로.

## 2. 가설 (결과 전에 적음)

- H1: L1(500 × 56)은 모든 장면에서 L0와 "같다". batch를 반으로 줄여도 0.12 m/s에서 샘플이 충분하다.
- H2: L2(300 × 40, 2.0 s 앞)는 Q2→E-3 · c_moving에서 L0와 같고, f_cart에서 시간이나 몸 여유가 나빠질 수 있다(앞보기가 짧아 카트를 늦게 본다).
- H3: L3(10 Hz, 200 × 20)은 L0보다 흔들림(w 부호 바뀜/분)이 커질 수 있다. 성공 · 접촉은 같을 것이다.
- H4: L4(100 × 15, 1.5 s 앞)는 하한 확인용이며, 장면 하나 이상에서 "같다"를 못 채울 것으로 본다.
- H5: 10 Hz RPP는 20 Hz RPP와 성공 · 접촉이 같다(시간은 비슷).

## 3. 판정 규칙 (계획 5절, 결과 전에 적음)

- "같다"(후보 vs L0, 장면마다 모두):
  - 성공 판 수가 L0보다 1판 넘게 줄지 않는다(5판 중 2판 이상 줄면 "같지 않다").
  - 접촉 판(몸 여유 0.005 m 이하가 한 번이라도 있는 판)이 L0보다 늘지 않는다.
  - 성공 판 시간 평균이 L0보다 2 SE(Welch 차이의 표준오차) 넘게 나빠지지 않는다.
- "낫다 · 나쁘다"는 차이가 2 SE를 넘을 때만 말한다. 성공이 5판에서 1판 차이로 갈리는 것은 판정하지 않는다.
- 칸마다 5판인 1차 거르기라 약한 판정이다. 결론에 쓰는 비교는 5단계(칸마다 10판)에서 한다.
- 성공 · 접촉 · BLOCKED는 통로 밖으로 돈 판까지 모든 판으로 센다(`report.py totals_table`).
  통로 안 지표(`diff_table`, Welch)는 통로 밖 판을 뺀다. Q2→E-3는 가운데 통로를 지나지 않아 모든 판이 "밖"이므로 시간 비교는 전체 판 값으로 한다.
- 같은 반복 번호끼리 짝지은 시간 차이(`paired_table`)를 참고로 함께 적는다(움직이는 장애물의 시각이 판마다 같음).
- MPPI 경량화 후보: 모든 장면에서 L0와 "같다"인 가장 가벼운 단계. 1단계 결과는 잠정 후보이고, 확정은 5단계(장면 여섯)에서 한다.
- 10 Hz 단계(L3 · L4)를 L0와 견준 차이에는 주기 차이와 MPPI 설정 차이가 함께 들어간다. 10 Hz RPP 기준판은 주기만 바꾼 RPP가 얼마나
  달라지는지 보여 줄 뿐이고 두 효과를 나눠 주지는 않는다.
- 흔들림 ②(각가속도 · 각저크 RMS)는 cmd_vel 열에서 명령 주기를 dt로 보고 미분하며, 이웃 간격이 명령 주기의 1.5배(20 Hz 0.075 s, 10 Hz 0.15 s)를
  넘는 곳에서 끊는다. 10 Hz 묶음의 값은 dt가 두 배라 20 Hz 값과 그대로 견주지 않는다.
- 경로 추종 오차: 참값 위치와 그 시각의 최신 `/plan` 사이 옆 거리(선분까지 최단 거리), 판마다 평균 · p95 · 최대.
- 주기 놓침: launch 로그의 "Control loop missed its desired rate" 줄 가운데 판의 벽시계 구간(goal 보냄 → 결과)에 든 개수.
- controller CPU %: controller_server 프로세스의 판 동안 CPU 시간 / 벽시계 시간(PC 값, Pi 4 아님).

## 4. 결과

(실행 뒤 채움)
