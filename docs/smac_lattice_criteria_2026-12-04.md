# Smac State Lattice 판정 기준 (2026-12-04, 판 전에 고정)

장애물 옆 멈칫을 근본에서 줄이려고, 실제 몸 발자국으로 계획하는 Smac State Lattice(후보 `pode/pode_nav_config/params/smac_lattice/`)를 NavFn(지금 기본)과 견준다.
이 문서는 Pi 4 측정과 Gazebo 판을 돌리기 전에 커밋한다. **결과를 본 뒤 기준 · 칸 · 판 수를 바꾸지 않는다.** 바꿀 일이 생기면 새 문서로 쓰고, 이미 돈 판은 이 기준으로 판정한 결과를 그대로 남긴다.

## 0. 이름

- **N**: NavFn(main 기본). **S**: Smac Lattice 후보(`smac_lattice:=true`, 동작 조각 `diff_2p5cm_r0p10.json`, `rotation_penalty` 0.5, 그 밖은 `smac_lattice.yaml`).
- **F0 / F1**: 다른 트랙(`feat/obstacle-footprint-2026-12-04`)의 발자국 막힘 판정(pode_fsm) 끔 / 켬. 그 트랙의 인자 이름은 합칠 때 정한다(아래 스크립트의 `FOOTPRINT_ARGS`).
- **멈칫**: nav_bench 한 판에서 첫 움직임 뒤 `vx < 0.005 m/s`이고 `|wz| < 0.3 rad/s`인 명령 시간의 합(`tools/nav_bench/metrics.py` `time_split`의 `stop_s`). 10 s 동안 0.05 m 못 움직인 횟수(`blocked`)는 따로 센다.
- **2 SE**: 두 칸 평균 차이를 Welch 표준오차로 나눈 값의 절댓값이 2보다 크면 "차이가 있다"고 한다(`metrics.welch`).

## 1. PC(WSL) 계획 시간 — 기록만, 판정 없음

- `tools/real_pode/plan_bench.py`로 N · S를 같은 쌍 · 장면에서 잰다. PC 값은 Pi 4 값이 아니므로 통과 · 미달을 정하지 않는다. Pi 측정에서 쓸 명령과 예상 크기를 정하는 데만 쓴다.

## 2. Pi 4 계획 시간 (주행 없음)

순서는 `docs/smac_pi4_measure_2026-12-04.md`다. 다음을 **모두** 채워야 통과다.

| # | 항목 | 통과 |
|---|---|---|
| P1 | 계획 성공 | 장면 `empty` · `f_cart`에서 S의 여덟 쌍 × 20번 모두 성공(`ok == plans`) |
| P2 | 계획 시간 | 두 장면 각각, 모든 쌍을 합친 `planning_time` **p95 200 ms 이하**, **최대 450 ms 이하**(설정 `max_planning_time` 0.5 s에 닿지 않음) |
| P3 | 1 Hz 계획의 CPU | `--rate 1 --duration 120`에서 planner 프로세스 CPU가 계획 한 번에 200 ms 이하(한 코어의 20 % 이하) |
| P4 | 메모리 | planner `VmHWM` 200 MB 이하 |
| P5 | 쓰로틀 | 판 시작과 끝 `vcgencmd get_throttled`의 비트 0~3이 꺼져 있다. 켜진 판은 판정에서 빼고 전원 · 온도를 고쳐 다시 잰다 |

- 행동 트리가 1 Hz로 다시 계획하므로 p95 200 ms는 한 주기의 1/5이다. NavFn 값은 같은 명령으로 대조만 한다.

## 3. Pi 4 계획 중 controller 계산 시간 (주행 없음)

- S planner를 `--rate 1 --duration 300`으로 계속 돌리는 동안 `pode_compute_bench`로 RPP(`rpp`, 실물 기본)와 MPPI L1(`mppi_l1`)을 잰다(같은 Pi, 다른 도메인).
- 통과: **RPP와 MPPI L1 각각 p95 25 ms 이하, 50 ms 초과 0번**(`docs/mppi_real_measure_2026-12-01.md` 4절과 같은 상한). RPP가 미달이면 S는 실물에 쓰지 않는다. RPP는 통과하고 L1만 미달이면 "S와 MPPI L1은 같이 쓰지 않는다"로 적는다.
- 계획 없이 같은 compute_bench를 한 번 더 재 대조로 남긴다(판정 아님). 쉬지 않고 계획하는 판(`--rate 0`)도 기록만 한다.

## 4. Gazebo 장애물 장면 (1단계: nav_bench, pode_fsm 없이 Nav2 goal만)

- 장면 셋, 칸 둘(N · S), **장면마다 칸마다 10판**, controller는 `FollowPathGoal`(RPP) 하나. 합계 60판.
  - `f_cart`: O_IN → M_E, 가운데 통로 안 카트(0.14 × 0.09, (0.85, 0.689), 남쪽으로 0.24 m 남음)
  - `hall_cart`: O_IN → M_E, 서쪽 넓은 곳 카트(0.14 × 0.09, (0.60, 0.44))
  - `e3_box`: O_OUT → E-3, E-3 근처 기둥 둘(반지름 0.02 (0.50, 0.09), 0.015 (0.685, 0.345)). 출발 · 도착 방향은 12-02 MPPI 튜닝 장면과 같다
- 순서는 장면마다 N 5판 → S 5판 → S 5판 → N 5판(ABBA, 시간에 따른 흐름이 한쪽에 몰리지 않게). 실시간 비(`rtf`) 0.95 미만인 판은 판정에서 빼고 수를 적는다.
- 통과(S, 장면마다):

| # | 항목 | 통과 |
|---|---|---|
| G1 | 접촉 | S의 모든 판 `collisions` 0 |
| G2 | 성공 | S 10/10 성공(`ok`), planner 실패로 끝난 판 0 |
| G3 | 멈칫 감소 | `f_cart` · `hall_cart`: S의 `stop_s` 평균이 N보다 작고 차이가 2 SE를 넘는다. `e3_box`: S가 N보다 2 SE 넘게 크지 않다 |
| G4 | 막힘 | S의 `blocked` 합이 N 이하 |
| G5 | 시간 | S의 `time_s` 평균이 N보다 2 SE 넘게 길지 않다 |

- 판정: 세 장면 모두 G1 · G2 · G4 · G5를 채우고 `f_cart` · `hall_cart` 중 적어도 하나에서 G3을 채우면 **"1단계 통과"**. G1이나 G2를 하나라도 못 채우면 **"S 멈춤"**(2단계를 돌지 않는다). 나머지는 **"효과 없음"**(2단계는 사용자가 정한다).

## 5. Gazebo 회귀와 2×2 (2단계: gz.launch, pode_fsm · 관제와 함께)

1단계를 통과한 뒤에만 돈다. 칸마다 같은 명령, 도메인 76, `sim_dock_stub:=true`.

| # | 회귀 | 장면 | 판 수 | 통과(S가) |
|---|---|---|---|---|
| R1 | E-2 · E-3 도킹 · 출발 | `gz_v7`(주문 8건, 3대) | N · S 각 3판 | 시나리오 모니터 PASS, 주문 모두 SHIPPED, 실패 · 교착 0. N이 PASS한 판 수보다 적지 않다 |
| R2 | 통로 교차, 붙어 선 청소 로봇 옆 | `gz_v7`, `cleaners:=pode3`, `tools/aisle_pass_stage.py`로 pode3을 (1.40, 0.278)에 세움, `monitor:=false`, 판마다 150 s | N · S 각 3판 | 지나간 운반 로봇의 몸 사이 5 cm 이상, BLOCKED 0, 청소 로봇 밀림 0 mm, 접촉 0 |
| R3 | keeper(길 유지, 기본 켬) | R1 판의 기록 | R1과 같음 | launch 기록에 `compute_path_keep` 실패(ABORTED) 수가 N 이하, 길 유지 노드가 죽지 않음 |
| R4 | 2×2: 발자국 막힘 판정과 같이 | `gz_v7` + `obstacles:=v7_corridor_box` | N·F0 · S·F0 · N·F1 · S·F1 각 3판(12판) | S·F1: 모든 판 PASS, 접촉 0, `fleet_check` 정지 횟수가 N·F1보다 적다(3판 합) |

- R4의 F 축은 다른 트랙이 합쳐진 뒤에만 돈다. 그 전에는 N·F0 · S·F0만 돌고 R4는 "보류"로 적는다.
- 2단계를 모두 채우면 **"기본으로 바꿀 후보"**다. 기본값을 바꾸는 것은 Pi(2 · 3절) 통과와 사용자 결정 뒤다.

## 6. 결과로 정하는 것

| 결과 | 다음 |
|---|---|
| Pi P2 · P3 미달 | 둘째 후보(`cache_obstacle_heuristic: true`, 그다음 `diff_2p5cm_r0p20.json`)를 PC에서 먼저 재고 Pi에서 같은 기준으로 한 번 더. 그래도 미달이면 S를 접고 NavFn 유지 |
| Pi 3절 RPP 미달 | S를 실물에 쓰지 않는다 |
| 1단계 "S 멈춤" | 접촉 · 실패 판의 bag을 보고 원인을 적는다. 설정을 바꾼 새 후보는 새 기준 문서로 |
| 1단계 "효과 없음" | 멈칫은 planner 탓이 아니라고 적고, 발자국 막힘 판정 트랙 결과로 넘어간다 |
| 1 · 2단계 통과 + Pi 통과 | 실물 확인 판(주행)을 사용자에게 제안한다 |

## 7. 판 수와 시간 어림

- 1단계: 60판 × 약 40 s + Gazebo 띄우기 12번(장면마다 4번) ≈ 1시간 30분.
- 2단계: R1 6판 × 약 10분, R2 6판 × 약 4분, R4 12판 × 약 10분 ≈ 3시간 30분(R4의 F 축 6판 제외 시 2시간 30분).
- 실행 스크립트(준비만, 돌리지 않음): `results/2026-12-04/smac_lattice/gz/run_cells.sh`.
