# Smac State Lattice 판정 기준 (2026-12-04, 판 전에 고정)

장애물 옆 멈칫을 근본에서 줄이려고, 실제 몸 발자국으로 계획하는 Smac State Lattice(후보 `pode/pode_nav_config/params/smac_lattice/`)를 NavFn(지금 기본)과 견준다.
이 문서는 Pi 4 측정과 Gazebo 판을 돌리기 전에 커밋한다. **결과를 본 뒤 기준 · 칸 · 판 수를 바꾸지 않는다.** 바꿀 일이 생기면 새 문서로 쓰고, 이미 돈 판은 이 기준으로 판정한 결과를 그대로 남긴다.

## 0. 이름

- **N**: NavFn(main 기본). **S**: Smac Lattice 후보(`smac_lattice:=true`, 동작 조각 `diff_2p5cm_r0p10.json`, `rotation_penalty` 0.5, 그 밖은 `smac_lattice.yaml`).
- **F0 / F1**: 다른 트랙(`feat/obstacle-footprint-2026-12-04`)의 발자국 막힘 판정(pode_fsm) 끔 / 켬. 그 트랙의 인자 이름은 합칠 때 정한다(아래 스크립트의 `FOOTPRINT_ARGS`).
- **멈칫**: nav_bench 한 판에서 첫 움직임 뒤 `vx < 0.005 m/s`이고 `|wz| < 0.3 rad/s`인 명령 시간의 합(`tools/nav_bench/metrics.py` `time_split`의 `stop_s`). 10 s 동안 0.05 m 못 움직인 횟수(`blocked`)는 따로 센다.
- **2 SE**: 두 칸 평균 차이를 Welch 표준오차로 나눈 값의 절댓값이 2보다 크면 "차이가 있다"고 한다. 표준오차가 0이면(두 칸 모두 값이 하나로 같음) 평균 차이의 부호로 본다: 차이가 0이면 z = 0, 아니면 차이 쪽으로 무한대(`tools/nav_bench/smac_cells.py` `compare`).
- **첫 호출 · 재계획**: plan_bench에서 새 goal을 처음 계획하는 호출이 첫 호출(`first`), 같은 goal을 다시 계획하는 호출이 재계획(`replan`), planner가 뜬 뒤 처음 성공한 계획이 시작 첫 계획(`startup`)이다. 시작 첫 계획이 성공하기 전의 실패(1 s 간격, 최대 60번)는 `startup_fail`로 plans.csv에 남기고 `summary.json`의 `startup_fails`로 따로 센다(costmap이 지도를 받기 전이라 판정 호출에는 넣지 않는다). 60번 안에 성공하지 못하면 plan_bench는 `ready`를 만들지 않고 종료 코드 1로 끝나며 그 판은 P1 미달이다. 버리는 호출(warmup)은 없다.

## 1. PC(WSL) 계획 시간 — 기록만, 판정 없음

- `tools/real_pode/plan_bench.py`로 N · S를 같은 쌍 · 장면에서 잰다. PC 값은 Pi 4 값이 아니므로 통과 · 미달을 정하지 않는다. Pi 측정에서 쓸 명령과 예상 크기를 정하는 데만 쓴다.

## 2. Pi 4 계획 시간 (주행 없음)

순서는 `docs/smac_pi4_measure_2026-12-04.md`다. 다음을 **모두** 채워야 통과다.

| # | 항목 | 통과 |
|---|---|---|
| P1 | 계획 성공 | 장면 `empty` · `f_cart`에서 S의 시작 첫 계획 + 여덟 쌍 × 20번(쌍마다 첫 호출 1 + 재계획 19)이 모두 성공(`ok == plans`, `plans` 161, `startup_ms`가 있음 = plan_bench 종료 코드 0). `startup_fails`는 수를 적는다 |
| P2 | 계획 시간 | 두 장면 각각, 시작 첫 계획 · 첫 호출 · 재계획을 모두 합친 `planning_time`(`summary.json`의 `plan_p95_ms` · `plan_max_ms`) **p95 200 ms 이하**, **최대 450 ms 이하**(설정 `max_planning_time` 0.5 s에 닿지 않음). 첫 호출 · 재계획 값은 따로도 적는다 |
| P3 | 1 Hz 계획의 CPU | `--rate 1 --duration 120 --replans 5`(같은 goal 5번 뒤 다음 쌍)에서 planner 프로세스 CPU가 계획 한 번에 200 ms 이하(한 코어의 20 % 이하) |
| P4 | 메모리 | planner `VmHWM` 200 MB 이하 |
| P5 | 쓰로틀 | 판 시작과 끝 `vcgencmd get_throttled`의 비트 0~3이 꺼져 있다. 켜진 판은 판정에서 빼고 전원 · 온도를 고쳐 다시 잰다 |

- 행동 트리가 1 Hz로 다시 계획하므로 p95 200 ms는 한 주기의 1/5이다. NavFn 값은 같은 명령으로 대조만 한다.

## 3. Pi 4 계획 중 controller 계산 시간 (주행 없음)

- S planner를 `--rate 1 --duration 300 --replans 5`로 계속 돌리는 동안 `pode_compute_bench`로 RPP(`rpp`, 실물 기본)와 MPPI L1(`mppi_l1`)을 잰다(같은 Pi, 다른 도메인: plan_bench 71, compute_bench 72. 둘 다 `base_footprint` TF를 내므로 같은 도메인에 두지 않는다). compute_bench는 plan_bench의 시작 첫 계획이 성공한 뒤(`ready` 파일)에 시작한다. 판마다 시각을 붙인 새 폴더를 쓰고, `ready`(`<pid> <성공 epoch>`)의 pid가 지금 띄운 plan_bench이고 시각이 띄운 뒤인지 확인한다.
- 유효 조건: compute_bench 종료 코드 0, 두 경우 모두 호출 수가 `--n`(600)이고 오류 0, compute_bench 시작 · 끝 시각 사이(`window.txt`) 내내 계획이 겹쳤다(창 시작 이전의 가장 가까운 계획, 창 안 계획, 창 끝 이후의 가장 가까운 계획이 모두 성공이고 그 연속 간격이 2.5 s 이하). 판정 명령 `samples_p95.py <폴더> --n 600 --plans <plan_bench 판>/plans.csv`.
- 통과: **RPP와 MPPI L1 각각 p95 25 ms 이하, 50 ms 초과 0번**(`docs/mppi_real_measure_2026-12-01.md` 4절과 같은 상한). RPP가 미달이면 S는 실물에 쓰지 않는다. RPP는 통과하고 L1만 미달이면 "S와 MPPI L1은 같이 쓰지 않는다"로 적는다.
- 계획 없이 같은 compute_bench를 한 번 더 재 대조로 남긴다(판정 아님). 쉬지 않고 계획하는 판(`--rate 0`)도 기록만 한다.

## 4. Gazebo 장애물 장면 (1단계: nav_bench, pode_fsm 없이 Nav2 goal만)

- 장면 셋, 칸 둘(N · S), **장면마다 칸마다 10판**, controller는 `FollowPathGoal`(RPP) 하나. 합계 60판.
  - `f_cart`: O_IN → M_E, 가운데 통로 안 카트(0.14 × 0.09, (0.85, 0.689), 남쪽으로 0.24 m 남음)
  - `hall_cart`: O_IN → M_E, 서쪽 넓은 곳 카트(0.14 × 0.09, (0.60, 0.44))
  - `e3_box`: O_OUT → E-3, E-3 근처 기둥 둘(반지름 0.02 (0.50, 0.09), 0.015 (0.685, 0.345)). 출발 · 도착 방향은 12-02 MPPI 튜닝 장면과 같다
- 순서는 장면마다 N 5판 → S 5판 → S 5판 → N 5판(ABBA, 시간에 따른 흐름이 한쪽에 몰리지 않게). 실시간 비(`rtf`)가 0.95 이상으로 확인되지 않은 판(0.95 미만이거나 `rtf`를 모름)은 판정에서 빼고 수를 적는다.
- 통과(S, 장면마다):

| # | 항목 | 통과 |
|---|---|---|
| G1 | 접촉 | S의 모든 판(rtf로 판 수에서 뺀 판 포함) `collisions` 0 |
| G2 | 성공 | S 10/10 성공(`ok`), 그리고 S의 모든 판(rtf로 뺀 판 포함)에 실패로 끝난 판 0 |
| G3 | 멈칫 감소 | `f_cart` · `hall_cart`: S의 `stop_s` 평균이 N보다 작고 차이가 2 SE를 넘는다. `e3_box`: S가 N보다 2 SE 넘게 크지 않다 |
| G4 | 막힘 | S의 `blocked` 합이 N 이하 |
| G5 | 시간 | S의 `time_s` 평균이 N보다 2 SE 넘게 길지 않다 |

- 판 수: 장면마다 N · S **각각 유효 판(확인된 rtf 0.95 이상) 10판**이 있어야 G3 · G5와 G2의 10/10을 판정한다. 모자라면 그 장면은 **"판정 못 함"**이고, 빠진 판만큼 같은 칸을 더 돌아 채운다(S의 접촉 G1과 S의 실패는 판 수 · rtf와 관계없이 S의 모든 판에서 본다).
- 판정: S의 어느 판에든 접촉이나 실패가 하나라도 있으면 **"S 멈춤"**. 그 밖에 판이 모자란 장면이 있으면 **"판정 못 함"**. 세 장면 모두 G1 · G2 · G4 · G5를 채우고 `f_cart` · `hall_cart` 중 적어도 하나에서 G3을 채우면 **"1단계 통과"**. G1이나 G2를 하나라도 못 채우면 **"S 멈춤"**(2단계를 돌지 않는다). 나머지는 **"효과 없음"**(2단계는 사용자가 정한다).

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

## 8. 판 전 바꾼 기록

어느 Pi · Gazebo 판도 돌리기 전, 2026-12-04 Codex 검토(`b5b850d8..df06d8f2`)를 받아 고쳤다.

- 4절: S만이 아니라 N · S 모두 장면마다 유효 판 10판을 요구하고, 모자라면 "판정 못 함"으로 둔다(전에는 S만 10판을 보고 N은 몇 판이든 견줬다).
- 0 · 4절: Welch 표준오차가 0이면 전에는 G3 · G5를 통과로 쳤다. 이제 평균 차이의 부호로 본다.
- 3절: compute_bench 종료 코드 · 호출 수 · 오류 수도 판정에 넣고(빨리 실패한 호출이 p95를 낮추지 못하게), plan_bench와 compute_bench의 도메인을 71 · 72로 적고, compute_bench는 planner 준비(`ready`) 뒤에 시작하며 두 측정이 겹친 구간을 확인한다.
- 0 · 2절: plan_bench가 쌍마다 버리던 warmup 2번과 시작 첫 계획을 판정에 넣는다(P1 · P2). 1 Hz 판은 같은 goal을 5번 다시 계획한 뒤 다음 쌍으로 간다(전에는 매번 goal이 바뀌었다). 12-04 PC 측정(`results/2026-12-04/smac_lattice/pc/`)은 고치기 전 도구(warmup 2번 버림, 1 Hz 판은 매번 새 goal)로 쟀다.

같은 날 1회차 수정의 재검토(`df06d8f2..78049e3f`)를 받아, 판을 돌리기 전에 한 번 더 고쳤다.

- 3절: 겹침은 창 주변 계획만이 아니라 창 경계를 덮는 가장 가까운 앞 · 뒤 계획까지 넣어 연속 간격(2.5 s 이하)과 성공을 본다(전에는 창 앞뒤에 계획이 있기만 하면 거리와 관계없이 통과했다).
- 0 · 2절: 시작 첫 성공 전에 실패한 호출을 버리지 않고 `startup_fail`로 남기고 `startup_fails`로 센다. 60번 안에 성공하지 못하면 판을 남기고 P1 미달로 끝난다(전에는 실패가 plans.csv에 나타나지 않았고 예외로 끝났다).
- 3절: 판마다 시각을 붙인 새 폴더를 쓰고, `ready`를 지금 띄운 plan_bench의 pid · 시각과 묶어 확인한다(전에는 같은 폴더로 다시 돌리면 이전 판의 `ready`로 compute_bench가 시작될 수 있었다).
- 4절: `rtf`를 모르는 판은 유효 판으로 세지 않는다(전에는 `rtf`가 없으면 넣었다).

같은 날 2회차 수정의 재검토(`78049e3f..80ebc4bf`)를 받아, 판을 돌리기 전에 한 번 더 고쳤다.

- 4절: S의 접촉(G1)과 실패(G2)는 rtf로 판 수에서 뺀 판까지 S의 모든 판에서 본다. 판이 모자라도 실패가 있으면 "S 멈춤"이다(전에는 rtf로 빠진 S 판의 접촉 · 실패를 보지 않았고, 판이 모자라면 실패보다 "판정 못 함"이 먼저였다).
