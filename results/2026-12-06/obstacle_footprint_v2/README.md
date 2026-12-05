# 발자국 막힘 판정 2판(block_footprint, 기본 끔): 시뮬 연결과 Gazebo 확인 순서 (2026-12-06)

브랜치 `feat/obstacle-footprint-v2-2026-12-06`(바탕 `origin/feat/obstacle-footprint-2026-12-04` 끝 `270d540d`. 이 바탕은 이미 main `b5b850d8`을 품고 있어 main을 다시 합치지 않았다).
[확정]은 코드 · 설정 · 시험 출력으로 확인한 것, [추측]은 확인하지 않은 것이다. 이 판에서는 Gazebo · 로봇을 돌리지 않았다.
주 세션은 3절의 판정 줄을 **판을 돌리기 전에** 커밋하고 돌린다.

## 0. 먼저 읽을 것

- 12-04 E 보고서(`docs/report_obstacle_2026-12-04.md` 0.2절 4번)는 발자국 판정을 켜기 전에 두 가지가 먼저라고 했다: (가) Pi 4 측정(판 전 기준 2.3), (나) follow_path 회귀(충전 칸 출입 · 도크 줄 · 급행).
  (나)를 돌리려면 `gz.launch.py`에 `fsm_block_footprint` 인자가 있어야 한다고 판 전 기준 2.4절이 적었다. 이 판은 그 인자를 더하고, 차이가 실제로 나는 장면(선 **옆** 상자)을 하나 만들었다.
- (가) Pi 4 측정은 로봇 접속이라 하지 않았다. 사용자 결정 거리다(5절).
- 12-04 저녁 결정(`origin/docs/academy-report-2026-12-04` 3.1절, `feat/smac-padding-2026-12-04`의 `results/2026-12-04/smac_padding/README.md` 4.1절): 전역 계획기는 NavFn 유지, Smac은 보류. 이 판은 Smac을 건드리지 않는다.
- 발자국 판정이 바꾸는 것은 pode_fsm의 **follow_path(관제 고정 경로) 구간** 막힘 판정뿐이다. 12-03의 "장애물 옆 멈칫"(nav_goal 구간, Nav2)은 이 플래그로 줄지 않는다 [확정, 설계 0.1절 · 판 전 기준 1절]. 이 플래그의 기대 효과는 "고정 경로 옆을 스치는 물체를 막힘으로 바르게 알아보고, 실패로 끝내는 대신 기다렸다가 다시 간다"는 정확성이다.

## 1. 12-04 뒤 바뀐 것

pode_fsm 코드는 바꾸지 않았다(판정 · 파라미터 · launch 인자는 12-04 그대로). 시뮬 쪽만 바꿨다.

| 무엇 | 파일 | 내용 |
|---|---|---|
| Gazebo 인자 | `sim/fleet_gz_sim/launch/gz.launch.py` | `fsm_block_footprint`(기본 `false`), `fsm_block_footprint_margin_m`(기본 빈칸 = pode_fsm 기본 0). `true`면 **운반 로봇에만** pode_fsm `block_footprint:=true`를 넘긴다. `cleaners`에 든 로봇에는 넘기지 않는다(설계 3절: 벽 1~3 cm를 따라가는 청소 로봇은 헛막힘). 여유는 켤 때만 넘긴다. 오타(`ture` 등)는 launch를 멈춘다 |
| 한 대 인자 | `sim/fleet_gz_sim/launch/one_pode.launch.py` | 같은 두 인자. 그 로봇 하나에 넘긴다 |
| 선 옆 상자 | `sim/fleet_gz_sim/fleet_gz_sim/obstacles.py` | 장애물 일정 항목에 `offset_m`(선에서 `link` 이름 순서 방향의 왼쪽으로 민 거리, 음수면 오른쪽, 기본 0 = 지금과 같음). 유한한 수만 받는다 |
| 일정 | `sim/fleet_gz_sim/obstacles/d2_side_box.yaml` | D2 배치 `N_E -> X_E`(고정 경로, 북쪽으로 오름)의 0.4 지점에서 동쪽으로 0.085 m, 0.08 m 상자, 시뮬 20 s부터 70 s |
| 주행 계획 | `sim/fleet_gz_sim/fleet_gz_sim/stage2_plan.py` | `side_box`(D2, 시작 `N_W`): `N_W→X_W→X_E→N_E`(고정 경로, 상자 옆을 내려옴) → `N_E→X_E→O`(상자 옆을 오름) → 물러나기 `O→N_E` → `N_E→X_E→X_W→N_W`. Nav2 goal 없음 |

상자 자리 [확정, 계산과 시험 `test_the_d2_side_box_sits_beside_the_east_climb_off_the_line_and_clear_of_the_start`]:
- 상자 중심 (1.715, 0.746), 면은 선(x 1.63)에서 0.045 m. 몸 반폭 0.056 m와 **1.1 cm 겹친다**(선을 그대로 따라가면 닿는다).
- 지금 판정(중심선 점이 99 칸에 드는가)은 치명 칸에서 내접 반지름 0.040 m 안만 99로 보므로, 면이 0.045 m인 상자는 중심선에 99를 만들지 않는다 [추측: 칸 양자화와 라이다 잡음으로 가끔 만들 수 있다. 그래서 잡음 0.003으로 돈다]. 발자국 판정은 몸 다각형이 치명 칸과 겹쳐 막힘으로 본다.
- `X_E`에서 도는 몸(외접 0.0845 m)과 2 cm 넘게 떨어진다. 진열대 동쪽 끝에서 0.195 m라 스캔 거르개 띠(0.05 m) 밖이다. 시작 `N_W`에서 1.3 m라 상자 놓기가 로봇 때문에 미뤄지지 않는다(놓기 여유 0.35 m).
- 놓아 두는 시간 70 s는 pode_fsm `block_timeout_s` 90 s보다 짧다. 켬이면 막혀 기다리다 상자가 치워진 뒤 다시 갈 수 있다.

## 2. 단위 · 헤드리스 결과 (이 판)

- 새 시험(먼저 써서 실패를 본 뒤 구현): `test_obstacles.py` 6개(`offset_m` 방향 · 거절 4 · 상자 자리), `test_stage2_plan.py` 1개(`side_box`), `test_launch_wiring.py` 3개(기본 끔 · 운반 로봇에만 · 오타), `test_one_pode_wiring.py` 5개(4가지 조합 · 오타).
  구현 전 실행: 9개 실패 · 6개 통과(통과 6개는 거절 시험 4개와 끔 조합 2개로, 구현 전에도 맞는 것이다).
- 구현 뒤 WSL(i7-10700K, Jazzy, 빌드 `~/gg_build/w6-footprint`, 도메인 73) 실행 [확정, 출력 끝줄]:
  - 새 시험만(`-k "offset or side_box or block_footprint"`): 16 passed(`side_box`가 모든 계획 시험의 매개변수 하나로도 든다).
  - `sim/fleet_gz_sim/test` 전체: 715 passed.
  - `pode/pode_fsm/test` 전체(한 번에): 688 passed, 6 skipped. pode_fsm 코드는 바꾸지 않았다.
  - `gz.launch.py`를 같은 검사 함수(`flag`)로 바꾼 뒤 네 시험 파일 다시: 255 passed.
- 헤드리스(`sim/fake_robots`)는 pode_fsm에서 `admin` · `backup` · `local_yield` · `params` · `yield_nav`만 가져다 쓰고 costmap 판정 · `node.py`는 쓰지 않는다 [확정, `grep "from pode_fsm" sim/fake_robots`]. 그래서 헤드리스 판은 이 플래그와 관계없고 돌리지 않았다(판 전 기준 U5와 같음).
- Pi 4 숫자는 없다. PC 시간은 12-04 그대로다(`results/2026-12-04/obstacle_footprint/pc_timing/results.txt`, 원호 배치 회전 포함 p95 0.883 ms, 기준 1.0 ms에 여유가 작다).

## 3. Gazebo 확인 (주 세션이 돌린다, 판 전 기준)

두 칸이다. A는 **효과**(선 옆 상자에서 켬이 끔과 다르게, 안전하게 끝나는가), B는 **회귀**(평소 주문에서 켬이 헛막힘을 만들지 않는가, 12-04 기준 2.4절을 그대로 씀).
공통: `.heavy_run.lock`을 잡는다. 판마다 launch를 새로 띄운다(상자 시각이 시뮬 절대 시각이다). 도메인은 주 세션이 고른다(85 · 86 · 94 · 95는 주 세션 Gazebo 몫).
켬 · 끔 순서는 ABBA로 번갈아 한쪽에 시간 흐름이 몰리지 않게 한다.

### 3.1 칸 A: 선 옆 상자 (D2, 한 대, 켬 5판 · 끔 5판)

- 순서(10판): 끔 · 켬 · 켬 · 끔 · 끔 · 켬 · 켬 · 끔 · 끔 · 켬.
- `fixed_line_collision_check:=true`로 돈다. 실물은 고정 경로 controller 셋도 충돌 검사를 켠다 [확정, `pode/pode_nav_config/params/nav2_params.yaml:128, 163, 198` `use_collision_detection: true`]. 시뮬 기본(끔)이면 RPP가 서지 않아 상자를 밀고 지나가고, pode_fsm은 1 s 넘게 섰을 때만 판정하므로 켬 · 끔이 같아진다.
- 판 하나(창 둘, 같은 도메인 · 같은 격리 환경):

```bash
# 창 1: Gazebo + Nav2 + pode_fsm 한 대. <켬|끔>에 true|false
ros2 launch fleet_gz_sim one_pode.launch.py layout:=d2 start:=N_W obstacles:=d2_side_box \
  fixed_line_collision_check:=true lidar_noise:=0.003 gui:=false rviz:=false \
  fsm_block_footprint:=<true|false>
# 창 2: 로봇이 IDLE이 되고 상자가 놓인 뒤(시뮬 20 s) 출발. 다리 한도 200 s
ros2 run fleet_gz_sim drive_check --plan side_box --wait-box 60 --timeout 200 \
  --json <결과 폴더>/run<번호>_<on|off>.json
# drive_check가 끝나면 창 1을 C-c로 끝낸다
```

- 재는 값(`drive_check` JSON, `results[0]`이 상자 옆 첫 다리 `N_W→X_W→X_E→N_E`):
  - `box_min_m.obstacle_1`: 상자가 놓인 동안 로봇 중심과 상자 중심의 가장 짧은 거리. 상자 반변 0.04 + 몸 반폭 0.056 = **0.096 m 아래면 닿은 것으로 본다**(옆으로 지날 때의 하한. 비스듬하면 실제 틈은 더 작을 수 있어 보수적인 쪽이 아니다 [추측]).
  - `result`, `states`, `blocked`, `recovering`, `sim_s`, `wall_s`. 판 전체는 `succeeded` / `steps`(4).
- 유효 판: (1) `results[0].box_min_m`에 `obstacle_1`이 있다(첫 다리 동안 상자가 있었다), (2) 첫 다리 `sim_s / wall_s` ≥ 0.9. 아니면 버리고 같은 쪽 판을 하나 더 돈다(버린 판과 까닭을 적는다).
- 판정:

| 번호 | 무엇 | 통과 조건 |
|---|---|---|
| A1 | 켬이 닿지 않음 | 켬 5판 모두 첫 다리 `box_min_m.obstacle_1` ≥ 0.096 |
| A2 | 켬이 끝까지 감 | 켬 5판 모두 `succeeded` = 4 |
| A3 | 켬이 상자 때문에 섰음(장면이 듦) | 켬 5판 모두 첫 다리 `states`에 `RECOVERING` 또는 `BLOCKED`가 있다. 없으면 상자가 판정에 걸리지 않은 것이라 칸 A를 "장면 무효"로 적고 A4를 판정하지 않는다 |
| A4 | 효과 | 끔 5판 가운데 3판 이상이 (첫 다리 `result` ≠ `success`) 또는 (`box_min_m.obstacle_1` < 0.096)이다 |

- 읽는 법: A1~A3을 채우면 "켬이 선 옆 상자에서 안전하게 기다렸다 간다". A4까지 채우면 "끔과 다르다(효과 있음)". A4를 못 채우면 "이 장면에서는 RPP 충돌 검사만으로 끔도 같은 결과"이고 효과는 보이지 않은 것이다. A1~A3 중 하나라도 못 채우면 켜지 않는다.
- 기대 [추측]: 끔은 RPP가 "collision ahead"로 서고 FollowPath가 중단되면, pode_fsm이 복구(후진 · 다시 보내기, `recovery_attempts` 2, 회당 10 s)를 하다가 앞 판정이 거짓이라 `NAV_ABORTED`로 끝낸다. 켬은 앞 발자국이 막혀 `LOCAL_YIELD`(RECOVERING) → `BLOCKED`로 기다리다 시뮬 90 s에 상자가 치워지면 1 s 뒤 다시 보낸다.

### 3.2 칸 B: 평소 주문 회귀 (v7, 운반 3대, 켬 3판 · 끔 3판)

12-04 판 전 기준 2.4절의 제안을 그대로 판정 줄로 고정한다.

- 순서(6판): 끔 · 켬 · 켬 · 끔 · 끔 · 켬. 시나리오 `gz_v7`(주문 8건, 3대, 청소 로봇 없음).
- 칸 A와 같은 까닭으로 두 쪽 모두 `fixed_line_collision_check:=true`.

```bash
ros2 launch fleet_gz_sim gz.launch.py layout:=v7 scenario:=gz_v7 gui:=false rviz:=none \
  fixed_line_collision_check:=true fleet_record:=true result_dir:=<결과 폴더>/run<번호>_<on|off> \
  fsm_block_footprint:=<true|false>
# 시나리오 모니터가 끝나면 launch가 스스로 끝난다
```

- 재는 값(`result_dir` 안): `summary.json`의 `checks.orders_shipped.value` · `checks.all_orders_finished.value`, `fleet_check.json`의 `min_distance_m`(로봇 중심 거리) · `rtf`,
  `events.csv`에서 `code`가 `LOCAL_YIELD`인 줄 수와 `BLOCKED_WAIT`인 줄 수. 참고로 `python tools/yield_report.py <결과>/fleet_record.jsonl`의 단계별 표를 함께 붙인다.
- 유효 판: `fleet_check.json`의 `rtf` ≥ 0.9. 아니면 버리고 같은 쪽을 하나 더 돈다.
- 판정:

| 번호 | 무엇 | 통과 조건 |
|---|---|---|
| B1 | 출고 같음 | 켬 3판 모두 `all_orders_finished` 참이고, 출고 수가 끔 3판의 최소값 이상 |
| B2 | 접촉 | 접촉 판(`min_distance_m` < 0.17 m, 청소 칸 기준과 같은 값) 수가 켬 ≤ 끔 |
| B3 | 막힘 사건이 늘지 않음 | 3판 합 `LOCAL_YIELD` + `BLOCKED_WAIT`가 켬 ≤ 끔. 늘면 미달이고, 늘어난 사건마다 자리(로봇 · 시각 · 가까운 지점)와 까닭을 적는다(충전 칸 E-x ↔ P-x, 도크 줄, 급행 어디인지) |

- 판정 불가: 끔 3판 가운데 2판 이상이 `all_orders_finished` 거짓이면(`fixed_line_collision_check:=true` 자체가 v7 주문을 못 끝내게 하는 경우) B를 판정하지 않고 그 사실과 끔 판의 막힌 자리를 적는다.
- 칸 B는 B1~B3을 모두 채워야 "헛막힘 없음"이다.

### 3.3 종합

- A1~A3 · B1~B3을 모두 채우면 "기본 끔으로 병합 가능, 켤 후보". 켜는 것은 Pi 4 측정(판 전 기준 2.3) 뒤 사용자가 정한다.
- 결과를 본 뒤 판정 줄을 바꾸지 않는다. 바꿀 일이 생기면 이 문서 끝에 "바꾼 기록"을 까닭과 함께 적는다.

## 4. 이 판의 한계

- Gazebo · 로봇 판은 돌리지 않았다. 3절의 기대는 모두 [추측]이다.
- 칸 A의 접촉은 중심 거리로만 본다(상자 방향 · 몸 방향을 쓰지 않음). `drive_check`의 `box_min_m`이 중심 거리만 남기기 때문이다.
- 칸 A의 상자 70 s와 출발 시각은 시뮬 시각 기준이다. 첫 다리에 상자가 없으면 유효 판 조건으로 버린다.
- RPP 충돌 검사가 발자국 변 위의 치명 칸을 본다는 것은 Nav2 코드를 이 판에서 다시 읽지 않았다 [추측]. 12-04 Smac 칸에서 몸 2.3 cm 틈에 "collision ahead"가 난 것과는 맞는다.

## 5. 사용자가 정할 것

| # | 정할 것 | 제안 | 까닭 |
|---|---|---|---|
| 1 | Pi 4 측정(판 전 기준 2.3, 로봇 접속) | 칸 A · B를 통과한 뒤에 한다 | 켜기 전에 필요하다. PC 원호 배치 p95 0.88~0.99 ms로 여유가 작다 |
| 2 | 시뮬 기본 `fixed_line_collision_check`(지금 끔)를 이 칸처럼 켜고 볼지 | 이 칸에서만 켠다(기본은 그대로) | 실물은 켜져 있어, 끔 기본이면 고정 경로 옆 물체 장면이 실물과 다르게 돈다 |
| 3 | 발자국 판정을 실물에서 켤지 | 지금은 켜지 않는다(12-04 결정 4번 그대로) | 1번과 칸 A · B 결과가 먼저다 |
