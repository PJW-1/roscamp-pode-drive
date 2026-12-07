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
| 판정 기록 | `sim/fleet_gz_sim/fleet_gz_sim/drive_check.py` | `--raw`(기본 끔): 다리마다 실제 자세(t, x, y, yaw), 다리 시작 때 상태와 상태가 바뀐 시각(`RobotState.stamp`), 상자 묶음이 바뀐 시각(표시 `header.stamp`)과 상자 자리 · 방향 · 크기, 다리의 경로 점을 JSON에 더 쓴다 |
| 판정 도구 | `sim/fleet_gz_sim/fleet_gz_sim/footprint_judge.py` | 칸 A: 몸 다각형-상자 사각형 틈, 상자 때문에 기다림 · 실패, 유효 판. 칸 B: `events.csv`의 `LOCAL_YIELD` 일화 · `BLOCKED_WAIT` 수 |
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
- Codex 1회차 반영(판정 도구): `test_footprint_judge.py` 12개, `test_drive_check.py`에 3개(`--raw`, `box_specs`). 먼저 써서 실패를 봤다(`test_drive_check.py` 3 failed, `footprint_judge` 모듈 없음으로 수집 실패).
  구현 뒤 두 파일 20 passed, `sim/fleet_gz_sim/test` 전체 730 passed [확정, 출력 끝줄].
- Codex 2회차 반영: `test_footprint_judge.py` 20개(바뀐 시각 같은 자세, 끝 자세, 막힌 뒤 실패, 걸려 있던 상태, 짧은 복구, 지나간 뒤 기다림, `NEAR_M` 근거), `test_drive_check.py`에 표시 시각 · 상태 시각 · 다리 시작 상태 · 경로 점.
  먼저 실행: 1회차 판정 도구에 대해 `15 failed, 5 passed, 1 skipped`(Windows), drive_check `3 failed, 28 passed`(WSL). 구현 뒤 두 파일 31 passed, `sim/fleet_gz_sim/test` 전체 741 passed [확정, 출력 끝줄].
- 헤드리스(`sim/fake_robots`)는 pode_fsm에서 `admin` · `backup` · `local_yield` · `params` · `yield_nav`만 가져다 쓰고 costmap 판정 · `node.py`는 쓰지 않는다 [확정, `grep "from pode_fsm" sim/fake_robots`]. 그래서 헤드리스 판은 이 플래그와 관계없고 돌리지 않았다(판 전 기준 U5와 같음).
- Pi 4 숫자는 없다. PC 시간은 12-04 그대로다(`results/2026-12-04/obstacle_footprint/pc_timing/results.txt`, 원호 배치 회전 포함 p95 0.883 ms, 기준 1.0 ms에 여유가 작다).

## 3. Gazebo 확인 (주 세션이 돌린다, 판 전 기준)

두 칸이다. A는 **효과**(선 옆 상자에서 켬이 끔과 다르게, 안전하게 끝나는가), B는 **회귀**(평소 주문에서 켬이 헛막힘을 만들지 않는가, 12-04 기준 2.4절을 그대로 씀).
공통: `.heavy_run.lock`을 잡는다. 판마다 launch를 새로 띄운다(상자 시각이 시뮬 절대 시각이다). 도메인은 주 세션이 고른다(85 · 86 · 94 · 95는 주 세션 Gazebo 몫).
켬 · 끔 순서는 ABBA로 번갈아 한쪽에 시간 흐름이 몰리지 않게 한다.

### 3.1 칸 A: 선 옆 상자 (D2, 한 대, 켬 5판 · 끔 5판)

- 순서(10판): 끔 · 켬 · 켬 · 끔 · 끔 · 켬 · 켬 · 끔 · 끔 · 켬. 버린 판은 같은 쪽으로 바로 하나 더 돌고, 버린 판과 까닭을 적는다.
- `fixed_line_collision_check:=true`로 돈다. 실물은 고정 경로 controller 셋도 충돌 검사를 켠다 [확정, `pode/pode_nav_config/params/nav2_params.yaml:128, 163, 198` `use_collision_detection: true`]. 시뮬 기본(끔)이면 RPP가 서지 않아 상자를 밀고 지나가고, pode_fsm은 1 s 넘게 섰을 때만 판정하므로 켬 · 끔이 같아진다.
- 판 하나(창 둘, 같은 도메인 · 같은 격리 환경):

```bash
# 창 1: Gazebo + Nav2 + pode_fsm 한 대. <켬|끔>에 true|false
ros2 launch fleet_gz_sim one_pode.launch.py layout:=d2 start:=N_W obstacles:=d2_side_box \
  fixed_line_collision_check:=true lidar_noise:=0.003 gui:=false rviz:=false \
  fsm_block_footprint:=<true|false>
# 창 2: 로봇이 IDLE이 되고 상자가 놓인 뒤(시뮬 20 s) 출발. 다리 한도 200 s. --raw가 판정에 필요하다
ros2 run fleet_gz_sim drive_check --plan side_box --wait-box 60 --timeout 200 --raw \
  --json <결과 폴더>/run<번호>_<on|off>.json
# drive_check가 끝나면 창 1을 C-c로 끝낸다. 판정(판마다 한 줄 JSON):
python3 -m fleet_gz_sim.footprint_judge side_box <결과 폴더>/run*_*.json
```

- 판정 도구 `sim/fleet_gz_sim/fleet_gz_sim/footprint_judge.py`(`judge_leg`)가 상자 옆 첫 다리(`results[0]`, `N_W→X_W→X_E→N_E`)에서 재는 것:
  - 몸-상자 틈: 실제 자세(`/pode1/sim/truth`)마다 local costmap 발자국 다각형(`nav2_params.yaml:323`, 시뮬도 같은 파일)과 상자 사각형(표시의 자리 · 방향 · 크기) 사이 가장 짧은 거리. 겹치면 0.
  - 상자가 놓여 있음: 표시 묶음의 시각으로 판단한다. 놓은 시각 · 치운 시각과 **같은 시각의 자세는 놓여 있는 쪽**으로 본다(보수적인 쪽).
  - "상자 옆": 몸-상자 틈 ≤ **0.55 m**(`NEAR_M`). 까닭: pode_fsm 앞 판정은 앞 경로 `block_lookahead_m` 0.5 m(`pode/pode_fsm/pode_fsm/params.py`, `obstacle_watch.py` `_ahead`)의 자세에 몸을 놓아 보고, 몸 앞 끝이 중심에서 0.04 m라 0.54 m 안의 물체에 설 수 있다. 0.01 m를 더했다. RPP 충돌 앞보기(0.6 s × 0.12 m/s = 0.072 m)는 그 안에 든다.
  - 섬: 0.5 s 창 안 이동 거리의 합 / 0.5 s < 0.02 m/s이고 회전량의 합 / 0.5 s < 0.1 rad/s(표본이 성기면 창 시작을 걸치는 구간은 창 안에 든 시간 비율만큼만 더한다)(pode_fsm `stopped_speed_mps` · `stopped_turn_rps`와 같은 값). 창 양 끝 변위가 아니라 합이라 앞뒤로 움직여 제자리로 와도 선 것이 아니다.
  - 기다림 구간(`waits`): 상자가 놓여 있고 상자 옆이며, **상자가 경로를 따라 로봇 앞 0.5 m 안**(`LOOKAHEAD_M`, 상자 중심을 다리 경로 `raw.path`에 투영한 길이 - 로봇 중심을 투영한 길이 가 0 이상 0.5 m 이하, 이미 지난 뒤는 안 든다)이고, 그때 **걸려 있는** 상태가 `RECOVERING`/`BLOCKED`이거나 서 있는 표본이 이어진 구간. 상태는 바뀐 순간만이 아니라 다리 시작 때 상태부터 이어서 보므로, 멀리서 시작해 상자 옆으로 이어진 상태도 든다. 구간마다 시작 · 끝 시각, 길이, 시작 자리, 걸린 상태를 적는다. 기다림과 `passed_while_present`는 결과 시각 `end_t` 이하의 자세만 쓰고(drive_check가 결과 뒤 0.3 s 더 받는 자세는 쓰지 않는다, 틈 · `min_gap_present_m` · 상자 옆 진입은 받은 자세 전체로 본다), 상태는 시각으로만 안정 정렬해 같은 시각은 받은 순서를 지킨다.
  - `blocked`: 길이 ≥ 1.0 s(pode_fsm `block_report_s`)인 기다림 구간이 있다.
  - `passed_while_present`: 상자가 놓여 있는 동안 로봇 중심이 다리 경로 위에서 상자 자리(상자 중심을 경로에 투영한 길이)를 지났다.
  - `box_wait`(상자 때문에 기다림): 길이 ≥ **5.0 s**인 기다림 구간이 있고(섬 1 s + LOCAL_YIELD 기다림 2 s를 넉넉히 넘김, 다른 까닭의 짧은 복구를 거름), `passed_while_present`가 거짓이다(상자가 치워지기 전에 지나가지 않았다).
  - `box_failure`(상자 때문에 실패): 다리가 성공이 아니고, (가) 그 앞에 `blocked` 구간이 있었거나(그 사이 상자가 치워진 뒤 시간 초과로 끝나도 든다), (나) 결과 시각 `end_t`에 상자가 놓여 있고 결과 시각 이하의 마지막 자세가 상자 옆이었다. drive_check가 결과 뒤 0.3 s 더 받는 자세는 쓰지 않는다.
  - `min_gap_present_m`: 상자가 놓여 있던 동안의 가장 작은 틈.
- 유효 판(`valid`, 하나라도 어기면 버림): (1) 첫 다리 `sim_s / wall_s` ≥ 0.9, (2) 상자 기록과 경로 점이 있다, (3) 로봇이 처음 상자 옆에 든 때 상자가 놓여 있었다(`box_at_approach`), (4) 첫 다리가 실패했다면 `box_failure`다. 막힌 구간 없이 상자 옆이 아닌 곳에서 난 실패(목표 거절 등)만 버린다. **켬의 상자 때문인 실패는 버리지 않고 A2 미달로 센다.**
- 판정:

| 번호 | 무엇 | 통과 조건 |
|---|---|---|
| A1 | 켬이 닿지 않음 | 켬 유효 5판 모두 `min_gap_present_m` > 0 |
| A2 | 켬이 끝까지 감 | 켬 유효 5판 모두 `succeeded` = 4 |
| A3 | 켬이 상자 때문에 기다렸음(장면이 듦) | 켬 유효 5판 모두 `box_wait` 참. 못 채우면 칸 A를 "장면 무효"로 적고 A4를 판정하지 않는다 |
| A4 | 효과 | 끔 유효 5판 가운데 3판 이상이 `box_failure` 참 또는 `min_gap_present_m` = 0 |

- 읽는 법: A1~A3을 채우면 "켬이 선 옆 상자에서 닿지 않고 기다렸다 간다". A4까지 채우면 "끔과 다르다(효과 있음)". A4를 못 채우면 "이 장면에서는 끔도 같은 결과"이고 효과는 보이지 않은 것이다. A1~A3 중 하나라도 못 채우면 켜지 않는다.
- 기대 [추측]: 끔은 RPP가 "collision ahead"로 서고 FollowPath가 중단되면, pode_fsm이 복구(후진 · 다시 보내기, `recovery_attempts` 2, 회당 10 s)를 하다가 앞 판정이 거짓이라 `NAV_ABORTED`로 끝낸다. 켬은 앞 발자국이 막혀 `LOCAL_YIELD`(RECOVERING) → `BLOCKED`로 기다리다 시뮬 90 s에 상자가 치워지면 1 s 뒤 다시 보낸다.

### 3.2 칸 B: 평소 주문 회귀 (v7, 운반 3대, 켬 3판 · 끔 3판)

12-04 판 전 기준 2.4절의 제안을 판정 줄로 고정한다.

- 순서(6판): 끔 · 켬 · 켬 · 끔 · 끔 · 켬. 시나리오 `gz_v7`(주문 8건, 3대, 청소 로봇 없음).
- 칸 A와 같은 까닭으로 두 쪽 모두 `fixed_line_collision_check:=true`. W 도킹은 시뮬 도킹 대역(`sim_dock_stub:=true`)으로 한다. 기본(false)이면 진짜 pode_fsm이 `DOCK_UNAVAILABLE`로 도킹을 끝내 주문이 끝나지 않는다(12-05 G9).

```bash
ros2 launch fleet_gz_sim gz.launch.py layout:=v7 scenario:=gz_v7 gui:=false rviz:=none \
  sim_dock_stub:=true fixed_line_collision_check:=true fleet_record:=true \
  result_dir:=<결과 폴더>/run<번호>_<on|off> fsm_block_footprint:=<true|false>
# 시나리오 모니터가 끝나면 launch가 스스로 끝난다. 사건 수(판마다 한 줄 JSON):
python3 -m fleet_gz_sim.footprint_judge events <결과 폴더>/run*_*/events.csv
```

- 재는 값(`result_dir` 안):
  - `summary.json`의 `checks.all_orders_finished.value`, `checks.orders_shipped.value`, `checks.orders_partial.value`, `checks.orders_canceled.value`, `checks.orders_held.value`.
  - `fleet_check.json`의 `min_distance_m`(로봇 중심 거리)와 `real_time_factor`.
  - `events.csv`에서 `footprint_judge events`가 센 `LOCAL_YIELD`(로봇마다 **일화 시작만**: 관제는 단계가 바뀔 때마다 한 줄, 끝날 때 `ends ...` 한 줄을 낸다, `pc/fleet_core/fleet_core/traffic/zone/blocked.py` `_note_local_yield`)와 `BLOCKED_WAIT`(일화마다 한 번, 같은 파일 `_event_once`).
  - 참고로 `python tools/yield_report.py <결과>/fleet_record.jsonl`의 단계별 표를 붙인다.
- 유효 판: `fleet_check.json`의 `real_time_factor` ≥ 0.9. 아니면 버리고 같은 쪽을 하나 더 돈다.
- 판정할 수 있는 조건: 끔 3판 **모두** 정상으로 끝났다(`all_orders_finished` 참, 출고 8, 부분 · 취소 · 보류 0). 하나라도 아니면 칸 B는 판정하지 않고, 그 끔 판이 어디서 왜 막혔는지 적는다(`fixed_line_collision_check:=true` 자체가 v7 주문을 막는 경우).
- 판정:

| 번호 | 무엇 | 통과 조건 |
|---|---|---|
| B1 | 주문 결과 같음 | 켬 3판 **판마다** `all_orders_finished` 참, 출고 8, 부분 0, 취소 0, 보류 0(끔과 같은 결과) |
| B2 | 접촉 | 접촉 판(`min_distance_m` < 0.17 m, 청소 칸 기준과 같은 값) 수가 켬 ≤ 끔 |
| B3a | LOCAL_YIELD 일화가 늘지 않음 | 3판 합 `LOCAL_YIELD` 일화 수가 켬 ≤ 끔 |
| B3b | BLOCKED_WAIT가 늘지 않음 | 3판 합 `BLOCKED_WAIT` 수가 켬 ≤ 끔 |

- B3a · B3b 가운데 하나라도 늘면 미달이고, 늘어난 사건마다 로봇 · 시각 · 가까운 지점과 까닭을 적는다(충전 칸 E-x ↔ P-x, 도크 줄, 급행 어디인지).
- 칸 B는 B1 · B2 · B3a · B3b를 모두 채워야 "헛막힘 없음"이다.

### 3.3 종합

- A1~A3 · B1~B3을 모두 채우면 "기본 끔으로 병합 가능, 켤 후보". 켜는 것은 Pi 4 측정(판 전 기준 2.3) 뒤 사용자가 정한다.
- 결과를 본 뒤 판정 줄을 바꾸지 않는다. 바꿀 일이 생기면 이 문서 끝에 "바꾼 기록"을 까닭과 함께 적는다.

## 4. 이 판의 한계

- Gazebo · 로봇 판은 돌리지 않았다. 3절의 기대는 모두 [추측]이다.
- 칸 A의 틈은 실제 자세 표본마다 잰다. 표본 사이(0.12 m/s에서 실제 위치 약 30 Hz면 약 4 mm [추측: 주기는 재지 않음])의 움직임은 보지 않는다. 시뮬 몸의 충돌 모양은 발자국 다각형과 다를 수 있다(`wheel_shape`).
- 상자 · 상태 시각은 메시지 시각을 쓰고, 시각이 0이면 그때 받은 마지막 실제 위치 시각으로 적는다. pode_fsm은 `RobotState.stamp`에 그 상태와 함께 낸 자세의 TF 시각(없으면 노드 시계)을 넣는다 [확정, `pode/pode_fsm/pode_fsm/node.py:684-688`]. 그래서 상태 시각은 TF 나이만큼(pose_timeout 안) 이를 수 있다. 상자가 표시보다 먼저 · 늦게 Gazebo에서 사라지는 차이는 보지 않는다.
- 칸 A의 상자 70 s와 출발 시각은 시뮬 시각 기준이다. 로봇이 상자 옆에 들 때 상자가 없으면 유효 판 조건으로 버린다.
- RPP 충돌 검사가 발자국 변 위의 치명 칸을 본다는 것은 Nav2 코드를 이 판에서 다시 읽지 않았다 [추측]. 12-04 Smac 칸에서 몸 2.3 cm 틈에 "collision ahead"가 난 것과는 맞는다.

- 칸 A 기다림의 앞보기는 상자 중심 · 로봇 중심을 경로 꺾은선에 투영한 길이로 잰다. 상자가 경로 끝점 밖에 있어 투영이 끝점으로 잘리는 경우는 고치지 않았다(짧은 다리 끝 근처에서 앞보기가 어긋날 수 있다).

### 4.1 고침-검토 3회를 채우고 남긴 판정 도구 결함 (12-06 Codex 3회차, 1 ~ 4는 12-07 고침)

주 세션이 `footprint_judge.py`에서 셋을 직접 확인했다(1 · 3 · 4). 2는 코드의 조건으로 보아 맞다. 넷 모두 칸 A의 판정을 뒤집을 수 있으므로, **고치기 전에는 칸 A Gazebo 판을 돌리지 않는다**(돌려도 "판정 못 함"). 칸 B(평소 주문 회귀)는 이 도구를 쓰지 않는다. [확정]

1. 결과 뒤 표본이 섞인다: 기다림 구간과 `passed_while_present`(`footprint_judge.py:196`)는 truth 전체로 만든다. `drive_check`는 결과 뒤 0.3 s를 더 모으므로, 결과 전 0.8 s 정지가 1 s를 넘어 `box_failure`가 되거나, 4.8 s 정지가 5 s를 넘어 A3을 채울 수 있다. 고칠 길: 기다림 · 지남 판단도 `end_t` 이하 표본만 쓴다.
2. 0.55 m 띠 안의 무관한 정지도 "상자 때문에 기다림"으로 센다(`footprint_judge.py:202`): 몸 틈과 정지만 보고 상자가 경로 앞보기(0.5 m) 안인지 보지 않는다. 예: 급행 `(1.20, 0.89)`에서 동쪽을 보고 서면 몸-상자 틈 약 0.435 m지만 경로를 따라 상자까지 약 0.574 m다. 고칠 길: 경로를 따라 로봇 앞 0.5 m 안에 상자가 있을 때만 센다.
3. 같은 시각 상태의 순서가 뒤집힌다(`footprint_judge.py:198`): `(시각, 상태 문자열)` 전체로 정렬하므로 같은 stamp(TF 시각이라 겹칠 수 있음)의 `RECOVERING` → `MOVING`이 문자열 순서로 `RECOVERING`으로 남을 수 있다. 고칠 길: 시각으로만 정렬하는 안정 정렬(받은 순서 유지).
4. "창 평균 속도"가 창 양 끝 변위다(`footprint_judge.py:130`): 0.5 s 안에 앞뒤로 움직여 제자리로 오면 서 있다고 본다. 고칠 길: 창 안 이동 거리 합 / 창 길이.
5. [추측] 상태 · 상자 stamp가 truth와 같은 시계인지, 얼마나 앞서는지 확인하지 않는다(`drive_check.py:86`). 제공된 launch는 장애물 노드에 시뮬 시계를 주므로 실제로 어긋날지는 모른다.

## 5. 사용자가 정할 것

| # | 정할 것 | 제안 | 까닭 |
|---|---|---|---|
| 1 | Pi 4 측정(판 전 기준 2.3, 로봇 접속) | 칸 A · B를 통과한 뒤에 한다 | 켜기 전에 필요하다. PC 원호 배치 p95 0.88~0.99 ms로 여유가 작다 |
| 2 | 시뮬 기본 `fixed_line_collision_check`(지금 끔)를 이 칸처럼 켜고 볼지 | 이 칸에서만 켠다(기본은 그대로) | 실물은 켜져 있어, 끔 기본이면 고정 경로 옆 물체 장면이 실물과 다르게 돈다 |
| 3 | 발자국 판정을 실물에서 켤지 | 지금은 켜지 않는다(12-04 결정 4번 그대로) | 1번과 칸 A · B 결과가 먼저다 |
| 4 | 4.1절 판정 도구 결함 넷을 고칠지(고침-검토 4회째) (12-07 고침) | 고친다: 넷 모두 작은 고침이고 고칠 길이 정해져 있다 | 고치기 전에는 칸 A 판을 돌려도 판정 못 함이다. 고침-검토 3회 규칙으로 멈춰 사용자에게 넘긴다 |

## 판 전 수정 기록

- 2026-12-06, Codex 검토 1회차(`270d540d..ad6f8a80`, 판을 하나도 돌리기 전): 칸 B 명령에 `sim_dock_stub:=true`, 유효 판 칸 이름 `rtf` → `real_time_factor`,
  A1을 중심 거리 0.096 대신 몸 다각형-상자 틈 > 0으로(중심 거리는 옆 0.085 · 앞뒤 0.080에서 0.117이어도 몸이 겹친다),
  유효 판 · A3 · A4를 "상자가 놓여 있고 로봇이 상자 옆(틈 ≤ 0.20 m)일 때"로 좁힘(그 밖의 실패는 버리고 보충),
  B1을 끔의 최소값 대신 끔 3판 모두 정상 + 켬 판마다 같은 결과로, B3을 `LOCAL_YIELD` 일화 · `BLOCKED_WAIT` 따로 세기로 바꿨다.
  판정 도구 `footprint_judge.py`와 `drive_check --raw`를 더했다.
- 2026-12-06, Codex 검토 2회차(`ad6f8a80..4e4cc71b`, 판 전): "상자 옆"을 0.20 → 0.55 m(pode_fsm 앞 판정 0.5 m + 몸 앞 0.04 m),
  상자 시각을 표시 시각 · 상태 시각을 `RobotState.stamp`로, 바뀐 시각과 같은 자세는 상자가 있는 쪽으로,
  끝 자세를 결과 시각 이하의 마지막 자세로, A3을 상태 바뀜 한 번 대신 "상자 옆 5 s 이상 기다리고 상자가 있는 동안 지나가지 않음"(걸려 있는 상태와 섬 포함)으로,
  실패를 "막힌 구간 뒤이거나 상자 옆"이면 상자 때문인 실패로 세고 그 밖만 버리게 바꿨다(켬의 실패가 성공으로 바뀌어 들어오지 않게).

- 2026-12-07, 판 전, 4.1절 결함 1 ~ 4 고침(사용자 결정: 고침-검토 4회째 허용), 커밋 SHA 3b3edd4e. 경로 정보는 `raw.path`(다리 계획 경로)를 썼다.
- 2026-12-07, 판 전, Codex 1회차(`3b3edd4e..806797c0`) 지적 1 · 2 · 3 고침(앞보기 하한 0, 창 분모 0.5 s와 시작 걸친 구간 보간, 틈은 전체 표본 · 기다림과 지남만 `end_t` 이하), 4 기각(왕복 시험은 5표본 = 0.5 s 주기라 창 양 끝이 같은 자리이고 고치기 전 실패를 확인함), 커밋 SHA 78669259.

## Gazebo 결과 (12-07) 칸 A

칸 B(평소 주문 회귀)는 판 중, 다음 절에 적음.

### 판정

| 번호 | 통과 조건(3.1절) | 값 | 결과 |
|---|---|---|---|
| A1 | 켬 유효 5판 모두 `min_gap_present_m` > 0 | 켬 5판 0.0379 ~ 0.0465 m | 채움 |
| A2 | 켬 유효 5판 모두 `succeeded` = 4 | 켬 5판 모두 4 | 채움 |
| A3 | 켬 유효 5판 모두 `box_wait` 참 | 켬 5판 모두 참 | 채움 |
| A4 | 끔 유효 5판 가운데 3판 이상 `box_failure` 참 또는 `min_gap_present_m` = 0 | 0/5(끔 5판 모두 `box_failure` 거짓, 틈 0.0346 ~ 0.0452 m) | **미달** |

- 칸 A 결론: 켬은 선 옆 상자에서 닿지 않고 기다렸다 간다(A1 ~ A3 채움). 끔도 똑같이 기다렸다 갔다. **이 장면에서는 끔도 같은 결과이고, 발자국 판정의 효과는 보이지 않았다**(A4 미달, 3.1절 읽는 법).
- 3.3절 종합(A1 ~ A3 · B1 ~ B3)은 칸 B가 끝나야 정한다. A4는 3.3절 종합 조건에 들지 않는다. 그래서 칸 B를 채우면 3.3절 글자대로는 "기본 끔으로 병합 가능, 켤 후보"가 된다. 다만 "켤 후보"의 근거인 효과는 이 판에서 보이지 않았다(아래 "사용자가 정할 것" 1번).
- 판정 줄은 바꾸지 않았다.

### 판 조건

- 브랜치 `feat/obstacle-footprint-v2-2026-12-06`, 빌드 HEAD `90e4de73`(차례 사슬 로그 `build w6-footprint start 09:24:28 HEAD 90e4de73 dirty=[]`), 빌드 폴더 WSL `~/gg_build/w6-footprint`.
- 2026-12-07 01:47에 시작한 차례 사슬의 아홉 번째 일 `g14a`. 시각은 사슬 로그(`chain1207.log`)에서 읽었다: 일 시작 09:24:28, 빌드 끝 09:25:12, 첫 판 시작 09:25:13, 마지막 판 drive_check 끝 09:49:05, 판정 도구 끝(`footprint_judge side_box done jrc=0`), 일 끝 09:49:14(`JOB g14a end rc=0`).
- 판마다 같은 명령(3.1절 그대로): `one_pode.launch.py layout:=d2 start:=N_W obstacles:=d2_side_box fixed_line_collision_check:=true lidar_noise:=0.003 gui:=false rviz:=false fsm_block_footprint:=<true|false>`, `drive_check --plan side_box --wait-box 60 --timeout 200 --raw`. 판마다 launch를 새로 띄웠다.
- 순서는 3.1절대로 끔 · 켬 · 켬 · 끔 · 끔 · 켬 · 켬 · 끔 · 끔 · 켬. 10판 모두 유효(`validity.txt`), 버린 판 · 더 돈 판 · 멈춘 판 없음. 메모리 안전장치는 판마다 앞 확인 `[guard] pre: ok`, 뒤 정리 `[guard] post: clean`(남은 메모리 WSL 15186 ~ 15201 MB, Windows 14903 ~ 16015 MB).
- 판 시작(사슬 로그 `runN_* start`) · drive_check 끝(`drive_check rc`): run1_off 09:25:13 · 09:27:29, run2_on 09:27:33 · 09:29:51, run3_on 09:29:54 · 09:32:12, run4_off 09:32:15 · 09:34:32, run5_off 09:34:35 · 09:36:54, run6_on 09:37:31 · 09:39:46, run7_on 09:39:49 · 09:42:05, run8_off 09:42:08 · 09:44:25, run9_off 09:44:28 · 09:46:45, run10_on 09:46:48 · 09:49:05. drive_check 끝 코드는 모두 0.
- 원본: WSL `~/gz_runs/footprint_a/`(판마다 `.json` · `.launch.log` · `.drive.log`, `validity.txt`, `side_box_judge.jsonl`, `judge.err` 0바이트). 작은 사본: `run_1207_a/`(아래 "사본").

### 판마다 결과

시각은 시뮬 시각(s). 상자는 10판 모두 시뮬 20.196 ~ 20.232 s에 놓이고 90.604 ~ 90.616 s에 치워졌다(`raw.boxes`). 첫 다리 sim/wall은 10판 모두 0.998이다(유효 판 기준 0.9 이상).

| 판 | `block_footprint`(pode_fsm 파라미터 파일) | 첫 다리 sim / wall (s) | `min_gap_present_m` | 기다림 구간 t0 → t1 (길이) | 기다림 시작 자리 | RECOVERING | BLOCKED | 다시 MOVING | RPP collision 줄 | follow_path 중단 | local yield 진입 | 후진 | succeeded | `box_wait` | `box_failure` |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| run1_off | false | 75.06 / 75.20 | 0.0346 | 36.432 → 90.576 (54.144) | (1.6263, 0.8425) | 37.06 | 39.06 | 93.96 | 24 | 1 (104) | 1 | 0 | 4 | 참 | 거짓 |
| run2_on | true | 76.03 / 76.16 | 0.0403 | 36.324 → 90.576 (54.252) | (1.6207, 0.8485) | 37.40 | 39.40 | 94.32 | 31 | 1 (104) | 1 | 0 | 4 | 참 | 거짓 |
| run3_on | true | 76.97 / 77.11 | 0.0426 | 36.180 → 90.576 (54.396) | (1.6254, 0.8561) | 36.78 | 38.78 | 94.08 | 21 | 1 (104) | 1 | 0 | 4 | 참 | 거짓 |
| run4_off | false | 75.85 / 76.00 | 0.0452 | 36.468 → 90.612 (54.144) | (1.6242, 0.8575) | 37.04 | 39.04 | 94.14 | 21 | 1 (104) | 1 | 0 | 4 | 참 | 거짓 |
| run5_off | false | 77.90 / 78.02 | 0.0364 | 36.324 → 90.612 (54.288) | (1.6237, 0.8426) | 37.10 | 39.10 | 93.80 | 24 | 1 (104) | 1 | 0 | 4 | 참 | 거짓 |
| run6_on | true | 74.77 / 74.90 | 0.0379 | 36.648 → 90.576 (53.928) | (1.6196, 0.8420) | 37.20 | 39.20 | 94.10 | 21 | 1 (104) | 1 | 0 | 4 | 참 | 거짓 |
| run7_on | true | 75.17 / 75.29 | 0.0382 | 36.576 → 90.576 (54.000) | (1.6169, 0.8396) | 37.20 | 39.20 | 93.90 | 21 | 1 (104) | 1 | 0 | 4 | 참 | 거짓 |
| run8_off | false | 75.78 / 75.90 | 0.0434 | 36.396 → 90.576 (54.180) | (1.6222, 0.8512) | 36.98 | 38.98 | 94.48 | 21 | 1 (104) | 1 | 0 | 4 | 참 | 거짓 |
| run9_off | false | 75.82 / 75.94 | 0.0427 | 36.252 → 90.576 (54.324) | (1.6269, 0.8561) | 36.78 | 38.78 | 93.88 | 21 | 1 (104) | 1 | 0 | 4 | 참 | 거짓 |
| run10_on | true | 77.04 / 77.16 | 0.0465 | 36.324 → 90.576 (54.252) | (1.6178, 0.8529) | 36.82 | 38.82 | 93.94 | 21 | 1 (104) | 1 | 0 | 4 | 참 | 거짓 |

- 열 출처: `block_footprint`는 WSL `/tmp/launch_params_*`(`run_1207_a/params_block_footprint.txt`). 틈 · 기다림 · `box_wait` · `box_failure` · succeeded는 `side_box_judge.jsonl`. RECOVERING · BLOCKED · 다시 MOVING은 첫 다리 `raw.states`(`RobotState.stamp`). RPP collision 줄 · 중단 · local yield 진입(`state MOVING -> RECOVERING wait`) · 후진(`backup #`)은 판의 `launch.log` 줄 수.
- 10판 모두 `blocked` 참, `passed_while_present` 거짓, `box_at_approach` 참, 기다림 구간은 하나씩이고 걸린 상태는 `[BLOCKED, RECOVERING]`이다. 네 다리 모두 성공했다.
- 켬 · 끔 평균: 처음 RECOVERING 켬 37.08 s · 끔 36.99 s, 다시 MOVING 켬 94.07 s · 끔 94.05 s, 틈 켬 0.0411 m · 끔 0.0405 m. 두 쪽의 범위가 겹치고 상태 흐름이 같다.
- 판 하나의 흐름(10판 같음, `launch.log`): RPP가 1.0 ~ 1.55 s(벽시계) 동안 `RegulatedPurePursuitController detected collision ahead!`를 21 ~ 31줄 낸다 → `Controller patience exceeded` → `[follow_path] [ActionServer] Aborting handle.` → pode_fsm `follow_path #1 aborted: 104` → `state MOVING -> RECOVERING wait (self-recovery attempts used 1)` → 정확히 2 s 뒤 `state RECOVERING -> BLOCKED` → 상자가 치워진 뒤 3.2 ~ 3.9 s(시뮬)에 다시 MOVING. 그 뒤로 collision 줄은 없다.
- 판정 도구의 기다림 시작(36.18 ~ 36.65 s)이 RECOVERING(36.78 ~ 37.40 s)보다 0.5 ~ 1.1 s 이르다. RPP가 먼저 서서 "섬" 표본이 이어진 때부터 세기 때문이다. 기다림 끝 90.58 ~ 90.61 s는 상자가 치워진 때다(상자가 없으면 기다림으로 세지 않는다).
- 둘째 다리(`N_E→X_E→O`, 상자 옆을 오름)는 10판 모두 상자가 치워진 뒤 돌았다(`box_min_m` 빈칸). 상자 옆 장면은 첫 다리에서만 났다.

### 까닭

#### 1. 끔 · 켬은 정말 다르게 설정됐다 [확정]

- 경로: launch 인자 `fsm_block_footprint` → `one_pode.launch.py:105-112`가 `true`일 때만 `fsm_extra["block_footprint"] = "true"` → `launch_parts.py:339` `fsm_args.update(fsm_extra)` → `pode_fsm.launch.py` 인자 → pode_fsm 파라미터 `block_footprint`(`params_ros.py:41, 49`, 기본 `params.py:69` False).
- 판에서 쓴 값: launch가 `/pode1/pode_fsm`에 넘긴 파라미터 파일 10개를 WSL `/tmp`에서 찾았다. 만든 시각이 판 시작 시각과 1 s 안에서 맞고, 끔 5판은 `block_footprint: false`, 켬 5판은 `block_footprint: true`다(`run_1207_a/params_block_footprint.txt`). 두 쪽 파일은 이 줄만 다르다.
- 판 명령도 쪽마다 다르다: `gz_queue.sh` `job_g14a`의 `fp=false; [ "$c" = on ] && fp=true` → `fsm_block_footprint:=$fp`. 빌드는 HEAD `90e4de73`, 바뀐 파일 없음(`dirty=[]`).
- 그래서 판은 유효하다. 같은 결과는 설정 실수가 아니다.
- pode_fsm은 시작할 때 이 값을 로그에 찍지 않는다. 노드가 실제로 읽은 값(`ros2 param get`)은 판 중에 보지 않았다. 파라미터 파일이 노드 시작 인자로 넘어가므로 같은 값이라고 본다.

#### 2. 끔에서 BLOCKED가 난 까닭

3.1절 끝의 기대 [추측]은 "끔은 RPP collision ahead → FollowPath 중단 → 복구 2회 → 앞 판정 거짓이라 `NAV_ABORTED`"였다. 실제 끔 흐름은 켬과 똑같이 RPP 중단 → local yield 기다림 → BLOCKED → 상자가 치워진 뒤 다시 감이었다.

(가) 상태 흐름이 코드의 어느 길인가 [확정, 코드와 로그 줄]

1. RPP 충돌 검사(`nav2_params.yaml:128, 163, 198` `use_collision_detection: true`, 시뮬은 `fixed_line_collision_check:=true`로 켬)가 멈춘다. 두 쪽 모두 같다. 이것은 Nav2 쪽이고 `block_footprint`와 관계없다.
2. controller patience가 지나 FollowPath가 104로 끝난다(`Controller patience exceeded` 다음 줄).
3. pode_fsm `core.py:261`: 중단이고 아직 막힘 표시가 없고 `_can_recover`면 `_start_attempt`. 기본 `local_yield` True(`params.py:59`)라 복구 한도는 1(`recovery.py:19`)이고, 후진 · 다시 보내기 대신 `_start_yield`(`recovery.py:41-42`, `yield_moves.py:29-41`)로 간다. 이 단계는 앞 판정을 보지 않는다. 그래서 끔 · 켬이 같이 `RECOVERING wait`가 된다. 3.1절 기대의 "복구 2회(후진 · 다시 보내기)"는 `local_yield` 끔일 때의 길이었다.
4. `yield_moves.py:44-66` `_watch_yield`: 기다리는 2 s(`local_wait_s` 2.0, `params.py:60`) 동안 앞 판정이 1 s(`block_clear_s`, `params.py:21`) 이어서 거짓이면 다시 보낸다(56-58행). 2 s가 다 가도록 그러지 않으면 상대 로봇이 없어 후진 거리 0 → `_yield_blocked`(63-65행)로 BLOCKED. 10판 모두 정확히 2 s 뒤 BLOCKED였으므로, **끔에서도 앞 판정이 1 s 이어서 거짓인 적이 없었다**.
5. BLOCKED에서 `obstacle_watch.py:35-51`: `waiting_since`가 있어 앞 판정을 계속 보고, 1 s 이어서 거짓이면 다시 보낸다(52-65행). 끔도 상자가 치워질 때(90.6 s)까지 약 54 s 동안 다시 보내지 않았다. 다시 보낸 뒤 RPP 중단이 또 났다면 한도 1을 다 써서, `core.py:264`에서 앞 판정이 거짓이면 `NAV_ABORTED`였을 것이다. 중단은 판마다 1번뿐이다.
6. 끔의 앞 판정은 `node.py:481-482`: `use_footprint`가 거짓이라 `obstacle_on(grid, points)`(`costmap.py:40`)만 쓴다. 앞 경로 0.5 m(`block_lookahead_m`)를 0.02 m 간격으로 뽑은 점 가운데 하나라도 local costmap 값이 99(`INSCRIBED`, `costmap.py:8`) 이상이면 막힘이다. 4 · 5가 보여 주는 것은 이 판정이 54 s 동안 **1 s 이어서 거짓인 적이 없었다**는 것까지다. 거짓이 1 s보다 짧게 자주 끼었어도 같은 결과가 나오므로, "거의 늘 참"이었는지는 이 기록으로 알 수 없다(판정 값 자체는 기록하지 않았다).

(나) 끔의 중심선 판정이 왜 상자를 막힘으로 봤는가 [추측, 설정으로 계산. local costmap은 기록하지 않아 직접 보지 못했다]

- 1절은 "면이 0.045 m인 상자는 중심선에 99를 만들지 않는다 [추측]"이라 적었다. 이 장면의 격자 정렬에서는 맞지 않았다고 본다.
- local costmap은 `odom` 틀(`nav2_params.yaml:315`), 칸 0.025 m(320행), 굴러가는 창이다. Nav2 굴러가는 창은 처음 원점에서 칸 단위로만 옮기므로 칸 경계가 odom의 0.025 m 배수에 놓인다고 본다. 시뮬 odom 원점은 출발 자세 `N_W` (0.35, 0.65, 방향 0)라고 본다.
- 그러면 선 x = 1.63(map)은 odom 1.28로 칸 [1.275, 1.300)에 든다. 상자 서쪽 면 x = 1.675(map)는 odom 1.325로 **칸 경계에 꼭 놓인다**. 라이다 잡음(0.003 m)과 odom 표류 몇 mm로, 면에 맞은 점의 절반쯤은 한 칸 앞 [1.300, 1.325)에 치명 칸을 만든다.
- 그 칸 중심과 선이 든 칸 중심은 0.025 m 떨어진다. 내접 반지름은 0.040 m(발자국 앞 변)라 inflation이 선의 칸을 253(내접), 곧 OccupancyGrid 99로 만든다. 대각 이웃도 0.035 m라 99다. 그래서 상자 옆 y 0.706 ~ 0.786 구간의 중심선 점이 99가 되고 `obstacle_on`이 참이다.
- 반대로 면에 맞은 점이 모두 [1.325, 1.350)에 들면 두 칸(0.05 m) 떨어져 비용이 약 94로 99 밑이다. 그랬다면 3.1절 기대대로 끔이 `NAV_ABORTED`로 끝났을 것이다. 매 스캔 여러 빔이 면에 맞으므로 갱신마다 앞 칸에 든 점이 하나쯤은 있었다고 본다. 10판이 모두 같은 흐름인 것과 맞는다.
- 켬은 `node.py:489` `blocked_on(...)`(중심선 판정 OR 발자국 판정)이라 이 장면에서는 두 판정 모두 참이다. 끔 · 켬의 차이가 결과에 드러날 틈이 없었다.

#### 3. 이 장면이 효과를 보여 주지 못한 까닭과 필요한 장면 [추측]

- 발자국 판정이 결과를 바꾸는 것은 "RPP는 서는데(몸 발자국이 치명 칸에 걸림) 중심선 판정은 거짓"인 경우뿐이다. 이 장면은 상자 면이 칸 경계에 놓여 중심선 판정도 참이 됐다. 그래서 두 쪽 모두 RPP가 세우고 pode_fsm이 기다렸다.
- 그 틈은 좁다. 중심선 판정이 거짓이려면 치명 칸 중심이 선의 칸 중심에서 두 칸(0.05 m) 넘게 떨어져야 하고, 몸에 닿으려면 면이 선에서 0.056 m(반폭) 안이어야 한다. 0.025 m 칸에서 이 창은 격자 정렬에 따라 0 ~ 1 cm쯤이고, 출발 자세와 표류에 따라 달라질 수 있다.
- 효과를 보려는 장면 제안:
  1. 상자를 선에서 조금 더 민다. 이 출발 자세의 odom 격자에서는 면이 선에서 약 0.054 ~ 0.055 m(상자 `offset_m` -0.094 ~ -0.095)이면 면 점이 모두 두 칸 밖에 든다. 몸과의 겹침은 1 ~ 2 mm로 아주 작아 RPP가 서는지부터 확인해야 한다. 한 값보다 0.050 ~ 0.058 m를 몇 단계로 나눠 도는 편이 낫다.
  2. 판마다 local costmap(`/pode1/local_costmap/costmap`)을 함께 기록하고, 같은 격자에서 `obstacle_on`과 `blocked_on`을 다시 계산해 "어느 시각에 두 판정이 달랐는가"를 직접 센다. 그러면 RPP 동작과 떼어 효과를 잴 수 있다.
  3. 옆 상자 대신 몸이 선 밖으로 쓸리는 곳을 쓴다: 고정 경로 꺾임(`X_E`)의 제자리 회전에서 뒤 모서리(외접 0.0845 m)가 쓸리는 자리에 상자를 둔다. 중심선은 닿지 않고 몸만 닿는다. `footprint_view`의 끝 방향 판정이 그 경우를 겨냥한다(`obstacle_watch.py:114-122`).

### [확정] / [추측] 정리

- [확정] 10판 모두 유효, 끔 · 켬 설정이 판마다 달랐다(파라미터 파일), A1 ~ A3 채움, A4 0/5 미달, 끔 · 켬의 상태 흐름 · 시각 · 틈이 같은 범위다.
- [확정] 두 쪽 모두 처음 멈춤은 RPP 충돌 검사다(`detected collision ahead` → `Controller patience exceeded` → 104).
- [확정] 중단 뒤 RECOVERING은 앞 판정을 보지 않는 local yield 길이다. 그 뒤 BLOCKED가 2 s에 나고 54 s 이어진 것은 앞 판정이 그동안 1 s 이어서 거짓인 적이 없었다는 뜻이다(코드 길).
- [추측] 끔의 중심선 판정이 참이 된 까닭은 상자 면이 local costmap 칸 경계에 놓여 inflation 내접 비용이 선의 칸까지 온 것이다. costmap을 기록하지 않아 직접 보지 못했다.
- [추측] 3절 장면 제안은 계산만이고 돌려 보지 않았다.

### 사본

`run_1207_a/`(합쳐 약 140 KB):
- `side_box_judge.jsonl`, `validity.txt`: 원본 그대로.
- `runN_<on|off>.drive.log`: 원본 drive.log에서 다리 줄의 `raw.truth`(실제 자세 표본, 판마다 약 2100개)를 개수 · 처음 · 끝으로 줄이고, `raw.boxes`는 바뀐 때만 남겼다. 끝의 판 json 전체 출력은 뺐다. 틈 · 기다림을 다시 계산하려면 WSL 원본 `run*.json`이 있어야 한다.
- `runN_<on|off>.launch_lines.txt`: launch.log에서 로그 폴더, pode_fsm 줄, RPP collision 줄, controller patience · 중단, 상자 놓기 · 치우기 줄만 뽑았다.
- `params_block_footprint.txt`: 판마다 pode_fsm 파라미터 파일의 `block_footprint` 줄과 파일 하나의 전체.

### 못 한 것

- local costmap을 기록하지 않아 끔의 중심선 판정이 참이 된 칸을 직접 보지 못했다(2절 (나)는 계산).
- pode_fsm이 실제로 읽은 `block_footprint`를 `ros2 param get`으로 보지 않았다(파라미터 파일로 확인).
- 원본 판 json(판마다 약 330 KB)은 저장소에 넣지 않았다.
- 칸 B는 판 중이라 쓰지 않았다. 3.3절 종합은 칸 B 뒤에 정한다.
- Pi 4 측정(5절 1번)은 하지 않았다.

### 사용자가 정할 것

| # | 정할 것 | 선택지 | 제안 |
|---|---|---|---|
| 1 | 칸 B를 채웠을 때 3.3절 종합을 어떻게 읽을지 | (가) 글자대로 "기본 끔으로 병합 가능, 켤 후보" (나) "기본 끔으로 병합 가능, 효과는 아직 못 봄, 켤 후보 아님" | (나). 기본 끔 병합은 안전하다. 켜는 근거(효과)는 이 판에서 보이지 않았다 |
| 2 | 효과를 보는 새 장면(칸 A2)을 돌릴지 | 3절 제안 1 · 2 · 3 가운데. 판 전 기준을 먼저 커밋한다 | 2(costmap 기록과 두 판정 다시 계산)를 1(상자 0.050 ~ 0.058 m)과 함께. 3은 그다음 |
| 3 | A4를 바꿔 다시 판정할지 | 예: "끔에서 RPP가 선 뒤 pode_fsm이 기다렸어도 효과 없음으로 보지 않는다"처럼 바꾸기 | 하지 않는다. 결과를 본 뒤 통과 쪽으로 바꾸는 것은 **기준을 느슨하게 하는 것**이다. 3.3절도 결과를 본 뒤 판정 줄을 바꾸지 않는다고 정했다 |
| 4 | 1절 "면 0.045 m 상자는 중심선에 99를 만들지 않는다 [추측]"과 3.1절 끝 기대(복구 2회)를 고쳐 적을지 | 이 절에 적은 것으로 둠 / 1절 · 3.1절에 이 절을 가리키는 한 줄을 더함 | 1절에만 한 줄을 더한다(3절 판정 줄은 그대로). 읽는 사람이 1절만 보고 잘못 알 수 있다 |

## 칸 B 1차 멈춤과 다시 돌기 (12-07, 다시 돌기 판 전에 적음)

- 1차(12-07 09:49:58 ~ 10:03:43, 차례 사슬의 G14 일 뒷부분): run1_off는 실시간 비 0.41로 버린 판(`validity.txt` "run1_off DISCARDED rtf=0.41"), run2_on도 판 중 `fleet_check.json` 실시간 비 0.392였다. 같은 실패가 두 번이라 주 세션이 10:03:42에 칸 B를 멈췄다(사슬 일 기록 `g14 137`). 1차 판 폴더는 WSL `~/gz_runs/footprint_b`이고, 다시 돌 때 `.old.*`로 옮겨진다.
- 원인 [확정]: 주 세션 판 큐 `gz_queue.sh`의 환경 스크립트에 `GALLIUM_DRIVER=d3d12`가 빠져 WSLg가 lidar를 CPU(llvmpipe)로 그렸다. 돌고 있던 `gz sim` 프로세스 환경에 `GALLIUM_DRIVER`가 없었다. 같은 v7 시나리오 G15 6판도 실시간 비 0.404 ~ 0.425였다. 12-02 v7 판(GPU)은 0.99 ~ 1.0이다(`results/2026-12-02/cleaner_v7_stuck/gz/summary_12runs.json` 등). 12-03 밤 같은 사고가 있었다.
- 다시 돌기: 판 명령 · 순서 · 유효 판 · 판정 줄(3.2절)은 그대로이고, 환경에 `GALLIUM_DRIVER=d3d12`만 더한다(스크래치 `chain_1207b.sh` `job_g14bg`). 기준을 바꾸지 않는다.

## Gazebo 결과 (12-07) 칸 B와 G14 종합

칸 B 2차(GPU 환경을 더해 다시 돈 판)의 결과다. 1차(실시간 비 0.41)는 앞 절에 적었고 판정에 쓰지 않는다.

### 판정

판정할 수 있는 조건(3.2절): 끔 3판(run1 · run4 · run5) 모두 `all_orders_finished` 참, 출고 8, 부분 · 취소 · 보류 0. **채움**. 6판 모두 유효(실시간 비 0.999 ~ 1.001, 기준 0.9 이상)이고 버린 판 · 더 돈 판은 없다.

| 번호 | 통과 조건(3.2절) | 끔 (run1 · run4 · run5) | 켬 (run2 · run3 · run6) | 결과 |
|---|---|---|---|---|
| B1 | 켬 판마다 `all_orders_finished` 참, 출고 8, 부분 · 취소 · 보류 0 | 3판 모두 참 · 8 · 0 · 0 · 0 | 3판 모두 참 · 8 · 0 · 0 · 0 | 채움 |
| B2 | 접촉 판(`min_distance_m` < 0.17) 수가 켬 ≤ 끔 | `min_distance_m` 0.19 · 0.207 · 0.203, 접촉 판 0 | 0.218 · 0.191 · 0.223, 접촉 판 0 | 채움 (0 ≤ 0) |
| B3a | 3판 합 `LOCAL_YIELD` 일화 수가 켬 ≤ 끔 | 0 · 1 · 2 = 3 | 0 · 2 · 1 = 3 | 채움 (3 ≤ 3) |
| B3b | 3판 합 `BLOCKED_WAIT` 수가 켬 ≤ 끔 | 0 · 0 · 1 = 1 | 0 · 0 · 1 = 1 | 채움 (1 ≤ 1) |

- 칸 B 결론: B1 · B2 · B3a · B3b를 모두 채웠다. **평소 주문에서 켬이 헛막힘을 늘리지 않았다("헛막힘 없음")**.
- 값의 출처: B1은 판마다 `summary.json`의 `checks.*.value`, B2는 `fleet_check.json`의 `min_distance_m`, B3은 판정 도구 출력 `events_judge.txt`(`footprint_judge events`, 유효 판만)다. 사본 `run_1207_b/`에서 다시 읽어 맞췄다.
- 판정 줄은 바꾸지 않았다.

### G14 종합 (3.3절)

- 3.3절 글자대로: A1 ~ A3(칸 A 절)과 B1 ~ B3을 모두 채웠다. 그래서 **"기본 끔으로 병합 가능, 켤 후보"**다. 켜는 것은 Pi 4 측정(판 전 기준 2.3) 뒤 사용자가 정한다.
- **같은 자리에 적는 단서: A4 미달.** 칸 A에서 끔도 켬과 똑같이 상자 앞에서 기다렸다 갔다(A4 0/5). 이 판들에서는 발자국 판정의 **효과(끔과 다른 결과)를 한 번도 보지 못했다**. 칸 B도 켬 · 끔의 사건 수와 자리가 같았다(아래 일화 표). 그래서 "켤 후보"는 "켜도 해가 보이지 않았다"까지이고, "켜면 낫다"는 아직 근거가 없다.
- A4는 3.3절 종합 조건에 들지 않는다. 판 전에 그렇게 정했으므로 종합은 위와 같다. 종합을 "켤 후보 아님"으로 읽을지는 사용자가 정한다(아래 "사용자가 정할 것" 1번).

### 판 조건

- 브랜치 `feat/obstacle-footprint-v2-2026-12-06`, 빌드 폴더 WSL `~/gg_build/w6-footprint`. 빌드 HEAD는 `f8429213`(`dirty=[]`)이다. 주 세션이 사슬 로그의 빌드 줄에서 읽었다. 이 절을 쓸 때 사슬 로그 앞부분은 터미널 경고 줄("screen size is bogus")에 덮여 그 줄이 없었고, 끝 조각 `…otprint end 10:06:17 rc=0`만 남아 있었다. 커밋 시각(`f8429213` 10:05:20, 다음 커밋 `807115ed` 10:05:57)과 맞는다. `90e4de73`(칸 A 빌드)과 `807115ed` 사이에 `pode pc sim interfaces tools` 변경은 없다(`git diff --stat` 빈 출력). 그래서 칸 A와 칸 B는 같은 코드다.
- 차례 사슬 `chain_1207b.sh`의 일 `g14bg` = 판 큐 `gz_queue.sh`의 `job_g14b`에 `GALLIUM_DRIVER=d3d12`만 더한 것. 판 명령 · 순서 · 유효 판 · 판정은 3.2절 그대로다: `gz.launch.py layout:=v7 scenario:=gz_v7 gui:=false rviz:=none sim_dock_stub:=true fixed_line_collision_check:=true fleet_record:=true result_dir:=<판> fsm_block_footprint:=<true|false>`. 판마다 launch를 새로 띄웠고 한도는 25분이다.
- 켬 · 끔 설정: `job_g14b`의 `fp=false; [ "$c" = on ] && fp=true` → `fsm_block_footprint:=$fp`. 칸 A처럼 WSL `/tmp`의 pode_fsm 파라미터 파일로 확인하려 했으나, 10:3x에 볼 때 그 파일들이 이미 없었다(WSL `/tmp` 소실). 판의 실제 파라미터 값은 이 판에서 직접 보지 못했다. 같은 launch 경로가 판마다 값을 바꾼다는 것은 칸 A 절 까닭 1에서 확인했다.
- 시각(사슬 로그): 결과 폴더 옮김 10:06:17(1차 → `footprint_b.old.1207_100617_076409303`), run1_off 10:06:18 ~ 10:10:20, run2_on 10:10:21 ~ 10:14:22, run3_on 10:14:23 ~ 10:18:21, run4_off 10:18:23 ~ 10:22:22, run5_off 10:22:23 ~ 10:26:25, run6_on 10:26:26 ~ 10:30:32. `footprint_judge (valid runs only) done jrc=1`, `JOB g14b end rc=1` 10:30:33. 메모리 안전장치는 판마다 `[guard] pre: ok`, `[guard] post: clean`(WSL 15134 ~ 15279 MB, Windows 14489 ~ 18589 MB).
- 실시간 비: 칸 B 2차는 GPU(`GALLIUM_DRIVER=d3d12`)로 `real_time_factor` 0.999 ~ 1.001이다. 칸 A는 GPU 설정 없이 돌았지만 로봇 한 대라 첫 다리 sim/wall 0.998이었다(칸 A 절 "판마다 결과"). 칸 B 1차는 세 대라 같은 빠짐으로 0.41이었다.

#### jrc=1 · 일 rc=1의 까닭: 판 결과와 관계없는 끝내기 단계 (근거 줄은 사본 `runN_*.launch_lines.txt`)

- [확정] 6판 모두 시나리오 모니터가 먼저 `scenario PASS: shipped 8, partial 0, held 0 of 8 in 221 ~ 229 s`를 내고 깨끗이 끝났다. 그 뒤 `process[scenario_monitor_node-25] was required: shutting down launched system`으로 launch가 끝내기를 시작한다.
- [확정] 끝내는 동안 nav2 `component_container_isolated`가 `Magick: abort due to signal 11 (SIGSEGV) "Segmentation Fault"...`를 낸다(launch.log마다 3 · 3 · 3 · 3 · 3 · 1줄, run6_on만 1줄). 세 컨테이너와 `gz_server`가 SIGINT 5 s · SIGTERM 10 s 안에 끝나지 않아 SIGKILL을 받고 `process has died ... exit code -9`가 된다. 마지막 줄은 판마다 `Caught exception in launch (see debug for traceback): Cannot shutdown a ROS adapter that is not running`이다.
- [확정] run4_off만 하나 더: 끝내기 중 `pode1` pode_fsm이 `exit code -11`(SIGSEGV)로 죽었다(launch.log 840행, SIGINT를 보낸 698행 뒤). 판 중이 아니라 끝내기 중이다.
- [확정] 판 결과와 관계없다: `summary.json` · `events.csv`는 `scenario PASS` 줄과 같은 초(run1 10:10:08)에 쓰였고, `fleet_check.json`은 1 s 안(run1 10:10:09)에 쓰였다. `fleet_check`는 6판 모두 `process has finished cleanly`다. SIGKILL은 그보다 10 ~ 15 s 뒤다(SIGINT 뒤 5 s + SIGTERM 뒤 10 s). 6판 모두 같은 순서다.
- [추측] launch 끝 코드 1은 이 끝내기 단계(SIGKILL로 죽은 프로세스와 launch 예외)에서 나온다. launch가 1을 정한 줄을 직접 찍지는 않는다.
- [확정] `job_g14b`는 launch 끝 코드가 0이 아니면 `jrc=1`로 둔다(`[ $rc = 0 ] || jrc=1`). 판정 도구는 실패할 때만 jrc를 바꾼다(`|| jrc=1`). `events_judge.txt`는 6줄 모두 있고 오류 줄이 없다. 그래서 jrc=1과 일 rc=1은 판 6개의 launch rc=1 때문이고, 판정 출력은 온전하다.

### 판마다 결과

시각은 판 시작부터의 시뮬 초(`events.csv` 시계).

| 판 | 끝남 | 출고 | 부분 · 취소 · 보류 | 걸린 시간 (s) | `real_time_factor` | `min_distance_m` (쌍, 시각) | `keepout_depth_m` | LOCAL_YIELD 일화 | BLOCKED_WAIT | 그 밖 경고 사건 |
|---|---|---|---|---|---|---|---|---|---|---|
| run1_off | 참 | 8 | 0 · 0 · 0 | 222.7 | 0.999 | 0.19 (pode1-pode2, 214.06) | 0.0 | 0 | 0 | GOAL_RETRY 1 · GOAL_ENDED_AT_TARGET 3 |
| run2_on | 참 | 8 | 0 · 0 · 0 | 222.5 | 1.0 | 0.218 (pode1-pode2, 214.85) | 0.0047 | 0 | 0 | GOAL_ENDED_AT_TARGET 2 |
| run3_on | 참 | 8 | 0 · 0 · 0 | 221.4 | 1.0 | 0.191 (pode1-pode2, 214.38) | 0.0 | 2 | 0 | GOAL_ENDED_AT_TARGET 3 |
| run4_off | 참 | 8 | 0 · 0 · 0 | 221.6 | 1.001 | 0.207 (pode1-pode2, 214.31) | 0.0 | 1 | 0 | GOAL_ENDED_AT_TARGET 3 |
| run5_off | 참 | 8 | 0 · 0 · 0 | 223.3 | 1.0 | 0.203 (pode1-pode2, 216.22) | 0.0065 | 2 | 1 | GOAL_RETRY 1 · GOAL_ENDED_AT_TARGET 3 |
| run6_on | 참 | 8 | 0 · 0 · 0 | 228.8 | 1.0 | 0.223 (pode1-pode2, 220.72) | 0.0015 | 1 | 1 | GOAL_ENDED_AT_TARGET 3 |

- 6판 모두 `summary.json` `pass` 참, `violations` 빈칸, `unexpected_errors` 0이다.
- `min_distance_m`은 6판 모두 끝 무렵 같은 장면이다: pode1이 P-2 칸에 서 있고 pode2가 E-2 ~ E-3 근처를 지나 P-3 칸으로 갈 때다.
- 끝 무렵 충전 칸 후진(`retreat`, `FollowPathReverse`)이 P-x에서 3 ~ 7 cm 앞에서 `Controller patience exceeded`로 중단돼 `goal ended: FAILED`가 판마다 3번(run1_off는 4번) 난다. 관제가 `GOAL_ENDED_AT_TARGET ... but the robot stands at P-x`로 받아 `RETREAT_DONE`이 된다. run1_off pode3의 첫 번째는 관제가 칸에 섰다고 보지 않아 `GOAL_RETRY FAILED, attempt 1` 뒤 다시 후진했다. run2_on은 세 번째(pode2 222.38 s)가 시나리오 끝(222.5 s)과 겹쳐 사건이 2개다. 켬 · 끔 모두 같은 자리 · 같은 꼴이다. `fixed_line_collision_check:=true`가 칸막이를 보고 세우는 것으로 본다 [추측]. LOCAL_YIELD · BLOCKED_WAIT에는 들지 않는다.
- run6_on의 걸린 시간이 약 6 s 길다. 25 ~ 31 s에 pode1이 W 앞에서 BLOCKED였던 것(아래 일화 6)이 첫 주문을 늦춘 것으로 본다 [추측].

### 일화 표

B3이 늘지 않아 3.2절상 의무는 아니지만 남긴다. 자리는 `robots.csv`의 그 시각 자세이고, "가까운 지점"은 `fleet_map_v7.yaml` 노드 가운데 가장 가까운 것과 그 거리다. pode_fsm 줄의 벽시계 시각은 첫 `ZONE_GRANTED`(관제 로그 ↔ `events.csv`)로 맞춰 시뮬 초로 바꿨다. 가장 가까운 다른 로봇은 일화 1에서 0.28 m(pode3, P-1 칸에 서 있음), 일화 5에서 0.64 m(pode1, O에 서 있음), 나머지는 1.04 m 넘게 떨어져 있었다.

| # | 판 | 로봇 | 시작 (s) | 자세 · 가까운 지점 | 하던 일 | 들어간 길 | 끝 |
|---|---|---|---|---|---|---|---|
| 1 | run3_on | pode2 | 26.61 RECOVERING | (0.389, 0.191), E-2 0.05 m | P-2에서 나와 Q2로 가는 Nav2 goal(seq 2 `nav_goal`. seq 1 `follow_path`는 24.30에 끝남) | Nav2 goal 정체 1 s(`yield_nav.py:28-34`). RPP collision 줄 없음 | 27.91 MOVING(1.3 s) |
| 2 | run3_on | pode3 | 62.18 RECOVERING | (1.866, 0.285), Q1 0.03 m | Q1 → W 고정 경로(`work_in`, seq 4) | RPP `collision ahead` 61.18 ~ 62.13(20줄) → patience → `follow_path #3 aborted: 104` → local yield | 63.38 MOVING(1.2 s) |
| 3 | run4_off | pode2 | 105.28 RECOVERING | (1.875, 0.319), Q1 0.06 m | Q1 → W(`work_in`) | RPP 102.23 ~ 105.23(45줄) → `follow_path #16 aborted: 104` → local yield | 106.28 MOVING(1.0 s) |
| 4 | run5_off | pode3 | 61.44 RECOVERING | (1.857, 0.249), Q1 0.01 m | Q1 → W(`work_in`) | RPP 60.04 ~ 61.39(27줄) → `follow_path #4 aborted: 104` → local yield | 62.49 MOVING(1.05 s). 그 뒤 RPP가 또 세워 66.14 `follow_path #7 aborted: 104` → 한도 1을 써서 `goal ended: NAV_ABORTED` → 관제 `GOAL_RETRY NAV_ABORTED, attempt 1`(66.30) → 68.30 다시 보냄 → 69.70 W 도착 |
| 5 | run5_off | pode3 | 176.44 RECOVERING | (0.150, 0.282), E-1 0.05 m | O_OUT에서 E-1로 가는 Nav2 goal(그다음 P-1로 후진) | Nav2 goal 정체 1 s. RPP 줄 없음 | 178.44 BLOCKED → `BLOCKED_WAIT stands before something on the way to P-1`(178.71) → 180.10 E-1 도착, 180.41 `robots.csv` MOVING |
| 6 | run6_on | pode1 | 24.92 RECOVERING | (1.871, 0.372), Q1 0.11 m | Q1 → W(`work_in`), 판의 첫 주문 | RPP 22.32 ~ 24.87(27줄) → `follow_path #6 aborted: 104` → local yield | 26.92 BLOCKED → `BLOCKED_WAIT stands before something on the way to W`(27.21) → 늦어도 31.52에 다시 달림(RPP 줄이 다시 남) → 32.61 W 도착. `robots.csv`는 W에 설 때(32.72)까지 BLOCKED(보고만 남는 막힘 유지) |

자리별로 모으면:

| 자리 | 끔 | 켬 |
|---|---|---|
| Q1 → W 고정 경로(`work_in`), RPP가 세움 | 2건: run4 pode2(1.0 s에 다시 감), run5 pode3(1.05 s에 다시 감, 뒤에 NAV_ABORTED · 관제 다시 보냄 1번) | 2건: run3 pode3(1.2 s에 다시 감), run6 pode1(BLOCKED → BLOCKED_WAIT, BLOCKED 4.6 s 이하) |
| 충전 칸 입구 근처 Nav2 goal 정체 | 1건: run5 pode3, E-1로 들어오다(BLOCKED → BLOCKED_WAIT) | 1건: run3 pode2, E-2에서 나가다(1.3 s에 다시 감) |

- 두 쪽 모두 같은 두 곳에서 났고 수도 같다(각 2 + 1). BLOCKED_WAIT는 끔이 칸 입구, 켬이 `work_in`으로 자리가 다르다.
- 판마다 RPP collision 줄 수는 끔 276 · 266 · 251, 켬 217 · 279 · 203이다. 대부분 끝 무렵 충전 칸 후진에서 난다.
- `yield_report`(판마다 `run_1207_b/runN_*.yield_report.txt`): 6판 모두 `backup` 0 · `retry` 0, HALL_YIELD 0이다. 마주침은 위 일화와 같다(run3_on 2 · run4_off 1 · run5_off 2 · run6_on 1, run1_off · run2_on 0). 로봇끼리 마주쳐 물러난 일은 없다.

### 까닭

#### 1. 켬 판에서 발자국 판정이 막힘을 냈는가

발자국 판정은 pode_fsm의 앞 판정(`node.py:481-489`, 켬이면 중심선 판정 OR 발자국 판정)에만 들어간다. 이 판정은 고정 경로(`Move`) 주행에서 쓴다: 섰을 때 막힘 시작(`obstacle_watch.py:41-45`), local yield 기다림의 풀림 · BLOCKED(`yield_moves.py:44-65`), BLOCKED의 풀림(`obstacle_watch.py:52-65`). Nav2 goal(`NavGoal`) 주행의 정체 처리(`yield_nav.py:20-55`)는 이 판정을 보지 않는다. `_watch_obstacle`도 `NavGoal`이고 막힘 표시가 없으면 판정 전에 돌아간다(`obstacle_watch.py:32-34`). pode_fsm은 두 판정 가운데 어느 쪽이 참이었는지 로그에 남기지 않는다.

- 일화 1(run3_on pode2) [확정]: Nav2 goal 정체 길이라 발자국 판정이 끼지 않는다. RPP 줄도 없다.
- 일화 2(run3_on pode3) [확정]: RPP 중단 → local yield는 끔과 같은 길(`core.py:261` → `recovery.py:41-42` → `yield_moves.py:29-41`)이고, 들어갈 때 앞 판정을 보지 않는다. 1.2 s 만에 MOVING이 됐다. `_watch_yield`는 앞 판정이 1 s(`block_clear_s`) 이어서 거짓이어야 다시 보내므로, 들어간 뒤 0.2 s 무렵부터 마지막 1 s 동안은 앞 판정(중심선 OR 발자국)이 내내 거짓이었다 [확정]. 들어간 직후 약 0.2 s 동안 발자국 판정이 참이어서 다시 보냄을 조금 늦췄는지는 알 수 없다(두 판정 값을 기록하지 않음). 그래서 "발자국 판정이 막힘을 냈다"는 근거는 없지만, "내지 않았다"고 단정하지도 않는다.
- 일화 6(run6_on pode1): 들어간 길은 끔의 일화 3 · 4와 같다 [확정]. 2 s 기다림 안에 앞 판정이 1 s 이어서 거짓인 적이 없어 BLOCKED가 됐고, 늦어도 31.52 s(BLOCKED 4.6 s 이하)에 1 s 이어서 거짓이 되어 다시 달렸다 [확정, 코드 길과 시각]. 이때 참이었던 것이 중심선 판정인지 발자국 판정인지는 **알 수 없다** [추측]. 다른 `work_in` 일화(y 0.249 ~ 0.324)보다 W 쪽으로 더 간 y 0.372에서 섰고, WORK_DOCK 사각형(y 0.395부터)까지 0.023 m다. 발자국 판정이 도크 둘레를 봤을 수도, 중심선 판정도 같이 참이었을 수도 있다.
- 정리: 켬 3판에서 발자국 판정이 **막힘을 낸 것이 확인된 적은 없다**. 냈을 수 있는 곳은 일화 6의 BLOCKED 한 번(4.6 s 이하)뿐이다. 그 한 번의 지연은 끔의 같은 자리 일화 4와 비슷했다(첫 RPP 줄에서 W 도착까지 일화 6 10.3 s, 일화 4 9.7 s. 일화 4는 두 번째 RPP 중단 → NAV_ABORTED → 관제 다시 보냄으로 늦었다).

#### 2. 켬 판 LOCAL_YIELD의 까닭

- [확정, 로그 줄] 켬 LOCAL_YIELD 3건(일화 1 · 2 · 6)은 모두 끔과 같은 두 까닭이다: `work_in`에서 Nav2 RPP 충돌 검사가 세워 FollowPath가 104로 끝난 것(일화 2 · 6, 끔은 3 · 4), 충전 칸 입구 근처 Nav2 goal 정체(일화 1, 끔은 5).
- [확정] 발자국 판정이 LOCAL_YIELD를 시작시킨 일은 없다: 고정 경로에서 섰을 때 앞 판정으로 들어가는 길(`obstacle_watch.py:44-45`)로 시작한 일화는 6판에 없다. 고정 경로 일화 넷 모두 바로 앞에 `follow_path #N aborted: 104` 줄이 있다.
- [추측] `work_in`에서 RPP가 서는 까닭은 이 판에서 보지 않았다. 고정 경로 충돌 검사를 켠 칸(`fixed_line_collision_check:=true`)에서 W 앞 도크 구조물 · 벽을 보는 것으로 본다. 켬 · 끔 모두 같다.
- 충전 칸 입구 Nav2 goal 정체(일화 1 · 5)의 까닭도 보지 않았다. RPP의 "collision ahead" 줄은 없다 [확정]. 그래서 RPP 충돌 검사로 선 것은 아니라고 보지만, Nav2의 다른 검사(진행 검사, costmap 비용 등)와 정체의 관계는 배제하지 못한다 [추측]. Nav2가 칸 입구 근처에서 1 s 넘게 나아가지 못한 까닭(제자리 돌기, 느린 접근 등)은 [추측]이다. 일화 5는 상대 로봇이 없어 후진 거리 0 → BLOCKED가 됐다(`yield_nav.py:51-53`).

### [확정] / [추측] 정리

- [확정] 6판 모두 유효(실시간 비 0.999 ~ 1.001), 끔 3판이 정상이라 판정할 수 있음, B1 · B2 · B3a · B3b 채움, 칸 B "헛막힘 없음".
- [확정] 3.3절 글자대로 G14 종합은 "기본 끔으로 병합 가능, 켤 후보"이고, A4 미달로 효과는 보지 못했다.
- [확정] jrc=1 · 일 rc=1은 판마다 launch rc=1 때문이고, 결과 파일과 판정 출력은 그 전에 온전히 쓰였다. rc=1이 끝내기 단계(Magick SIGSEGV, SIGKILL, launch 예외)에서 정해진다는 것은 [추측].
- [확정] 켬 LOCAL_YIELD 3건은 끔과 같은 두 까닭(RPP 중단 → local yield, Nav2 goal 정체)으로 시작했다. 일화 1은 앞 판정을 보지 않는 길이라 발자국 판정과 상관없고, 일화 2는 마지막 1 s 동안 발자국 판정이 거짓이었다(들어간 직후 약 0.2 s는 알 수 없음, 위 일화 2 줄).
- [추측] 일화 6의 BLOCKED 동안 참이던 것이 발자국 판정인지 중심선 판정인지 모른다.
- [추측] `work_in` RPP 멈춤과 충전 칸 후진 FAILED의 원인(충돌 검사를 켠 시뮬에서 도크 · 칸막이를 봄).
- 확인 못 함: 이 판의 pode_fsm 파라미터 파일(판 명령으로만 켬 · 끔을 확인).

### 사본

`run_1207_b/`(합쳐 약 260 KB, `fleet_record.jsonl`은 넣지 않음):
- `events_judge.txt`, `validity.txt`: 원본 그대로.
- `runN_<on|off>.summary.json` · `.fleet_check.json` · `.events.csv`: 원본 그대로(`footprint_judge events`를 다시 돌릴 수 있다).
- `runN_<on|off>.yield_report.txt`: `nice -n 19 python3 tools/yield_report.py --encounters <판>/fleet_record.jsonl` 출력.
- `runN_<on|off>.launch_lines.txt`: launch.log에서 pode_fsm 중단 · 상태 · FAILED · NAV_ABORTED 줄, `Controller patience exceeded` · `Aborting handle`, `scenario PASS`, 끝내기 줄(`was required`, `Magick`, `failed to terminate`, `process has died`, `Caught exception`)만 행 번호와 함께 뽑았다.
- `episodes.txt`: 판마다 결과 값, LOCAL_YIELD · BLOCKED_WAIT 사건과 pode_fsm 중단 · 상태 줄마다 그 시각의 자세 · 가까운 지점 · 하던 주문 · 다른 로봇 거리. `episode_states.txt`: 일화 구간의 RPP collision 줄 묶음과 `robots.csv` 상태 바뀜. 둘 다 스크래치 분석 스크립트(`robots.csv` · `events.csv` · launch.log · `fleet_map_v7.yaml`을 읽음)의 출력이고, 스크립트는 저장소에 넣지 않았다.

### 못 한 것

- pode_fsm 파라미터 파일(`block_footprint`)을 이 판에서 확인하지 못했다(WSL `/tmp`에서 사라짐).
- 일화 6에서 어느 판정이 참이었는지 보지 못했다. pode_fsm이 두 판정을 따로 기록하지 않고, local costmap도 기록하지 않았다.
- `work_in` RPP 멈춤 · 충전 칸 후진 FAILED · 칸 입구 Nav2 정체의 원인은 따지지 않았다(켬 · 끔 같음).
- launch rc=1이 launch 안의 어느 단계에서 정해지는지는 보지 않았다.
- 끝내기 중 SIGSEGV(nav2 컨테이너의 Magick, run4_off pode_fsm `-11`)의 원인은 따지지 않았다.
- Pi 4 측정(5절 1번)은 하지 않았다.

### 사용자가 정할 것

칸 A 절의 결정 거리를 이어서 정리한다.

| # | 정할 것 | 선택지 | 제안 |
|---|---|---|---|
| 1 | G14 종합을 어떻게 읽을지 | (가) 3.3절 글자대로 "기본 끔으로 병합 가능, 켤 후보" (나) "기본 끔으로 병합 가능, 효과는 아직 못 봄, 켤 후보 아님" | (나). 기본 끔 병합은 A1 ~ A3 · B1 ~ B3으로 안전하다. 켜는 근거(효과)는 칸 A(A4 0/5)에서도 칸 B에서도 보이지 않았다. (나)는 판 전 기준보다 엄격하게 읽는 쪽이라 기준을 느슨하게 하지 않는다 |
| 2 | 효과를 보는 새 장면(칸 A2)을 돌릴지 | 칸 A 절 까닭 3의 제안 1(상자를 선에서 0.050 ~ 0.058 m로 몇 단계) · 2(local costmap 기록과 두 판정 다시 계산) · 3(`X_E` 제자리 회전에서 몸 모서리만 쓸리는 자리). 판 전 기준을 먼저 커밋한다 | 2와 1을 함께. 2가 있으면 일화 6 같은 경우에도 어느 판정이 참이었는지 셀 수 있다. 3은 그다음 |
| 3 | A4를 바꿔 다시 판정할지 | 예: "끔에서 RPP가 선 뒤 pode_fsm이 기다렸어도 효과 없음으로 보지 않는다" | 하지 않는다. 결과를 본 뒤 통과 쪽으로 바꾸는 것은 **기준을 느슨하게 하는 것**이다(3.3절: 결과를 본 뒤 판정 줄을 바꾸지 않는다) |
| 4 | Pi 4 측정(판 전 기준 2.3, 로봇 접속) | 지금 함 / 효과를 본 뒤 함 | 1번을 (가)로 읽으면 지금 한다. (나)로 읽으면 칸 A2에서 효과를 본 뒤에 한다(켤 근거가 없으면 잴 까닭도 작다) |
| 5 | 이 브랜치를 기본 끔으로 main에 병합할지 | 지금 병합 / 칸 A2 뒤 병합 | 병합 가능하다(3.3절). 기본 끔이라 실물 동작은 바뀌지 않는다. 시점은 사용자가 정한다 |
| 6 | pode_fsm에 두 판정의 값을 따로 남기는 기록을 더할지 | 더함 / 안 더함 | 칸 A2의 제안 2와 함께 정한다. 없으면 일화 6 같은 BLOCKED의 까닭을 판 뒤에 가를 수 없다 |
