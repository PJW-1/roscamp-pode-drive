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
- 2026-12-07, 판 전, Codex 1회차(`3b3edd4e..806797c0`) 지적 1 · 2 · 3 고침(앞보기 하한 0, 창 분모 0.5 s와 시작 걸친 구간 보간, 틈은 전체 표본 · 기다림과 지남만 `end_t` 이하), 4 기각(왕복 시험은 5표본 = 0.5 s 주기라 창 양 끝이 같은 자리이고 고치기 전 실패를 확인함), 커밋 SHA SHA_PLACEHOLDER.
