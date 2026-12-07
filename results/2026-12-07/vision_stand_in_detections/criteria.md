# 비전 대역 판단 결과 → pode_fsm obstacle_kind Gazebo 판 기준 (초안, 판 전에 커밋)

판 전에 이 기준과 `judge.py`를 커밋한다. 결과를 본 뒤 기준 · 판정 도구를 바꾸지 않는다. 값은 `judge.py` 맨 위 상수와 같다.

## 판 하나(칸)의 모양

- 명령: `run_gz.sh <칸>`(칸 = `object`, `person`, `off`, `stop`). 판 환경 · 잠금 · precheck · 원자료 자리는 `README.md`.
- Gazebo 한 대: `one_pode.launch.py layout:=d2 start:=P-1 gui:=false rviz:=false fixed_line_collision_check:=true fsm_vision_detections:=true`, 상자 칸은 `obstacles:=d2_express_box`를 더한다.
- 막힘을 만드는 법: `drive_check --layout d2 --plan stage2`가 넷째 이동(고정 경로 N_W → X_W → X_E → N_E)에서 급행 가운데 (0.99, 0.89)를 지난다. 그 자리에 0.08 m 상자(`d2_express_box`, 시뮬 15 s에 놓음) 또는 사람 대역 원기둥(반지름 0.04 m, 높이 0.25 m, `tools/nav_bench/scenarios.yaml`의 `person`)을 둔다. 고정 경로 충돌 검사가 로봇을 세우고, pode_fsm이 1 s 서 있으면(`block_report_s`) 자가 복구를 하다 BLOCKED를 낸다.
  - [확정] 코드: 고정 경로(`Move`)는 `obstacle_watch.py` `_watch_obstacle`(서 있음 + 앞 물체 → 복구 시도 → BLOCKED), Nav2 goal은 `nav_goal.py` `watch`(10 s 동안 0.05 m 못 감 → BLOCKED). BLOCKED 동안 MoveTo는 열어 둔다.
  - [추측] 같은 자리 상자(0.12 m)로 2026-11-12에 3/3 BLOCKED, 처음 선 뒤 9.0~9.4 s(`docs/worklog_nav2base_2026-11-12.md` 2-2 표). 0.08 m 상자 · 원기둥으로 이번 빌드에서 같은지는 판이 보여 준다.
- 비전 대역은 launch가 아니라 `run_gz.sh`가 따로 띄운다(`vision_stand_in --ros-args -r __ns:=/pode1 -p use_sim_time:=true -p publish_detections:=<칸>`). 4번 칸에서 그 PID만 끝내려고. `vision_obstacles` 관측원은 끈 채라 주행은 main과 같다.
- 읽는 토픽: `/pode1/state`(RobotState, contract `robot_state` = `/{pode}/state`, best effort). 지시서의 `/<로봇>/robot_state`는 이 저장소에 없는 이름이라 `/pode1/state`로 바꿨다.
- 판정에 쓰는 RobotState: `state == BLOCKED`이고 `obstacle_x`가 유한한 것("막은 점 있음"). pode_fsm은 costmap에서 앞 물체를 찾았을 때만 `obstacle_kind`를 채운다(`node.py` `_publish_state`, main에서는 늘 `unknown`, 못 찾으면 빈 문자열). 시각은 녹화의 받은 벽시계 시각.
- 녹화: BLOCKED(막은 점 있음) 30번 연속(5 Hz로 6 s)을 본 뒤 6 s 더. 4번은 30번 연속 뒤 대역을 `kill -KILL`로 끝내고 6 s 더.

## 모든 칸 공통

| 항목 | 통과 조건 | 근거 |
|---|---|---|
| 실시간 비(RTF) | ≥ 0.9. 미달이면 판 **무효**(불합격 아님, 다시 돈다) | 학원 공통 규칙. RobotState `stamp`(시뮬 시각) 증가 ÷ 받은 벽시계 증가, 녹화 처음~끝 |
| 막은 점 있는 BLOCKED 수 | ≥ 25 (4번은 대역 종료 전 ≥ 25) | 5 Hz로 5 s. 30번 연속을 기다린 뒤 끝내므로 정상이면 넘는다 |
| 접촉 | 몸 발자국 다각형(`pode_peer_obstacles` FOOTPRINT = local costmap footprint, 실제 자세)과 놓인 상자 · 원기둥 면 사이 최소 거리 ≥ 0.005 m. 표시의 자리 · 모양마다 처음 받은 시각부터의 자세만 본다(녹화 전체) | nav_bench `collision_m`과 같다 |

## 칸마다

| 칸 | 대역 | 통과 조건 |
|---|---|---|
| 1 `object` 상자에 막힘 | `publish_detections:=true` | 막은 점 있는 BLOCKED 중 `obstacle_kind == object` 비율 ≥ 0.95, `person` · `robot`은 0개. `vision/detections` 받은 빈도 ≥ 8 Hz, 이웃한 두 메시지 간격 ≤ 0.3 s(첫 detection부터 막은 점 있는 BLOCKED 끝까지, BLOCKED 구간 양 끝 포함) |
| 2 `person` 사람 대역에 막힘 | `publish_detections:=true`, `person_stand_in.py` | 같은 조건에서 `object` 자리에 `person` |
| 3 `off` 판단 결과 끔 | `publish_detections:=false` | 막은 점 있는 BLOCKED 모두(비율 1.0) `unknown`(main과 같음). `vision/detections` 메시지 0개 |
| 4 `stop` 대역 종료 | `publish_detections:=true`, 30번 연속 뒤 `kill -KILL` | 종료 전: 1번과 같은 조건(`object` ≥ 0.95, 다른 종류 0, ≥ 25개, ≥ 8 Hz, 간격 ≤ 0.3 s, 끝은 종료 시각). 종료 뒤: 막은 점 있는 BLOCKED ≥ 10개, 종료 시각부터 처음 `unknown`이 온 시각까지 Δ ≤ 0.5 + 0.2 + 0.1 = 0.8 s, 처음 `unknown` 뒤로 `unknown` 아닌 것 0개, 종료 0.1 s 뒤로 받은 detection 0개 |

### 기준 숫자의 근거

- 비율 0.95(1 · 2 · 4번): 대역 점(물체의 가장 가까운 표면 점)과 pode_fsm의 막은 점(costmap에서 앞으로 찾은 가장 가까운 칸) 차이는 칸 크기(0.025~0.05 m)와 라이다 잡음 정도라 짝짓기 한도 0.15 m(`vision_match_m`) 안이다. 그래서 거의 모두 맞아야 한다. 5 %는 BLOCKED가 시작되는 순간 · 복구 직후처럼 막은 점이 막 바뀌는 몇 칸의 여유다. [추측] 판이 보여 줘야 할 값.
- 다른 종류 0개: 시야(1.0 m, 70°)에 그 물체 하나만 있게 자리를 골랐다(급행 가운데, 다른 로봇 없음). 하나라도 틀리면 종류 붙이기나 짝짓기가 틀린 것이다.
- 8 Hz: 대역은 10 Hz(시뮬 시계 타이머)라 벽시계로 10 × RTF ≥ 9 Hz. 1 Hz는 실행기 지연 여유.
- 간격 0.3 s: 평균만 보면 중간의 긴 끊김을 놓친다. 주기 0.1 s의 세 배이고 받는 쪽 stale 0.5 s보다 짧아, 이보다 길면 정상 판에서도 받는 쪽이 "모름"으로 바뀔 수 있다.
- 3번 비율 1.0: 판단 결과가 한 번도 오지 않으니 pode_fsm은 늘 "모름"이어야 한다.
- 4번 Δ 한도 0.5 + 0.2 + 0.1 = 0.8 s:
  - 마지막 detection은 종료 전에 받았다(받은 시각 ≤ 종료 시각).
  - pode_fsm은 마지막으로 받은 뒤 `vision_stale_s` 0.5 s가 지나면 "모름"으로 본다. 그 뒤 첫 RobotState는 `state_rate_hz` 5 Hz라 0.2 s 안에 나간다.
  - [확정] 상태 발행 타이머는 steady clock이다(`pode_fsm/node.py` 246~250줄). 그래서 0.2 s는 RTF로 나누지 않는다.
  - [확정] 수신 갈래(feat/vision-detections-rx-2026-12-07)는 받은 시각을 `time.monotonic()`으로 적고 같은 시계로 stale 0.5 s를 잰다(`pode_fsm/node.py` `_on_vision`, `_publish_state`). 그래서 0.5 s도 RTF로 나누지 않는다(판 전 주 세션이 조임).
  - 사용자 지시의 "0.5 s 안에 unknown"은 받는 쪽이 "모름"으로 바뀌는 시각이다. 녹화에서 보는 것은 그 뒤 첫 RobotState라서 상태 주기 0.2 s와 여유 0.1 s를 더한다.
  - 0.1 s: kill 명령과 `date` 사이, 녹화 수신 지연 여유.
  - 아래 한도는 두지 않는다. 마지막 detection이 종료보다 최대 0.1 s 앞일 수 있어 0.5 s보다 짧게 나올 수 있다.
- 종료 뒤 detection 0개(0.1 s 뒤로): 대역 프로세스가 실제로 멈췄는지 본다.

## 판정 도구

- `judge.py judge --bag <원자료>/bag --case <칸> [--kill-t <원자료>/kill_t.txt] --out <원자료>/verdict.json`
- 끝 줄 `VERDICT <칸> PASS|FAIL|INVALID <항목>=<값> ... [failed=<항목들>]`, 종료 코드 0 / 1 / 3.
- 판정 함수는 녹화 없이 가짜 기록으로 시험한다: `python3 -m pytest -q test_judge.py`.
