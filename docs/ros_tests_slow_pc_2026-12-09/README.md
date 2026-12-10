# 느린 PC에서 실패하던 노드 시험 18건 고침 (2026-12-09)

- 브랜치: `fix/ros-tests-slow-pc-2026-12-09` (개인 저장소, 기준 `a3c92276`)
- 대상: 팀 CI 실행(Actions run 48256537373)의 `ros` 작업에서 실패한 관제 · 주행 쪽 노드 시험 18건
  - fake_robots: `test_ros_pode` 10, `test_ros_pode_realism` 2, `test_ros_dock_wait` 1, `test_ros_arm` 1, `test_ros_workcell` 1
  - pode_fsm: `test_ros_no_motion` 3
- 팀 저장소 반영: 사용자 지시(12-09 저녁)로 팀 dev 위로 옮겨 PR 두 개로 병합했다. 이 개인 브랜치는 그 전 판이고, 팀 판이 기준이다.
  - 1단계 #55 (merge commit `a1d17495`): 이 문서의 고침을 팀 dev(846e9854)로 옮긴 것. 커밋 넷(도킹 단계 · 하트비트 틈 · 진실 stamp · 시험)
  - 2단계 #56 (squash `e175296c`): 요청서 6회차 RQ-F4 모드 거절과 F-25 ① (9절)
  - 12-09 22:31 팀 dev head: `e175296c`

## 1. 재현 방법과 결과

- 도구: `~/ros2camp/ws_slowtest/loaded.sh <CPU %> <바쁜 프로세스 수> <도메인> <기록> <pytest 인자>`
  - `systemd-run --user --scope -p CPUQuota=<CPU %>%` 안에서 바쁜 루프와 pytest를 같이 돌린다.
  - `100 1`은 1 CPU를 바쁜 루프 하나와 나눠 쓰고, `100 3`은 바쁜 루프 셋과 나눠 쓴다.
- 기준 커밋(`a3c92276`, 고치기 전)의 결과:

| 판 | 부하 | 결과 |
|---|---|---|
| fake_robots 전체 | 100 1 | 1 실패: `test_progress_feedback_runs_on_sim_time` (10 ≥ 12 아님, CI와 같은 모양) |
| fake_robots 다섯 파일(pode · realism · dock_wait · arm · workcell) | 100 3 | 2 실패: 위 시험, `test_an_arm_error_shows_only_after_the_result_went_out` |
| pode_fsm 전체 | 100 1 | 1 실패: `test_order_goals_give_the_same_sequences_as_fake_pode` (`'E-1' in ['O_IN','O_OUT']`, CI의 order_canceled와 같은 시험 함수, 다른 단언) |

- 파일 하나씩 돌리면 pode_fsm 실패는 나지 않았다. CI처럼 패키지 전체를 한 프로세스로 돌려야 났다.
- 이 PC에서 부하로 재현된 것은 18건 중 3건이다. 나머지는 CI 실패 메시지와 코드를 읽고 원인을 잡았다.
  CI 실행기(4 vCPU)는 이 PC의 부하보다 더 오래 굶는다.

## 2. 원인

1. **시작 순서 경합**: 물체 고장은 노드 시작부터 센 시각(`at_s`)에 나타나는데, 시험은 목표가 1초에 간다고 가정했다.
   느린 PC에서 목표가 늦게 가면 로봇이 출발점 가까이서 물체를 만나 후진이 짧거나 0이 된다.
2. **받는 쪽 시각으로 잰 시간**: 시험 프로세스의 실행기(16 스레드, 한 프로세스)가 밀리면 받은 시각이 늘어난다.
   정지 시간, RECOVERING 길이, BLOCKED까지 시간, 회전 시간, 지연 나이, 시계 배율이 모두 늘어 보였다.
3. **늦게 깨어 건너뛴 도킹 단계**: 단계 소식 루프가 늦게 돌면 ALIGN 구간을 건너뛰고 APPROACH 다음 DONE을 냈다.
4. **같은 프로세스 안의 하트비트 오판**: 시험의 하트비트 송신 타이머와 가짜 Pode가 한 프로세스에 있다.
   프로세스가 0.5 s 넘게 멈췄다 깨면, 가짜 Pode 틱이 밀린 하트비트보다 먼저 돌아 끊김으로 판정했다.
5. **결과와 상태의 받는 순서**: 결과를 받은 때 상태를 읽으면 아직 이전 상태일 수 있다(workcell ERROR, 이동 끝 자리).
6. **고정 대기 15 s**: 이동 성공 시험은 이동에만 14.55 s(1.746 m ÷ 0.12 m/s)가 걸리는데 15 s만 기다렸다.

## 3. 바꾼 것

### 제품 코드

- `fake_robots/dock_wait.py`, `pode_fsm/no_motion.py`: `dock_phases_between(last, now)`가 건너뛴 단계까지 차례대로 돌려준다.
  `real_dock_wait_node.py`, `pode_goals.py`, `pode_fsm/server_ros.py`가 이를 써서 APPROACH → ALIGN → DONE을 빠짐없이 낸다.
  pode_fsm은 실행 루프가 늦게 끝나도 결과 직전에 남은 단계를 모두 낸다.
- `fake_robots/beat_watch.py`(새 파일) + `fake_pode_node.py`: 가짜 Pode 하트비트 판정.
  노드가 멈춘 사이(마지막 틱 또는 마지막 하트비트부터 0.1 s 넘게) 기한이 지났거나 0.25 s 안에 지나면,
  깬 뒤 0.25 s만 더 기다린다. 이 틈은 하트비트 한 구간에 한 번만 준다.
  기한보다 한참 전에 깨면 아무것도 바꾸지 않는다.
- `fake_robots/pode_report.py`: 진실 토픽(`/sim/truth/<robot>`)에도 잰 시각(`stamp`)을 싣는다. 이 칸을 읽는 다른 소비자는 없다.

### 시험

| 시험 | 바꾼 것 |
|---|---|
| test_move_to_publishes_state_feedback_and_succeeds | 기다림 15 s → `move_wait`(약 23.8 s, 사용자 결정). 끝 자리 보고도 같은 기한 안에서 기다린다 |
| test_a_late_report_says_where_the_robot_was_when_it_was_measured | 보고 자세 = 그 stamp 때 진실 자세. 지연은 가장 덜 늦게 받은 보고로(1.0 ± 0.3 s). 0.5 s 잠 대신 움직이는 보고 10개 넘게 기다림 |
| test_reports_measured_during_a_comm_loss_never_come | 받는 쪽 빈틈 대신 로봇 stamp가 2.5 s 넘게 건너뛴 자리를 기다림 |
| test_a_move_stops_when_no_heartbeat_comes | 로봇 stamp로: 아래 한계는 보내기 전 시각부터(≥ 0.4 s), 위 한계는 목표 뒤 첫 보고부터(≤ 1.5 s) |
| test_a_heartbeat_keeps_a_move_going_past_the_timeout | 시험은 그대로. BeatWatch로 고침 |
| test_a_persistent_obstacle_gives_two_recovering_attempts_then_blocked | 물체는 간 거리 0.6 m에서 사건(`after_event`)으로 띄움. RECOVERING 길이는 stamp로: 위 한계는 안쪽 표본, 아래 한계는 바깥쪽 표본 |
| test_an_obstacle_at_the_path_start_gives_no_back_up | BLOCKED까지 시간을 stamp로(아래는 보내기 전부터, 위는 첫 보고부터, 3.0 ± 0.6 s) |
| test_no_back_up_into_a_robot_behind | 뒤 로봇이 처음부터 0.25 m 뒤를 따라옴, 물체는 0.6 m에서. 기다림은 예전대로 |
| test_attempts_reset_after_the_robot_gets_three_tenths_of_a_metre_on | 첫 물체 0.45 m(후진이 0.15 m로 차서 늦게 만나도 시간표가 같음), 둘째는 0.6 m 더 간 뒤. 모두 합쳐 40 s 기한(예전과 같음) |
| test_heartbeat_loss_during_recovering_stops_everything | 물체는 간 거리로, 모두 합쳐 10 s 기한(예전과 같음) |
| test_the_last_nav_goal_segment_goes_to_its_end_and_turns_there | 회전 시간을 시뮬 stamp로(안쪽 ≤ 상한, 바깥쪽 ≥ 하한). "끝에서 서로 다른 방향 10개 넘게" 대신 "어느 표본도 nav_turn_rps보다 빨리 돌지 않음" |
| test_progress_feedback_runs_on_sim_time | 시계를 0.25배로 늦추고, 소식 사이 시뮬 시간(남은 거리 차 ÷ 속도)의 가운데 값 ≥ 주기 − 한 틱, 시뮬 초당 ≥ 0.6/주기 |
| test_robot_at_the_dock_succeeds_after_the_wait | 시험은 그대로. 도킹 단계 고침으로 |
| test_sim_clock_runs_at_speed_factor | 앞뒤 삼분의 일에서 가장 덜 늦게 받은 표본끼리 배율을 잼 |
| test_an_arm_error_shows_only_after_the_result_went_out | `_set_state`와 `finish_action`에 기록 고리를 달아 RESULT가 ERROR보다 먼저인지 봄 |
| test_ros_no_motion 3건(zone replacing, order_canceled, heartbeat) | 상태 구간을 로봇 stamp로 자름. 0.3/0.4 s 잠 대신 그 목표로 MOVING을 본 뒤 대체 · 취소. 끊김 뒤 멈춘 때 = min(결과 받은 때, 첫 비MOVING 상태 stamp). 시험 쪽 상태 구독 깊이 500(best_effort 그대로) |

## 4. 완화한 것 (기준을 느슨하게 한 곳)

1. 이동 성공 시험의 기다림 상한 15 s → 약 23.8 s. 이동만 14.55 s라 여유가 0.45 s였다. 사용자 결정(같은 파일의 move_wait 규칙).
2. 시간 재는 자리를 받는 쪽에서 로봇 stamp로 옮겼다. 그래서 위 한계는 목표 접수부터 첫 보고까지(보통 한 틱 이하)를 빼고 잰다.
   아래 한계는 보내기 전 시각부터 재므로 접수 지연만큼 느슨하다(예전에는 결과 받은 때까지 재서 더 느슨했다).
3. RECOVERING 길이와 회전 시간은 표본 사이를 알 수 없으므로 안쪽 · 바깥쪽 표본으로 잰다. 표본이 성기면 표본이 증명하는 만큼만 본다.
4. 늦은 보고 시험은 가장 덜 늦게 받은 보고 하나로 지연을 본다. 보고마다의 위 한계는 받는 쪽에서 잴 수 없다.
5. 끝에서 돌기 시험의 "방향 표본 10개 넘게" 검사를 빼고 회전 속도 검사로 바꿨다. 빠르게 돈 경우는 더 잘 잡지만 표본 수는 보지 않는다.
6. 소식 주기 시험에 새 조건 기다림(최대 6.8 s)이 생겼다. 예전 시험에는 같은 자리의 기다림이 없었다.
7. 가짜 Pode(시뮬)는 스스로 멈췄다 깬 뒤 기한이 지났으면 0.25 s 더 기다린다. 멈춤 뒤 끊김 판정이 최대 0.25 s 늦을 수 있다.
8. pode_fsm heartbeat 비교의 멈춘 때는 결과 받은 때와 첫 비MOVING stamp 중 이른 쪽이다.
   결과는 일찍 오고 IDLE 보고만 늦는 결함은 잡지 못한다(예전 시험도 잡지 못했다).

## 5. 확인

팀 판(#55 head 56872a18) 최종 판, 무거운 작업 잠금 안, 판마다 1 CPU 한도:

| 판 | 부하 | 결과 |
|---|---|---|
| 팀 dev 846e9854 기준, 다섯 파일 | 100 3 | 2 실패(`test_progress_feedback_runs_on_sim_time`, `test_an_arm_error_shows_only_after_the_result_went_out`) = 재현 |
| 실패 18건이 든 다섯 파일 + `test_beat_watch` · `test_dock_wait` | 100 3, 5회 동시 | 5번 모두 148 통과 |
| pode_fsm 전체 | 100 3, 5회 동시 | 5번 모두 748 통과, 6 건너뜀 |
| `tools/sim/run_scenarios.sh` 시나리오 17개 | 판 뒤 | 모두 PASS |
| dev b6dbabdb(#52 ~ #54)를 받아 합친 트리: fake_robots 전체 · pode_fsm 전체 | 100 1 | 929 통과 · 748 통과 |

팀으로 옮기면서 더 고친 것(팀 판에만 있음):
- `test_an_obstacle_at_the_path_start_gives_no_back_up`: 5회 판 한 번에서 목표를 받기 전에 잰 IDLE 보고가 늦게 닿아 앞머리에 끼었다. 그 IDLE 앞머리만 빼고 [MOVING, RECOVERING, BLOCKED]를 정확히 본다.
- `test_an_arm_error_shows_only_after_the_result_went_out`: 팀 `_show_errors`는 `_set_state`를 거치지 않으므로 상태 표(`node._state`)를 기록 dict로 바꿔 끼우고, RESULT는 `finish_action`이 끝난 뒤 남긴다.
- 가짜 Pode 도킹: 실행 루프보다 도킹이 먼저 끝나면 결과 직전에 남은 단계를 차례대로 낸다(pode_fsm 동작 없음 모드와 같게).

## 6. 남은 위험

- 이 PC 부하로는 CI 실패 18건 중 3건만 재현됐다. 이 PC에서 통과해도 CI 수준으로 굶는 실행기에서 모두 통과한다고 장담하지 못한다.
- pode_fsm 동작 없음 비교의 대체 · 취소는 목표 접수 뒤 1.0 s(`no_motion_move_s`) 안에 로봇에서 처리되어야 한다.
  CI에서 또 실패하면 그 창을 넓힐지는 사용자가 정한다(기준을 넓히는 일이라 하지 않았다).
- 하트비트 정지 시험은 로봇 자신이 1.25 s 넘게 멈추면 여전히 실패할 수 있다. 그때는 로봇이 실제로 늦게 멈춘 것이다.
- 사건으로 띄우는 물체는 사건 처리가 늦으면 로봇이 조금 더 간 뒤 나타난다. 그래서 늦게 나타나도 결과가 같은 자리(0.45 m, 0.6 m)를 골랐다.
- 가짜 Pode는 실패 · 취소로 끝날 도킹에도 루프에서 `DONE`을 낼 수 있다(Codex 지적). 팀 dev 원래 코드에도 있던 동작이고 승인받은 변경 밖이라 그대로 두었다.

## 7. 작업 중 실수

- 기준 판을 돌리는 동안 소스를 고쳤다. 설치가 심볼릭 링크라 판이 섞였다. 그 판을 멈추고, 깨끗한 기준 worktree(`a3c92276`)를 `EXTRA_PYTHONPATH`로 써서 기준 판을 다시 돌렸다.
- workcell 실패를 처음에 "팀 판에만 있는 원인"이라고 봤다. 더 센 부하(100 3)에서는 개인 main에서도 실패했다.

## 8. 검토

- Codex 4회(코드 수정 · 검토 세 회차 상한까지).
  - 1차 8건: 고친 것 3건. BeatWatch를 다시 설계(하트비트 전 멈춤까지 빼던 것, 틱이 계속 늦으면 판정을 오래 미루던 것), 기다림 총량이 늘었던 시험 되돌림, pode_fsm 도킹 끝 단계.
    나머지는 4절의 측정 변경으로 적었다.
  - 2차 3건: 고친 것 2건(끝점 변수를 기한으로 덮어쓴 것, 시간 초과가 0.25 s보다 짧을 때 막 받은 하트비트 뒤에도 틈을 준 것). 1건은 기준 커밋과 기다림이 같아 고치지 않았다.
  - 3차 1건: 하트비트 직후 멈춤을 깨어남으로 보지 못한 것. 고쳤다.
  - 4차 1건: 기한이 깬 시각 + 0.25 s와 정확히 같은 경계. 그 경우에도 깬 뒤 0.25 s 안에 판정하므로 계약대로라 고치지 않았다.

## 9. 2단계: 요청서 6회차 RQ-F4 모드 거절 · F-25 ① (팀 #56)

- 가짜 양팔 `mode_gate` 기본 true. 가짜 Pode는 모드 `UNKNOWN`이면 주행 · 도킹 목표를 움직이지 않고 `MODE_MISMATCH`로 끝낸다(Dock은 success=false, 액션 ABORTED). 물러나기는 IR-72의 업무 목표가 아니라 받는다. 가짜 출고 팔은 교환 목표를 `MODE_MISMATCH`로 끝낸다.
- F-25 ①: 강제 `ERROR` 키가 남아 있으면 가짜 양팔 `fault_resolved`를 `accepted=false`, `NOT_READY`, `forced ERROR; clear first`로 거절하고 팔 상태를 그대로 둔다. `force_arm_error` 시나리오는 `ARM_ERROR` 1초 뒤 강제 지움, 10초 뒤 [장애 처리 완료].
- 시험 쪽: 모드 없이 목표를 보내던 시험 틀(test_ros_pode `start`, test_ros_arm `start_arm`, test_ros_workcell `Cell`, test_ros_monitor `start`, pode_fsm test_ros_no_motion fleet 대역)이 목표 전에 `NORMAL`을 보낸다. 깨졌던 것은 test_ros_monitor 2건, test_ros_no_motion 3건. `test_ros_matches_fake_pode.py`는 파일 전체가 skip이라 손대지 않았다.
- 새 시험 4건은 고치기 전 코드에서 모두 실패, 고친 코드에서 통과.
- 최종 판(13836467 = dev a1d17495 + 2단계, 잠금 안): fake_robots 전체 b1 932 통과, 18건 파일 b3 152 통과, pode_fsm 전체 b3 748 통과, 시나리오 19개(dev의 dock_fail_* 2개 포함) 모두 PASS. `force_arm_error`에서 강제 지움과 두 팔 [장애 처리 완료]가 모두 받아들여졌다.
- Codex 2회: 1차 3건(양팔 강제 시험이 TEST + UNKNOWN을 더는 보지 않던 것, 거절 시험이 액션 상태를 보지 않던 것, CLEAR와 [장애 처리 완료] 간격이 실제 0.4 s뿐이던 것) 모두 고침. 2차 결함 없음.
- #44 [수동 출고 완료]의 fleet 쪽은 F-21 제안대로 짜여 있다: 응답(`fleet_manager_node.py` `_on_manual_ship`)에는 접수 판단만, 완료는 `MANUAL_SHIP_DONE` 사건(기록용), 같은 `request_id`는 거절이었어도 처음 답 그대로(`admin.py` `_once`).
  다만 주문 쪽 `orchestrator.on_manual_ship`이 아직 없어 지금 팀 dev에서는 요청이 `NOT_IMPLEMENTED`("주문 쪽 미구현")로 거절된다(`manager.py` `on_manual_ship`, 시험 `test_manual_ship_is_not_implemented_until_the_order_side_takes_it`). 받음 쪽 동작은 주문 쪽 함수를 대역으로 넣은 시험(`test_manual_ship_judges_the_place_and_answers_a_repeat_the_same`)으로만 확인된다.
- 남은 일(문서 주인 몫): 통신 규칙 IR-72의 "그 전까지 가짜 로봇은 모드를 받기 전 목표를 거절하지 않는다" 문장이 이제 가짜 로봇 쪽은 낡았다(pode_fsm 쪽은 그대로 맞음, RQ-F5).
