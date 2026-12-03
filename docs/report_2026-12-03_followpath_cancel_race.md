# 명령 유실(H1 · H2) 고침 보고 (2026-12-03)

- 브랜치: `fix/followpath-cancel-race-2026-12-03` (main에서, push됨, main 병합 안 함)
- 기준(돌리기 전 push): `docs/followpath_cancel_race_criteria_2026-12-03.md` (cfcbfac1, a1229bd3, b4fd4348)
- 설계 메모: `docs/design_followpath_cancel_race_2026-12-03.md`
- 로봇 배포 · 팀 레포 · Drive: 하지 않았다. 플래그를 켜서 실물에 올릴지는 사용자가 정한다.

## 1. 바뀐 것과 플래그

| 무엇 | 어디 | 플래그(기본) | 끄면 |
|---|---|---|---|
| (나) 새 이동 바로 앞 이동 goal 취소 빼기 | `fleet_core/common/cancel_skip.py`, `manager.py` tick 출력 끝 | `skip_cancel_before_move` (false) | 지금과 같다 |
| (나)가 뺀 취소의 뒤처리: 새 goal이 못 가면(준비 안 됨 · 전송 예외 · 거절) 뺀 goal을 그때 취소 | `fleet_manager_node.py` `_hold_replaced` · `_cancel_replaced` | 위와 같다(`replaces`가 빌 때 아무것도 안 함) | 지금과 같다 |
| (가) 새 FollowPath 뒤 1 s 안에 피드백이 없으면 다시 보냄(한 목표 최대 2번, 넘으면 기존 실패 길 `nav_lost`) | `pode_fsm` `follow_watch.py`, `core.py` `follow_stale` | `follow_watch_s` (0 = 끔), `follow_resend_max` (2) | 지금과 같다 |
| H1 · H2 감지 기록: 로그 `FOLLOW_LOST_H1/H2`, 상태 detail `NAV_CMD_LOST ...` 3 s, 관제 사건 `WARN NAV_CMD_LOST` | `pode_fsm` `follow_watch.py` · `node.py`, 관제 `on_robot_note` | `follow_lost_detect_s` (1.0, 기록만이라 켬. 0이면 끔) | - |
| 시험용: Gazebo `fleet:=false`, `follow_watch_s` · `follow_resend_max` 인자 | `gz.launch.py`, `launch_parts.py` | 주지 않으면 지금과 같다 | - |

- (나) 범위: 이동 goal(`MoveCmd`, `MoveOrderCmd` update 0)을 같은 tick에 덮어쓰는 이동이 바로 뒤따를 때만 그 앞의 취소를 뺀다. 도킹 · 물러나기 goal 취소와 update > 0 앞의 취소는 그대로 보낸다.
- 로봇 쪽 (나)는 고칠 것이 없었다. `pode_fsm`은 보통 MoveTo와 새 주문에서 이미 CancelNav 없이 FollowPath를 덮어쓴다.

## 2. 단위 시험

| 묶음 | 결과 |
|---|---|
| fleet_core | 1993 passed, 7 xfailed |
| fleet_manager | 357 passed. 전체 실행에서 `test_scenario_integration` 3개(order_burst, shared_lane_failure, operator_recovery)가 부하 평균 약 30에서 실패했고, `SCENARIO_FIRST_DOMAIN=80`으로 따로 돌리니 3개 모두 통과했다(실패 원인은 로그가 잘려 확인하지 못했다) |
| pode_fsm (ROS 없이) | 575 passed, `test_ros_follow_watch.py` 3 passed |
| fleet_gz_sim 실행 배선 | 135 passed (`test_launch_wiring.py`, `test_one_pode_wiring.py`) |
| tools/fpcr_bench | 13 passed (`test_analyze.py`, `test_analyze_gz.py`) |

## 3. 헤드리스 v7 · d2 회귀 (기준 3절)

`results/2026-12-03/fpcr_headless/summary.md`. seed 1~120, 지도마다 끔 · 켬, 480판. 코드 c9ab47a2.
뒤 커밋(repr · 노드 · pode_fsm)은 헤드리스 관제 출력을 바꾸지 않는다(헤드리스는 pode_fsm을 쓰지 않는다).

| 값 | v7 끔 | v7 켬 | d2 끔 | d2 켬 |
|---|---|---|---|---|
| CLEAN_STUCK 합 | 24 | 24 | 84 | 84 |
| CLEAN_HOME 합 | 137 | 137 | 127 | 127 |
| 접촉 판 | 13 | 13 | 50 | 50 |
| 위반 합 | 0 | 0 | 1 | 1 |
| 멈춘 판 · 주문 못 끝낸 판 | 0 · 0 | 0 · 0 | 0 · 0 | 0 · 0 |
| 첫 바퀴 평균(s) | 287.9 | 287.9 | 462.6 | 462.6 |
| covered_planned 평균 | 0.8766 | 0.8766 | 0.8606 | 0.8606 |
| 이동 goal 취소 → 덮어쓰기 쌍 | 619 | 0 | 607 | 0 |

- 판정: 3절 기준을 모두 통과했다. 끔 · 켬의 결과는 두 지도 모두 120/120 seed에서 같았고, 같은 tick 취소 쌍만 0이 되었다.

## 4. Nav2만 띄운 재현 판 (기준 2절)

도구: `tools/fpcr_bench/`(README). 결과: `results/2026-12-03/fpcr_bench/full/`.

### V0 (고치기 전: A 취소 → 간격 → B, 플래그 끔)

| 경우 | 판 | 잰 판 | H1 | H2 | B 미수락 | 1.5 s 안 되살아남 | A 취소가 controller에 닿은 판 |
|---|---|---|---|---|---|---|---|
| g0 | 500 | 499 | 0 | 0 | 1 | 499 | 20 |
| g1 | 500 | 500 | 0 | 0 | 0 | 500 | 10 |
| g5 | 500 | 498 | 0 | 0 | 0 | 498 | 205 |
| g20 | 500 | 500 | 0 | 0 | 0 | 500 | 497 |
| near | 500 | 500 | 0 | 0 | 0 | 500 | 52 |
| order | 100 | 100 | 0 | 0 | 1 | 100 | 13 |

- 못 잰 판 3: g0 "A ended before B" 1, g5 "B path not connected (bench)" 2.
- "Forgot to handle a preemption" 줄 0, 단독 주행 30/30 성공(도착 평균 7.221 s).

### 왜 재현되지 않았나 (깔린 코드에서 확인)

- Nav2 1.3.13 `nav2_util/simple_action_server.hpp` 452~468줄: 대기 칸에 goal이 있으면 `is_cancel_requested()`는
  **대기 칸 goal의** 취소 여부를 돌려준다. 그래서 B가 먼저 대기 칸에 들어가 있으면 A 취소는 무시되고 B가 A를 밀어낸다.
  설계 메모 2절 (1)의 "B까지 `terminate_all()`로 끝남"은 `is_cancel_requested()`가 잠금을 놓은 뒤
  `terminate_all()`까지의 아주 짧은 틈에서만 생긴다. g20에서 A 취소가 controller에 닿은 497판도 모두 B로 이어졌다.
- `pode_fsm` `server_ros.py:143`은 MoveTo 취소를 20 ms마다만 본다(`slot.done.wait(0.02)`). 그래서 간격 0 · 1 ms에서는
  B의 `move()`가 먼저 A를 덮어쓰고 FollowPath 취소는 나가지 않는다(g0 500판 가운데 20판만 닿음).
- H2 틈(작업 스레드가 빈 대기 칸을 본 뒤 끝나기 전)도 ms 단위라 500번에 걸리지 않았다.

### V2 · V1

- 첫 V2(18:58~19:03)는 부하 평균 67~72에서 돌았다. V0는 중앙값 8.3(10 % 4.3, 90 % 60.6)이었다.
  333판에서 H1 0, H2 0, 못 잰 판 4(모두 "A ended before B": near 3은 판이 "목표까지 6 cm"를 늦게 알아채
  controller가 먼저 도착, g0 1은 A 경로 PATH_NOT_CONNECTED)였다. V0의 near는 부하 40 이상 47판에서도 못 잰 판이 없었다.
  조건이 V0와 달라 멈추고, 기록은 `full/V2_load70_partial_*`에 남겼다. 기록용 V1 일부는 `full/V1_partial_*`.
- 다시 돌리기(`results/2026-12-03/fpcr_bench/restart_v2.sh`): 다른 세션의 Gazebo가 끝난 뒤 V2 네 묶음과
  V0 단독 30번(`full/V0p_single`)을 같은 시각에 돈다. 2.6 단독 비교는 원래 V0와 같은 시각 V0 둘 다 적는다.
  이 방식은 V2 결과를 보기 전에 정했다.
- (다시 돌린 V2 결과가 나오면 채운다)

### 판정 (2.5)

- H1: **판정 못 함** (V0 잰 판 2597에서 H1 0번)
- H2 · B 미수락: **판정 못 함** (V0 잰 판에서 H2 0번)
- 2.6 정상 경우: (V2 결과가 나오면 채운다)

## 5. Gazebo pode3 (기준 4절)

(돌린 뒤 채운다)

## 6. Codex 검토

| 차례 | 대상 | 지적 | 처리 |
|---|---|---|---|
| 기준 1 | 기준 문서 | 8건 | 돌리기 전에 모두 고침(a1229bd3), 범위 분명히(b4fd4348) |
| 관제 1 | (나) | 새 goal이 못 가면 앞 goal이 계속 달린다 | `replaces` + 노드 취소(5100f50f) |
| 관제 2 | (나) | 전송 호출이 바로 예외를 냄 · repr이 ZONE_TICK_TRACE를 바꿈 | 고침(b237b08e). 옛 켬 기록 재생은 뺐다(켬 기록이 없다) |
| 관제 3 | (나) | 취소된 goal의 거짓 H2(pode_fsm) · 예외 처리 안의 취소가 또 예외 | 앞은 고침(77b8f752). 뒤는 뺐다: 끝 상태가 끔과 같다(두 겹 고장) |
| pode_fsm 1 | 감지 · (가) | 4건 + 1건 | 고침(77b8f752) |
| pode_fsm 2 | 감지 · (가) | Retreat 다시 보내기가 시간 한도를 늘림 | 고침(ba27c202). 셋은 뺐다: 상한 뒤 `nav_lost`는 기존 실패 길(유한 자기 회복 포함), 옛 seq의 무한 시간은 `move()` 덮어쓰기와 같음, 전송 예외 때 `cancel_all` seq는 두 겹 고장 |
| pode_fsm 3 | 감지 · (가) | 결함 없음 | - |
| 도구 1 | Gazebo 판 · 재현 판 도구 | 5건: 판 수 부족해도 판정, 실시간 비 없음 · 반올림, MoveTo 거절을 실패로 안 침, 평균 궤적을 가장 짧은 판에서 자름, 최초 관찰 시각을 수락 시각으로 씀 | 넷 고침(dc909435). 마지막은 뺐다: 거절된 goal은 상태 목록에 나오지 않으므로 목록에 보인 goal은 수락된 goal이다(받은 시각의 한계는 README에 적음) |
| 도구 2 | 고친 것 | 평균 궤적이 마지막 1 cm 표본 뒤 끝점을 버림, 같은 출력 폴더에 이어 쓰면 판 번호 겹침 | 고침(c5a74f16) |
| 도구 3 | 고친 것 | 빈 `trials.jsonl`이면 시작함, 1 µm 이하 끝점은 안 넣음 | 뺐다: 빈 파일에 이어 써도 번호가 겹치지 않고, 1 µm는 0.01 m 기준을 바꾸지 못한다. 세 차례로 끝냄 |
| 재현 판 에이전트 | Nav2만 판 도구 | 자체 Codex 검토 3번 | 반영. 둘은 뺐다(동작 영향 없음: reset 전 원점 odom, 백그라운드 SIGINT) |

## 7. 알릴 것

- 기준을 느슨하게 한 곳: 없음. CLEAN_HOME ×1.05와 덮어쓰기 경로 0.02 m는 돌리기 전에 기준 문서에 정한 값이다.
- `test_params_validate.py`의 OPTIONAL 목록 고정값에 새 키 `skip_cancel_before_move`를 더했다(새 키를 넣으면 바뀌는 고정값).
- 시나리오 시험은 기본으로 도메인 50~59를 쓴다. 전체 실행 때 auto_isolation이 사용자 도메인 57을 잡았다. 앞으로는 `SCENARIO_FIRST_DOMAIN=80`으로 돌린다.

## 8. 사용자가 정할 것

- 실물에 플래그를 켤지: `skip_cancel_before_move`(관제), `follow_watch_s: 1.0`(pode_fsm). 감지 기록(`follow_lost_detect_s`)은 이미 켬이다.
- (나)는 물러나기 goal 취소를 빼지 않는다. 물러나기 경로는 앞 결과와 바퀴 멈춤을 기다린 뒤 보내므로 H1 · H2 구간 밖이다.
- 기준 2.4의 H1은 "B goal이 피드백 없이 ABORTED(시간 제한 없음)"다. V2에서 (가)가 H2 goal을 다시 보내면 묵은 B goal이
  "Forgot to handle a preemption"으로 ABORTED되므로 글자 그대로는 H1이기도 하다. 판정 도구는 이런 판을 H1로 세고
  (`h1_after_h2`로 따로도 적는다) 그래서 "H1 0번"에 걸린다. 나오면 어떻게 읽을지 정해 주셔야 한다(기준은 바꾸지 않았다).
- 설계 메모의 H1 경로는 Nav2 1.3.13에서 아주 짧은 틈에서만 생긴다(4절). 메모는 고치지 않았다.
