# 12-07 저녁 작업 보고: 팀 PR #37 교체 + 관제 · 주행 개발(B1 ~ B5)

- 마지막 갱신: 2026-12-07 22:05 (B3 판 2 결과 반영)

- 지시: "[1207 저녁: 팀 PR #37 교체 + 관제·주행 개발] 이대로진행해", 이어서 "#37은 병합되게 수정됐으면 알아서 병합까지 해줘", "쭉진행하고 결과 보고 기록및 push까지 깔끔하게 해놔".
- 이 문서는 개인 저장소의 새 브랜치 `docs/eve-report-2026-12-07`에만 있다(main 병합 없음). 갈래마다 자세한 결과는 각 브랜치의 `results/2026-12-07/<폴더>/README.md`에 있다.
- 지킨 것: 팀 저장소는 A의 두 브랜치 push, PR #37 설명 수정, 사용자가 허락한 PR #37 병합만 했다. 개인 저장소는 새 브랜치 push만 했다. 로봇 배포 · ssh, Drive · Jira 수정, 팀 도킹 · 회피 코드 수정은 하지 않았다. 새 동작은 모두 기본 끔이다.

## 열 줄 요약

1. **A 완료**: PR #37을 contract 1.5 위로 다시 맞추고(769a83c5 → c468288d) 시험한 뒤, 사용자 말대로 squash 병합했다(team dev 6bc5fb88, 17:59).
2. **B1 합격**: pode_fsm 비전 판단 결과 수신(ad4c3349). 단위 시험과 돌린 ROS 시험이 통과했다(`test_ros_matches_fake_pode.py` · `test_ros_no_motion.py`는 fake_robots 없는 빌드라 건너뜀).
3. **B2 부분 합격**: Gazebo 네 칸 중 off만 합격했다. object · person · stop은 종류를 100 % 맞게 붙였지만, detection 이웃 간격(≤ 0.3 s) 하나로 불합격했다(BLOCKED 밖에서 0.40 ~ 0.57 s 끊김).
4. **B3 불합격**: 판 1 · 판 2 모두 V4 하나가 미달이었다(게이트가 로봇이 완전히 서기 전에 goal을 끝냄). 나머지(끄면 지금과 같음, 사람이면 기다림 · 재출발, 상자는 10 s → 0.1 s, 접촉 0)는 채웠다. 같은 항목 두 번 실패라 멈췄다(f148951b).
5. **B4 합격**: dock_check 도구(076c9414), 30 passed. 실물에서는 돌리지 않았다.
6. **B5**: 로봇의 vision_msgs 확인 · 설치 명령만 적었다(실행 안 함).
7. **Gazebo 판정**: B2 1/4 칸 합격. B3 판 1 · 판 2 불합격(V4만 미달).
8. **느슨해진 기준**: B2 대역 정지 한도 0.8 s(사용자 글자 "0.5 s 안에"보다 김), A의 원래 PR에 있던 네 가지(아래 A 절).
9. **남은 것**: B2 대역의 끊김 원인, B3 넘겨받은 속도가 실제보다 먼저 0이 되는 까닭, MovePlan 10 s 재발행 문구, 실물 확인(vision_msgs 설치, 서 있을 때 odom 속도, dock_check 실행).
10. **사용자가 정할 것**: B2 간격 기준과 대역 동작, B3 고칠 방향((가) 정지 머무름 시간 · (나) 기준 변경), 팀 명세 문구 수정 push, B 갈래들의 main 병합.

## A. 팀 PR #37 교체와 병합

| 항목 | 값 |
|---|---|
| 백업 브랜치 | `backup/sync-pode-drive-2026-12-04-769a83c5` (팀 저장소) |
| 바꾸기 전 → 후 | `769a83c5` → `c468288d` (= 769a83c5 + #36 3d0e0db2 병합 864bbc79 + 명세 머리 1.6) |
| 충돌 | `contract.yaml`(version 1.6, 이력에 1.6 · 1.5 둘 다), `test_contract.py`(버전 시험 1.6, placed · move_plan 시험 둘 다) |
| mergeable | true |
| 병합 | squash, sha 고정 PUT, team dev `6bc5fb88`, 2026-12-07T08:59:23Z(17:59). 병합 트리는 시험한 트리 1506a8cf와 같다 |
| 병합 뒤 | team dev에 다른 사람 커밋 `821e2030` "Add files via upload"(18:22)가 더 들어왔다. 내 것이 아니다 |

A1 시험(도메인 62 · 67, localhost, `test_ros_*.py`는 한 파일씩):

| 묶음 | 결과 |
|---|---|
| `pc/fleet_core/test` | 1988 passed, 7 xfailed (dev 기준값과 같음) |
| `pc/fleet_manager/test` | 330 passed (`central` 빌드 뒤) |
| `pode/pode_fsm/test` ROS 없음 | 529 passed |
| `pode/pode_fsm/test/test_ros_*.py` 11개 | 79 passed, 6 skipped (dev에도 있는 모듈 skip) |
| `sim/fake_robots/test` ROS 없음 | 702 passed, 3 skipped |
| `sim/fake_robots/test/test_ros_*.py` 10개 | 9개 통과(`test_ros_pode` 62, `test_ros_pode_order` 18은 혼자 다시 돌려 통과). `test_ros_workcell` 25 passed, 1 failed(dev에서도 나는 실패, 이 PR이 바꾼 모듈을 쓰지 않음) |

- 내 실수: 처음에 `test_ros_pode` · `test_ros_pode_order`를 fleet_manager 시험과 같은 도메인 62에서 겹쳐 돌려 거짓 실패가 났다. 혼자 다시 돌려 통과를 확인했고, PR 설명에도 적었다.
- 원래 PR(769a83c5)에 있던 느슨해진 기준 네 가지(이번에 새로 만든 것은 아니고 병합으로 dev에 들어갔다): fake 쪽 `move_plan`을 `not_in_fake`로 둠, 파라미터 다섯 개를 선택으로 바꿈, 회전 시험 세 개를 `nav_turn_one_way=False`로 고정, ROS 시험 skip · `noqa` · shellcheck disable.
- 남은 것: 명세 3.5와 `contract.yaml`의 MovePlan "10 s 재발행" 문구가 코드와 맞는지 고칠 일. 팀 저장소 push가 필요해 사용자가 정한다.

## B. 개인 저장소 갈래 (모두 push, main 병합 없음)

| 갈래 | 브랜치 · 커밋 | 결과 폴더 | 판정 |
|---|---|---|---|
| B1 pode_fsm 수신 | `feat/vision-detections-rx-2026-12-07` ad4c3349 | `results/2026-12-07/vision_detections_rx/` | 합격 |
| B2 비전 대역 판단 결과 | `feat/vision-stand-in-detections-2026-12-07` b3c1b62c | `results/2026-12-07/vision_stand_in_detections/` | off 합격, 나머지 셋 간격 항목 불합격 |
| B3 사람 멈춤 비전 게이트 | `feat/people-stop-vision-gate-2026-12-07` f148951b (코드 6fc49d0a) | `results/2026-12-07/people_stop_vision_gate/` | 판 1 · 2 불합격(V4만 미달), 멈춤 |
| B4 dock_check | `feat/dock-check-2026-12-07` 076c9414 | `results/2026-12-07/dock_check/` | 합격(시험) |
| B5 vision_msgs 명령 | 파일 `/home/ane/ros2camp/eve1207/b5_commands.md` | 없음 | 실행 안 함 |

### B1 (ad4c3349)

- pode_fsm 파라미터 `vision_detections`(기본 false)를 켜면 `vision/detections`(vision_msgs/Detection3DArray, reliable depth 5)를 구독하고, BLOCKED 보고의 `obstacle_kind`를 채운다. 끊김 0.5 s(단조 시계), 점수 ≥ 0.5(NaN 거절), 짝 맞춤 0.15 m.
- 시험: ROS 없음 677 passed, `test_ros_vision_detections.py` 4 passed, 다른 ROS 시험 파일 12개 통과. `test_ros_matches_fake_pode.py` · `test_ros_no_motion.py`는 이 빌드에 fake_robots가 없어 건너뛰었다(돌리지 않음). 시험을 먼저 쓰고 실패를 본 뒤 구현했다. Codex 지적(NaN 점수 통과)을 시험 먼저 고쳤다.

### B2 (b3c1b62c)

- 시뮬 `vision_stand_in`이 `publish_detections`(기본 false)로 R10 형식의 판단 결과를 낸다. 상자 → object, 원기둥(`/sim/person_markers`) → person.
- Gazebo(18:43 ~ 18:59, 도메인 61, 판 코드 11ba8d02, 기준은 판 전 커밋):

| 칸 | 판정 | 종류 | detection 최대 간격 | 떨어진 항목 |
|---|---|---|---|---|
| object | FAIL | object 1.0, 다른 종류 0 | 0.41 s | detection_max_gap_s |
| person | FAIL | person 1.0, 다른 종류 0 | 0.566 s | detection_max_gap_s |
| off | PASS | unknown 1.0, detection 0개 | (없음) | 없음 |
| stop | FAIL | 종료 전 object 1.0, 종료 뒤 0.642 s에 unknown(한도 0.8 s) | 0.398 s | detection_max_gap_s |

- 세 칸 모두 BLOCKED 구간과 겹치는 간격은 0.2 s보다 짧았다. 끊김은 대역이 막 뜬 뒤나 BLOCKED 5 s 전 주행 중에 났다. 같은 실패가 두 번 나서 간격 검사는 다시 돌리지 않았다.
- [추측] 원인 후보: 대역은 `sim/truth` 자세가 없는 동안 detection을 내지 않는다. R10은 빠짐없이 내기를 요구한다.
- **느슨해진 기준**: stop 칸 한도를 0.8 s로 두었다. 사용자 글자는 "0.5 s 안에"이다. 0.5 s는 받는 쪽이 끊김을 판정하는 시간이고, 여기에 상태 발행 주기 0.2 s와 여유 0.1 s를 더했다. 처음 안은 RTF로 늘어나는 한도였으나, 받는 쪽이 단조 시계로 재므로 0.8 s 고정으로 조였다(8254e881).

### B3 (사람 멈춤 비전 게이트)

- Nav2 controller 플러그인 PeopleStop의 `vision_kind_gate`(기본 false): 띠 안 물체로 기다리는 동안 판단 결과가 object · robot이면 기다림 상한을 넘긴 것처럼 FollowPath를 끝낸다(사람이면 지금처럼 기다림).
- 판 1(18:59 ~ 19:51, 판 코드 e27dbec4): **불합격**. V0 · V1 · V2 · V3 · V5는 채웠다. 상자 5판 모두 기다림 시작 뒤 0.024 ~ 0.036 s에 끝났다(끔은 10.04 ~ 10.08 s). V4는 미달이었다: goal이 끝난 순간 로봇이 아직 0.04 m/s로 움직여 판 안에 선 때가 없었다. 판 스크립트의 게이트 켬 줄 수 검사도 틀렸다(Nav2 노드가 WARN 수준이라 INFO 줄이 안 나옴).
- 고침: 9792b996(로봇이 `|v| < 0.01 m/s` · `|w| < 0.05 rad/s`로 선 뒤에 끝냄, 켬 줄 WARN), 6fc49d0a(세우는 중 품은 controller 예외는 삼키고 명령 0, Codex 지적). 단위 시험 127개(22 + 37 + 64 + 4) · 연결 시험 3개 통과, Codex 재검토 결함 없음.
- 판 2(21:32 ~ 21:57, 판 코드 6fc49d0a, 학원 묶음 잠금을 20:20부터 기다림): **불합격**, V4만 미달. 게이트 켬 줄 검사는 맞았다(끔 0, 사람 2, 상자 1). 상자 5판은 기다림 시작 뒤 0.076 ~ 0.128 s에 끝났다(판 1은 0.024 ~ 0.036 s). [확정] 끝낸 순간 넘겨받은 속도는 0.01 m/s 아래였지만 ground truth 속도는 0.017 ~ 0.064 m/s였다. 넘겨받은 속도가 실제 정지보다 먼저 0이 되었다. [추측] 시뮬 odom이 명령을 바로 따라가거나 평활 창이 짧다.
- 같은 항목(V4) 두 번 실패라 계획 규칙대로 멈췄다. 고칠 후보는 (가) 문턱 아래가 일정 시간(예: 0.3 s) 이어진 뒤 끝내기, (나) 기준을 바꿔 goal 끝 뒤 정지까지 보기(판 뒤 기준 변경이라 "바꾼 기록"에 남겨야 함)이고, 사용자가 정한다.
- 판 1 · 2의 judge 출력은 결과 폴더의 `judge_r1.txt`, `judge_r2.txt`에 있다. 9792b996으로 걸었다가 장면 전에 멈춘 판은 `/home/ane/gz_runs/eve1207/_aborted_b3_r2_9792b996/`에 있다.

### B4 (076c9414)

- `tools/real_pode/dock_check.py --robot podeN --dock WORK [--cancel-after N]`: 도킹 서버 수, 단계, 결과, 결과 뒤 조용함(≥ 5 s), 취소를 판정한다. 시험 30 passed(판정 함수, 대역 통과, 가짜 서버 실패 넷).
- 실물에서는 돌리지 않았다(로봇 접속 금지).

### B5

- `/home/ane/ros2camp/eve1207/b5_commands.md`: 로봇 세 대(.200, .201, .202)의 `ros-jazzy-vision-msgs` 확인 한 줄과 설치 명령. pode_fsm은 `vision_detections:=true`일 때만 이 패키지를 쓴다.

## Codex 검토에서 고치지 않은 것

- B2: 옮겨지거나 지워진 표시의 앞 자리를 끝까지 접촉 대상으로 보는 것(이 판에서는 표시가 그대로라 영향 없음), launch 프로세스 무리에 신호를 보내는 것(의도한 동작).
- B3: 실물에서 선 뒤에도 속도가 문턱 위로 계속 들어오면 게이트가 끝내지 못한다[추측]. 이때는 게이트 끔(지금 실물 기본)과 같이 기다린다. 실물 확인 항목이다(판 2에서 본 것은 반대로 너무 일찍 0이 되는 쪽이다).
- B3: "시험이 주기마다 진단 사건을 보지 않는다"는 지적은 반복 뒤 `capped() == false` 검사가 앞 주기의 잘못된 사건을 잡으므로 고치지 않았다.

## 사용자가 정할 것

1. B2: detection 간격 기준(≤ 0.3 s, 첫 detection부터)은 그대로 두고, 대역이 자세가 없을 때도 빈 메시지를 내게 고칠지.
2. B3: 고칠 방향 (가) 정지 머무름 시간을 둘지, (나) V4 기준을 goal 끝 뒤까지 보게 바꿀지, 지금 상태로 둘지.
3. A: 명세 MovePlan 10 s 재발행 문구 수정을 팀 저장소에 push할지.
4. B 갈래(B1 · B2 · B3 · B4)를 main에 넣을지와 순서(B3는 학원 `a1207/g10` 위에 있다).
5. 실물 확인 순서: B5 명령으로 vision_msgs 확인, dock_check 실행.
</content>
</invoke>
