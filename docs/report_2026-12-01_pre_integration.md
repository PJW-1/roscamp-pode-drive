# 통합 테스트 전 확인 넷 (12-01 저녁)

11-30 실물 시험(팀 보고서 `reports/스프린트_4회차/2026-11-30_양팔_담기_연동_시험_보고.md`)에서 나온 항목 넷을 확인하고 고쳤다. 네 갈래는 각자 worktree에서 OpenCode로 돌렸고, 결과는 직접 다시 확인했다. 병합과 팀 PR은 사용자가 정한다. **12-01 저녁 사용자 결정으로 pode-drive의 두 브랜치(TT-54, 배터리)는 main에 넣었다(7절).** 개인 포크의 두 브랜치(O-04, B-01)는 그대로 브랜치에만 있다.

| 항목 | 결론 | 브랜치 (저장소) | 커밋 |
|---|---|---|---|
| TT-54 남은 틈 | Nav2 서버가 보여도 activate 전에는 goal을 거절한다. 이제 Nav2가 active가 된 뒤에 IDLE을 보고한다 | `fix/nav2-active-before-idle-2026-12-01` (pode-drive, main 병합) | `51d2d39d`, `a39c981a`, 고침 `87662e7e` · `47e20c93` |
| O-03 배터리 −1 | 관제는 정상이다. 실물 묶음이 배터리 토픽을 비워 두어 pode_fsm이 −1을 보냈다 | `fix/real-battery-topic-2026-12-01` (pode-drive, main 병합) | `caaccf91` |
| O-04 pode1이 P-3으로 감 | 관제 결함은 찾지 못했다. 지금 동작을 고정하는 시험만 더했다 | `fix/parking-choice-2026-12-01` (개인 포크 `PJW-1/roscamp-repo-2`) | `bc722ac`, `bbae49f` |
| B-01 팔 PAUSED | 최신 팀 dev에서도 담기 없는 PAUSED 작업대로 담기를 보낸다. 고쳤다 | `fix/arm-paused-block-2026-12-01` (개인 포크 `PJW-1/roscamp-repo-2`) | `07ce7a9` |

pode-drive의 두 브랜치는 각각 main에 충돌 없이 들어간다. 둘을 함께 넣으면 `pode/pode_fsm/pode_fsm/node.py`의 import 한 줄이 충돌한다. 해결은 `from std_msgs.msg import Float32, Header`와 `from std_srvs.srv import Trigger`를 둘 다 남기면 된다.

## 1. TT-54 남은 틈: Nav2가 active가 된 뒤에 IDLE

- 원래 고침(0cb82192, 팀 945740f)은 `follow_path`와 `navigate_to_pose` 서버가 `server_is_ready()`일 때 LOCALIZING을 벗어났다.
- [확정] Nav2 Jazzy의 controller_server와 bt_navigator는 configure만 끝난(inactive) 상태에서도 `server_is_ready()`가 참이다. 그런데 goal은 거절한다(`Action server is inactive. Rejecting the goal.`). WSL에서 실제 lifecycle_manager로 띄워 보니, 두 서버가 다 보인 때부터 `Managed nodes are active`까지 약 1.8 s였다. 그동안 옛 코드는 IDLE을 보고한다.
- 고침: 두 서버가 보이는 것에 더해, 같은 namespace의 `lifecycle_manager_navigation/is_active`(std_srvs/Trigger)가 참을 답해야 LOCALIZING을 벗어난다.
  - 새 파라미터는 `nav_active_service`이고, 기본값은 `lifecycle_manager_navigation/is_active`다. 실물 키트와 Gazebo가 쓰는 `pode_nav_config/launch/nav2.launch.py`가 이 이름으로 띄운다.
  - 물음은 제어 주기에서 비동기로 보낸다(`pode/pode_fsm/pode_fsm/nav_active.py`). 물음은 한 번에 하나이고, 답을 기다리는 동안에는 다시 묻지 않는다. 2 s(`timeout_s`) 안에 답이 없을 때만 버리고 다시 묻는다. 답이 비활성이면 0.5 s 뒤에 다시 묻는다. 처음에는 0.5 s마다 버리고 다시 물었는데, 병합 검토에서 결함이 나와 고쳤다(7절).
  - 서비스 이름은 `create_client`가 푼다. 그래서 토픽 전용 remap(`rostopic://`)은 따르지 않는다(Codex 첫 검토 지적을 시험으로 고정).
  - 기존 규칙은 그대로다. 한 번 준비되면 그대로 두고, 준비 전 goal은 NAV_UNAVAILABLE이다. 동작 없음 대역(`NO_MOTION`)은 물을 곳이 없어 처음부터 준비로 본다.
- 실험: 고친 pode_fsm을 실제 Nav2(autostart)와 함께 띄우니 IDLE은 `Managed nodes are active`보다 0.26 s 뒤, 두 서버가 다 보인 때보다 2.1 s 뒤에 나왔다.
- 시험: 새 시험은 고치기 전에 실패했다(`{'IDLE'} == {'LOCALIZING'}`). 고친 뒤 pode_fsm 전체 시험은 아래 5절에 적었다.
- 확인하지 못한 것: 실물(composition)에서 이 틈의 길이, Gazebo `navigation_delay_s` 판.
- 사용자가 정할 것: 실행 중에 Nav2가 다시 비활성이 되면(bond 끊김, 재시작) LOCALIZING을 다시 보고할지. 지금은 기존 규칙대로 IDLE을 유지하고, 그때의 goal은 Nav2가 거절한다.
- 팀 dev의 pode_fsm(945740f)도 같은 코드라 같은 틈이 있다.

## 2. O-03 배터리 −1

- [확정] 관제 경로(pode_fsm `RobotState.battery` → fleet_manager → 코어 → `/fleet/robots`)는 값을 바꾸지 않는다. −1은 로봇이 보낸 값이다.
- [확정] 원인: `tools/real_pode/real_pode.launch.py`의 `battery_topic` 기본값이 빈 값이었다. 그래서 pode_fsm이 배터리를 구독하지 않고 `UNKNOWN_BATTERY = -1.0`을 보냈다. 11-16 기록(`docs/worklog_real_pinky_kit_2026-11-16.md`)에도 토픽 이름을 확인하지 못해 비워 두었다고 적혀 있다.
- [확정] 핑키 프로 bringup의 `battery_publisher`(pinklab-art/pinky_pro b1600c30)는 `battery/percent`와 `battery/voltage`를 `std_msgs/Float32`로 5 s마다 낸다. 실물 묶음이 bringup을 로봇 namespace로 감싸므로 실제 이름은 `/<ns>/battery/percent`다.
- 고침: pode_fsm에 `battery_type`(`BatteryState` 기본, `Float32`)을 더했다. Float32 값은 0~100으로 자르고 NaN과 inf는 버린다. 실물 묶음의 기본값은 `battery_topic=battery/percent`, `battery_type=Float32`다.
- [추측] 단위가 0~100이라는 것은 이름과 같은 회사의 이전 로봇에서 추정했다. 처음 실물에서 `ros2 topic echo /pode1/battery/percent --once`로 확인한다. 값이 1보다 크면 0~100이다. 1 이하이면 한 번 읽은 값으로는 가를 수 없으니 같은 때의 `battery/voltage`나 알려진 충전 상태와 대조한다(12-01 병합 검토 지적). 0~1이면 곱하기를 더해야 한다.
- 팀 몫: 팔 줄은 `battery=-1.0`으로 가고(`pc/fleet_manager/fleet_manager/adapters.py`의 `arm_status`), 웹이 팔 카드에도 −1을 그린다. 웹이 음수를 "-"로 그리거나 팔 카드에서 배터리를 빼야 한다.

## 3. O-04 pode1이 P-1이 아니라 P-3으로 감

- [확정] 팀 dev(26d8c5b)에서 v7 · 로봇 2대로 돌리면, 알려진 배치에서는 모두 P-1 또는 P-2를 고른다. 관제가 P-3을 고르는 경우는 "P-1은 다른 로봇이 쥐었고 P-2로 가는 길에 막힘 표시가 있을 때"뿐이다. 막힘 표시는 BLOCKED가 10 s 넘게 이어져야 생기는데, 11-30에 보고된 BLOCKED는 3 s였다.
- 주차 자리 고르기(`turns.py`)는 11-24(b9c26e5) 뒤로 바뀌지 않았다. 그래서 11-26 옛 빌드였어도 규칙은 같았다고 본다.
- [추측] 원인 후보 둘:
  1. 1회차 뒤 pode2가 P-1에 서 있었다. 가짜 로봇 세계에서 같은 순서를 돌리면 seed 셋 모두 pode2가 P-1에 선다. 그러면 관제가 고를 자리는 P-2다.
  2. 관제는 P-2를 골랐는데, 위치 추정이 칸 간격(0.26 m)만큼 어긋나 로봇이 P-3에 섰다. 가는 길에 RECOVERING이 세 번 있었다.
- 다음 실물 시험에서 가르는 방법: fleet 로그의 pode1 `ZONE_GRANTED ... to P-x`, `ORDER_SENT ... to P-x`, `ZONE_MARKED_BLOCKED`와 그때 `/fleet/robots`의 pode2 위치를 남긴다. 기록이 P-2인데 로봇이 P-3에 있으면 위치 추정 문제다.
- 사용자가 정할 것: 로봇마다 집 자리를 정해 두는 기능이 필요한지.

## 4. B-01 팔 PAUSED일 때 새 담기

- 팀원 지적("11-30 관제는 11-26 옛 빌드라 PAUSED 처리가 없었다. 최신 dev로 다시 하면 된다")은 절반만 맞다.
  - 맞는 것: 옛 빌드에는 팔 관제 합의(PR #21, 11-27)가 없었다. 다시 시험해야 한다.
  - 틀린 것: [확정] 최신 dev(26d8c5b)도 담기가 없는 작업대의 팔이 PAUSED여도 새 담기를 보낸다. 작업대 막힘(`pc/fleet_core/fleet_core/arm/jobs.py`의 `_block_of`)이 합의 Q-03대로 ERROR와 상태 모름만 세기 때문이다.
  - PAUSED 동안 주문이 FILLING에 머무는 것은 합의대로다(팔 관제 계약 정리 148행). FILLING_PAUSE는 담기 결과가 PICK_FAILED, RECOGNITION_ERROR, OUT_OF_STOCK일 때만 생긴다.
- 고침(`07ce7a9`, `arm/jobs.py`만 바꿈, `orders/`는 그대로): 담기가 없는 작업대의 팔이 PAUSED면 작업대를 막는다. 담기 결과, 시간 초과, 명령 뒤에도 막힘을 다시 계산한다. 팔이 PAUSED를 벗어나면 막힘이 풀리고, 주문 쪽은 원래 흐름대로 담기를 다시 묻는다.
- 시험: 새 시험 넷은 고치기 전 코드에서 셋이 실패했고, 고친 뒤 통과했다. fleet_core 1488, fleet_manager 290 통과(OpenCode 실행), Codex 결함 없음.
- 가짜 Phody(`fake_workcell_node`)는 PAUSED를 흉내 내지 못한다. 그래서 확인은 단위 시험까지다.
- 사용자 · 팀이 정할 것: 담기 없는 PAUSED 팔에 [복구]가 필요한지, 팔 재시작 대기(`_resume_wait`)와 PAUSED가 겹칠 때의 흐름, 담기 뒤 PAUSED가 오래 남을 때 배정을 미룰지, 합의 문서에 적을지.
- pode-drive main의 `arm/jobs.py`도 같은 코드라 같은 결함이 있다.

## 5. 다시 확인한 것

- TT-54: 커밋된 HEAD(`a39c981a`)를 WSL 새 폴더에 빌드해 새 시험과 pode_fsm 전체 시험을 돌렸다. 결과: 빌드 9 패키지 실패 0, 새 시험(`test_nav_active.py`, 비활성 Nav2 시험, `test_ros_action_node.py`) 13 통과, pode_fsm 전체 550 통과 · 6 건너뜀(건너뜀은 원래부터 있던 `test_ros_matches_fake_pode.py`). 고치기 전 실패는 OpenCode 실행 로그에서 확인했다.
- 배터리: 벤더 파일과 namespace 감싸기를 읽어 확인했고, 새 시험(pode_fsm 3, tools 2)을 다시 돌려 통과했다.
- O-04: 새 시험 10개를 다시 돌려 통과했다. 보고서의 사실(11-30 보고서 행, `turns.py` 이력)을 대조했다.
- B-01: 고치기 전 코드에서 새 시험 셋이 실패하고, 고친 코드에서 고른 시험 14개가 통과하는 것을 직접 봤다.

## 6. 지도 확인 (사용자 질문)

- 지금 최신 지도는 v7이다. 로봇 Nav2 지도(`tools/real_pode/maps/arena_v7_a`, `arena_v7_fine`, `arena_v7_keepout`)의 pgm은 pode-drive main(7347ba98, 11-25 줄자 진열대)과 팀 dev(cd6420b, 11-26)가 md5까지 같다. yaml은 첫 줄 주석만 다르다.
- 로봇 키트는 pode2가 11-25 20:30(c80b7594, 지도 md5 확인), pode1이 11-26 19:33(3ccf2a3f)에 배포됐다. 둘 다 최신 지도를 담고 있다. 11-30 당일의 배포 판은 기록이 없다.
- 팀 관제 지도 `fleet_map_v7.yaml`은 cd6420b(11-26 18:39)에 급행 줄 y 0.882로 바뀌었다. 사용자는 11-30 관제가 0.882였다고 기억한다.
- 다음 실물 시험부터는 보고서에 관제 빌드 커밋과 로봇의 `~/nav2fleet_ws/src/SOURCE_COMMIT`을 함께 적는다.

## 7. 12-01 저녁: TT-54 · 배터리 main 병합

사용자 결정(12-01 저녁)으로 pode-drive의 두 브랜치를 main에 넣었다. 미리 시험 브랜치 `merge/nav-active-battery-2026-12-01`에서 합치고 시험한 뒤, main을 그 끝(`c0fcb9e9`)으로 빨리 감기했다.

- 합친 순서: `fix/nav2-active-before-idle-2026-12-01`(`72145a44`), 그다음 `fix/real-battery-topic-2026-12-01`(`4da19dc1`). `node.py` import 충돌은 위에 적은 대로 두 줄을 모두 남겼다.
- [확정] 병합 검토(Codex)에서 결함 하나가 나왔다. `is_active` 답이 늘 0.5 s보다 늦게 오면, 0.5 s마다 기다리던 요청을 지우고 다시 물어서 답을 한 번도 읽지 못한다. 그러면 Nav2가 active여도 LOCALIZING에 머문다.
  - 고침(`87662e7e`): 답을 기다리는 동안에는 다시 묻지 않는다. `timeout_s`(기본 2.0 s) 안에 답이 없을 때만 지우고 다시 묻는다. `timeout_s < period_s`는 거절한다.
  - 시험 먼저: 0.55 s에 지우지 않고 0.6 s에 온 답을 읽는 시험을 쓰고, 고치기 전에 실패하는 것을 봤다. 시간 초과 전에는 지우지 않는다는 확인도 더했다(`47e20c93`, 재검토 지적). 재검토는 결함 없음이었다.
  - **느슨해진 기준:** 답이 없는 요청을 지우는 시각이 0.5 s에서 2.0 s로 늘었다. 요청을 잃어버린 드문 경우에는 IDLE 보고가 최대 2 s 늦어질 수 있다. 대신 답이 늘 느린 경우에 영영 준비가 안 되는 일을 막는다.
- [추측, 검토 지적] 배터리 단위가 0~1이면 관제가 실제의 100분의 1로 본다. pode-drive 관제에서 배터리가 동작을 바꾸는 곳은 `battery_low_pct`(기본 0, 꺼짐)뿐이라 기본 설정의 주행에는 영향이 없다. 단위는 그대로 처음 실물에서 확인한다.
- 병합 트리 시험(WSL 새 빌드, 둘 다 실패 0):

| 트리 | colcon | fleet_core | fake_robots | fleet_gz_sim | pode_nav_config | tools | pode_fsm |
|---|---|---|---|---|---|---|---|
| `4da19dc1`(고치기 전) | 19 패키지 | 1909 통과 · 7 xfailed | 1251 통과 · 1 건너뜀 · 30 xfailed | 656 | 161 | 436 | 553 통과 · 6 건너뜀 |
| `c0fcb9e9`(main) | 19 패키지 | 1909 통과 · 7 xfailed | 1251 통과 · 1 건너뜀 · 30 xfailed | 656 | 161 | 436 | 555 통과 · 6 건너뜀 |

- pode_fsm의 2개 증가는 7절의 새 시험이다. 건너뜀 6은 원래부터 있던 `test_ros_matches_fake_pode.py`다.
- 실물에 반영하려면 로봇에 다시 배포하고 `colcon build`를 해야 한다(배포는 사용자). 반영 뒤 바뀌는 것: IDLE 보고가 Nav2 lifecycle이 active가 된 뒤로 늦어진다(WSL 실측 약 2 s). 실물 `start.sh`에서 배터리 값이 관제로 간다(`NO_MOTION=1`은 그대로 −1).
