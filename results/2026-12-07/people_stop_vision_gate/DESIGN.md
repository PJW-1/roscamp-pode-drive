# 사람 멈춤(TT-73)에 비전 판단 종류 잇기: 설계 (2026-12-07)

- 바탕: `a1207/g10` 끝 `0079ca5e`(G10 상한 고침 `24d6329d` 포함, G10 상한 칸 재판 합격 `/home/ane/gz_runs/a1207pm/G10/cap1.log`).
- 스위치 `vision_kind_gate`(기본 false). 끄면 지금 동작과 같다.
- 줄 번호는 이 브랜치 끝 커밋 기준이다.

## 1. 지금 띠와 기다림을 정하는 곳

- 사람 멈춤은 Nav2 `controller_server` 안의 controller 플러그인 `pode_people_stop::PeopleStop`이다(C++, 로봇 Pi 4의 Nav2 프로세스). 실물은 `tools/real_pode/real_pode.launch.py`가 로봇에서 띄운다. `pode_fsm`이 아니다.
- 띠: `PeopleStop::band`(`pode/pode_people_stop/src/people_stop.cpp`의 `band` 함수)가 map 틀 경로를 로봇 자리에 내린 점부터 `front + slow_m`(0.04 + 0.30 m) 길이로 자른 꺾은선(`bandLine`, `people_rule.cpp`)을 만든다. 반폭은 `half_width` 0.076 m. 점 하나의 띠 위 거리는 `alongBand`(`people_rule.cpp`)이고 띠 시작 뒤 · 끝 너머 · 반폭 밖이면 음수다.
- 기다림: `observe`가 scan 점 가운데 띠 안 · 지도에 없는 점 덩어리를 거르개(k = 2 scan)에 넣고, `WaitGate::update`(`people_rule.cpp`)가 거리 `stop_m`(0.15 m) 안이면 기다림을 시작한다. 띠가 `resume_s`(1 s) 비면 풀린다.
- 상한: `computeVelocityCommands`가 기다림이 `wait_cap_s`보다 길면 상한 표지(`people_wait_cap`, Bool TRANSIENT_LOCAL)를 참으로 내고 `nav2_core::PatienceExceeded`를 던진다. 기다림과 `people_wait` 참은 그대로라 로봇은 서 있다. 행동 트리 사본은 표지가 참이면 FollowPath 복구를 하지 않는다(`24d6329d`).

## 2. 게이트를 끼우는 자리

- `computeVelocityCommands`의 상태 블록에서 `gate_.update` 바로 뒤, 상한 판정(`over_cap`) 앞이다.
- 조건: 스위치 켬, 이번 계산이 기다림 중(`d.waiting`), 띠 안 물체 때문(`obstacle`, `person_near` 기다림은 뺀다), 이번 기다림에서 아직 막지 않았음.
- 판단 함수 `visionGate`(`pode/pode_people_stop/src/vision_gate.cpp`, ROS 없음)가 `GATE_BLOCK`을 주면 이번 기다림을 "상한을 이미 넘은 것"처럼 다룬다. 같은 표지를 참으로 내고 같은 `PatienceExceeded`를 던진다. 기다림 · `people_wait` 참 · 정지는 그대로다(로봇은 물체 앞에 서 있다). 물체가 치워져 띠가 `resume_s` 비면 기다림이 풀리고 보통대로 간다.
- (12-07 판 1 뒤 고침) 막더라도 controller_server가 넘긴 지금 속도가 `|v| < 0.01 m/s` · `|w| < 0.05 rad/s`(`visionStanding`, nav_bench `STILL_MPS`와 같은 문턱)가 될 때까지는 예외를 던지지 않고 기다림(명령 0)만 이어 간다. 판 1에서 기다림 첫 주기에 바로 던져 로봇이 0.04 m/s로 아직 움직이는 중에 goal이 끝났다(V4 미달). 서지 않으면 보통 상한(`wait_cap_s`)이 끝낸다.
- 기다림마다 한 번 막으면 그 기다림이 끝날 때까지 막은 채다(상한의 `cap_reported_`와 같은 방식). 막힌 뒤 다시 온 FollowPath도 첫 계산에서 같은 예외로 끝난다.
- 감지 상태 줄(`diag_topic`): 스위치를 켰을 때만 칸 `vision`(이번 기다림의 마지막 판단 까닭, 아직 없으면 null)을 더한다. 기다림을 시작한 계산에서 막으면 사건은 `wait_start`가 앞서고 막음은 `vision` 칸으로 안다. 기다림 도중 막으면 사건 `vision_block`이다. 끄면 줄은 지금과 같다.

## 3. 판단 규칙 (`visionGate`)

입력: 지금 단조 시각, 마지막 수신 단조 시각(없으면 음수), 마지막 메시지의 판단 결과 목록(class_id, score, x, y; base_footprint, 앞 +, 왼쪽 +), 로봇 map 자세, 띠 꺾은선(map), `front`, `half_width`, 문턱(`vision_stale_s` 0.5 s, `vision_score_min` 0.5).

차례대로 본다.
1. 끔 → `KEEP_WAIT`(off).
2. 받은 적 없음, 나이 < 0, 나이 > `vision_stale_s` → `KEEP_WAIT`(stale). 나이가 꼭 0.5 s면 아직 새것이다.
3. 목록에 `camera_lost` · `scan_lost`가 있음 → `KEEP_WAIT`(그 이름).
4. 각 판단 결과를 로봇(base_footprint) 자세로 map에 옮기고 `alongBand`로 띠 안인지 본다. 기다림 고정 띠(`hold_band_on_wait`)가 있으면 고정 띠와 지금 경로의 띠 가운데 하나라도 안이면 띠 안이다(장애물이 어느 띠에서든 올 수 있으므로). 띠 밖은 버린다.
5. 띠 안에 `person`이 하나라도 있으면(점수와 상관없이) → `KEEP_WAIT`(person_in_band). 사람 우선.
6. 띠 안에 `unknown`이나 다른 이름이 있으면 → `KEEP_WAIT`(unknown_in_band). 점수가 문턱 밑인 `object` · `robot`이 있으면 → `KEEP_WAIT`(low_score_in_band).
7. 띠 안에 문턱 넘은 `object`가 있으면 `GATE_BLOCK`(object_in_band), 없고 `robot`이면 `GATE_BLOCK`(robot_in_band).
8. 띠 안에 아무것도 없으면(라이다는 보았는데 비전은 못 봄) → `KEEP_WAIT`(no_kind_in_band).

끊김 규칙과 문턱은 pode_fsm vision_kind와 같은 규칙이다(`feat/vision-detections-rx-2026-12-07` `ad4c3349`의 `pode/pode_fsm/pode_fsm/vision_kind.py`: `from_msg`는 `results[0]`과 `bbox.center.position`만 읽고 결과 없는 detection은 뺀다, `is_unknown`은 나이 > `stale_s` · `camera_lost` · `scan_lost`면 모름, 점수는 `not score >= score_min`이라 NaN도 뺀다). 바탕이 달라 그 파일을 쓰지 않고 C++로 따로 두었다. 다른 점 하나: 이 게이트는 나이가 음수(받은 시각이 지금보다 뒤)여도 끊김으로 본다(단조 시계에서는 생기지 않는다). 받은 시각은 PeopleStop이 콜백에서 찍는 `steady_clock`이라 PC와 로봇 시계가 달라도 된다(회피 R10).

## 4. `vision/detections` 받기

- 켜면 `base_frame`은 `base_footprint`여야 한다(판단 결과 좌표와 같은 틀, 아니면 configure 실패). 끄면 비전 값(`vision_stale_s`, `vision_score_min`)은 읽지도 검사하지도 않는다.
- 스위치를 켰을 때만 `vision_topic`(기본 `vision/detections`, 노드 namespace 안 = `/podeN/vision/detections`)을 `vision_msgs/Detection3DArray`, QoS 기본(reliable, depth 5)으로 구독한다. 끄면 구독을 만들지 않는다.
- 콜백은 판단 결과 목록(`results[0].hypothesis.class_id`, `score`, `bbox.center.position.x/y`)과 받은 `steady_clock` 시각을 `mutex_` 안에 둔다. `results`가 빈 detection은 뺀다.
- C++이라 `vision_msgs`는 스위치와 상관없이 빌드 · 링크 의존이다. 로봇 Pi에 `ros-jazzy-vision-msgs`가 깔려 있어야 빌드된다(PC 설치 목록에는 있음, 비전 4.5). 로봇에 깔렸는지는 확인하지 않았다.
- 판단 결과 위치는 영상 시각의 base_footprint이고 게이트는 지금 자세로 map에 옮긴다. 기다림을 시작할 때 로봇은 0.04 m/s 밑으로 서는 중이라 0.5 s 묵은 결과라도 2 cm 안이다.

## 5. "BLOCKED를 바로 보고"가 지금 구조에서 뜻하는 것

- PeopleStop은 BLOCKED를 직접 보고하지 못한다. 할 수 있는 것은 기다림을 건너뛰고 FollowPath를 바로 실패로 끝내는 것이다. 로봇은 계속 서 있다(기다림은 그대로, 바퀴를 움직이지 않는다).
- nav_bench(행동 트리, `pode_fsm` 없음): 상한 표지 덕에 행동 트리가 복구 없이 NavigateToPose를 실패로 끝낸다. 지금(상한 10 s) 선 뒤 약 9.9 s인 끝이 선 직후로 당겨진다. 단 행동 트리 사본은 launch가 `people_stop_wait_cap_s`가 0이 아닐 때만 만든다. 그래서 Gazebo 판은 모든 켬 칸에 상한 10 s를 같이 준다(기준 초안). 상한 없이 게이트만 켜면 행동 트리가 복구를 6번 한다(12-06 G10 실패와 같은 길).
- `pode_fsm`과 함께(실물 · 관제 판): `pode_fsm`은 FollowPath를 직접 보낸다. 지금은 선 뒤 1 s에 교착 처리를 시작하고 `local_wait_s` 2 s 뒤, 곧 선 뒤 약 3 s에 BLOCKED다(설계 `docs/design_people_stop_2026-12-05.md` 5절 표). 게이트가 FollowPath를 선 직후 실패시키면 `nav_result` aborted 갈래(`pode/pode_fsm/pode_fsm/core.py:261`)가 같은 교착 처리(`_start_attempt`)를 1 s 일찍 시작한다. 그래서 BLOCKED는 선 뒤 약 2 s로, 관제의 다른 길(`blocked_mark_s` 10 s 뒤)은 약 13 s에서 약 12 s로 당겨진다 [추측: 코드 읽기, 재지 않음]. 줄어드는 몫은 약 1 s뿐이다.
- 더 크게 줄이려면 관제가 종류를 봐야 한다. `RobotState.obstacle_kind`는 지금 `pode_fsm`이 늘 `OBSTACLE_UNKNOWN`으로 낸다(`pode/pode_fsm/pode_fsm/node.py:690`). vision 받기 갈래가 여기에 object를 채우고, 관제가 object면 `blocked_mark_s`를 기다리지 않게 하는 일은 이 갈래 밖이다(6절 순서 4).

## 6. 위험

- 물체를 사람으로 잘못 봄(object → person/unknown): 지금과 같다(기다림, 상한).
- 사람을 물체로 잘못 봄(person → object, 점수 ≥ 0.5): 기다리지 않고 FollowPath를 실패시킨다. 그래도 로봇은 서 있다. 게이트는 정지(허용 속도 0)를 바꾸지 않고, 기다림과 `people_wait` 참도 그대로라 `pode_fsm`도 앞을 막힘으로 본다. 접촉 위험은 늘지 않는다. 바뀌는 것은 그 사람 앞에서 1 s 일찍 BLOCKED가 되고 관제가 다른 길을 고를 수 있다는 것뿐이다. 다른 길로 물러날 때(`pode_fsm` 후진)는 사람 앞 멈춤 띠 밖(뒤)이라 지금과 같다.
- 사람과 물체가 같이 띠 안: 사람 우선이라 기다린다. 사람이 비전 시야(70°, 1.0 m) 밖이고 물체만 보이면 막는다. 라이다 정지 판정은 그대로다.
- 판단 결과 위치는 덩어리의 가장 가까운 점이다. 띠 가장자리에 걸친 물체는 가장 가까운 점이 반폭 밖일 수 있다 → no_kind_in_band → 기다림(안전 쪽).
- 비전이 조용히 죽음: 0.5 s 넘게 안 오면 stale → 지금 동작.
- `robot` → 막음: 다른 Pode는 관제 자리로 이미 빠진다(`peers`). 빠지지 않은 로봇(통신 끊김 · 운영 밖) 앞에서 막고, 양보는 `pode_fsm`이 한다.

## 7. 다음 차례

1. (끝남) 판단 함수 · 단위 시험 · 플러그인 연결 · 연결 시험, 판 기준(`criteria.md`)과 Gazebo 판 스크립트. 비전 대역 갈래를 합치고, nav_bench 대역을 `bench_node --markers`로 비전 대역에 보이게 했다.
2. 주 세션이 `criteria.md`의 숫자를 확정 · 커밋한다.
3. Gazebo nav_bench 판(끔 · 사람 · 상자 칸).
4. 실물 연결: launch 인자(`nav2.launch.py`, `real_pode.launch.py`)에 스위치를 더하고, 상한 없이 켤 때도 행동 트리 사본을 만들지 정한다. 로봇에 `ros-jazzy-vision-msgs` 설치 확인.
5. 관제 쪽: `obstacle_kind`로 object BLOCKED면 `blocked_mark_s`를 줄이는 안(다른 갈래, 사용자 결정).
