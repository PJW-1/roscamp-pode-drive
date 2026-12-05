# 운반 로봇 사람 앞 정지: 설계 (Jira TT-73, 2026-12-05)

운반 로봇이 경로 앞에 사람이 있으면 멈춰 기다리는 규칙을 라이다만으로 만든다. 비전은 쓰지 않는다. 비전 팀의 "사람 가까움" 신호는 받을 자리만 둔다.
바탕은 main `b5b850d8`이고, 브랜치는 `feat/people-stop-2026-12-05`다. 줄 번호는 따로 적지 않으면 main 기준이다.
판정 기준은 `docs/people_stop_criteria_2026-12-05.md`에 따로 둔다.

## 0. 요약과 계획 초안에서 바꾼 것

- 넣을 자리: Nav2 controller를 감싸는 플러그인 `pode_people_stop::PeopleStop`(새 패키지 `pode/pode_people_stop`)이다. 품은 controller(RPP)의 명령을 받아 줄이거나 0으로 바꾼다. 앞으로 가는 controller 셋(`FollowPath`, `FollowPathThrough`, `FollowPathGoal`)을 감싼다. `mppi_timed:=true`면 Nav2 goal 다리가 쓰는 `FollowPathMPPI`도 감싼다(6절). 후진 `FollowPathReverse`와 물러나기(BackUp)는 감싸지 않는다.
- 감지: 남은 경로를 따라 몸 앞면에서 `slow_m`까지, 경로 중심선에서 `half_width` 안인 띠에서 지도(`map_fine`)에 없는 라이다 점 덩어리를 찾는다. 청소 로봇 `static_watch`(TT-75)의 계산을 옮겨 왔다.
- 행동: 덩어리가 `slow_m` 안이면 감속, `stop_m` 안이면 정지하고 기다린다. 기다리는 동안 띠 전체가 `resume_s`(1 s) 비면 다시 출발한다.
- BLOCKED: 새 타이머를 두지 않는다. `pode_fsm`이 기다림 신호를 "경로 앞 물체"로 보게 하면, 지금의 막힘 보고(1 s 섬)와 관제의 막힘 표시(10 s, 다른 길)가 그대로 돈다. 멈춘 뒤 관제가 다른 길을 정하기까지 약 11~13 s다(5절).
- 신호: `/<로봇>/people_wait`(`std_msgs/Bool`)를 켜져 있는 동안 5 Hz로 늘 낸다(기다리면 참, 아니면 거짓, RELIABLE · VOLATILE). `/<로봇>/person_near`(`std_msgs/Bool`)는 파라미터를 켜면 정지 조건에 더한다(기본 끔).
- 모두 기본 끔이다. 끄면 플러그인이 설치되어도 controller 설정과 노드 구성이 main과 같다(9절).

계획 초안에서 바꾼 것과 까닭:

| 항목 | 초안 | 이 설계 | 까닭 |
|---|---|---|---|
| 감속 거리 | 0.8 m | 몸 앞면에서 0.30 m | [확정] 경기장은 1.98 × 0.98 m이고 가운데 통로 폭은 0.35 m다(`tools/nav_bench/scenarios.yaml`의 `corridor_band` 0.404~0.754). 사람 대역 지름은 0.08 m다(11-26 RL 판의 `person`, 반지름 0.04). 사람 지름 0.3~0.4 m를 0.08 m로 줄인 비율(약 0.2~0.27)을 0.8 m에 곱하면 0.16~0.21 m다. 반응 지연(scan 이어짐 0.2 s + controller 0.05 s, 0.12 m/s에서 약 3 cm)과 AMCL 오차(2~3.5 cm)는 비율로 줄지 않아 여유를 더해 0.30 m로 둔다. 0.8 m면 통로 길이(약 1.15 m)의 2/3를 늘 보게 된다 |
| 정지 거리 | 0.4~0.5 m | 몸 앞면에서 0.15 m | 같은 비율로 0.08~0.13 m에 여유를 더했다. 감속 거리의 절반이라는 초안의 비율은 지켰다. 0.15 m에 서면 사람 몸 쪽 면이 로봇 중심에서 0.19 m라 `pode_fsm`의 막힘 검사 범위(경로 앞 0.5 m, `pode/pode_fsm/pode_fsm/params.py:24` `block_lookahead_m`) 안이다 |
| 띠 반폭 | 정하지 않음 | 0.076 m | 몸 반폭 0.056 m(`nav2_params.yaml:323` 발자국)에 2 cm를 더했다. 통로 안 정적 장애물(`scenarios.yaml`의 `box`, 남쪽 틈 0.19 m) 옆을 지나는 경로에서 상자 면은 중심선에서 약 0.095 m다. 반폭을 0.10 m로 두면 그 상자 앞에서 영영 선다. 시연 조건의 "통로 안 회피가 최우선"을 깨지 않으려고 좁혔다 |
| 10~15 s 막힘 | 새로 BLOCKED 보고 | 지금 사슬을 쓴다 | 5절. 새 타이머를 더하면 관제가 다른 길을 정하는 시각이 20 s 넘게 늦어진다 |
| 다른 로봇 | 언급 없음 | 띠에서 뺀다 | 다른 로봇도 지도에 없어서 그대로면 사람처럼 선다. 마당에서 길이 엇갈리는 두 로봇이 서로를 보고 함께 서면 로봇단 교착 처리보다 먼저 막힌다. `/fleet/robots` 자리에서 0.15 m 안의 점은 뺀다(3.3절) |

## 1. 지금 코드가 하는 일

### 1.1 명령 사슬

- [확정] controller_server가 `cmd_vel`을 바로 낸다. velocity smoother와 collision_monitor는 없다(`pode/pode_nav_config/launch/nav2.launch.py:196-210`의 노드 목록, `nav2_params.yaml`에 둘 다 없음). 주기는 20 Hz다(`nav2_params.yaml:78`).
- [확정] 운반 로봇 controller는 넷이다: `FollowPath`, `FollowPathThrough`, `FollowPathReverse`, `FollowPathGoal`(`nav2_params.yaml:92`). `FollowPathGoal`(마당 Nav2 goal)의 값은 회피 패키지 파일에 있다(`pode/pode_avoidance/params/avoidance.yaml`의 `follow_path_goal`).
- [확정] RPP 충돌 검사는 앞보기 0.6 s다(`nav2_params.yaml:129`). 0.12 m/s에서 7 cm만 본다. 시뮬은 고정 경로 셋의 충돌 검사를 기본으로 끈다(`sim/fleet_gz_sim/fleet_gz_sim/launch_parts.py:118`, `:223-224`). 그래서 시뮬 통로에서는 사람 대역을 밀고 간다.
- [확정] `pode_timing_shim`은 이름이 비슷하지만 MPPI 시간 재기 감싸개다(`pode/pode_timing_shim/src/timing_shim.cpp`). 명령을 바꾸지 않는다. `pode_delay_comp`는 main에 없다.
- [확정] `pode_fsm`이 `speed_limit`(nav2 `SpeedLimit`)을 잠금 경계 감속에 이미 쓴다(`pode/pode_fsm/pode_fsm/core.py:377-391`). 그래서 이 토픽으로 세우면 두 쪽이 서로 덮는다. 또 RPP는 속도 제한 0을 "제한 없음"으로 읽는다.

### 1.2 로봇의 막힘 보고 (`pode_fsm`)

- [확정] 이동 중 1 s(`block_report_s`) 서 있고 경로 앞 0.5 m(`block_lookahead_m`)의 local costmap에 99 이상 칸이 있으면 막힘으로 본다(`pode/pode_fsm/pode_fsm/obstacle_watch.py:36-49`). 로봇단 교착 처리가 켜져 있으면(기본) 먼저 FollowPath를 취소하고 `local_wait_s`(2 s) 기다린다. 앞을 막은 것이 다른 로봇이 아니면 `BLOCKED`로 둔다(`yield_moves.py:28-90`).
- [확정] 물체가 `block_clear_s`(1 s) 안 보이면 남은 경로를 다시 보낸다(`obstacle_watch.py:51-65`, `yield_moves.py:51-58`).
- [확정] 물체 판정은 `node.py`의 `_obstacle`이 costmap으로 한다(main `node.py:468-477`).

### 1.3 관제의 BLOCKED 처리 (`pc/fleet_core`)

- [확정] 이미 있다. `BLOCKED`가 `blocked_mark_s`(10 s, `pc/fleet_core/fleet_core/data/fleet_params.yaml:13`) 이어지면 그 연결을 막힘으로 표시하고 goal을 거둔 뒤 물러나 다른 길로 보낸다(`pc/fleet_core/fleet_core/traffic/zone/blocked.py:54-63`, `_mark_blocked` `:184-215`, 사건 `ZONE_MARKED_BLOCKED` · `REROUTE`).
- [확정] 앞이 다른 로봇이면 표시 대신 양보를 시도한다(`blocked.py:57-60`). 서 있기만 하고 `BLOCKED`가 아니면 `stall_s`(12 s, `fleet_params.yaml:10`)에 멈춤으로 본다.
- 그래서 관제 쪽은 고치지 않는다. 로봇이 `BLOCKED`를 제때 보고하게만 한다(5절).

## 2. 넣을 자리와 까닭

| 후보 | 장점 | 단점 | 판단 |
|---|---|---|---|
| A. controller 감싸기(이 설계) | 경로(`setPlan`)와 명령을 둘 다 이미 쥔다. controller 주기 안에서 바로 줄이므로 반응이 빠르다. 청소 로봇 FollowWall과 같은 방식이라 검증된 틀이 있다. 끄면 플러그인 이름 하나도 바뀌지 않는다 | C++ 플러그인 하나가 는다. controller마다 감싸야 한다 | 쓴다 |
| B. `cmd_vel` 중계 노드 | controller와 무관하다 | 경로를 따로 받아야 한다(controller마다 내는 토픽이 다르다). 명령 사슬에 홉이 하나 늘고, 끌 때 remap을 되돌려야 한다. Pi 4에 프로세스와 scan 구독이 하나 는다 | 쓰지 않는다 |
| C. `pode_fsm` 안 | 막힘 보고와 가깝다 | 바퀴 명령을 직접 못 줄인다. 세우려면 FollowPath를 취소해야 해서 반응이 늦다. scan 10 Hz 파이썬 콜백이 이미 무거운 노드(Pi 4 주행 55~57 %, `docs/report_2026-11-27_pode_fsm_drive_cpu.md:4`)에 더해진다 | 쓰지 않는다 |

- `pode_fsm`에는 신호 하나를 받는 자리만 더한다(5절).

## 3. 감지: 경로 띠 안의 지도에 없는 점

### 3.1 정의

- 띠: 로봇(map 틀 `base_footprint`)을 경로에 내린 점부터 경로를 따라 `front + slow_m`(0.04 + 0.30 m)까지 이은 꺾은선이다. 경로 끝을 지나면 마지막 구간 방향으로 `front + end_margin`(0.07 m)까지만 늘인다. 띠는 그 꺾은선에서 `half_width`(0.076 m) 안이다. 꺾은선의 시작 뒤(몸 뒤)와 끝 너머 점은 뺀다. 몸 기준 직선이 아니라 경로를 따르므로, 꺾이는 곳 너머의 진열대나 사람은 들지 않는다(gtest `FindInBand.FollowsABendInThePath`).
- 경로가 점 하나뿐이거나 길이가 0이면(목표 바로 앞에서 받은 경로 등) 갈 방향을 모른다. 이때는 로봇이 보는 방향(map 틀 `base_footprint`의 yaw)으로 `front + slow_m` 곧은 띠를 쓴다. 띠가 사라져 아무것도 안 보는 일을 막으려는 것이다(gtest `AOnePointPathStillHasABandAlongTheHeading`).
- 경로를 map 틀로 옮기지 못하면(경로 틀의 TF 없음) 띠를 그릴 수 없으니 볼 수 없는 것과 같이 정지한다(7절).
- 지도에 없는 점: scan 점을 map 틀에 놓아, 그 점에서 `tau`(0.05 m) 안에 지도의 막힌 칸(값 65 이상)이 없으면 지도에 없는 점이다. 표는 지도를 받을 때 한 번 만든다.
- 덩어리: 띠 안의 지도에 없는 점을 경로를 따라 가까운 순으로 본다. 둘레 `cluster`(0.10 m) 안에 `min_points`(3)개 이상 모이는 첫 점이 그 scan의 장애물 점이다. 앞의 외톨이 잡음 점이 뒤의 사람을 가리지 않는다(gtest `ANearStrayPointDoesNotHideTheObstacleBehindIt`).
- 이어짐: 장애물 점이 앞 scan의 장애물 점에서 `same_place`(0.15 m) 안인 scan이 `scans`(2)번 이어지면 "있음"이다. 덩어리 없는 scan이 2번 이어지면 "없음"이다.
- 거리 `d`: 몸 앞면에서 장애물 점까지 띠를 따라 잰 길이다. scan 사이에는 지금 자세로 그 점까지 다시 잰다.

### 3.2 값의 근거

| 이름 | 값 | 근거 |
|---|---|---|
| 지도 | `map_fine`(1 cm) | AMCL · 스캔 거르개 · FollowWall이 쓰는 지도다(`nav2_params.yaml:43`). 청소 로봇 설계(TT-75) 2.2절과 같다 |
| `tau` | 0.05 m | AMCL 오차 2~3.5 cm에 1.5 cm를 더했다(TT-75 2.2절과 같다) |
| `half_width` | 0.076 m | 0절 표 |
| `front` | 0.04 m | 발자국의 가장 앞 x(`nav2_params.yaml:323`) |
| `cluster`, `min_points` | 0.10 m, 3 | 사람 대역(지름 0.08 m)은 0.30 m에서 약 0.27 rad로, 시뮬 라이다(640점/바퀴, `tools/real_pode/scan_info.py:8`)에서 약 27점이다. 사람이 띠에 몸 일부만 걸쳐도 잡히게 TT-75의 5보다 낮췄다. 외톨이 잡음 한두 점은 거른다 |
| `same_place` | 0.15 m | 사람 대역은 0.10~0.15 m/s로 움직여 scan 사이(0.1 s) 1.5 cm 움직인다. 덩어리 첫 점이 몸 위에서 옮겨 다니는 몫을 더했다. TT-75의 0.10 m는 정지 물체용이다 |
| `scans` | 2 | 한 번 튄 점을 거른다. 반응 지연이 0.1 s 는다 |

### 3.3 다른 로봇 빼기

- `/fleet/robots`(`RobotStatusArray`, 계약 LATCHED)에서 나를 뺀 Pode 자리(`kind`가 비었거나 `POD`)를 받는다. 그 자리에서 `peer_radius`(0.15 m) 안의 점은 띠에서 뺀다. 0.15 m는 몸 중심에서 가장 먼 뒤 모서리 0.0845 m(발자국 `(-0.076, ±0.037)`)에 보고 지연 여유 약 6 cm(0.12 m/s × 0.5 s)를 더한 값이다.
- `fault`가 `COMM_LOST`나 `OUT_OF_SERVICE`인 로봇은 빼지 않는다. 그 자리는 통신이 끊기기 전의 낡은 자리일 수 있어, 빼면 그 둘레 0.15 m의 사람을 놓친다(gtest `PeopleStopPeers.LeavesOutOnlyLivePodsOtherThanMe`). `RECOVERING` · `ERROR`는 자리가 살아 있으니 뺀다.
- 목록이 `peers_timeout_s`(3 s) 넘게 오래되면 빼지 않는다(멈춤 쪽). 관제 없이 도는 nav_bench 판에서는 목록이 없어 빼지 않는다.
- 대가 [추측]: 로봇 바로 옆 0.15 m 안에 선 사람은 못 본다. 다른 로봇과 마주치는 일은 지금처럼 local costmap · 로봇단 교착 처리 · 관제가 맡는다.

### 3.4 보지 않는 것

- 띠 밖에서 몸 옆으로 다가오는 사람, 제자리 회전 때 뒤 모서리가 쓸고 가는 곳.
- 벽 · 진열대에서 `tau`(0.05 m) 안에 붙어 선 사람. 시연의 사람 대역은 통로 가운데를 지나므로 걸리지 않는다.
- 라이다 높이(약 0.125 m)보다 낮은 물체.

## 4. 행동

### 4.1 거리 문턱

- `d ≥ slow_m`(0.30 m) 또는 "없음": 품은 controller 명령 그대로.
- `stop_m < d < slow_m`: 허용 속도 = `min_speed + (d − stop_m)/(slow_m − stop_m) × (max_speed − min_speed)`. 0.04~0.12 m/s 직선이다. `max_speed`는 그 controller의 `desired_linear_vel`이다(시뮬은 속도 상한을 덮은 값). |v|가 허용 속도보다 크면 v와 w를 같은 비율로 줄인다(곡률 그대로). 직선으로 둔 까닭: 감속 구간이 0.15 m로 짧아, 0.12 m/s에서 1.6 s 안에 최저 속도에 닿는다. 최저 0.04 m/s를 두어 기어 가다 서지 못하는 일을 막는다(정지 거리에서 0으로 끊는다).
- `d ≤ stop_m`(0.15 m): (0, 0)이고 기다림을 시작한다.

### 4.2 시각

- 기다림은 "있음"이고 `d ≤ stop_m`이거나, `person_near`가 켜져 있고 참이면 시작한다.
- 기다리는 동안은 명령이 (0, 0)이다. 사람이 물러나 `stop_m` 밖으로 가도 띠 안에 있으면 계속 기다린다(사람 쪽으로 다시 다가가지 않는다).
- 띠 전체가 "없음"이고 `person_near`도 아닌 때가 `resume_s`(1 s) 이어지면 기다림을 풀고 그대로 간다. 그 사이 다시 들어오면 시계를 처음부터 센다. scan · 자세가 없는 동안은 비었다고 치지 않는다.
- FollowPath goal은 취소하지 않는다. 그래서 짧은 기다림(약 1 s 안)은 관제나 `pode_fsm`이 다시 보내지 않아도 이어 간다. 1 s 넘게 서면 `pode_fsm`의 로봇단 교착 처리가 FollowPath를 거두므로, 다시 출발은 `pode_fsm`이 `block_clear_s`(1 s) 뒤 남은 경로를 다시 보낼 때다. 그래서 사람이 띠를 비운 뒤 다시 움직이기까지는 1~2 s다(5절 표).
- 기다리던 중에 goal이 끝나면(`cancel` · `reset`, 위의 양보 취소나 관제 취소) controller 계산이 멈춘다. 이때 기다림을 지우지 않고 "지켜보기"로 넘긴다: 신호 타이머(5 Hz)가 마지막 경로와 지금 자세로 띠를 다시 그리고 새 scan으로 기다림을 다시 매긴다.
  - 띠가 `resume_s`(1 s) 비면 거짓이 된다. 그래야 `pode_fsm`이 사람이 실제로 떠난 뒤 1 s(`block_clear_s`)에 남은 경로를 다시 보낸다.
  - 로봇이 그 자리에서 0.05 m 넘게 움직이면(관제의 물러나기 등) 지켜보기를 그치고 거짓이 된다. 다른 길로 가는 동안 옛 경로의 사람이 막힘으로 보이지 않게 하려는 것이다.
  - scan이나 자세가 없어 다시 매길 수 없으면 값을 새로 매기지 않고, 신호는 0.5 s 뒤 거짓이 된다(4.3절). 볼 수 없는 동안은 빈 띠 시계를 끄므로, 다시 보이면 `resume_s`를 처음부터 센다(끊긴 시간이 들어가지 않는다). 계산 쪽도 같다(`WaitGate`가 sensing 거짓이면 시계를 끈다).
  - 취소 때 자세가 없어도 지켜보기로 넘긴다. 움직임을 재는 기준 자리는 다음에 자세를 얻을 때 정한다.
  - 기다리지 않던 중의 `cancel` · `reset`과 `deactivate`는 기다림을 바로 지운다.
  - 주 세션 지시(12-05 Codex 1회차 5번)는 "cancel · reset에서 기다림을 지운다"였다. 그대로 지우면 양보 취소 직후 `people_wait`가 거짓이 되어 `pode_fsm`이 1 s 뒤 경로를 다시 보내고, 다시 서고, 다시 거두는 고리가 생긴다(`pode/pode_fsm/pode_fsm/yield_moves.py` `_watch_yield`). 그래서 지우는 대신 위처럼 scan으로 다시 매기게 했다. 낡은 참이 계속 나가는 문제(지적의 핵심)는 0.5 s 신선도로 막는다.

### 4.3 신호 둘

| 토픽 | 형 | 방향 | 뜻 |
|---|---|---|---|
| `/<로봇>/people_wait` | `std_msgs/Bool` | 냄 | 기다림 중 참, 아니면 거짓. 아래 약속대로 낸다. 이름과 형식은 주 세션이 정했다(`aisle` 트랙이 "통로 먼저" 막힘 타이머를 멈추는 데 쓴다) |
| `/<로봇>/person_near` | `std_msgs/Bool` | 받음 | 비전 팀의 "사람 가까움" 자리(임시 이름). `people.person_near`(기본 끔)를 켜야 구독한다. 참이고 `person_near_timeout_s`(0.5 s) 안에 받은 것이면 기다림 조건에 더한다 |

- `people_wait` 발행 약속(12-05 주 세션이 `aisle` 트랙 `feat/aisle-first-robot-2026-12-05`와 맞춘 것):
  - controller_server에 감싼 controller가 하나라도 켜져 있는(activate ~ deactivate) 동안 5 Hz(`publish_hz`)로 참이든 거짓이든 늘 낸다. 켜진 controller(PeopleStop)마다 기다림을 따로 두고, 그 OR를 낸다. 그래서 기다리지 않던 다른 controller의 `reset` · `cancel`이 지켜보던 controller의 기다림을 지우지 않는다(gtest `AnotherControllersResetDoesNotClearMyWait`). 각 값은 계산 중에는 계산이, 계산이 멈춘 뒤에는 지켜보기(4.2절)가 매긴다.
  - 각 controller의 값은 마지막으로 매긴 지 0.5 s(`WaitSignal::kStaleS`) 넘으면 거짓으로 친다. 낡은 참이 계속 나가 `pode_fsm`의 1 s 신선도를 채우지 않게 하려는 것이다.
  - QoS는 RELIABLE · VOLATILE, depth 10이다.
  - 받는 쪽은 마지막 메시지가 2 s 넘게 오래되면 거짓으로 본다(`aisle` 쪽). `pode_fsm`은 1 s(`people_wait_timeout_s`)로 본다(5절).
  - 기능을 끄면 PeopleStop이 없으므로 내지 않는다.
  - 한 controller_server 안의 PeopleStop 셋은 발행자와 타이머 하나를 같이 쓴다(`WaitSignal`, `pode/pode_people_stop/include/pode_people_stop/people_stop.hpp`). 그래서 토픽에 발행자가 하나다.
  - 시험 `PeopleStopTest.PublishesTheWaitSignalAtFiveHertzWhileActiveReliableAndVolatile`이 비었을 때 2 s에 9~11개(거짓), 기다릴 때 참, QoS, deactivate 뒤 멈춤을 본다.
- `people_wait`는 다른 로봇 앞에서는 참이 되지 않는다(3.3절). 라이다가 끊겨 선 것도 참이 아니다(7절).

## 5. BLOCKED와 관제

- `pode_fsm`에 파라미터 `people_wait_topic`(기본 빈 값 = 받지 않음)과 `people_wait_timeout_s`(1.0 s)를 더했다. 켜면 `people_wait`가 참이고 1 s 안에 받은 것인 동안 `_obstacle`이 참을 준다(`pode/pode_fsm/pode_fsm/node.py:486`, 순수 부분 `pode_fsm/people_wait.py`). 띠(반폭 0.076 m)가 costmap 검사(경로 중심선의 점마다 99 이상 칸, 사실상 반폭 약 0.06 m + 칸 크기)보다 조금 넓어서, 띠 가장자리의 사람 앞에 서도 막힘 보고가 빠지지 않게 하려는 것이다.
- 그러면 지금 사슬대로 간다. 사람이 오래 서 있을 때의 시각(예상, [추측], Gazebo 판에서 잰다):

| 시각(정지부터) | 일 |
|---|---|
| 0 s | PeopleStop이 세우고 `people_wait` 참 |
| 1 s | `pode_fsm`이 섬 1 s + 앞 물체로 로봇단 교착 처리 시작: FollowPath를 거두고 `RECOVERING`(wait) |
| 3 s | 다른 로봇이 아니므로 `BLOCKED` 보고 |
| 13 s | 관제가 `BLOCKED` 10 s(`blocked_mark_s`)로 그 연결을 막힘 표시, goal을 거두고 다른 길(`REROUTE`) |

- 초안의 "10~15 s 넘게 막히면 BLOCKED 보고"는 "멈춘 뒤 약 13 s에 관제가 다른 길을 정한다"로 이뤄진다. 지나가는 사람 앞에서도 `BLOCKED`가 몇 초 보고된다. 관제는 그때 `BLOCKED_WAIT`(INFO)만 남긴다(`blocked.py:49`). costmap에 잡힌 물체 앞에서 지금도 같다.
- `people_stop`은 `pode_fsm`의 `people_wait_topic`과 함께 켠다(시뮬 `gz.launch.py`와 실물 `real_pode.launch.py`는 함께 켠다). 따로 켜면 사람 앞에서 선 채 Nav2 진행 검사(0.05 m / 10 s)에 걸려 10 s 뒤 FollowPath가 실패하고 Nav2 복구로 간다. 함께 켜면 `pode_fsm`이 1 s에 FollowPath를 거두므로 진행 검사에 닿지 않는다. 목표 허용 범위 안에서 선 것은 도착이 맞으므로 goal checker는 감싸지 않는다.
- (12-06) 기다림 상한 `wait_cap_s`는 `people_wait`를 거짓으로 바꾸지 않는다. `pode_fsm`은 `people_wait`를 진행 타이머를 멈추는 신호가 아니라 "앞에 물체가 있다"는 근거(`_obstacle`)로 쓴다. 그래서 상한 뒤 `people_wait`를 끄면 `pode_fsm`은 길이 비었다고 보고 `block_clear_s`(1 s) 뒤 남은 경로를 다시 보낸다. 로봇은 PeopleStop 때문에 계속 서 있고 `BLOCKED`도 풀린다. 그래서 상한은 `people_wait` 참을 그대로 두고 FollowPath만 실패로 끝낸다. 예외로 끝나면 Nav2 Jazzy controller_server는 플러그인의 `reset` · `cancel`을 부르지 않으므로, PeopleStop이 던지기 전에 스스로 지켜보기(4.2절)로 넘어가 신호 타이머가 기다림과 gate를 이어 간다(12-06 Codex 1회차 1번). 품은 controller가 기다리는 중에 예외를 던질 때도 같다(3번).
- (12-06 Codex 1회차 2번) `pode_fsm`과 함께일 때 상한이 짧으면 문제가 있다. `nav_result`의 aborted 처리(`core.py:261`)는 아직 `BLOCKED`가 아니고 복구 횟수가 남았으면 `people_wait`를 보기 전에 복구(`_start_attempt`)를 시작한다. `pode_fsm`은 선 뒤 `block_report_s` 1.0 s + `local_wait_s` 2.0 s = 3.0 s에 `BLOCKED`로 간다(`params.py:20`, `:60`, `yield_moves.py` `_watch_yield`). 그 뒤의 실패는 `not self._blocked`가 거짓이라 복구를 다시 시작하지 않고 막힘으로 기다린다. 그래서 launch(`nav2.launch.py`, `pode_nav_params.people_wait_cap`)는 0이 아닌 상한을 5.0 s(`PEOPLE_WAIT_CAP_MIN_S` = 3.0 s + 여유 2.0 s) 밑이면 거절한다. 여유는 PeopleStop의 기다림 시계(정지 거리 안에 든 때부터)와 `pode_fsm`의 섬 시계(속도 0.02 m/s 밑부터)가 다르게 시작하고 tick 간격이 있기 때문이다. 이 순서는 보장이 아니다 [추측]: 기다림 시작 뒤 2 s 넘게 로봇이 선 것으로 판정되지 않으면(선속도 0.02 m/s · 각속도 0.1 rad/s 밑이 1 s 이어져야 함) 상한 실패가 BLOCKED보다 먼저 와 복구가 시작될 수 있다. 시험으로 재지 않았다. `pode_fsm`을 바꾸는 안(복구 전에 `people_wait`를 봄)은 고르지 않았다. 섬 시계의 복구(`obstacle_watch.py`의 stood 갈래)가 상한과 상관없이 1 s에 같은 `_start_attempt`를 부르므로 aborted 갈래만 막아도 복구는 0.5~1 s 늦어질 뿐이고, 둘 다 막으면 12-05에 정한 BLOCKED 시각(3 s)이 바뀐다. 플러그인 자체는 상한 최솟값을 두지 않는다(nav_bench처럼 `pode_fsm` 없이 쓸 때와 시험을 위해).
- 따라서 "상한 뒤에도 로봇은 서 있다"는 PeopleStop 쪽 말이다. `pode_fsm`의 복구는 상한이 없어도 사람 앞에서 1 s에 시작한다(기존 동작). `local_yield`(기본 참)면 그 복구는 기다리기만 하고 물러나기는 앞을 막은 로봇이 있고 내가 양보할 때만 한다(`_backs_up`). 사람 앞에서는 물러나지 않는다. `local_yield`가 거짓이면(바퀴 없는 대역 `no_motion`만) 복구가 후진할 수 있다. 이것은 상한이 만든 길이 아니다. `pode_fsm` 없이 Nav2 goal만 보내는 nav_bench에서는 상한이 FollowPath를 실패로 끝내 BT가 복구(지도 지우기 · Wait, 로봇을 움직이지 않음) 뒤 NavigateToPose를 실패로 끝낼 수 있다 [추측: Gazebo에서 보지 않았다].
- 마당 Nav2 goal(`nav_goal`)에서는 `pode_fsm`의 진전 없음 판정(`blocked_after_s` 10 s)과 로봇단 교착 처리가 같은 `_obstacle`을 본다. Nav2 진행 검사(0.05 m / 10 s, `nav2_params.yaml:93-96`)가 FollowPath를 중단해도, 앞 물체가 있으면 `pode_fsm`은 실패로 끝내지 않고 기다린다(`core.py:263-268`).

## 6. 파라미터

모두 `<controller>.people.` 아래다(예: `FollowPath.people.stop_m`). 품은 controller는 같은 이름으로 원래 값을 그대로 읽는다.

| 이름 | 기본 | 뜻 |
|---|---|---|
| `inner_controller` | (필수) | 품을 controller 플러그인. launch가 원래 `plugin`을 옮겨 넣는다 |
| `scan_topic`, `map_topic` | `scan`, `map_fine` | 입력 |
| `map_frame`, `base_frame` | `map`, `base_footprint` | 틀 |
| `wait_topic` | `people_wait` | 기다림 신호 |
| `person_near`, `person_near_topic`, `person_near_timeout_s` | `false`, `person_near`, 0.5 | 비전 자리 |
| `peers_topic`, `peers_timeout_s`, `peer_radius` | `/fleet/robots`, 3.0, 0.15 | 다른 로봇 빼기. 빈 값이면 빼지 않는다 |
| `tau`, `occupied_threshold` | 0.05, 65 | 지도 차이 |
| `half_width`, `front`, `end_margin` | 0.076, 0.04, 0.03 | 띠 |
| `cluster`, `min_points`, `scans`, `same_place` | 0.10, 3, 2, 0.15 | 덩어리와 이어짐 |
| `slow_m`, `stop_m`, `min_speed`, `max_speed` | 0.30, 0.15, 0.04, 0.12 | 거리 문턱과 허용 속도. `max_speed`는 launch가 그 controller의 `desired_linear_vel`로 넣는다 |
| `resume_s`, `scan_timeout_s` | 1.0, 0.5 | 시각 |
| `publish_hz` | 5.0 | `people_wait` 발행 주기(4.3절 약속). 0 이하면 configure 실패 |
| `hold_band_on_wait` | false | 기다림 고정 띠(12-05 Gazebo `p_long` 5 실패 고침). 켜면 기다림을 시작한 때의 띠로 기다리는 동안 보고, 다시 출발은 고정 띠가 `resume_s` 비고 로봇 둘레 `resume_clear_radius_m` 안에도 지도에 없는 덩어리(`cluster` · `min_points`, 다른 로봇 자리는 뺀다)가 없을 때만이다. 기다림이 끝나면 띠는 다시 남은 경로를 따른다 |
| `resume_clear_radius_m` | 0.27 | 둘레 반경(로봇 중심에서). 멈춘 자리에 그대로 선 사람(반지름 0.04)의 보이는 면이 모두 몸 앞면 0.04 + 정지 0.15 + 지름 0.08 안에 든다. 남쪽 틈으로 비킨 사람(12-05 판: 로봇 (0.903, 0.570), 사람 (1.139, 0.31))의 가까운 면은 0.31 m라 막지 않는다. 몸이 제자리에서 돌 때의 원(가장 먼 모서리 0.085 m)보다 크다 |
| `resume_clear_ahead` | false | (12-06) 둘레 검사의 앞쪽 판. `hold_band_on_wait`와 함께 쓴다. 켜면 둘레 반경 안이면서 고정 띠나 지금 띠의 앞쪽(로봇을 경로에 내린 점부터 갈 방향, 띠 끝 너머는 뺌), 중심선에서 `resume_clear_half_width_m` 안인 점만 센다(`findAroundAhead`). 12-05 오후 판 TIMEOUT 다섯(옆에 서거나 오가는 사람)이 모두 둘레 조건이었다. 켜면 `around_pts`도 이 점만 센다 |
| `resume_clear_half_width_m` | 0.12 | (12-06) 앞쪽 판의 가로 폭. 몸 반폭 0.056 + 여유 0.064. 띠 반폭 0.076보다 넓어 띠 바로 옆 사람은 계속 막고, 12-05 `p_pass` 반복 5처럼 틈에 선 사람(가까운 면이 경로에서 약 0.2 m)은 막지 않는다 [추측: 그 판의 점별 가로 거리는 재지 않았다]. 0 이하면 configure 실패 |
| `wait_cap_s` | 0(끔) | (12-06) 기다림 상한(s). 한 기다림(시작부터 풀릴 때까지, 취소 뒤 지켜보기 포함)이 이보다 길면 계산을 `nav2_core::PatienceExceeded`로 끝낸다. controller_server가 0 속도를 내고 FollowPath를 실패(`PATIENCE_EXCEEDED`)로 끝낸다. 기다림 · gate · `people_wait` 참은 그대로라 로봇은 서 있고, 사람이 떠나 `resume_s`가 차기 전에는 다시 보낸 goal도 바로 같은 실패로 끝난다. 처음 넘을 때 감지 상태 줄에 `event` `wait_cap`을 남긴다. 던지기 전에 지켜보기로 넘어가 계산이 멈춰도 `people_wait` 참과 gate가 이어진다. 음수면 configure 실패. launch는 0이 아니면 5.0 s 이상만 받는다(5절) |
| `diag_topic` | 빈 값(끔) | 감지 상태 기록. 켜면 controller마다 이 토픽에 `std_msgs/String`으로 JSON 한 줄을 `publish_hz`로(일이 있으면 바로) 낸다. 새 메시지 꼴을 만들면 `fleet_interfaces` 같은 패키지와 nav_bench가 그 꼴에 묶이므로, 이미 쓰는 `std_msgs`에 담았다. 칸은 아래 |

감지 상태 줄의 칸: `t`(초), `ctl`(controller 이름), `state`(`go` · `slow` · `stop` · `wait` · `blind`), `event`(`wait_start` · `wait_end` · `wait_cap` · `watch_moved_drop_band` · `plan` · null), `cap`(허용 속도, 제한 없음은 null), `waited`, `wait_reason`(`obstacle` · `person_near`, 기다릴 때만), `end_reason`(마지막으로 풀린 까닭: `band_clear_resume_s`, `band_and_radius_clear_resume_s`, 취소 뒤 지켜보기의 `watch_…`, `watch_moved`), `person_near`, `pts` · `clu` · `hit`(마지막 scan의 띠 안 지도에 없는 점 수, 덩어리 점 수, 덩어리 있음), `obstacle` · `d` · `nearest`(거르개 뒤 판정, 거리, 점), `hold`(고정 띠 씀), `around_pts` · `around_hit` · `around_d`(둘레 반경 판정, 고정 띠를 켰을 때만 잰다), `plan_seq` · `plan_t`(받은 경로가 바뀐 번호와 시각), `band_seq`(띠를 그린 경로 번호, 고정 띠면 그때의 번호), `band`(띠의 첫 · 끝 점).

- `mppi_timed:=true`(실물 MPPI 측정)면 행동 트리의 Nav2 goal 기본 controller가 `FollowPathMPPI`로 바뀐다. 그래서 `people_stop:=true`면 `people_stop_controllers`에 없어도 `FollowPathMPPI`를 감싼다. 감싸는 차례는 PeopleStop → RotationShim → TimingShim → MPPI다. 각 겹은 자기 이름(`people.*`, `primary_controller`, `timed_controller`)만 읽어 겹치지 않는다. 감속 구간 시작 속도는 `vx_max`다(시험 `test_people_stop_with_mppi_timed_also_wraps_the_goal_mppi`).

launch 인자(모두 기본 끔):

| 파일 | 인자 | 하는 일 |
|---|---|---|
| `pode/pode_nav_config/launch/nav2.launch.py` | `people_stop`(false), `people_stop_controllers`(`FollowPath,FollowPathThrough,FollowPathGoal`), `person_near`(false), `people_stop_hold`(false), `people_stop_diag`(false), `people_stop_ahead`(false), `people_stop_wait_cap_s`(0) | 켜면 `pode_nav_params.with_people_stop`이 고른 controller의 `plugin`을 PeopleStop으로 바꾼다. `people_stop_hold`는 `hold_band_on_wait: true`, `people_stop_diag`는 `diag_topic: people_diag`, `people_stop_ahead`는 `resume_clear_ahead: true`, `people_stop_wait_cap_s`가 0보다 크면 `wait_cap_s`를 넣는다(끄면 값을 넣지 않는다. `people_stop`을 꺼도 숫자가 아니거나 음수이거나 0 < 값 < 5.0이면 launch가 멈춘다) |
| `pode/pode_fsm/launch/pode_fsm.launch.py` | `people_wait_topic`(빈 값) | 5절 |
| `sim/fleet_gz_sim/launch/gz.launch.py` | `people_stop`, `person_near` | 운반 로봇(`cleaners` 밖)만 켜고, 그 로봇의 `pode_fsm`에 `people_wait_topic:=people_wait`를 준다 |
| `sim/fleet_gz_sim/launch/one_pode.launch.py` | `people_stop`, `people_stop_hold`, `people_stop_diag`, `people_stop_ahead`, `people_stop_wait_cap_s` | nav_bench 판용. 감지 기록을 판 기록 json(`people_diag` 키)에 담으려면 `BENCH_PEOPLE_DIAG=1`(`bench_node.py --people-diag`) |
| `tools/real_pode/real_pode.launch.py` | `people_stop`, `person_near` | 실물. `pode_fsm`에도 `people_wait_topic`을 준다 |

## 7. 안전

- 정지가 늦지 않게: 감지는 controller 주기(20 Hz) 안에서 명령을 바로 바꾼다. 늦음은 scan 주기 0.1 s × 이어짐 2 + 주기 0.05 s = 약 0.25 s, 0.12 m/s에서 3 cm다. Gazebo 바퀴 감속 2.0 m/s²(TT-75 2.2절)로 멈추는 길이는 4 mm다. 감속 구간에 들어온 사람은 0.15 m에서 서고, 띠 옆에서 갑자기 0.15 m 안으로 들어온 사람 앞에서는 약 0.11 m에서 선다.
- 볼 수 없으면 멈춤: 아래 가운데 하나면 명령을 (0, 0)으로 둔다. WARN을 한 번 남긴다. 이때 기다림이 새로 시작되지는 않는다(사람 때문이 아니다).
  - 마지막으로 map에 놓은 scan의 header 시각이 `scan_timeout_s`(0.5 s)보다 오래되었다. 신선도는 콜백이 받은 시각이 아니라 scan의 header 시각으로 잰다. 늦게 온 옛 scan은 새 것으로 치지 않는다.
  - 시계가 뒤로 가면(시뮬 재설정 등) 처음부터 다시 센다: 지금이 마지막으로 놓은 scan 시각보다 0.1 s 넘게 이르거나, 새 scan 시각이 마지막 본 시각보다 1 s 넘게 이르면 저장한 scan 시각과 거르개를 비운다. 나이가 음수인(지금보다 0.1 s 넘게 뒤 시각인) scan은 신선하지 않다. 0.1 s 여유는 시뮬에서 scan 시각이 controller가 받은 `/clock`보다 조금 앞설 수 있어서 둔 것이다(scan 한 주기).
  - 이미 본 header 시각과 같거나 이른 scan(되풀이 · 순서 바뀜)은 새 scan으로 세지 않는다. 같은 scan이 두 번 와도 "있음" 판정(2번 이어짐)이 채워지지 않는다.
  - 가장 최근에 받은 새 scan을 map에 놓지 못했다(laser TF 없음, 또는 scan 시각의 자세를 모름). 그 앞의 scan이 아직 0.5 s 안이어도, 다시 놓을 때까지 볼 수 없는 것으로 본다. 그 시각의 TF가 없을 때 최신 TF로 대신하지 않는다. 옛 점을 지금 자리에 잘못 놓지 않으려는 것이다. 경로 · 로봇 자세는 최신(시각 0)으로 찾는다.
  - 경로를 map 틀로 옮기지 못했다(3.1절), 또는 map 틀 로봇 자세를 못 얻었다.
- 지도를 아직 못 받았으면 띠 안의 모든 점을 장애물로 본다(멈춤 쪽, 5 s마다 WARN).
- 품은 controller의 예외는 그대로 위로 보낸다(Nav2의 실패 처리를 바꾸지 않는다).
- 이 규칙은 명령을 줄이기만 한다. 품은 controller보다 빠르게 하지 않는다.

## 8. Pi 4 CPU 부담 어림

- 하는 일: 새 scan이 왔을 때만(10 Hz) 띠 길이 안의 점만 놓는다(먼 점은 거리로 먼저 버린다). 점마다 띠 선분(남은 경로 0.34 m, 경로 점 간격 0.05 m라 약 7개) 거리 계산과 지도 표 한 칸 조회다. 덩어리 계산은 띠 안 점 수 n에 대해 n²(사람 앞 n ≈ 30이면 900번 비교)다.
- scan 사이 주기에는 장애물 점 하나의 띠 거리만 다시 잰다.
- 지도 표는 지도를 받을 때 한 번 만든다(1 cm 지도 228 × 128칸, 반지름 5칸 원판).
- 감싼 controller 셋이 각자 scan을 구독하지만, 돌지 않는 controller는 콜백에서 포인터만 바꾼다.
- [추측] controller_server(C++) 안에서 주기당 수천 번의 덧셈 · 비교라 Pi 4에서 1 % 밑이다. `pode_fsm`에는 Bool 구독 하나(5 Hz)만 는다. 실측은 실물 판에서 controller_server와 `pode_fsm`의 CPU를 켬 · 끔으로 적는다.

## 9. 끈 상태가 main과 같다는 근거

- [확정] `people_stop`이 거짓이면 `WithOverlays`가 `with_people_stop`을 부르지 않는다(`nav2.launch.py`). 시험 `test_without_people_stop_the_controllers_are_exactly_as_before`가 인자를 안 줄 때와 `false`일 때(`person_near:=true`, controller 목록을 함께 줘도) controller_server 파라미터가 기본과 같음을 본다.
- [확정] `pode_fsm`: `people_wait_topic`이 비면 구독을 만들지 않고 `_people`이 `None`이다. `_obstacle`은 그때 main과 같은 순서로 같은 값을 낸다(no-motion이거나 점이 없으면 거짓, costmap이 없으면 거짓, 아니면 costmap 판정). 시험 `test_the_people_wait_signal_is_off_by_default_and_reaches_the_node`.
- [확정] 시뮬 · 실물 launch: 끄면 `nav2.launch.py`와 `pode_fsm.launch.py`에 새 인자를 넘기지 않는다(시험 `test_without_people_stop_no_robot_gets_its_arguments`, `test_without_people_stop_the_fsm_gets_no_people_wait_topic`). 실물은 `people_stop`을 기본값 그대로 넘긴다(`false`).
- [확정] nav_bench: `bench_node.py`는 `people_wait`를 받아 기록만 한다. 끈 판에서는 빈 목록이다. `movers.py`의 `hold_s`는 기본 0이고, 0이면 `pose_at`이 예전 식 그대로다.
- 새 패키지 `pode_people_stop`은 켤 때만 불린다. `deploy.sh`의 패키지 목록에는 넣지 않았다(11절).

## 10. 시험

- `pode/pode_people_stop/test/test_people_rule.cpp`(gtest, ROS 없음): 지도 표, 띠 꺾은선(꺾임 · 끝 너머 · 길이 0 구간), 띠 안 점(옆 · 지도 · 몸 뒤 · 띠 끝 너머 · 외톨이 · 다른 로봇 · 지도 없음), 이어짐(걷는 사람 · 튀는 점), 허용 속도, 명령 줄이기(곡률 · 후진), 시각(감속만 · 정지 · 1 s 뒤 출발 · 띠 안에 남음 · 다시 들어옴 · person_near · 라이다 끊김 · 끊김 중 시계 · reset).
- `pode/pode_people_stop/test/test_people_stop.cpp`(gtest, 가짜 품은 controller): 같은 이름 넘기기, 비었을 때 그대로, scan 없으면 정지, 감속 구간, 정지와 기다림, 띠 옆 무시, 품은 controller 없으면 configure 실패, `people_wait` 5 Hz · QoS · 꺼지면 멈춤, laser TF 없음 · 옛 scan · 되풀이 scan · scan 시각 TF 없음 · 경로 TF 없음이면 정지, 점 하나 경로의 곧은 띠, 취소 뒤 지켜보기(사람이 떠나면 · 로봇이 물러나면 거짓, scan 없으면 0.5 s 뒤 거짓), 다른 로봇 빼기(통신 끊김 · 운영 밖은 빼지 않음).
- `pode/pode_nav_config/test/test_nav2_launch.py`: 끈 상태 같음, 켜면 셋을 감쌈(합성 · 비합성), controller 목록과 `person_near`, 틀린 목록 · 스위치 거절.
- `pode/pode_fsm/test/test_people_wait.py`, `test_launch.py`; `tools/test/test_real_pode.py`; `sim/fleet_gz_sim/test/test_launch_wiring.py`; `tools/test/test_nav_bench.py`(서 있다 가는 사람 대역, 장면 파일, 판정 지표 `tools/nav_bench/people_report.py`).
- `pode_fsm`이 실제로 `people_wait`로 `BLOCKED`를 보고하는지의 ROS 시험(가짜 Nav2)은 쓰지 않았다. Gazebo 판(기준 문서 G4)에서 본다.

## 11. 남은 위험과 정할 것

- [추측] 실물 라이다의 점 수 · 잡음은 재지 않았다. 실물에서 `min_points`나 `tau`를 바꿔야 할 수 있다.
- [추측] `p_loop`(쉬지 않고 오가는 사람)에서 로봇이 지나가는 도중 사람이 옆에서 들어오면 띠 밖이라 못 보고 닿을 수 있다. 사람 대역이 로봇을 보지 않는 장면이라 참고로만 잰다(기준 문서).
- 실물에 쓰려면 `tools/real_pode/deploy.sh`의 `packages=(...)`에 `pode/pode_people_stop`을 더해야 한다. 끈 상태에도 Pi 빌드 시간이 늘어 이번에는 넣지 않았다(주 세션 결정).
- `start.sh`에는 켜는 환경 변수를 더하지 않았다. 실물은 `real_pode.launch.py people_stop:=true`로 켠다.
- 거리 문턱(0.30 / 0.15 m)과 띠 반폭(0.076 m)은 초안과 다르다. 초안 값이 필요하면 `<controller>.people.slow_m` · `stop_m`으로 바꿀 수 있다(`nav_overrides` 파일).
