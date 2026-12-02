# 청소 비키기 띠를 운반 로봇의 실제 Nav2 경로로 그리기(H4) (2026-12-02)

브랜치 `feat/cleaner-h4-real-path-2026-12-02`. 바탕은 `feat/cleaner-v7-stuck-2026-12-02`의 67f7a6b7이다.
지시한 바탕은 f7c95ae9였는데, 67f7a6b7은 그 위에 보고서 문구만 고친 커밋 하나가 더 있는 같은 코드다(코드 차이 없음).
판정 기준은 측정 전에 `docs/cleaner_h4_real_path_criteria_2026-12-02.md`(커밋 c7dcc9b0)로 고정했다.

## 0. 요약

(측정 뒤에 채운다)

## 1. 조사

### 1.1 로봇 → 관제 보고 경로 (지금)

| 정보 | 메시지 | 보내는 곳 → 받는 곳 | 주기 |
|---|---|---|---|
| 자리 · 상태 · 배터리 · 장애물 · `current_goal`(가는 지점 이름) | `/{pode}/state` (`RobotState`, QoS STATE) | pode_fsm `node.py` → fleet_manager `_on_robot_state` → `adapters` → `FleetManager.on_robot_state` → `Progress.on_robot_state` | 5 Hz |
| 끝낸 조각 번호, base 끝 대기, 남은 거리, horizon 경고 | `MoveTo` 액션 피드백 | pode_fsm → fleet_manager → `FleetManager.on_move_feedback` → `OrderAnswers.on_move_feedback` | 바뀔 때 + 주기 |
| 성공 · 이유 · 끝낸 조각 번호 | `MoveTo` 액션 결과 | 같은 길 → `on_move_result` | goal마다 한 번 |

관제가 로봇에 주는 `MoveTo` goal에는 `order_id`, `order_update_id`, 조각(`seq_id`, `mode`, `path`, `target_pose`, `end_node_id`)이 있다.
nav_goal 조각의 `path`는 비어 있고 `target_pose`만 있다. 로봇이 어느 길로 가는지는 어떤 메시지에도 없었다.

### 1.2 nav_goal 조각의 실제 경로를 로봇에서 얻는 곳

| 후보 | 내용 | 판단 |
|---|---|---|
| keeper(`pode_plan_keep`)가 돌려준 경로 `/{pode}/plan_kept` | `nav_msgs/Path`, NavigateToPose가 도는 동안 BT가 1 Hz로 부를 때마다 낸다. 컨트롤러가 실제로 따라가는 길이다 | **이것을 쓴다.** keeper가 기본 켬이고(main 441aaf93부터), 붙잡은 길이라 덜 바뀐다 |
| planner_server `/plan` | keeper를 끄면 컨트롤러가 따라가는 길 | 파라미터 `move_plan_source_topic`으로 바꿀 수 있게 했다. keeper를 켠 채 `/plan`을 쓰면 버려진 새 경로까지 보고하게 된다 |
| BT 블랙보드의 `path` | 같은 내용 | pode_fsm에서 읽을 길이 없다(BT 노드를 새로 만들어야 한다) |

keeper가 경로를 바꾸는 때: 목표가 5 cm 넘게 달라짐, 로봇이 붙잡은 길에서 0.30 m 넘게 벗어남, 붙잡은 길이 막힘(cost 99 이상),
새 길이 0.30 m 또는 20 % 넘게 짧음. 그 밖에는 새 길이 0.20 m 안에서 같으면 붙잡은 길을 그대로 준다.
실제로 얼마나 자주 바뀌는지는 4절 Gazebo 판의 경로 메시지 수로 적는다.

### 1.3 팀 계약에 닿는가

닿는다. 새 토픽 `/{pode}/move_plan`(`fleet_interfaces/msg/MovePlan`)이 로봇 ↔ 관제 사이에 생긴다.
- 개인 레포: `contract.yaml`을 1.0 → 1.1로 올리고 토픽을 적었다(2절). 개인 레포에서는 진행했다.
- **팀 계약 반영 필요**: 팀 dev(계약 1.3)에는 이 토픽이 없다. 팀 dev에도 청소 관제가 PR #31로 들어가 있어서, H4를 팀에 올리려면 팀 계약에 메시지와 토픽을 더해야 한다. 반영 여부는 사용자가 정한다(8절).
- 계약 시험이 보는 것: 버전 숫자(`test_contract.py`), 계약에 적은 토픽이 가짜 로봇(FakePode)에 있거나 `not_in_fake: true`인지(`test_ros_check_interfaces.py`).

### 1.4 관제에서 nav_goal 다리를 곧은 선으로 가정하는 다른 곳 (목록만, 고치지 않았다)

| 곳 | 가정 |
|---|---|
| `fleet_map/parse.py` `zones_along`, `_edge` | nav edge의 구역 목록과 길이를 두 지점 사이 곧은 선으로 계산한다 |
| `fleet_map/keepout.py` `dock_openings`, `_leaving` | 도크에서 나가는 다리를 곧은 선으로 본다 |
| `fleet_map/checks.py` | 진열대 검사에서 nav edge를 건너뛴다(길을 모르기 때문) |
| `traffic/zone/goals.py` `_split`, `_split_chain`, `fleet_map.py` `split_via`, `graph.py` | 경로 비용 · ETA · 조각 나누기를 곧은 길이로 한다 |
| `traffic/zone/routes.py` `_shortest`, `segment_end`, `left_s`, `nav_end_s`, `move_command` | 남은 시간과 도착 방향을 곧은 선으로 계산한다 |
| `traffic/zone/blocked.py` `_point_keys`, `_edge_on`, `_make_way`, `block_marks.py` `keys_at` | 막힌 자리가 어느 edge 위인지를 곧은 선과의 거리로 정한다 |
| `traffic/zone/yard_retreat.py`, `results.py`(도착 판정), `progress.py` | 물러날 자리와 도착을 지점 좌표로만 본다 |
| 운반 로봇끼리의 판단 | 구역 · 지점 쥐기로 하고 길 모양은 보지 않는다. 넓은 구역(HALL) 안에서 두 로봇의 Nav2 경로가 만나는 것은 로봇의 지역 회피에 맡긴다 |

`fleet_map_*.yaml`에 "통로를 건너는 쌍"을 적는 키는 찾지 못했다(`cross`로 찾아 본 결과 없음).

### 1.5 청소 로봇 자신의 Nav2 goal 다리 (조사만)

청소 로봇의 nav_goal 다리는 둘이다: 줄을 돌아가는 `clean_detour_k`(`_clean_detour`)와 집에서 바닥으로 돌아가는 `clean_start`(`_back_leg`의 BACK_NAV).
둘 다 관제가 `[(지금 자리), (목표)]` 곧은 선으로 만들고, 쥘 지점(`_leg`), 겹침 검사(`_clean_conflict`), 금지 구역 검사(`_strip_refusal`)를 그 선으로 한다.
청소 로봇은 order 모델이 아니라 단일 `MoveCmd`로 간다. 이번 보고는 order 조각(`order_id`, `seq_id`)에 묶여 있어서 그대로는 못 쓴다.
쓰려면 로봇이 단일 nav_goal goal에도 경로를 보고하고(식별자를 goal id로), 관제가 달리는 중인 다리의 쥔 지점과 겹침을 그 경로로 다시 보게 해야 한다.

## 2. 설계

### 2.1 메시지

`fleet_interfaces/msg/MovePlan.msg`, 토픽 `/{pode}/move_plan`.

| 필드 | 뜻 |
|---|---|
| `string robot_id` | 로봇 이름 |
| `string order_id` | 달리는 주문(`MoveTo` goal의 `order_id`) |
| `uint32 seq_id` | 달리는 nav_goal 조각 번호 |
| `geometry_msgs/Point32[] points` | 줄인 경로(map 좌표). 비어 있으면 그 조각이 끝났다는 뜻 |
| `builtin_interfaces/Time stamp` | 보낸 시각 |

- 지시에는 "goal_id를 함께 보낸다"였다. 액션 goal id 대신 `(order_id, seq_id)`를 썼다. 관제는 주문을 갱신할 때마다 새 액션 goal을 보내는데(같은 `order_id`, `order_update_id`만 오름),
  달리는 조각의 경로는 그대로다. goal id로 묶으면 갱신 때마다 멀쩡한 경로를 버리게 된다. `(order_id, seq_id)`는 조각 하나를 가리키고 관제 · 로봇 모두 이미 안다.

### 2.2 로봇 (pode_fsm)

- 순수 모듈 `pode_fsm/plan_report.py`: 줄이기(`reduce_path`, Ramer-Douglas-Peucker)와 보낼지 판단(`PlanReport`).
- 길은 보조 노드(`FrequentInputs`, TF · odom을 받는 작은 노드)가 구독한다. 주 노드의 wait set에 구독을 더하지 않으려는 것이다(TT-56에서 줄인 부담).
- 받은 길은 nav_goal 조각을 달릴 때만 줄인다(잠금 밖). 줄이는 사이 조각이 바뀌었으면 버린다.
- 보내는 때:

| 때 | 보내는 것 |
|---|---|
| 조각의 첫 길 | 줄인 길 |
| 길이 지난번 보낸 길에서 `move_plan_change_m`(0.05 m) 넘게 벗어남 | 줄인 길. 조각 안에서 `move_plan_min_period_s`(1 s)보다 자주 보내지 않는다 |
| 길이 그대로 | `move_plan_refresh_s`(10 s)마다 다시(관제가 오래된 경로를 버리기 때문). 새 길이 오지 않아도(서서 기다릴 때) 주기에서 마지막 길을 다시 보낸다 |
| 조각이 끝나거나 바뀜 | 빈 `points` 한 번 |
| 길 끝이 조각 목표에서 0.10 m 넘게 멂 | 보내지 않는다(앞 조각의 길이 늦게 온 것) |

- 줄이기: 허용 오차 `move_plan_tolerance_m`(0.02 m), 점 수 상한 `move_plan_max_points`(40). 상한을 넘으면 오차를 1.5배씩 키운다.
- 끄기: `move_plan_report: false`면 발행자와 구독을 만들지 않는다.
- 읽는 토픽: `move_plan_source_topic`(기본 `plan_kept`). Gazebo launch는 keeper를 끄면 `plan`을 준다. 실물 launch(`tools/real_pode/real_pode.launch.py`)는 이 인자를 넘기지 않는다: keeper 기본 켬에서는 맞고, `plan_keep:=false`로 실물을 돌리면 경로가 보고되지 않는다(남은 것).
- 메시지 크기(직렬화): 44 + 12 × 점 수 바이트(`robot_id` "pode1", `order_id` "O-0001" 기준). 점 10개 164 B, 40개 524 B. Gazebo에서 잰 실제 수 · 크기는 4절에 적는다.
- Pi 4 부담: 실물에서 재지 않았다. 구조로 본 **추측**: 1 Hz로 오는 `plan_kept` 한 건마다 자세 100~400개를 읽고 RDP를 한 번 돌린다(nav_goal 조각일 때만).

`fleet_manager`: 로봇마다 `move_plan`을 계약 QoS(EVENT: reliable, depth 50)로 구독하고, 로봇 상태와 같은 문(`silent`, `_reachable`)을 지난 것만 코어에 넘긴다.

### 2.3 관제 (fleet_manager → fleet_core)

- `fleet_manager`가 로봇마다 `move_plan`을 구독해 `FleetManager.on_move_plan(robot, order_id, seq_id, points)`로 넘긴다.
- `FleetManager.on_move_plan`: 입력을 `fleet_record.jsonl`에 남기고(`tools/replay.py`가 이름으로 다시 넣는다), 로봇 이름 · 형식 · 유한한 수 · 지도 범위 · 점 수(200개 이하)를 검사한다.
  틀린 입력은 버리고 `INPUT_REJECTED`를 로봇마다 한 번 낸다.
- 교통 코어는 받은 경로를 로봇 상태 `Robot.plan`(`order_id`, `seq`, `points`, 받은 시각)에 둔다. 점이 둘 미만이면 같은 조각의 경로만 지운다.
- 쓸 수 있는 경로인지는 쓸 때마다 본다(`OrderAnswers._nav_plan`). 아래를 모두 만족해야 한다.

| 조건 | 값 |
|---|---|
| 스위치 | `clean_band_from_plan` true |
| 지금 다리 | order 모델이고 지금 달리는 edge가 nav_goal |
| 같은 조각 | 경로의 `(order_id, seq)`가 지금 달리는 조각(`MoveOrder.cuts` 가운데 `route.done`이 든 것)과 같다 |
| 오래되지 않음 | 받은 지 `clean_plan_max_age_s`(60 s) 이하 |
| 로봇이 경로 위 | 로봇 자리와 경로의 거리가 `clean_plan_off_m`(0.15 m) 이하 |
| 끝이 맞음 | 경로 끝과 조각 끝 지점의 거리가 `clean_plan_off_m` 이하 |

하나라도 어긋나면 지금까지처럼 곧은 선을 쓴다.

### 2.4 청소 관제

- `_clean_band`(띠): 첫 구간을 "로봇 자리 → 경로에서 로봇에 가장 가까운 구간의 다음 점부터 끝까지"로 그린다. 그 뒤 다리는 지금처럼 끝점끼리 잇는다.
- `_band_ahead`(비킬 길이 가로지르면 안 되는 곳): "첫 구간 전체"가 실제 경로 전체가 된다. 지금 nav_goal goal 하나로 달리는 길이기 때문이다.
- `_base_line` · `_base_near`(운반 로봇이 쥔 base 선): 같은 조각을 보고받은 경로 전체로 바꾼다(지나온 부분도 둔다. 곧은 선일 때도 지금 edge를 처음부터 봤다).
  띠와 base는 같은 로봇의 같은 길을 그린 두 선이다. 띠만 바꾸면 한 판단 안에서 두 선이 서로 다른 길을 가리킨다.
  `clean_base_check: ahead`(기본값 아님)일 때의 base는 바꾸지 않았다.
- 새 파라미터 세 개는 `fleet_params.yaml`에 있다. `clean_band_from_plan` 기본값은 false로 두었다(기본값 제안은 8절).

### 2.5 헤드리스

헤드리스 세계의 운반 로봇은 nav_goal 조각에서 격자 A*로 짠 길(`NavGoalRun.way`)을 따라간다. 그 길을 새로 짤 때마다 `on_move_plan`으로 알리고,
조각이 끝나면 빈 목록으로 지운다(`Link._plan_report`). `clean_band_from_plan`이 꺼져 있으면 알리지 않는다(끔 = 앞 브랜치와 같은 입력).
`tools/cleaner_defer_sweep.py`에 `--set KEY=VALUE`를 더했고, 판마다 보낸 경로 수 · 가장 많은 점 수 · 관제가 그 경로를 쓴 횟수를 적는다.

## 3. 헤드리스 (v7 seed 1~120, d2 seed 1~20)

`tools/cleaner_defer_sweep.py -c default --seeds 1..120 --set clean_band_from_plan=<false|true>`, d2는 `-c d2_default --seeds 1..20`.
결과 파일은 `results/2026-12-02/cleaner_h4/{off,on}_{v7,d2}.{json,md,log}`, 요약은 `summ_h4.py`.
본 측정은 커밋 032612d6에서 했다. 그 뒤 Codex 지적을 고친 최종 코드(97f5ac55)로 H4 켬 v7 seed 1~16과 d2 seed 1~8을 다시 돌렸고 판마다 모든 값이 본 측정과 같았다.

### 3.1 판정: **불합격** (H4 켬이 네 항목에서 기준을 넘지 못했다)

| 항목 | v7-stuck 브랜치 | H4 끔 | H4 켬 | 기준 (H4 켬) | 판정 |
|---|---|---|---|---|---|
| 끔이 앞 브랜치와 seed마다 같은가 | - | 같다(v7 240판, d2 40판 모두) | - | 같다 | 합격 |
| v7 서로 막힌 판 · 주문 못 끝낸 판 · 위반 | 0 · 0 · 0 | 0 · 0 · 0 | 0 · 0 · 0 | 0 · 0 · 0 | 합격 |
| v7 운반만(no_cleaner) | 195.3 s | 195.3 s | seed마다 끔과 같다 | 같다 | 합격 |
| v7 청소 STUCK | 25 | 25 | 27 | ≤ 27 | 합격 |
| v7 바퀴를 다 끝낸 판 | 82 | 82 | **77** | ≥ 80 | **불합격** |
| v7 운반 지연 가운데 값 | 2.5 s | 2.5 s | **2.9 s** | ≤ 2.8 s | **불합격** |
| v7 운반 지연 평균 | 7.2 s | 7.2 s | 7.1 s | ≤ 7.7 s | 합격 |
| v7 운반 지연 최대 | 35.7 s | 35.7 s | **40.8 s** | ≤ 40.7 s | **불합격** |
| v7 덮은 비율 | 0.960 | 0.960 | 0.957 | ≥ 0.955 | 합격 |
| d2 서로 막힌 seed · 위반 | 0 · 0 | 0 · 0 | 0 · 0 | 0 · 0 | 합격 |
| d2 운반 지연 평균 | −1.8 s | −1.8 s | −2.0 s | ≤ −0.8 s | 합격 |
| d2 덮은 비율 | 0.937 | 0.937 | **0.922** | ≥ 0.932 | **불합격** |

기준에 없지만 같이 적는 것: d2 청소 STUCK 10 → 16(STUCK이 난 seed 10 → 15), v7 지연 20 s 넘는 판 18 → 11, v7 미룸 404 → 447(R2 355 → 383, R4 43 → 60),
d2 `CLEAN_YIELD` 761 → 589.

### 3.2 켬 · 끔이 달라진 이유

기준 문서는 "헤드리스에는 Nav2가 없으니 같거나 거의 같아야 정상"이라고 봤다. 실제로는 v7 120판 가운데 87판, d2 20판 가운데 19판에서 값이 하나 이상 달라졌다.
헤드리스의 운반 로봇도 곧은 선으로 가지 않기 때문이다. 격자 A*가 모퉁이 지점을 거치지 않고 질러가거나 진열대 반대쪽으로 돈다.
보고된 길이 곧은 선(알릴 때 자리 → 조각의 edge 끝점들)에서 벗어난 거리를 다리별로 쟀다(`plan_vs_straight.py`, v7 seed 1~20 · d2 seed 1~10).

| 배치 | 다리(조각) | 보고 수 | 벗어난 거리 가운데 값 · 최대 m | 0.235 m 넘은 수 |
|---|---|---|---|---|
| v7 | E-2 → E-3 → Q2 | 35 | 0.287 · 0.403 | 27 |
| v7 | M_E → O_IN | 27 | 0.005 · 0.343 | 6 |
| v7 | O_OUT → E-3 → Q2 | 56 | 0.050 · 0.336 | 2 |
| v7 | (조각 중간) → Q2 | 16 | 0.012 · 0.337 | 2 |
| v7 | 그 밖 6개 다리 | 109 | 다리마다 0.02 아래(한 건뿐인 다리 하나는 0.157) · 0.157 | 0 |
| d2 | N_W → O_Q | 109 | 0.137 · 0.485 | 13 |
| d2 | N_E → W_Q | 97 | 0.158 · 0.478 | 10 |
| d2 | 그 밖 8개 다리 | 118 | 다리마다 0.01 아래(한 건뿐인 다리 하나는 0.076) · 0.076 | 0 |

- 경로 보고: v7 120판에서 경로 1542건 · 지움 1344건(판마다 13건쯤), 점은 많아야 8개. 관제가 띠 · base를 그리며 그 경로를 쓴 횟수는 194,627번이다.
- 한쪽으로 쏠린 변화는 아니다. v7에서 주문 끝 시각은 켬이 평균 0.06 s 빠르고, 5 s 넘게 늦어진 판 5 · 빨라진 판 10, 같은 판 44다.
  바퀴를 다 끝낸 판은 13판을 잃고 8판을 얻었다. 최대 지연 40.8 s는 한 판(기준을 0.1 s 넘음)이다.
- 왜 나빠진 쪽이 조금 더 많은지는 밝히지 못했다. **추측**: (1) 띠의 "첫 구간 전체"가 곧은 선일 때는 다음 지점까지였는데 실제 경로일 때는 조각 끝까지라서, 비킬 길을 찾기가 더 어렵다.
  (2) base 선이 실제 경로가 되면서 R4 미룸(43 → 60)이 늘었다. 둘 다 따로 떼어 측정하지 않았다.

### 3.3 측정 전에 돌린 시범 판 (기준 커밋 뒤)

기준 문서를 커밋한 뒤 본 측정 전에 구현을 확인하려고 v7 seed 1~6과 1~12를 돌렸다. 첫 구현은 base 선을 "로봇 자리부터 남은 경로"로 잘랐는데, 6판에서 운반 지연 평균이 1.3 → 9.6 s로 늘었다.
곧은 선일 때의 base는 지금 edge를 처음부터 보므로, 지나온 부분도 두도록(보고받은 경로 전체) 고쳤다. 그 뒤 12판에서 지연 평균은 4.6(끔) → 3.9 s(켬)였다.
기준 숫자는 바꾸지 않았다. 다만 본 측정에 쓴 seed의 일부를 먼저 보고 구현을 고른 것이므로 여기에 적는다.

## 4. Gazebo

(측정 뒤에 채운다)

## 5. 단위 시험

모두 통과했다. skip · xfail 수는 바탕 브랜치와 같다(새로 더한 skip · xfail 없음).

| 꾸러미 | 결과 | 바탕(v7-stuck) | 비고 |
|---|---|---|---|
| fleet_core | 1951 passed, 7 xfailed | 1913 passed, 7 xfailed | 최종 코드(97f5ac55). 새 파일 `test_zone_clean_plan.py` 30개 |
| pode_fsm (ROS 없음) | 508 passed | 재지 않음 | 새 파일 `test_plan_report.py` 28개 |
| pode_fsm (ROS, 파일 하나씩) | 83 passed, 6 skipped | 재지 않음 | 6 skipped는 `test_ros_matches_fake_pode.py`(전부터 skip) |
| fake_robots (ROS 없음) | 1039 passed, 1 skipped, 30 xfailed | 1036 passed | 새 파일 `test_world_move_plan.py` 3개. 97f5ac55가 바꾼 fleet_core 한 곳(`on_move_plan`)이 들어가기 전(f39af6ab)에 돈 값 |
| fake_robots (ROS, 파일 하나씩) | 215 passed | 215 passed | |
| fleet_manager | 352 passed | 349 passed | |
| fleet_gz_sim | 656 passed | 재지 않음 | |
| tools | 434 passed, 2 skipped | 433~434 passed | |

- 처음 돌렸을 때 fleet_core에서 1개가 실패했다: `test_fms_boundary.py`(시뮬 꾸러미가 교통 코어의 밑줄 속성을 읽으면 안 된다). 새 헤드리스 시험이 `traffic._robots`를 읽고 있었고, 읽지 않게 고쳤다.
- ROS 시험은 도메인 62, LOCALHOST에서 돌렸다. MPPI 세션의 Gazebo(도메인 63 · 64)가 같은 PC에서 돌고 있었다.
- 돌리지 않은 것: central, pode_dock 등 이번에 바꾸지 않은 꾸러미의 시험, 실물 로봇 시험.

## 6. Codex 검토 (gpt-6.1-terra, 읽기 전용)

코드는 세 번 받았다(처음 67f7a6b7..a599a12e, 재검토 a599a12e..f39af6ab, 재검토 f39af6ab..97f5ac55). 세 번째 답은 "결함 없음"이었다.

| # | 지적 ([확정]) | 확인 | 처리 |
|---|---|---|---|
| 1 | 그대로인 길의 다시 알림이 새 `Path`가 올 때만 된다. 로봇이 서서 새 길이 안 오면 관제가 60 s 뒤 경로를 버린다 | 맞다. 가운데 통로 만남처럼 운반 로봇이 서서 기다리는 때가 바로 그 경우다 | 고침(f39af6ab): 주기(`_tick`)에서 `on_tick`이 마지막 길을 다시 보낸다 |
| 2 | 길을 줄이는 사이(잠금 밖) 조각이 바뀌면 앞 조각의 길에 새 조각 번호가 붙는다 | 맞다(두 조각의 목표가 0.10 m 안일 때만) | 고침(f39af6ab): 줄이기 전 조각과 같을 때만 보낸다. 이 경합만 따로 보는 시험은 못 만들었다 |
| 3 | 줄이기가 무한 직선까지의 거리를 써서, 같은 선 위로 나갔다 돌아오는 구간이 사라진다 | 맞다 | 고침(f39af6ab): 선분까지의 거리 |
| 4 | 새 길이 지난 길의 일부만 따라가면(우회가 없어짐) 바뀐 것으로 보지 않는다 | 맞다. 다만 10 s 다시 알림 때 남은 길이 간다 | 고치지 않음: 그때까지 관제는 없어진 우회 구간도 띠에 넣는다(더 넓게 비킨다) |
| 5 | `clean_base_check: ahead`에서는 실제 경로를 보지 않는다 | 맞다(기본값은 `all`) | 고침(f39af6ab) |
| 6 | 헤드리스에서 점이 40개를 넘으면 끝점이 잘려 관제가 경로를 버린다 | 맞다. 측정에서는 많아야 8점이라 생기지 않았다 | 고침(f39af6ab) |
| 7 | 헤드리스에서 통신이 끊긴 동안 끝난 조각의 지움 보고가 사라진다 | 맞다 | 고치지 않음: 남은 경로는 `(order_id, seq)`가 달라 쓰이지 않는다 |
| 8 | 점 하나짜리 입력이 빈 목록처럼 경로를 지운다 | 맞다 | 고침(f39af6ab): 입력에서 거부, 코어는 빈 목록만 지움 |
| 9 | 새 ROS 시험 파일에 `# noqa: E402`가 있다 | 맞다. `importorskip` 뒤에 import하는 기존 ROS 시험 파일들과 같은 꼴이다 | 그대로 둠 |
| 10 (재검토 1) | 다시 알림이 최소 간격 시계를 새로 세서, 바로 뒤에 온 바뀐 길이 1 s 밀린다 | 맞다 | 고침(97f5ac55): 시계 둘로 나눔 |
| 11 (재검토 1) | `ahead` 모드에서 같은 선을 왕복하는 경로면 지나온 쪽을 앞으로 볼 수 있다 | 코드로는 맞다. 플래너 경로에서 그런 꼴이 나오는지는 확인하지 않았다 | 고치지 않음(세 번째 재검토 뒤에 남은 것, 기본값이 아닌 모드) |
| 12 (재검토 1) | 경로에 되풀이 점이 있으면 `ahead`의 가까운 구간 찾기가 어긋난다 | 맞다 | 고침(97f5ac55): 둘 때 되풀이 점을 버린다 |

느슨하게 만든 기준: 없다(기존 시험의 삭제 · skip · xfail 없음). 기존 시험의 기대값을 바꾼 곳은 둘이고 둘 다 기능이 바뀐 것이다: 계약 버전 시험 1.0 → 1.1(`test_contract.py`), 보조 노드의 구독 목록에 `plan_kept` 추가(`test_ros_fsm.py`, 주 노드에는 없다는 검사를 더함).
