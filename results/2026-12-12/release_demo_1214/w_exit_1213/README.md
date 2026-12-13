# W 근처 출구 갇힘: 원인 표와 고칠 방법 (사용자 12-13 15:55 지시, Gazebo 없음)

사용자 결정(12-13 15:55): 월요일은 ② `release/demo-1214b`. W 근처 출구 갇힘은 대응 규칙으로 버티지 않고 고쳐서 간다. 고칠 방법은 사용자가 고르고, 고른 것은 기본 꺼짐으로 시험부터 쓴다.
기록만 읽었다. 판 기록은 이 키트의 `gz_b1/g4/run1`(회귀 R5 1판, 코드 `823741704`)과 `b2140/results/`(`d71384f17`)에 있다. 코드 읽기는 서브에이전트가 했고, 아래에 쓴 주장은 창 2가 코드 줄을 다시 열어 확인했다. `[추측]`은 기록이나 코드로 보이지 않은 것이다.

## 1. 원인 표

### 1.1 갇힌 두 판 (시뮬 기본 `dock_front` 켬)

| 항목 | 회귀 R5 1판 (`gz_b1/g4/run1`) | `r5def` 1판 (`b2140/results/r5def/g4/run1`) |
|---|---|---|
| 로봇 · 도킹 | pode1, `dock WORK ok (-6.5, -7.2) cm` | pode2, `dock WORK ok (-6.3, -7.5) cm` |
| 도킹 끝 참 자세 (x, y, yaw) | (1.8221, 0.4226, −0.161) | (1.8242, 0.4197, −0.153) |
| 그때 AMCL (x, y) | (1.8269, 0.4141) | (1.8323, 0.4124) |
| keepout 마스크 | WORK_DOCK 구역(1.78 ~ 1.98, 0.395 ~ 0.63)을 0.06 덧댄 곳이 keepout이고, W → M_E 출구 둘레만 x 1.72 ~ 1.947 · y 0.435 ~ 0.593이 열려 있다(`fleet_map/keepout.py` `dock_openings`, 1 cm 칸으로는 y 0.43부터 빈칸). 참 y는 열린 곳 남쪽 끝(0.43)에서 0.7 cm 안쪽, AMCL y는 1.6 cm 안쪽이다 | 참 y 1.0 cm 안쪽, AMCL y 1.8 cm 안쪽 |
| global costmap | 그때 기록 없음. 같은 빌드 다른 판(`gz_b1/h4/1_on` bag)에서 x 1.76 ~ 1.90 · y 0.33 ~ 0.42 줄이 치명(100), 정적 지도 · 팽창은 이 줄을 막지 않음(`a2140/README.md` 1절 3) | 같음(기록 없음) |
| 받은 출구 다리 | `ORDER_SENT pode1-14: base to O_IN, horizon to O_F`. OUTBOUND 대기 O_X 대신 O_IN으로 도는 길, 첫 구간 W → M_E는 지도의 `leave_dock` Nav2 goal(`fleet_map_v7.yaml` nav 절 `{nodes: [W, M_E], leave_dock: true}`) | `ORDER_SENT pode2-14: base to O_IN, horizon to O_F`, 같은 다리 |
| NavFn 문구 · 횟수 | `GridBased plugin failed to plan from (1.83, 0.41) to (1.65, 0.55): "Failed to create plan with tolerance of: 0.050000"` 8번 | 같은 문구 8번 |
| 로봇 상태 | MOVING → RECOVERING(59.2 s) → BLOCKED(61.4 s) | MOVING → RECOVERING(60.1 s) → BLOCKED(62.1 s) |
| 관제가 막힘으로 닫은 출구 | `ZONE_MARKED_BLOCKED Q1->W, Q1->W_F, W_F->M_E, W->W_X, W->M_E at (1.91, 0.41) in WORK_DOCK` | `ZONE_MARKED_BLOCKED Q1->W, Q1->W_F, W->W_X, W->M_E at (1.96, 0.39) in HALL` |
| 그 뒤 | `base to W` 물러나기(2.4 s 만에 끝, 자리 그대로) → `BLOCK_CONFIRMED ... still blocked` 200줄, 판 한도까지 | 같음, 280줄, 25분 상한에 끊김 |
| 같은 판 같은 자리에서 앞서 나간 다리 | pode2 `dock WORK ok (-6.1, -6.7)` 뒤 `base to O_X`(고정 길 W → W_X, 계획기 안 씀)는 나갔다 | pode1 `(-6.4, -6.6)` 뒤 `base to O_X`는 나갔다 |

- NavFn이 길을 못 짠 까닭 [추측, 앞 분석 그대로]: NavFn은 시작 자리를 반올림한 칸 하나만 비운다. AMCL y 0.4141 · 0.4124는 56번 줄(y 0.41 ~ 0.42)이고, 이웃 55 · 57번 줄이 keepout이라 시작 칸에서 퍼지지 못한다. y ≥ 0.415면 57번 줄이 되고 바로 위 58번 줄(빈칸)과 이어진다.
- 막힘 점은 keepout이 아니다 [확인, 코드]: 로봇은 BLOCKED 때 **local** costmap에서 앞 0.30 m · 옆 0.12 m 안의 가장 가까운 치명 칸을 보내고, keepout은 global costmap에만 있다. 관제는 그 점에서 0.135 m(몸 0.085 + 여유 0.05) 안의 고정 길 이음과, 그 점의 구역에 든 Nav2 goal 이음을 모두 닫는다(`traffic/zone/block_marks.py` `keys_at`). 그래서 로봇이 쓰지도 않은 W → W_X(W에서 0.088 m)까지 닫혔다. 계획 실패와 장애물을 가르는 정보는 로봇에도 관제에도 없다(로봇은 Nav2 결과 코드를 버린다, `pode_fsm/nav_goal_ros.py` `_finished`).
- 물러날 곳도 W라(`yard_retreat`: 도크는 그 자리) 움직임이 없고, W의 출구가 모두 닫혀 길이 없다. 다른 로봇이 CheckClear에 같은 고정 칸을 보고 BLOCKED라 답해 막힘이 계속 다시 확인된다 [추측].

### 1.2 실물 설정(`dock_front` 끔) 두 판에서 남는 여유 (`r5df0` 1 · 2판)

| 항목 | 1판 | 2판 |
|---|---|---|
| WORK 도킹(W 대비 cm) | x −0.7 ~ −1.8, y −3.6 ~ −5.2 (8번) | x −0.8 ~ −2.4, y −2.9 ~ −4.7 (8번) |
| 도킹 끝 참 y (W.y 0.495 기준) | 0.443 ~ 0.459 | 0.448 ~ 0.466 |
| 나가는 지시 때 보고 자세 y(AMCL, `robots.csv`) | 0.4448 ~ 0.4526 | 0.4394 ~ 0.4554 |
| 출구 다리 | `base to O_X` 7번, `base to O_IN` 1번(pode2-14, 보고 y 0.4526) | `base to O_X` 7번, `base to O_IN` 1번(pode2-14, 보고 y 0.4496) |
| 계획 실패 · 막힘 표시 | 0 · 0 | 0 · 0 |

- 여유: 열린 곳 남쪽 끝(0.43)까지 참 y로 1.3 ~ 3.6 cm, AMCL y로 0.9 ~ 2.5 cm. 갇히는 문턱(시작 칸 반올림 0.415, [추측])까지 AMCL y로 2.4 ~ 4.0 cm.
- 실물에서 갇히려면 AMCL y가 0.415 아래여야 한다 [추측]: 도킹이 W보다 짧게 끝난 양과 AMCL의 남쪽 오차를 **더해** 8 cm를 넘을 때다(예: 4 cm 짧고 AMCL이 4.1 cm 남쪽으로 틀림). 두 판에서 관측한 여유(AMCL 기준 2.4 ~ 4.0 cm)는 그 두 오차가 이미 섞인 값이다. 실물 도킹 끝 자리와 실물 AMCL 오차는 기록이 없다. 위 두 판은 옛 시뮬 AMCL(`SIM_AMCL`)로 돌았고, 실물 값으로는 아직 재지 않았다.
- O_IN 우회는 두 판 16번 출구 가운데 2번이었다(OUTBOUND 대기 O_X를 다른 로봇이 쥐었을 때 [추측]).
- 막힘 표시가 계획기가 필요 없는 출구까지 닫는 동작은 `dock_front`와 상관없이 남는다 [확인, 코드].

## 2. 고칠 방법

| | 가. 도크 출구 계획 실패를 관제가 따로 다룸 (후보 ② + ③, 추천) | 나. 도크 출구를 고정 길로 (후보 ①) | 다. 막힘 표시만 좁힘 (후보 ③ 단독) |
|---|---|---|---|
| 바꾸는 것 | 관제(`pc/fleet_core`)만. 로봇이 `leave_dock` Nav2 goal 다리에서, 아직 자기 도크(W에서 0.15 m 안)에 선 채 BLOCKED를 내면 "출구 계획 실패"로 본다. 그때 (1) 그 `leave_dock` 이음(W → M_E)을 **그 로봇이 W를 떠날 때까지** 그 로봇에게 닫고(60 s로 다시 열면 같은 실패가 되풀이된다), (2) 점 둘레 이음은 닫지 않고, (3) 물러나기 · CheckClear를 하지 않고 길을 다시 고른다. 그러면 고정 길 W → W_X → 급행 → O_X로 간다. **O_X가 차 있을 때 W에서 기다리는 동작은 지금 없다**(`traffic/zone/turns.py` `_may_stay`가 도크에서 머물기를 막음). 그래서 "O_X가 빌 때까지 W에서 머묾"을 가 안에 새로 만들어야 한다. 스위치 기본 꺼짐 | 지도(`fleet_map_v7.yaml`)에서 `{W, M_E, leave_dock}` Nav2 goal을 고정 길 `[W, M_E]`(FollowPath)로 바꾼다. 도크를 떠나는 다리에 계획기를 쓰지 않는다 | 막힘 표시(`block_marks.keys_at` · `blocked._point_keys`)에서 그 로봇이 달리지 않던 고정 길, 또는 자기 도크에서 나가는 고정 길은 닫지 않는다 |
| 안전 검사 | **느슨해짐:** 이 경우에 한해 장애물 점 둘레의 이음을 **다른 로봇에게도** 닫지 않고, 다른 로봇에게 묻는 CheckClear 다시 확인도 하지 않는다. 그 BLOCKED가 실제로는 사람 · 물건 때문이었다면 다른 로봇이 그 점 둘레 길을 받을 수 있다. 로봇 쪽 주행 검사(controller 충돌 검사, local costmap)와 keepout은 그대로다. W 북쪽 출구에 진짜 장애물이 있으면 고정 길 다리에서 다시 BLOCKED가 나고 그때는 지금처럼 막힘 표시가 된다 [추측] | **검사 경로가 바뀐다:** 이 이음은 global costmap 계획(keepout과 장애물을 피해 길 짜기)을 거치지 않고, 지도에 그린 선을 local costmap 충돌 검사로만 따라간다(keepout은 global에만 있음, `pode_nav_config/README.md`). 선 자체는 지도 시험이 진열대 · 구역과의 거리를 본다. 고정 길은 M_E 근처에 선 로봇이나 사람을 돌아가지 못해 서고 BLOCKED가 된다(지금 다른 고정 길과 같음). 지도 규칙 "서 있는 로봇에 너무 가까운 Nav2 쌍은 잇지 않는다"도 이 이음에는 안 걸린다 | **느슨해짐(넓게):** 모든 BLOCKED에서 로봇이 쓰지 않던 고정 길을 닫지 않는다. 진짜 장애물을 관제가 덜 막는다. 게다가 W → M_E는 여전히 닫히고 CheckClear 다시 확인이 계속돼, 길 다시 고르기를 따로 넣지 않으면 갇힘이 풀린다는 보장이 없다 |
| 실물에 닿는 것 | PC만(관제). 로봇 재배포 없음 | 지도가 바뀌면 `dock_openings`가 W 출구 구멍을 만들지 않아 keepout 마스크가 바뀐다(W 둘레가 global keepout이 됨). 실물 키트 `arena_v7_keepout.pgm`을 다시 만들어 로봇에 배포해야 한다. 다리 값이 바뀌어 O_X / O_IN 고르기도 달라질 수 있다 | PC만 |
| 시험 방법 | 시험 먼저: `fleet_core` 단위 시험(v7 지도, 로봇이 W에서 `leave_dock` 다리 중 BLOCKED → W → M_E만 닫힘 · W → W_X 열림 · 다음 길이 W_X 쪽 또는 W 대기, 스위치 끔이면 지금과 같음), 헤드리스 `fake_robots` G4 장면(가짜 로봇에 출구 계획 실패를 넣을 수 있는지 확인 필요), `fleet_core` · `fake_robots` 전체. Gazebo는 사용자 명령 때 `r5def` 장면(시뮬에서 갇힘이 2/2 재현)을 켬으로 | `fleet_core` 지도 · keepout · v7 배치 시험(`test_layout_v7.py`, `test_keepout_mask.py`, `test_fleet_map.py`), 헤드리스 G4 · H4, 마스크 다시 만들기와 md5 확인. Gazebo R5 · H4(출구가 바뀌므로 모든 장면에 닿음) | `test_zone_block_marks.py`, `test_zone_yard_retreat.py`, `test_zone_clear_checks.py` 고침과 더함 |
| 오늘 밤 안에 | 빠듯하다. 관제 코드 · 단위 시험 · 헤드리스에 "W에서 머묾"을 새로 만드는 일이 더해진다. Gazebo 확인은 칸 1 차례에 따라 | 코드는 되지만 마스크 재생성 · 로봇 배포 · 넓은 회귀가 따라와 빠듯하다 | 코드는 되지만 그것만으로는 안 풀린다 |

- 라. keepout을 W 남쪽으로 넓게 비우기(사용자 예시): 지금 열린 곳 남쪽 끝 0.435를 WORK_DOCK 남쪽 끝 0.395까지 내리면 시작 칸 문제는 사라진다. 그러나 모든 로봇의 NavFn이 Q1 → W_F 오르막(x 1.82 ~ 1.84, y 0.33 ~ 0.47) 옆을 WORK_DOCK을 쥐지 않고 지나는 길을 짤 수 있게 된다 [추측]. 실물 마스크도 다시 배포해야 한다. 다른 로봇 안전을 느슨하게 하므로 권하지 않는다.
- 로봇 쪽 대안(표에 넣지 않음): pode_fsm이 Nav2 결과 코드(계획 실패)를 버리지 않고, `leave_dock` 다리 시작에서 계획이 실패하면 W까지 짧은 고정 길로 다가간 뒤 다시 계획한다. 로봇 코드 · 계약 · 배포가 바뀌어 오늘 밤에는 무겁다.
- 추천은 가: PC만 바뀌고 로봇 재배포가 없으며, 스위치를 끄면 지금과 같다. 느슨해지는 것은 "자기 도크에서 계획기 다리를 막 시작한 로봇"의 BLOCKED 한 경우의 막힘 표시와 CheckClear다(다른 로봇 길 보호 포함). 대신 W에서 머무는 동작을 새로 만들어야 해 일이 더 크다.
- Codex 검토(한 번, 12-13 16시대): 확정 지적 넷을 고쳤다. 가의 60 s 재개방과 W 대기가 없는 점, 가의 느슨해지는 범위(다른 로봇 길 보호 · CheckClear), 나의 검사 경로 변화, 실물 여유 계산(두 오차를 더함).
