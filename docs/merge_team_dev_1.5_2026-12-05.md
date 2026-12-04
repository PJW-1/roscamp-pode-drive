# 팀 dev(+ contract 1.5)를 개인 main에 합친 병합 후보 (2026-12-05)

브랜치 `merge/team-dev-1.5-2026-12-05`는 개인 main `b5b850d8`에 팀 `feat/sprint5-fill-placed-kinds`(`3d0e0db`, 팀 `dev`
`59e063b` + PR #36 contract 1.5)를 합친 **병합 후보**다. main에는 합치지 않았다(사용자가 정한다). push하지 않았다.
로봇 접속, deploy, Gazebo는 하지 않았다.

## 0. 사용자가 정할 것 (요약)

### 0.1 지운 시험이 지키던 동작 — 팀 판에 있는가

주문 코어(`orders/`)와 보고 보내기를 팀 판으로 바꾸면서 main에만 있던 시험을 지웠다. 지운 주문 코어 시험 5개
파일(120개)은 **팀 코어에 그대로 돌려 보았다**(`trees/main`의 파일을 병합 트리 `pc/fleet_core/test/`에 잠시 복사해
Windows pytest, 끝난 뒤 지움): `50 failed, 70 passed in 2.48s`. 자세한 표는 2.6절이다. 줄 번호는 이 브랜치의 파일이다.

| 동작 (지운 시험) | 팀 코어에서 | 팀 판에 있나 | 지키는 팀 시험 / 결론 |
|---|---|---|---|
| A. **로봇 격리 중 주문 처리**: 격리된 로봇의 주문을 보류(HELD ROBOT_FAULT)하거나 대기로 되돌림, 격리 뒤 팔의 늦은 결과를 기다려 셈, 격리 로봇에 출고 호출을 다시 내지 않음 | 17 실패 | [확정] 없음. `on_robot_isolated` 몸통이 비어 있다(`orchestrator.py:576-582`), 머리말 "격리 … 2차 범위 … 몸통이 비어 있다"(`orchestrator.py:6-7`) | 팀 시험 `test_orders_skeleton.py:12`는 오히려 "격리는 출력 없음"을 지킨다. **병합하면 잃음** |
| B. **늦은 팔 결과**: 시간 초과 · 치움 뒤에 온 담기 · 교환 결과를 묶인 주문에 한 번만 반영, "두 번 담기 · 두 번 출고" 경고(ARM_LATE_RESULT) | 13 실패 | [확정] 없음. `ArmLate`를 받으면 아무것도 하지 않는다(`orchestrator.py:281-286`, "1차는 아무것도 내지 않는다") | 팀 시험 `test_orders_fill_ship.py:510` `test_a_late_arm_result_is_ignored_silently`가 무시를 지킨다. **병합하면 잃음** |
| C. 출고 호출 실패가 한도를 넘으면 로봇 고장 + **그 로봇 주문을 HELD(ROBOT_FAULT)로 보고** | 1 실패 | [확정] 고장 넘김(RobotFaultCmd, ERROR DISPATCH_FAILED)은 있다(`orchestrator.py:637-647`). 주문 HELD 보고는 없다(실패 메시지 `assert [] == [('HELD', 'ROBOT_FAULT')]`) | 고장 넘김은 `test_orders_fill_ship.py:324` `test_too_many_outbound_failures_fault_the_robot`. **HELD 보고는 병합하면 잃음** ([추측] main에서는 격리 처리(A)가 이어 받아 보류했다) |
| D. 담기 진행(FILLING) · 일시 중지(FILLING_PAUSE) 보고의 `missing` | 5 실패 | [확정] 다르게 있다. main은 "아직 안 담은 것 전부", 팀은 "못 담는다고 확정된 것만"(`orchestrator.py:322-330`, `:333-338`) | `test_orders_fill_ship.py:149` `test_progress_reports_placed_so_far_and_only_real_missing`, `:377`. 잃음은 아니고 **뜻이 바뀜**(브리지 · 화면의 missing) |
| E. force_ship 거절 코드, 담은 것이 0개인 팔 보류의 강제 출고 | 2 실패 | [확정] 다르게 있다. 거절 코드 main `NOT_READY` → 팀 `ORDER_STATE`(계약 코드), 0개는 main CANCELED → 팀 RECEIVED로 되돌림(Q-03, `orchestrator.py:441-450`) | `test_contract.py:15`, `test_orders_force_ship_removed.py:56` · `:115`. **바뀜**(팀이 계약 · 브리지 DB에 맞춘 것) |
| F. 서비스 정지 중 시작한 담기 · 교환은 계속, 새 담기 · 새 호출은 안 함 | 3 실패 | [확정] 있다(`orchestrator.py:8-9`, `:160-167`). 실패는 시험이 main 코어 속 `carries`를 읽다 난 AttributeError | `test_orders_fill_ship.py:585`~`:630`, `:857`. 유지. 교환 중인 로봇이 계속 가는지는 [추측](팀 시험에 따로 없음) |
| G. 치움 · 보류 정리: 치운 로봇의 주문을 한 번만 대기로, 두 번 치워도 보류는 한 번, central이 주문을 내리면 보류를 잊음, 팔 보류 주문이 내려가도 로봇은 관리자를 기다림 | 5 실패 | [추측] 있다(`orchestrator.py:181-188`, `:520-559`). 실패 넷은 main 코어 속 `_held` · `_pending`, 하나는 도움 함수(`test_orchestrator.py:287`)에서 남 | `test_orders_force_ship_removed.py:123` · `:142` · `:154`, `test_orders_fill_ship.py:82` · `:101`. 유지 [추측] |
| H. 용량 초과 주문은 경고 한 번 · 묶지 않음, 0개면 CANCELED, 묶을 주문이 없으면 로봇을 놓아 줌 | 4 실패 | [확정] 있다(`orchestrator.py:189-198`, `:251-256`). 실패는 모두 main 코어 속 `_pending` · `_reported`의 AttributeError | `test_orders_dispatch.py:56`, `test_orders_fill_ship.py:58` · `:205`. 유지 |
| I. 나머지 70개(팔 ERROR · 락 풀림 · 재시작 · 재개 · 손에 쥔 채 보류, 출고 재시도 기다림, 일시 중지 뒤 정지 유지, 호출 · 묶기 · 출고 · 교환, 보류 · 강제 출고 등) | 70 통과 | [확정] 있다(지운 시험이 팀 코어에서 그대로 통과) | 팀 시험 이름을 하나씩 맞추지는 않았다. 되살리면 이 70개가 그대로 지킨다(아래 결정 1) |
| J. 보고 대기열(`test_bridge_outbox.py` 14개): 1 → 10 s 늘림 · ±20 % · epoch 전 대기 · 운반 건당 하나 · 최신으로 바꿔 끼움 · 같은 번호로 다시 보냄 · 응답 한도 · 동시 한도 | — | [확정] 대부분 있다(`report_queue.py:130-156`, `:158-162`, `:197-201`, `:223-228`) | `test_report_queue.py`(`:42` · `:53` · `:81` · `:95` · `:113` · `:263` · `:309` · `:327`), `test_report_flush.py:164` · `:175` |
| J1. **실패가 수천 번 이어져도 간격이 10 s에 머묾** | — | [확정] 없다. `min(first_s * 2 ** step, max_s)`(`report_queue.py:228`)가 1024번째 연속 실패에서 `OverflowError: int too large to convert to float`를 낸다(아래 명령으로 재현, 10 s 간격이면 약 2.8시간 끊김) | **병합하면 잃음**(main `test_the_backoff_stays_at_the_cap_after_thousands_of_failures`). 팀원 파일이라 고치지 않았다 |
| J2. Hello 뒤 **ListOpenTrips**로 열린 운반 건 받아 두기, **ReportEvent**(WARN · ERROR 사건을 브리지로, IR-12) | — | [확정] fleet_manager에 없다(`grep -rn "ListOpenTrips\|ReportEvent" pc/fleet_manager --include=*.py`에서 시험 밖 0건) | **병합하면 잃음** |
| J3. 거절된 관리 명령 결과(ReportCommand accepted=false)는 다시 보내지 않음 | — | [확정] 반대로 한다. 팀은 false면 다시 보낸다(`report_queue.py:179-182`) | 팀 시험 `test_report_queue.py:353`, `test_report_flush.py:210`이 다시 보냄을 지킨다. **바뀜** |
| K. 노드 보고 배선(`test_node_reports.py` 5개, `test_node_wiring.py`의 ReportOutbox 시험 8개): Hello 먼저, 보고는 epoch 뒤 순서대로, 실패하면 같은 번호로 다시, 받으면 한 번만, 거절은 ERROR 하나 | — | [확정] ListOpenTrips(J2)와 거절 명령(J3) 말고는 있다(`fleet_manager_node.py:816` `_flush_reports`) | `test_report_flush.py:73` · `:84` · `:102` · `:164` · `:175` · `:199`. 주문 한 건이 담기 · 교환을 거쳐 SHIPPED 보고까지 가는 노드 시험 `test_an_order_goes_through_fill_and_swap_to_its_report`는 팀 판에 없으나, 시험 대역에 브리지를 붙여(2.5) 이 브랜치에 되살렸다(통과) |
| L. `test_zone_mixins.py`의 한 줄: OrderOrchestrator의 MRO가 `Faults` · `Stations` | — | [확정] 구조 시험이라 팀 코어(한 클래스)에는 해당 없음 | 동작 손실 없음 |
| M. main 보고 설정 `bridge_reply_limit_s` · `bridge_retry_first_s` · `bridge_retry_max_s` · `bridge_max_in_flight`(`test_params_validate.py`의 브리지 설정 시험 3개) | — | [확정] 키와 검사는 남아 있으나(`params.py:156-159`, `:234-238`, `fleet_params.yaml:37-40`) 읽는 코드가 없다. 팀 대기열은 `report_retry_s` · `report_retry_max_s` · `report_max_in_flight`와 고정값 `REPORT_REPLY_LIMIT_S`를 쓴다(`fleet_manager_node.py:187-189`) | **이 네 값은 바꿔도 보고 동작이 바뀌지 않는다.** 키는 지우지 않았다(0.2의 10번) |

J1 재현(병합 트리, Windows):
`ReportQueue('b', 1.0, 10.0, 2.0, 4)`에 Hello를 답 없음으로 1100번 → `failure 1024 OverflowError int too large to convert to float`.

### 0.2 정할 것

1. **주문 코어를 팀 판으로 바꿀지.** 받으면 A(격리 중 주문 처리) · B(늦은 팔 결과) · C(출고 실패 한도의 HELD 보고)를
   잃는다. 팀 머리말은 이를 "2차 범위"로 미뤘다. 개인 시뮬(fake_robots 시나리오, Gazebo 판)도 이 코어로 돈다.
   - 지운 시험 가운데 팀 코어에서도 통과하는 70개(I)를 되살려 둘지도 함께 정해야 한다. 되살리면 지키는 동작이
     늘지만 팀원 코어의 속 이름(`_open_calls` 등)을 읽는 시험이 개인 저장소에 남는다.
2. **보고 보내기를 팀 `ReportQueue`로 바꿀지.** 받으면 J1(1024번 연속 실패 뒤 예외) · J2(ListOpenTrips, ReportEvent)를
   잃고 J3이 바뀐다. J1은 팀에 알려 고치게 할지 정해야 한다.
3. **missing의 뜻(D)과 force_ship 코드(E).** 팀 판으로 바뀐다. 개인 쪽 문서 · 화면 · 기록 비교가 main의 뜻을 가정하면 맞춰야 한다.
4. **실물 시나리오 상품 코드.** `real_two_orders` · `real_three_orders`가 A~D에서 실제 상품 코드로 바뀐다. 실물 시험
   스크립트와 기록 비교가 A~D를 가정하면 맞춰야 한다.
5. **contract 번호.** main의 "1.1 = MovePlan"이 팀 번호 "1.6"이 된다. 개인 저장소 문서가 1.1을 가리키는 곳은 바꾸지 않았다.
6. **`pc.launch.py` 기본 시나리오.** main(`basic_orders`)을 지켰다. 팀은 `real_three_orders`를 기본으로 쓴다.
7. **팀에만 있는 파일.** `pode/podeamr/models/best.pt`(팀원 모델 가중치, 바이너리) 등 팀 파일 420개가 개인 저장소에 들어온다.
8. **fake 스테이션이 RECEIVED를 받게 한 것**(2.5). 계약에 있는 값이지만 사용자 파트 시뮬의 받는 값을 넓혔다.
9. **브리지 대역을 central 대역과 함께 띄우는 것**(2.5). 팀 보고 방식에서는 브리지 없이 끝 보고가 central에 가지 않는다.
   이 후보에서는 central 대역을 띄우는 두 launch(`fakes.launch.py`, `gz.launch.py`)를 고쳤다. 진짜 central과 진짜 브리지로
   돌릴 때는 바뀌는 것이 없다. 진짜 브리지를 따로 띄울 때는 `fake_bridge:=false`로 대역을 끈다(기본 켬).
10. **안 쓰이는 `bridge_*` 설정 네 개**(0.1 M). 지울지, 팀 대기열에 이어 줄지 정해야 한다. 지금은 바꿔도 아무 일이 없다.
11. **시험 대역은 진짜 브리지를 흉내 내지 않는다**(2.5, 4절). 새 fleet의 Hello가 진행 중 운반 건을 HELD로 바꾸는 것,
    ReportTrip의 DB 오류 거절 · 늦은 보고(LATE_REPORT)는 이 브랜치의 관제 노드 시험 · 시뮬이 보지 않는다(브리지 자체 시험 `pc/service_bridge/test/test_hello.py:35` · `test_reports.py:88` · `:161`은 브리지 안에서 이 셋을 본다. 관제와 진짜 브리지를 함께 돌리는 시험은 없다).

## 1. 병합 방법

- [확정] 두 저장소에는 공통 조상이 없다. `git merge-base b5b850d8 3d0e0db`가 아무것도 내지 않는다(종료 코드 1).
  팀 저장소는 개인 저장소를 그때그때 파일로 옮겨(PR #28 · #29 · #31, 12-02 `5bbaf5fd` · `865ea903` 등) 이력이 따로다.
- 그래서 `git merge --allow-unrelated-histories --no-commit 3d0e0db`로 합쳤다. 병합 커밋의 두 부모가 main과 `3d0e0db`라
  팀 쪽 이력이 그대로 남는다. 결과: 팀에만 있는 파일 420개는 그대로 더해졌고, main에만 있는 파일은 그대로 남았고,
  양쪽에 있고 내용이 다른 파일 131개가 add/add 충돌이 됐다.
- 공통 조상이 없으면 git은 파일 전체를 충돌로 낸다. 그래서 **파일마다 공통 판**을 찾아 3-way 병합을 다시 했다:
  팀 이력에서 그 파일의 가장 새 판 가운데 개인 main 이력에도 똑같이(같은 blob) 있는 판을 공통 판으로 썼다.
  - 공통 판 = 팀 판: 팀은 main의 옛 판을 갖고 있을 뿐이다 → main 그대로(50개).
  - 공통 판 = main 판: main은 그 뒤 바꾸지 않았고 팀만 바꿨다 → 팀 판(25개, 아래 2.2에서 4개는 되돌림).
  - 둘 다 바꿈 → `git merge-file`로 3-way(27개). 남은 충돌 덩어리는 손으로 풀었다(2.3).
  - 같은 blob이 없는 파일(29개 + 두 주문 코어 orchestrator 등)은 개인 이력의 판 가운데 팀 판에 가장 가까운 것을
    공통 판으로 삼아 3-way 했고, 파일마다 결과를 보고 정했다(2.4).
- `interfaces/fleet_interfaces/` 계약 파일(`contract.yaml`, `CMakeLists.txt`)은 같은 날 다른 트랙이 팀 저장소에 올린
  `feat/sync-pode-drive-on-1.5-2026-12-05`(`864bbc7`, PR #37을 #36 위로 다시 맞춤)의 판을 그대로 썼다. 그 판은
  "팀 1.5 + MovePlan"과 정확히 같다(`git diff 864bbc7 -- interfaces/`가 비어 있음을 확인).

## 2. 충돌 파일과 풀이

### 2.0 파트 경계 판단

- 사용자 파트(main 쪽을 기본): `pc/fleet_core`(주문 코어 `orders/` 빼고), `pc/fleet_manager`의 교통 · 이동 · 팔 배선,
  `pode/*`, `sim/*`, `tools/*`, `scripts/check_interfaces.py`, `bringup/iponic_bringup/launch/pc.launch.py`
  (팀 이력 5커밋 중 PJW-1 4커밋).
- 팀원 파트(팀 것 그대로): `pc/central`, `pc/service_bridge`, `design/`, `.github/`, 팀 운영 문서, `pode/podeamr` ·
  `pode/aruco_parking_integrated.py`(팀원 Jungyu Han), 그리고 아래 두 가지.
  - **주문 코어 `pc/fleet_core/fleet_core/orders/orchestrator.py`.** [확정] 팀 판은 팀원 ManCheol Yang이 11-25부터 따로
    만든 주문 코어다(`git log 3d0e0db -- pc/fleet_core/fleet_core/orders`: ManCheol Yang 19, man 1, PJW-1 8 — PJW-1은
    11-19 이전의 옛 판). main의 주문 코어(`orders/faults.py` · `records.py` · `stations.py`로 나눈 판, PJW-1 18커밋)와는
    줄 단위로 합칠 수 없는 다른 구현이다(가장 가까운 개인 판과도 766줄 다름). 그래서 팀 판을 그대로 쓰고, main에만
    있던 `orders/faults.py` · `records.py` · `stations.py`는 지웠다(이 판을 부르는 곳이 없어졌다).
  - **fleet_manager의 브리지 · central 보고 보내기.** [확정] 팀 판은 ManCheol Yang의 `report_queue.py`(HELLO · TRIP ·
    ORDER · COMMAND 한 대기열, IR-40 1 → 10 s 늘림, NOT_READY 다시 보냄)이고, main 판은 PJW-1의 `reports.py`
    (`BridgeReports`) + `goal_tracker.py`의 `ReportOutbox` · `BridgeOutbox` · `Handshake`다. 같은 일을 하는 두 구현이라
    팀 판을 쓰고 main의 `reports.py`와 `goal_tracker.py`의 세 클래스를 뺐다. 결품 확인(`stock_check.py`, W-40)은
    팀 판에 없는 main 기능이라 남겼다.

### 2.1 main 그대로 (팀 판이 main의 옛 판, 50개)

`pc/fleet_core/fleet_core/manager_record.py`, `orders/validate.py`, `traffic/api.py`, `traffic/zone/base.py` · `calls.py` ·
`cleaning.py` · `order_answers.py` · `robots.py`, `test/test_zone_clean_yield.py` · `test_zone_cleaning.py`,
`pc/fleet_manager/fleet_manager/admin.py`, `pode/pode_fsm/`의 README · launch · `action_client.py` · `core.py` ·
`follow_ros.py` · `nav_goal.py` · `node.py` · `order_fsm.py` · `params.py` · `params_ros.py` · `records.py` ·
`recovery.py` · `retreat.py` · `yield_nav.py` · 시험 8개(`fake_nav.py`, `test_action_runners.py`, `test_launch.py`,
`test_nav_goal.py`, `test_order.py`, `test_ros_qos.py`, `test_yield_nav.py`), `sim/fake_robots/`의 `fake_admin.py` ·
`fake_arm_node.py` · `safety_meter.py` · `world/`(free_space · geom · invariants · link · nav_goal · order_run ·
recording · runs · world) · `setup.py` · `test_fake_admin.py` · `test_ros_arm.py`, `tools/real_pode/make_params.py` ·
`start.sh`, `tools/replay.py`.

### 2.2 팀 판 (main은 공통 판 그대로, 팀만 바꿈)

`interfaces/fleet_interfaces/action/FillBasket.action`(1.3 OPERATOR_ABORT, 1.5 placed), `srv/ReportOrder.srv`(1.3 reason),
`srv/SetRunMode.srv`, `pc/central/package.xml` · `setup.py`, `pc/fleet_core/fleet_core/arm/fill_outcome.py` · `arm/jobs.py`
(OPERATOR_ABORT · 1.5 placed), `test/orders_and_arm.py` · `test_arm_rules.py` · `test_fill_outcome.py` ·
`test_report_trip_cmd.py` · `test_trip_command.py`, `pc/fleet_manager/fleet_manager/mode_sync.py`(팔 모드 막기 D-14) ·
`test_mode_sync.py` · `test_node_arm_rules.py`, `pode/pode_fsm/test/conftest.py` · `sim/fake_robots/test/conftest.py`
(`ROS_DISCOVERY_SERVER`가 있으면 건너뜀 — 조건이 늘었을 뿐 느슨해지지 않음), `sim/fake_robots/fake_robots/motion.py` ·
`scenario_cfg.py` · `scenario_parts.py`(operator_abort 고장), `sim/fake_robots/test/test_ros_central.py`.

다만 아래 4개는 main으로 되돌렸다. [확정] 팀 쪽 변경이 12-02 동기화 때 "팀 레포에 없는 시뮬 · 학습 파일에 기대는 곳
정리"(`73f66c3b`, `3f284b3f`)뿐이고, 그 파일들이 main에는 있다: `pode/pode_nav_config/README.md`,
`pode/pode_nav_config/test/test_nav2_launch.py`, `pode/pode_nav_config/test/test_nav_config.py`, `pc/fleet_core/test/test_tuck.py`.

### 2.3 둘 다 바꾼 파일

충돌 없이 3-way로 합쳐진 것: `pc/fleet_core/fleet_core/common/commands.py`(팀의 end_reason · OPERATOR_ABORT ·
FORCED_PARTIAL · TRIP_RECEIVED), `common/validate.py`, `pode/pode_fsm/test/test_ros_fsm.py`(팀의 set_mode 시험),
`tools/real_pode/deploy.sh`.

손으로 푼 것:

| 파일 | 덩어리 | 풀이와 까닭 |
|---|---|---|
| `interfaces/fleet_interfaces/contract.yaml` · `CMakeLists.txt` | 1 · 2 | `864bbc7` 판: version 1.6, 이력 1.6(MovePlan) · 1.5 · 1.4 · 1.3 · 1.2 · 1.1(팀 번호). main의 "1.1 = MovePlan"은 팀 번호 1.6으로 바뀐다 |
| `pc/fleet_core/test/test_contract.py` | 1 | `864bbc7` 판: 1.6 버전 시험 + 1.6 MovePlan 시험 + 팀의 1.3 ReportOrder reason 시험 |
| `.gitignore` | 1 | 둘 다(main의 onnx · pt 예외 + 팀의 `bags/` · `design/db/secrets/` 등) |
| `pc/fleet_core/fleet_core/manager.py` | 5 | 팀: `force_ship_problem` import 위치, `force_ship(order_id)`, `service_paused`를 getattr로 읽기, 팔 입력 메서드(1.5 `placed` 인자, `set_arm_mode_blocked`). main: `on_move_plan`(H4). 3-way가 팔 메서드를 두 벌 만들어 main 쪽 사본을 지웠다 |
| `pc/fleet_core/fleet_core/manager_views.py` | 1 | 팀(주문 코어가 팀 판이라 `NONE`도 orchestrator에서) |
| `pc/fleet_core/fleet_core/common/params.py` | 6 | 둘 다: main의 청소 · 브리지 · `skip_cancel_before_move` 키와 팀의 `report_retry_max_s`(IR-40). `report_retry_max_s`는 `OPTIONAL`에도 넣었다(옛 기록 · 시험용 params 파일에 없음, 기본 10.0) |
| `pc/fleet_core/fleet_core/data/fleet_params.yaml` | 2 | main(move_plan 띠, clean_max_laps 등). 팀의 `report_retry_s: 1.0` · `report_retry_max_s: 10.0`은 3-way로 들어왔다 |
| `pc/fleet_core/fleet_core/data/fleet_map_v7.yaml` | 1 | main(근거 문서 경로가 있는 주석) |
| `pc/fleet_core/test/test_manager.py` | 5 | 팀(주문 코어 시험이 팀 코어에 맞음, 1.5 placed 기록 시험, D-14 팔 모드 시험) |
| `pc/fleet_core/test/test_zone_tick_order.py` | 1 | 팀(팀 주문 코어의 호출 흐름) |
| `pc/fleet_core/test/test_params_validate.py` | 1 | 둘 다 |
| `pc/fleet_manager/fleet_manager/fleet_manager_node.py` | 23 | 보고 보내기는 팀(`ReportQueue`, Hello · ReportTrip · ReportOrder · ReportCommand, NOT_READY 로그), 팔 모드 막기(`arm_changes`)는 팀, 1.5 `fill_feedback` 어댑터는 팀. main: move_plan 구독, 결품 확인, `_lost_notes`(NAV_CMD_LOST), `_replaced`(skip_cancel_before_move), goal 보내기 실패 때 바꾼 이동 취소. main의 `BridgeReports` 호출(`_bridge.*`)은 뺐다. 3-way가 팔 상태 메서드 7개를 두 벌 만들어 같은 사본 하나를 지웠다 |
| `pc/fleet_manager/fleet_manager/adapters.py` | 2 | 팀(보고 요청 만들기, `trip_status(status, hold, end)`), `CheckStock` import는 main(결품 확인) |
| `pc/fleet_manager/fleet_manager/goal_tracker.py` | 2 | 팀(보고 대기열은 report_queue로 옮겨 감) |
| `pc/fleet_manager/test/test_adapters.py` · `test_goal_tracker.py` | 1 · 1 | 팀 |
| `pc/fleet_manager/test/test_node_wiring.py` | 9 | main: move_plan · NAV_CMD_LOST · 바꾼 이동 취소 · force_ship 거절 · 치움 거절 · 모드 · 기록 재생 · 취소 경고 시험. 팀: import. main의 `ReportOutbox` 시험 8개는 그 클래스와 함께 뺐다. 팀이 지운 주문 한 건 전체 흐름 시험은 되살렸다(2.5) |
| `sim/fake_robots/fake_robots/fake_workcell_node.py` | 12 | main(일시 중지 · 락 · 재시작 · 단계별 feedback이 있는 새 판)을 바탕으로 팀의 계약 변경 둘을 옮겨 넣음: 1.3 `operator_abort` 고장(OPERATOR_ABORT 결과, 집은 채면 uncertain, 팔은 ERROR가 아님), 1.5 feedback `placed`(종류별 누적, `run.lock` 안에서 읽음) |
| `sim/fake_robots/fake_robots/fake_central_node.py` | 1 | 팀(ReportOrder 거절에 reason NOT_FOUND, 1.3) |
| `sim/fake_robots/test/test_ros_workcell.py` | 1 | 둘 다(main의 관리 명령 시험 + 팀의 operator_abort 시험 3개) |
| `tools/real_pode/README.md` | 1 | main |

### 2.4 같은 blob이 없던 파일

| 파일 | 풀이와 까닭 |
|---|---|
| `README.md`(맨 위) | main(개인 저장소 안내). 팀 README는 팀 저장소 안내라 넣지 않았다 |
| `bringup/iponic_bringup/launch/pc.launch.py` | main(`cleaners` 인자, 기본 시나리오 `basic_orders`). 팀 판은 기본 시나리오가 `real_three_orders`이고 `cleaners`가 없다 |
| `pc/fleet_core/fleet_core/orders/orchestrator.py` | 팀(2.0) |
| `pc/fleet_core/test/test_fms_boundary.py` | 팀(반례가 FleetManager. 주문 코어가 팀 판이라) |
| `pc/fleet_core/test/test_arm_jobs.py` · `test_mode_block.py` · `test_input_reject.py` · `test_zone_mixins.py` | 팀(팀 주문 코어 · OPERATOR_ABORT · force_ship에 맞는 시험) |
| `pc/fleet_core/test/test_fleet_map.py` · `test_layout_v7.py` | main + 팀이 더한 시험 하나씩(통과) |
| `pc/fleet_core/test/test_site.py` | main + 팀의 "기본 배치는 v7" 한 줄 |
| `pc/fleet_core/test/test_keepout_mask.py` | main(시뮬 마스크 비교 시험) + 팀이 더한 실물 키트 지도 시험 두 개 |
| `pc/fleet_core/test/test_layout_v7_split.py` · `test_zone_plan_split.py` · `sim/fake_robots/fake_robots/dock_wait.py` · `world/table.py` · `sim/fake_robots/test/test_traffic_bugs.py` · `test_world_local_yield.py` · `test_world_obstacle_view.py` · `test_situation_table.py` | main. 팀 쪽 차이는 팀 레포에 없는 파일(`docs/`, `sim/fleet_gz_sim`, 상황 표)에 기대는 줄과 시험을 뺀 것뿐 |
| `pc/fleet_manager/test/test_mode_wiring.py` · `test_node_admin.py` · `test_node_inbox.py` · `pode/pode_fsm/test/test_admin.py` | 팀(팀 쪽에서 더한 시험: 팔 모드 D-14, force_partial, [복구], 거절된 모드 요청) |
| `pode/pode_avoidance/params/avoidance.yaml` | main(주석 한 줄 차이) |
| `scripts/check_interfaces.py` | main(머리말만 다름) |
| `sim/fake_robots/scenarios/real_two_orders.yaml` · `real_three_orders.yaml` | 팀(실제 상품 코드 mentos 등, 두 팔 같은 재고. 팀원 `a9b47378`, service_bridge seed와 같게) |
| `sim/fake_robots/test/test_dock_wait.py` | 팀(위 시나리오에 맞음. gz_v7 앞 4건과 같다는 시험은 상품 코드가 달라 뺌) |
| `sim/fake_robots/test/test_scenario.py` | 팀(operator_abort 시나리오, 시나리오 목록 시험) + main의 배치 고르기 시험 |

### 2.5 병합 뒤 더 고친 것

- main에만 있던 주문 코어 시험 5개 파일을 주문 코어와 함께 지웠다(2.6, 5절).
- `pc/fleet_manager/fleet_manager/reports.py`, `test/test_bridge_outbox.py`, `test/test_node_reports.py`를 지웠다
  (팀 `ReportQueue`로 바뀜, 2.6 · 5절).
- `sim/fake_robots/fake_robots/world/stations.py`: fake 출고대(운반 건 보고를 받는 쪽)가 `TRIP_RECEIVED`도 받게 했다.
  [확정] 팀 주문 코어는 묶었던 주문을 대기로 되돌릴 때 `ReportTripCmd(..., TRIP_RECEIVED, ...)`를 낸다
  (`orchestrator.py:514-518`, Q-03, 계약 ReportTrip `STATUS_RECEIVED`). fake는 `TRIP_STATUSES`만 받아 배치 c의
  `comm_loss_reinstate` 상황 시험 9개가 실패했다(WSL fake_robots 첫 판 `9 failed`). 고친 뒤 상황 시험만 다시 돌려
  `206 passed, 30 xfailed`. 받는 값을 넓힌 것이라 0.2의 8번에 올렸다.
  Codex 지적으로 더 고쳤다: RECEIVED가 오면 그 주문의 보류(`held`)를 풀고, "같은 사유 보류 두 번" 위반은 마지막 RECEIVED
  뒤의 보류 보고만 센다(`stations.py`의 `_put_back`). 전에는 ARM_FAULT 보류 → 강제 출고로 RECEIVED(`orchestrator.py:441-447`)
  → 다시 ARM_FAULT 보류가 오면 옛 보고 때문에 `held twice for ARM_FAULT` 위반이 됐다. 시험
  `test_world_central.py::test_an_arm_fault_hold_put_back_to_received_may_be_held_again`(고치기 전 실패 확인)과
  `test_without_a_put_back_the_same_hold_twice_is_still_a_violation`(되돌림 없는 반복은 여전히 위반)을 더했다.
  `hold_reports`(받은 보류 보고 전부)는 그대로 남긴다.
- `docs/plan_flip_2026-11-24/fleet_params_plan_split.yaml`의 `report_retry_s`를 새 기본(1.0)에 맞추고
  `report_retry_max_s: 10.0`을 더했다. 이 파일은 "기본 파일과 plan_split만 다르다"를 시험이 지킨다(`test_zone_plan_split.py`).
- `test_params_validate.py`의 `OPTIONAL` 목록 시험에 `report_retry_max_s`를 더했다.
- 병합으로 쓰지 않게 된 import를 지웠다(`ruff check --select F`).
- **브리지 대역을 붙였다(병합에서만 생기는 실패 둘의 원인).** [확정] 팀 `ReportQueue`는 Hello로 epoch를 받고 ReportTrip이
  받아들여진 뒤에야 ReportOrder를 central에 보낸다(`report_queue.py:7-9`, `:139-142`, `:186-191`). main의 보고는
  브리지 없이도 central에 갔다. 그래서 브리지가 없는 두 곳에서 끝 보고가 central에 가지 않았다.
  - `pc/fleet_manager/test/test_node_wiring.py`의 `World`(시험용 central · 팔 · 로봇 대역)에 Hello · ReportTrip 서버를
    더했다(늘 받아들임, epoch 1). 이것이 없을 때 main 시험 3개가 `world.reports`를 기다리다 실패했다
    (`test_a_record_of_the_running_node_plays_back_to_the_same_commands`,
    `test_a_bad_clear_gives_a_reason_and_input_rejected_and_the_ticks_go_on`,
    `test_stop_cancels_the_fill_on_its_server_and_run_sends_what_remains`). 더한 뒤 `39 passed in 64.09s`, 아래 전체 흐름 시험을 되살린 뒤 `40 passed in 67.60s`. 시험의 단언은 바꾸지 않았다.
    팀도 같은 `World`에 브리지가 없어 이런 시험(주문 한 건 전체 흐름)을 지웠다고 [추측]한다.
  - `sim/fake_robots/launch/fakes.launch.py`: central 대역(`fake_central`)을 띄울 때 브리지 대역 `fake_bridge_node`(main에
    이미 있던 노드)도 함께 띄운다. 이것이 없을 때 `test_fms_restart.py`가 `scenario FAIL: shipped 0, partial 0, held 0 of 3
    in 1500 s`로 실패했다(로그: 두 로봇이 OUTBOUND에 도킹하고 교환까지 했으나 ORDER_SHIPPED 없음). fakes.launch로 도는
    모든 시뮬(`pc.launch.py`의 가짜 실행 포함)이 같은 까닭으로 출고를 세지 못했을 것이다 [추측]. 시험
    `sim/fake_robots/test/test_launch_dock_wait.py::test_the_central_stand_in_comes_with_the_bridge_stand_in`을 더했다.
  - `sim/fleet_gz_sim/launch/gz.launch.py`도 central 대역을 직접 띄우므로 같은 줄을 더했고, 띄우는 fake 목록 시험
    (`sim/fleet_gz_sim/test/test_launch_wiring.py::test_the_fleet_runs_the_layout_map_after_every_pode_is_ready`)의 기대에
    `fake_bridge_node`를 더했다. Gazebo는 돌리지 않았다.
  - 두 launch에 `fake_bridge` 인자(기본 `true`)를 더했다. `false`면 central 대역만 띄운다(진짜 브리지와 함께 쓸 때).
    시험: `test_launch_dock_wait.py::test_the_bridge_stand_in_can_be_switched_off_for_a_real_bridge`,
    `test_launch_wiring.py::test_the_bridge_stand_in_runs_with_the_fake_central_unless_switched_off`(오타 값은 ValueError).
  - **대역의 한계.** 시험 `World`의 Hello · ReportTrip(`test_node_wiring.py`)와 `fake_bridge_node`는 늘 받아들이고 HELD를
    만들지 않는다. 진짜 브리지는 (가) 다른 boot_id의 Hello가 오면 epoch를 올리고 진행 중 운반 건을 모두
    HELD(FLEET_RESTART)로 바꾸고(`pc/service_bridge/service_bridge/core/hello.py:52-59`, `_hold_active` `:78`),
    (나) ReportTrip을 DB 오류일 때만 accepted=false로 거절하며(`core/reports.py:30-37`), 모르는 건 · 허용 안 되는 전이는
    accepted=true에 LATE_REPORT로 답한다(`:46-47`, `_late` `:177`). 이 셋은 이 브랜치의 노드 시험 · 시뮬이 보지 않는다.
    특히 `test_fms_restart`는 대역 덕에 통과하지만, 진짜 브리지라면 FMS를 다시 띄울 때 진행 중 주문이 HELD가 된다 [추측].

### 2.6 지운 시험 하나하나

주문 코어 시험 5개 파일은 함수 118개, 매개변수까지 120경우다. 팀 코어에서 실패한 50경우(함수 48개)를 0.1의 묶음으로
나누면 아래와 같다(`test_fill_pause`의 매개변수 3경우는 함수 하나로 셌다).

- A (17): `test_arm_fleet_rules::test_an_isolated_robot_whose_fill_left_an_uncertain_item_is_held_not_requeued`, `test_arm_fleet_rules::test_an_isolation_during_the_restart_wait_holds_what_was_placed`, `test_arm_fleet_rules::test_a_late_result_with_an_uncertain_item_after_the_wait_holds_an_isolated_robot`, `test_arm_fleet_rules::test_an_isolated_robot_whose_arm_restarts_is_decided_at_once`, `test_arm_fleet_rules::test_an_isolated_robot_after_a_holding_lock_release_is_held_not_requeued`, `test_arm_fleet_rules::test_an_isolated_robot_whose_arm_restarts_holding_is_held_not_requeued`, `test_dispatch_retry::test_an_isolated_robot_is_not_sent_again`, `test_order_hold::test_an_isolated_robot_with_a_filled_basket_holds_the_order_once`, `test_order_hold::test_an_isolated_robot_with_nothing_placed_puts_the_order_back`, `test_order_hold::test_isolation_during_a_swap_still_stops_the_arm_and_then_holds_the_order`, `test_order_hold::test_isolation_during_a_fill_waits_for_the_arm_and_holds_what_it_placed`, `test_order_hold::test_isolation_during_a_fill_that_placed_nothing_puts_the_order_back`, `test_order_hold::test_an_arm_held_robot_that_gets_isolated_turns_into_a_robot_fault_hold`, `test_order_hold::test_isolation_after_an_arm_timeout_waits_for_the_late_fill_and_counts_it`, `test_order_hold::test_isolation_after_a_swap_timeout_still_ships_on_a_late_take`, `test_order_hold::test_an_arm_timeout_on_an_isolated_robot_waits_for_the_late_result`, `test_order_hold::test_isolation_during_a_forced_swap_stops_it_even_with_an_old_result_due`
- B (13): `test_orchestrator::test_a_late_fill_result_goes_on_the_order_that_is_still_bound`, `test_orchestrator::test_a_late_swap_that_took_the_basket_reports_the_order_as_on_time`, `test_orchestrator::test_a_late_swap_that_finished_both_steps_leaves_an_empty_basket_and_no_release`, `test_orchestrator::test_after_a_late_swap_result_clearing_the_robot_requeues_nothing_and_reports_nothing`, `test_orchestrator::test_a_late_swap_that_did_not_take_the_basket_changes_nothing`, `test_orchestrator::test_a_late_result_counts_only_once`, `test_orchestrator::test_a_late_swap_result_after_the_clear_warns_of_a_second_shipment_and_changes_nothing`, `test_orchestrator::test_a_late_fill_result_after_the_clear_warns_of_a_second_fill_and_changes_nothing`, `test_orchestrator::test_a_late_put_after_the_order_was_reported_only_says_so`, `test_orchestrator::test_a_fill_the_clear_canceled_that_still_placed_something_warns_of_a_second_fill`, `test_orchestrator::test_a_swap_the_clear_canceled_that_took_the_basket_warns_of_a_second_shipment`, `test_order_hold::test_a_late_fill_after_a_forced_ship_keeps_placed_and_missing_in_step`, `test_order_hold::test_a_late_fill_after_an_arm_hold_goes_on_the_held_order_without_a_new_report`
- C (1): `test_dispatch_retry::test_failures_past_the_limit_are_an_error_like_the_other_retry_limits`
- D (3): `test_arm_fleet_rules::test_fill_feedback_reports_the_trip_filling_as_the_count_goes_up`, `test_arm_fleet_rules::test_progress_after_a_refill_counts_what_was_placed_before`, `test_fill_pause::test_a_failure_with_a_result_reports_the_trip_paused_with_its_reason`
- E (2): `test_order_hold::test_force_ship_of_an_arm_hold_with_nothing_placed_cancels_and_releases`, `test_order_hold::test_force_ship_refusals`
- F (3): `test_arm_fleet_rules::test_service_stop_lets_a_started_fill_go_on_to_the_outbound_station`, `test_arm_fleet_rules::test_service_stop_starts_no_new_fill_and_takes_no_new_call`, `test_arm_fleet_rules::test_service_stop_keeps_a_robot_mid_swap_going`
- G (5): `test_orchestrator::test_removing_a_robot_requeues_its_order_once_and_opens_a_dispatch_for_it`, `test_order_hold::test_a_loaded_robot_cleared_twice_holds_its_order_once_and_keeps_it_held`, `test_order_hold::test_a_hold_is_forgotten_when_central_takes_the_order_off_the_board`, `test_order_hold::test_an_arm_held_robot_with_nothing_placed_that_gets_cleared_puts_the_order_back`, `test_order_hold::test_an_arm_held_order_central_closes_leaves_the_robot_waiting_for_the_operator`
- H (4): `test_orchestrator::test_a_work_result_with_nothing_left_to_bind_releases_the_robot`, `test_order_hold::test_an_order_over_capacity_gets_no_robot_and_one_warning`, `test_order_hold::test_an_order_over_capacity_is_never_bound`, `test_order_hold::test_nothing_placed_reports_canceled_with_the_whole_order_missing`

팀 코어에서 그대로 통과한 70개(0.1의 I):

- `test_arm_fleet_rules.py` (28): `test_an_arm_in_error_takes_back_the_open_calls_and_opens_them_again_after_it_recovers`, `test_no_fill_goal_goes_to_a_workcell_with_an_arm_in_error`, `test_a_lock_released_on_a_holding_arm_keeps_the_fill_going_until_resume`, `test_the_fill_after_a_holding_lock_release_is_held_when_the_result_lists_the_item`, `test_the_fill_after_a_holding_lock_release_is_held_even_without_uncertain_items`, `test_a_repeated_unlocked_state_raises_the_event_once`, `test_a_restart_after_a_holding_lock_release_holds_the_order`, `test_a_lock_released_on_an_empty_arm_keeps_the_fill_waiting`, `test_a_lost_arm_state_blocks_dispatch_and_alerts_without_holding_the_fill`, `test_a_restart_during_a_fill_waits_for_resume_without_a_hold_or_a_timeout`, `test_resume_after_a_restart_sends_only_what_is_left_under_the_same_trip`, `test_a_late_result_of_the_goal_lost_in_the_restart_is_dropped`, `test_a_restarted_trip_ships_once_the_rest_is_placed`, `test_an_arm_holding_an_item_before_the_restart_holds_the_trip`, `test_resume_with_the_goal_still_alive_asks_both_arms_to_go_on`, `test_resume_without_a_fill_or_for_an_unknown_arm_is_refused`, `test_feedback_of_an_unknown_goal_is_ignored`, `test_a_stop_canceled_fill_with_an_uncertain_item_is_held`, `test_a_successful_fill_with_an_uncertain_item_is_held`, `test_a_restart_while_the_other_arm_holds_an_item_holds_the_trip`, `test_clearing_the_robot_during_the_restart_wait_holds_what_was_placed`, `test_an_error_during_the_restart_wait_holds_with_what_was_placed`, `test_a_restart_after_everything_was_placed_still_waits_for_resume_before_shipping`, `test_the_last_feedback_count_counts_even_when_it_goes_down`, `test_service_stop_takes_back_every_open_call_and_run_opens_them_again`, `test_a_holding_lock_release_while_a_stop_cancel_waits_still_holds_the_order`, `test_a_lock_release_seen_only_after_the_gripper_opened_still_counts`, `test_holding_seen_before_the_goal_started_does_not_count_as_a_holding_lock_release`
- `test_dispatch_retry.py` (4): `test_a_failed_outbound_dispatch_is_sent_again_after_the_wait`, `test_a_success_resets_the_count`, `test_a_cleared_robot_is_not_sent_again`, `test_a_robot_without_a_basket_also_waits_between_tries`
- `test_fill_pause.py` (3): `test_a_paused_fill_sends_no_goal_and_keeps_the_robot_at_the_station`, `test_the_paused_order_is_not_offered_to_another_robot`, `test_clearing_a_paused_robot_holds_what_was_placed_for_the_operator`
- `test_orchestrator.py` (21): `test_open_dispatches_follow_the_unbound_order_count`, `test_open_dispatches_ask_for_the_fill_station_and_name_no_robot`, `test_a_work_result_binds_the_oldest_order_and_closes_that_dispatch`, `test_filling_asks_the_workcell_for_what_is_missing`, `test_a_finished_fill_names_the_robot_for_the_outbound_station`, `test_nothing_placed_reports_canceled_and_releases_the_robot`, `test_an_outbound_result_starts_the_swap_and_the_finished_swap_releases`, `test_the_order_is_reported_on_the_take_even_if_the_put_still_has_to_be_done`, `test_running_out_of_arm_attempts_holds_the_order_and_faults_no_robot`, `test_an_arm_that_never_answers_a_cancel_holds_the_order`, `test_stop_cancels_the_arm_and_keeps_every_dispatch_open`, `test_no_robot_feedback_becomes_the_warning_naming_the_waiting_orders`, `test_a_failed_outbound_dispatch_keeps_the_order_for_the_operator`, `test_a_fill_the_server_canceled_by_itself_is_held_without_a_retry`, `test_a_swap_the_server_canceled_by_itself_counts_as_an_attempt_with_the_retry_wait`, `test_a_cancel_this_fms_asked_for_stays_harmless`, `test_the_result_of_a_job_the_clear_canceled_stays_silent_when_the_arm_did_nothing`, `test_a_job_the_clear_canceled_is_reported_once`, `test_the_cancel_warning_waits_as_long_as_the_core_waits_for_an_arm`, `test_the_settle_time_of_a_timeout_is_no_shorter_than_a_plain_cancel_wait`, `test_a_result_nobody_waits_for_stays_silent`
- `test_order_hold.py` (14): `test_an_order_off_the_board_is_forgotten_for_the_capacity_warning`, `test_there_is_no_ship_partial_parameter`, `test_a_short_basket_always_ships_as_partial`, `test_a_cleared_robot_with_a_filled_basket_holds_the_order`, `test_a_clear_during_a_fill_drops_the_arm_and_holds_what_was_placed_so_far`, `test_an_arm_past_its_retries_holds_the_order_and_keeps_the_robot_at_the_station`, `test_an_arm_that_never_answers_holds_the_order_without_a_robot_fault`, `test_an_outbound_arm_past_its_retries_holds_the_order_too`, `test_a_clear_decides_an_isolated_robot_whose_arm_never_answered`, `test_an_order_cut_down_to_fit_under_the_same_id_gets_a_robot`, `test_force_ship_of_an_arm_hold_with_items_sends_them_out_and_reports_partial`, `test_force_ship_of_an_outbound_arm_hold_tries_the_swap_again`, `test_force_ship_of_a_finished_order_is_not_held`, `test_an_outbound_arm_that_fails_the_put_after_the_report_holds_only_the_robot`

fleet_manager에서 지운 시험:

- `test_bridge_outbox.py`(14, main `BridgeOutbox`): `test_the_backoff_doubles_from_one_second_up_to_ten`,
  `test_the_backoff_stays_at_the_cap_after_thousands_of_failures`(0.1 J1, 병합하면 잃음),
  `test_the_backoff_is_jittered_by_twenty_percent`, `test_nothing_goes_out_before_the_epoch_and_everything_waits`,
  `test_a_waiting_trip_report_is_replaced_by_the_newest_with_a_new_n`,
  `test_one_report_per_trip_is_in_flight_and_the_next_waits_for_the_answer`, `test_other_trips_do_not_wait_for_a_trip_in_flight`,
  `test_a_failed_report_is_sent_again_on_the_backoff_schedule_forever`(J1 때문에 1024번째에서 끊김),
  `test_a_resend_keeps_the_same_n_so_the_bridge_can_say_duplicate`, `test_a_newer_report_replaces_a_failed_one`,
  `test_a_request_past_the_reply_limit_counts_as_failed`, `test_a_delivered_report_resets_the_backoff`,
  `test_requests_in_flight_are_capped_and_the_rest_keep_their_order`,
  `test_the_handshake_asks_hello_then_open_trips_and_retries_on_the_backoff`(ListOpenTrips 부분은 J2, 병합하면 잃음).
  나머지는 0.1 J의 팀 시험이 지킨다. `test_other_trips_do_not_wait_for_a_trip_in_flight`와
  `test_a_delivered_report_resets_the_backoff`는 [추측] 동작은 있으나(칸이 운반 건마다 하나 `report_queue.py:197-201`,
  성공하면 단계 0 `:185`) 같은 것을 따로 지키는 팀 시험은 찾지 못했다.
- `test_node_reports.py`(5): `test_hello_comes_first_then_open_trips_with_its_epoch_and_they_are_kept`(Hello는
  `test_report_flush.py:73`, ListOpenTrips는 잃음), `test_reports_wait_for_the_bridge_and_then_go_with_the_epoch_in_order`
  (`test_report_flush.py:73` · `:84`), `test_a_failed_trip_report_is_sent_again_with_the_same_n`(`test_report_flush.py:175`),
  `test_a_command_result_goes_to_the_bridge`(`test_report_flush.py:199`), `test_a_refused_command_result_is_not_sent_again`
  (J3, 팀은 반대로 다시 보냄).
- `test_node_wiring.py`에서 main `ReportOutbox`와 함께 뺀 8개: `test_an_accepted_report_is_sent_once`
  (`test_report_queue.py:221`), `test_a_report_with_no_reply_yet_is_sent_again_and_ends_with_the_reply`
  (`test_report_queue.py:231`), `test_a_refused_report_is_dropped_with_one_error_naming_the_order`
  (`test_report_flush.py:102`), `test_a_request_past_the_reply_limit_is_dropped_without_a_resend`
  (팀도 한도를 넘긴 요청을 클라이언트에서 지우고 바로 다시 보내지 않는다. 다시 보내는 때는 간격 뒤, `report_queue.py:158-162`,
  `:223-228`; `test_report_flush.py:164`), `test_a_resent_report_removes_only_requests_past_the_reply_limit`(`test_report_flush.py:164`),
  `test_a_late_answer_to_a_done_report_is_harmless`(`test_report_queue.py:309`),
  `test_a_failed_reply_keeps_the_report_for_sending_again`(같은 이름의 팀 시험 `test_report_flush.py:175`),
  `test_the_node_keeps_reports_over_the_limit_for_a_later_flush`(`test_report_queue.py:275`). 3-way가 함께 뺀 `test_an_order_goes_through_fill_and_swap_to_its_report`(노드 전체 흐름, 팀 판에 없음)는
  브리지 대역을 붙인 뒤 되살렸다.
- `test_zone_mixins.py`의 MRO 한 줄(0.1 L).

## 3. 시험

세 트리: 병합 = 이 브랜치의 작업 트리(커밋 직전), main = `b5b850d8`, 팀 = `3d0e0db`(main · 팀은 `git archive`로 꺼낸 사본).
Windows는 `python -m pytest -q`(ROS 없는 시험만, ROS 시험은 skip), WSL은 colcon 빌드 뒤 `nice -n 19`,
`MAKEFLAGS=-j2`, `--parallel-workers 1`, `ROS_DOMAIN_ID=86`, fleet_manager는 `flock ~/.fleet_manager_tests.lock`.
G4 Gazebo가 같은 WSL에서 nice 0으로 돌고 있었다(`uptime` 부하 5.7, 16코어).

아래 줄은 pytest 마지막 줄을 그대로 옮겼다.

| 패키지 | 병합 | main `b5b850d8` | 팀 `3d0e0db` |
|---|---|---|---|
| fleet_core, Windows | `2019 passed, 7 xfailed in 144.48s` | `1993 passed, 7 xfailed in 166.14s` | `1918 passed, 7 xfailed in 134.25s` |
| fleet_core, WSL | `2019 passed, 7 xfailed in 184.04s` | `1993 passed, 7 xfailed in 161.96s` | `1918 passed, 7 xfailed in 142.91s` |
| fleet_manager, Windows | `150 passed, 18 skipped in 2.09s` | `134 passed, 14 skipped in 2.70s` | `141 passed, 15 skipped in 2.27s` |
| fleet_manager, WSL | 파일마다 따로: 377 passed, 10 skipped, 그 뒤 `test_node_wiring` 시험 하나를 되살려 `40 passed in 67.60s`(아래 주 1) | `350 passed, 10 skipped in 340.31s` | `327 passed in 177.80s`(파일 목록으로, 주 2) |
| fake_robots, Windows | `1030 passed, 15 skipped, 30 xfailed in 540.59s` | `1026 passed, 15 skipped, 30 xfailed in 506.50s` | `686 passed, 16 skipped in 32.40s` |
| fake_robots, WSL | `1262 passed, 1 skipped, 30 xfailed in 1056.04s`(모든 고침 뒤 다시, 주 5) | `48 failed, 1206 passed, 1 skipped, 30 xfailed, 1 warning in 975.07s` → 실패 파일만 혼자 다시: `345 passed, 30 xfailed in 771.20s`(주 3) | `1 failed, 878 passed, 3 skipped in 535.43s`(주 4) |
| fleet_gz_sim `test_launch_wiring.py`, WSL | `101 passed in 24.49s`(fleet_gz_sim까지 빌드 `12 packages finished [1min 55s]` 뒤) | — | — |
| pode_fsm, Windows | `504 passed, 16 skipped in 2.03s` | `504 passed, 16 skipped in 1.09s` | `417 passed, 14 skipped in 0.89s` |
| pode_fsm, WSL | `657 passed, 6 skipped, 1 warning in 193.94s` | `656 passed, 6 skipped in 191.50s` | `556 passed, 6 skipped in 174.11s` |
| central, Windows | `25 passed, 2 skipped in 0.21s` | 시험 폴더 없음 | `25 passed, 2 skipped in 0.09s` |
| 빌드, WSL | `10 packages finished [3min 5s]`, 고친 뒤 fake_robots `1 package finished [30.3s]` | `10 packages finished [2min 20s]` | `10 packages finished [2min 13s]` |

주:
1. 병합 fleet_manager를 한 프로세스로 돌린 두 판은 믿을 수 없었다. 첫 판(`15 failed, 367 passed, 10 skipped`)은 main
   fake_robots와 같은 도메인 86에서 겹쳐 돌았고(다른 노드의 주문 `O-1`이 섞여 들어옴), 둘째 판(`18 failed, 304 passed,
   10 skipped, 55 errors`)은 `test_node_admin`의 준비 단계가 부하로 20 s 안에 "never on the map"에 걸린 뒤 rclpy를 닫지
   않아 뒤 시험이 모두 `Context.init() must only be called once`로 무너졌다. 그래서 파일마다 따로 돌렸다
   (`wsl_r3`): 29개 파일 모두 실패 0. 병합에서만 실패하던 것은 `test_fms_restart`(1)와 `test_node_wiring`(3)뿐이었고,
   원인과 고침은 2.5의 "브리지 대역"이다. 고치기 전 같은 방식(파일마다)의 비교: 병합 `test_node_admin 27 passed`,
   `test_mode_wiring 8 passed`, `test_node_inbox 7 passed`, `test_fms_restart 1 failed`, `test_node_wiring 3 failed, 36 passed`;
   main `26 · 4 · 7 passed`, `test_fms_restart 1 passed`, `test_node_wiring 48 passed`; 팀 `27 · 8 · 7 · 22 passed`(팀에는
   `test_fms_restart` 없음).
2. 팀 fleet_manager를 폴더째 돌리면 `1 skipped in 1.42s`다. `test_report_not_ready_connected.py`의 모듈 단위
   `importorskip("central")`가 central을 빌드하지 않은 작업 공간에서 수집 전체를 건너뛰게 한다. central을 빌드하고 파일
   목록으로 돌린 것이 위 줄이다(병합도 같은 방식).
3. main fake_robots의 48개(`test_ros_pode` 17, `test_ros_pode_order` 8, `test_ros_pode_realism` 2, `test_ros_workcell` 11,
   `test_ros_workcell_rules` 10)는 병합 fleet_manager 시험과 같은 도메인에서 겹쳐 돈 탓이다. 그 파일들과 상황 시험만
   혼자 다시 돌려 모두 통과했다.
4. 팀의 1개는 `test_ros_workcell.py::test_an_arm_error_shows_only_after_the_result_went_out`(5 s 기다림 시간 초과). 병합에서는 통과.
5. 병합 fake_robots WSL 첫 판은 `9 failed, 1252 passed, 1 skipped, 30 xfailed in 1045.87s`였다. 9개 모두 배치 c
   `comm_loss_reinstate`였고 2.5의 `stations.py` RECEIVED로 고쳤다(상황 시험만 다시: `206 passed, 30 xfailed in 300.31s`).

**병합에서만 생긴 실패(고친 뒤 남은 것 없음):**

| 실패 | 원인 | 고침 |
|---|---|---|
| fake_robots 상황 `comm_loss_reinstate`(배치 c) 9개 | 팀 코어가 내는 ReportTrip RECEIVED를 fake 스테이션이 몰랐다 | `world/stations.py`(2.5) |
| fleet_manager `test_node_wiring` 3개 | 팀 보고 방식은 브리지 없이 ReportOrder를 보내지 않는데 시험 대역에 브리지가 없었다 | 시험 `World`에 Hello · ReportTrip(2.5) |
| fleet_manager `test_fms_restart` 1개 | 같은 까닭, fakes.launch에 브리지 대역이 없었다 | `fakes.launch.py`(+ `gz.launch.py`)에 `fake_bridge_node`(2.5) |

ruff `--select F`: 병합 13건 = 팀 파일 1건(`test_orders_force_ship_removed.py:3` 쓰지 않는 import, 팀 트리에도 있음) +
main에 이미 있던 12건(`test_zone_clean_plan.py` 11, `test_zone_clean_yield.py` 1). 병합으로 생긴 것은 없다.

## 4. 느슨해진 기준

| 무엇 | 이름 | 까닭 |
|---|---|---|
| 시험 파일 삭제 | `pc/fleet_core/test/test_arm_fleet_rules.py`(39) · `test_dispatch_retry.py`(6) · `test_fill_pause.py`(4) · `test_orchestrator.py`(34) · `test_order_hold.py`(35) | main 주문 코어(`orders/faults.py` · `records.py` · `stations.py`)를 지우고 팀 코어로 바꿈. 팀 코어에서 50경우 실패, 70경우 통과(0.1, 2.6). 잃는 동작: 0.1 A · B · C |
| 시험 파일 삭제 | `pc/fleet_manager/test/test_bridge_outbox.py`(14) · `test_node_reports.py`(5) | main `BridgeOutbox` · `BridgeReports`를 지우고 팀 `ReportQueue`로 바꿈. 잃는 동작: 0.1 J1 · J2, 바뀐 동작: J3 |
| 시험 삭제 | `pc/fleet_manager/test/test_node_wiring.py`의 `ReportOutbox` 시험 8개(2.6) | 같은 까닭(시험 대상 클래스가 없어짐) |
| 시험 한 줄 삭제 | `pc/fleet_core/test/test_zone_mixins.py`의 `OrderOrchestrator.__mro__` 줄 | 구조 시험. 팀 코어에는 mixin이 없다(0.1 L) |
| 받는 값 넓힘 | `sim/fake_robots/fake_robots/world/stations.py`가 `TRIP_RECEIVED`도 받고, 받으면 그 주문의 보류를 풂 | 팀 코어가 내는 계약 값(2.5). 되돌림 없는 같은 사유 반복은 여전히 위반. 안전 검사는 아니다 |
| 대역이 늘 성공 | 시험 `World`의 Hello · ReportTrip, `fake_bridge_node` | 진짜 브리지의 Hello 때 HELD(FLEET_RESTART), DB 오류 거절, LATE_REPORT를 보지 않는다(2.5 "대역의 한계") |
| 시험 함수 삭제(남은 파일 안) | 아래 표, 11개 파일 54개 | 아래 까닭 |

### 4.1 남은 파일 안에서 지운 시험 함수

`git diff b5b850d8 HEAD -- '*/test/*'`로 main에 있던 `def test_*`가 같은 파일의 이 브랜치 판에 없는 것을 셌다(파일째 지운 7개
파일 137개는 위 표). 이름이 바뀌어 같은 것을 지키는 경우도 센 수에 들어 있다.

| 파일 | 수 | 지운 시험 | 까닭 · 대체 |
|---|---|---|---|
| `pc/fleet_core/test/test_manager.py` | 13 | `test_a_real_fill_opens_the_trip_out_by_name`, `test_a_trip_stuck_during_service_stop_is_still_caught_as_stalled`, `test_an_arm_error_while_filling_holds_the_order_through_the_manager`, `test_an_arm_fault_holds_the_order_and_leaves_the_robot_in_service`, `test_an_order_goes_from_the_dock_to_the_fill`, `test_clearing_a_robot_in_two_calls_puts_its_order_back_once`, `test_confirm_clear_reaches_both_cores`, `test_force_ship_goes_through_the_manager`, `test_recovery_after_a_real_fill_still_heads_to_outbound`, `test_service_stop_dispatches_no_waiting_order`, `test_service_stop_lets_a_robot_that_shipped_leave_the_outbound_station`, `test_service_stop_lets_the_started_trip_reach_the_outbound_station`, `test_the_fill_result_fields_reach_the_arm_report` | 충돌 덩어리를 팀 판으로 풀며 빠짐(main 코어를 매니저로 몰던 시험). force_ship은 팀 `test_force_ship_goes_to_the_orders_side_and_returns_its_answer`(`test_manager.py:330`)가 지킨다. 나머지(실제 주문의 도킹 → 담기, 치움 두 번에 한 번 되돌림, 팔 고장 보류, 서비스 정지 중 출고 · 정체 감지 등)를 매니저를 거쳐 지키는 팀 시험은 찾지 못했다 [추측] |
| `pc/fleet_core/test/test_zone_tick_order.py` | 2 | `test_in_production_an_arm_timeout_holds_the_order_inside_the_same_tick`, `test_in_production_the_arm_job_starts_in_the_tick_after_the_dock_result` | 팀 판의 대체 `test_in_production_an_arm_timeout_is_an_arm_fault_inside_the_same_tick`(`:168`)은 ArmLost · ArmFault가 같은 틱인지만 보고, main이 보던 "같은 틱에 ReportOrder HELD(ARM_FAULT), Pode 격리 없음, 교통에서 쓸 수 있음"을 잃었다 |
| `pc/fleet_core/test/test_params_validate.py` | 3 | `test_bridge_max_in_flight_is_a_positive_integer`, `test_the_bridge_retry_cannot_start_above_its_cap`, `test_the_bridge_timings_ship_as_the_ir_40_table` | 충돌 풀이에서 빠짐. 검사 코드(`params.py:234-238`)는 남아 있으나 시험이 없다. 값 자체를 아무도 읽지 않는다(0.1 M) |
| `pc/fleet_core/test/test_arm_jobs.py` | 4 | `test_a_swap_that_took_the_basket_and_failed_reports_the_order_before_the_retry_warning`, `test_an_arm_error_while_filling_holds_the_order_for_the_arm`, `test_removing_a_robot_cancels_its_goal_before_the_order_is_held`, `test_the_orders_ask_the_arm_and_send_no_goal_themselves` | 팀 판 파일(2.4). 팀 판의 비슷한 이름 `..._passes_the_take_on_before_the_retry_warning`(`:350`), `test_removing_a_robot_cancels_its_goal_first`(`:359`)는 주문 보고 순서 대신 팔 층 출력만 본다 |
| `pc/fleet_core/test/test_contract.py` | 2 | `test_contract_1_1_has_the_move_plan_topic`, `test_the_contract_is_version_1_1` | 번호가 1.6으로 바뀐 같은 시험이 있다(손실 아님) |
| `pc/fleet_core/test/test_mode_block.py` | 1 | `test_it_takes_trips_again_when_the_mode_matches` | 팀 판 파일. 팀 `test_it_is_called_again_when_the_mode_matches`(`:62`)가 비슷한 것을 본다 [추측] |
| `pc/fleet_core/test/test_trip_command.py` | 1 | `test_without_an_order_handler_it_is_not_implemented` | 팀 판 파일. 팀 코어에는 늘 처리기가 있어 해당 없음 [추측] |
| `pc/fleet_manager/test/test_adapters.py` | 6 | `test_a_command_result_goes_as_a_report_command`, `test_a_progress_report_goes_as_a_trip_report_with_the_full_state`, `test_a_warning_goes_as_a_report_event_with_its_id_and_robot`, `test_an_order_end_goes_as_a_trip_report_with_cancelled_and_its_reason`, `test_duplicate_and_late_count_as_delivered`, `test_open_trips_come_out_as_plain_values` | main 어댑터(ReportEvent · ListOpenTrips · BridgeReports용)와 함께 빠짐. 보고 요청 만들기는 팀 `test_order_report_adapters.py`가 본다. ReportEvent · ListOpenTrips는 잃음(0.1 J2) |
| `pc/fleet_manager/test/test_goal_tracker.py` | 13 | `test_a_failed_request_frees_its_place`, `test_each_report_resend_draws_its_own_delay`, `test_finishing_a_report_hands_back_its_other_waiting_requests`, `test_no_more_requests_than_the_limit_wait_for_an_answer`, `test_only_requests_past_the_reply_limit_are_handed_back`, `test_outbox_drops_a_report_once_it_is_done`, `test_outbox_keeps_reports_until_the_service_is_ready`, `test_outbox_says_when_a_second_reply_finds_the_report_already_gone`, `test_outbox_sends_a_report_again_only_after_the_retry_period`, `test_outbox_sends_nothing_while_the_service_is_gone_and_at_once_when_it_is_back`, `test_outbox_takes_reports_that_cannot_be_hashed`, `test_the_default_report_delay_stays_within_20_percent`, `test_the_report_retry_waits_between_0_8_and_1_2_of_the_period` | main `ReportOutbox`와 함께 빠짐. 대부분 팀 `test_report_queue.py`가 본다(0.1 J). "해시 안 되는 보고도 받음"은 팀 판에서 확인하지 않았다 [추측] |
| `pc/fleet_manager/test/test_node_wiring.py` | 8 | ReportOutbox 시험 8개(2.6) | 위 표 |
| `sim/fake_robots/test/test_dock_wait.py` | 1 | `test_real_two_orders_are_the_first_four_of_gz_v7_shifted_20_s` | 실물 시나리오 상품 코드가 바뀌어 gz_v7과 같지 않음(2.4, 0.2의 4번) |

이 지적 전 4절에는 `test_manager` · `test_zone_tick_order` · `test_params_validate` · `test_arm_jobs` · `test_contract` ·
`test_mode_block` · `test_trip_command` · `test_adapters` · `test_goal_tracker` · `test_dock_wait`의 46개가 빠져 있었다.

안전 검사(정지 · 잠금 · 격리 판단)는 느슨하게 하지 않았다. 다만 주문 코어를 바꾸면 격리된 로봇의 주문을 보류하는
처리(0.1 A)가 없어진다. 로봇을 격리하는 교통 층 판단은 그대로다.
