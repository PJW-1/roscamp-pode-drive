# 팀 dev 동기화: 팀 dev(e175296c, #56까지) → 개인 main (2026-12-10 새벽, 집 PC)

- 지시: 개인 레포 `main`(`a3c92276`)에 팀 레포 `dev`(`e175296c`, #56까지)를 들인다. 12-08 동기화(`merge/team-dev-sync-2026-12-08`, `b38fefd8`, [기록](merge_team_dev_sync_2026-12-08.md))의 방식과 "개인 레포에 들이지 않는 것"을 따른다. 새 브랜치에서 합치고 전체 시험을 통과하면 개인 `main`에 병합해도 된다. `fix/ros-tests-slow-pc-2026-12-09`는 팀 #55 · #56으로 이미 dev에 들어갔으니 코드는 팀 판을 따르고 그 브랜치의 기록 문서만 살린다. 겹치는 파일은 양쪽 고침을 다 살리고, 어느 쪽이 맞는지 정말 애매하면 멈추고 보고한다. 청소 · MPPI · 라티스 · rotate-safe 브랜치는 건드리지 않는다. 팀 레포에는 push하지 않는다. 전체 시험은 `flock ~/ros2camp/.heavy_run.lock` 안에서 돈다.
- 작업 브랜치 `merge/team-dev-sync-2026-12-10`(바탕 `a3c92276`), 작업 폴더 `C:\Users\pjw\ros2camp\wt\sync-1210`.
- 표시: [확정] = 이 세션이 명령이나 파일로 직접 확인. [전달] = 앞 기록의 값을 옮김.

## 0. 판 전 기준 (시험 전에 커밋, 결과를 본 뒤 바꾸지 않음)

판 도구는 `results/2026-12-10/team_dev_sync/scripts/`에 이 절과 같은 커밋으로 둔다. 12-08 도구를 경로만 바꿔 옮기고, 아래 "12-08과 다른 점"만 고쳤다.

### 0.1 비교 대상과 환경

| 트리 | 커밋 | 쓰임 |
|---|---|---|
| main | `a3c92276` (개인 main, 12-09 12:58) | G2 바탕 |
| team | `e175296c` (팀 `dev`, 12-09 22:31, #56) | G2 바탕 |
| merged | 판이 시작할 때의 이 브랜치 끝. 코드는 커밋 `c7fded4d`까지이고, 이 절과 판 도구 커밋은 코드를 바꾸지 않는다. 실제로 꺼낸 커밋은 결과에 적는다 | G1 ~ G4 |

- 같은 PC(집, WSL2 Ubuntu, 16코어, 메모리 16 GB, RTX 3080)에서 세 트리를 같은 스크립트로 돈다.
- 12-08과 다른 점 1(조임): 시험 사본은 `.git`을 뺀 rsync 사본이 아니라 개인 레포 저장소에서 `git clone --shared` 뒤 그 커밋을 꺼낸 WSL 사본(`prep_tree.sh`, LF, `.git` 있음)이다. 12-08에서 `.git`이 없어 세 트리 모두 실패한 `tools/test` deploy 시험 9개와 `test_robots.sh`가 이번에는 실제로 돈다.
- 12-08과 다른 점 2(사용자 지시): 판 차례 전체(`chain.sh`: 세 트리 빌드 · 시험, `shared_lane_failure` 번갈아, `compare.py`, G3, G4)를 `flock ~/ros2camp/.heavy_run.lock` 하나 안에서 돈다. 그래서 `gz1.sh`는 12-08의 `mkdir` 잠금을 다시 잡지 않는다. 다시 돌기(`rerun.sh`)도 같은 잠금 안에서 돈다.
- ROS: 모든 실행에 `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`. 시험 도메인 main 61 · team 62 · merged 63. 도메인을 코드에 고정한 묶음은 잠금으로 트리 사이에서 한 번에 하나만 돈다: fleet_manager(50 ~ 59 · 56)는 `~/.fleet_manager_tests.lock`, service_bridge(94) · fleet_gz_sim(42 · 44 · 97) · tools/test는 `~/.s1210_pinned.lock`. G3은 도메인 100 ~ 110, G4는 72.
- 합친 트리와 main을 같이 돌고, 그 뒤 team을 돈다(한 번에 두 트리까지, 12-08과 같음). Gazebo(G4)는 시험이 다 끝난 뒤 혼자, 12-07 메모리 안전장치(`gz_guard.sh`)를 켜고 돈다.

### 0.2 G1 ~ G4 판정

12-08 기록 0.2 ~ 0.5절과 0.7절(판 전 고침)의 기준과 판정 규칙을 그대로 쓴다 [전달]. 요약:

- G1: 세 트리 사본 전체 `colcon build`가 종료 코드 0이고 실패 패키지 0.
- G2: 합친 트리에서만 실패하는 시험 0. 시험 범위 · 이름 맞추기 · 다시 돌기(실패한 시험만 합친 트리와 바탕을 번갈아 3판씩) · 실패율 비교 · `shared_lane_failure` 번갈아 3판(`slf_alt.sh`)은 12-08 0.3절과 같다. 판정은 `compare.py`.
- G3: 합친 트리 빌드에서 팀 `tools/sim/run_scenarios.sh -j 3 -d 100 <결과>` 한 번. `real_*`를 뺀 시나리오 전부가 `scenario PASS`이면 지킴. 팀 dev에 시나리오가 늘었으면(#54의 Dock 실패 둘 등) 그것도 포함하고, 실제 개수는 결과에 적는다.
- G4: `ros2 launch fleet_gz_sim gz.launch.py layout:=v7 scenario:=gz_v7 sim_dock_stub:=true gui:=false rviz:=none result_dir:=<판 폴더>` 1판. 합격 6개(3대 IDLE, `START_POSE_SUSPECT` 0, `Error loading XML` 0, pode_fsm 죽음 0, 주문 8/8, 접촉 0)와 무효 규칙(실시간 비 < 0.9 등은 한 번 다시)은 12-08 0.5절과 같다. 판정은 `judge_gz.py`.
- 그 뒤: G1 ~ G4를 모두 채우면 개인 `main`을 이 브랜치 끝으로 fast-forward하고 개인 레포에만 push한다. 하나라도 못 채우면 이 브랜치만 push하고 멈춘다.

### 0.3 판 전에 알고 있는 것

- 팀 `run_scenarios.sh`는 브리지 대역(`board_trips_stub`)을 따로 띄우고 `pc.launch.py bridge_stub:=false`를 준다. 개인 판 `pc.launch.py`는 가짜 브리지(`fake_bridge`, 기본 켬)도 띄우므로 G3에서는 Hello · ReportTrip · ReportCommand 서버가 둘이고 둘 다 `/system/mode` TEST를 낸다. 12-08 G3도 같은 상태(가짜 브리지 + 대역)로 돌았다. 이번 판에서는 바꾸지 않는다.

### 0.4 판 전 고침 (첫 판 차례를 멈춘 뒤, 두 번째 판 차례의 결과를 보기 전)

- 첫 판 차례: 01:11:30에 잠금을 잡고 시작해(01:11:24의 첫 시도는 판 도구에 잘못 적은 SHA로 사본 만들기에서 바로 끝남) 세 트리 사본, 합친 트리 · main 빌드(G1 둘 다 rc=0), central · fleet_core까지 돌았다. 01:17에 Codex 1회차가 작업대 결함을 짚어 합친 트리 코드가 바뀌게 되어 01:18에 멈췄다. 이 판의 결과는 판정에 쓰지 않는다. 기록만 `~/gg_build/s1210_try1`(WSL)에 남긴다.
- 잠금을 놓지 않으려고 대기하는 보관자(`hold_then_chain.sh`)를 먼저 띄운 뒤 첫 판을 멈췄다. 보관자는 01:18:52에 잠금을 넘겨받았다. 두 번째 판 차례는 이 보관자 안에서 돈다. 같은 잠금을 기다리는 다른 세션(rotate-safe Gazebo 판)은 그동안 계속 기다린다.
- 첫 판에서 드러난 판 환경 문제 [확정]: `pc/central` 시험은 도메인 57 ~ 66을 코드에 고정한다(`rclpy.init(domain_id=...)`). 12-08 도구는 이 범위를 잠그지 않았고, 트리 도메인 61 · 63도 이 범위 안이다. 합친 트리와 main의 central 묶음이 01:13:50 ~ 01:14:07에 겹쳐 돌아 서로의 central 노드를 봤다(부트 id 2개, 목록 호출 2번 등, 합친 트리 4건 · main 1건 실패).
- 그래서 고친 판 도구(모두 판정 기준이 아니라 환경을 고친 것):
  - 트리 시험 도메인 main 61 → 31, team 62 → 32, merged 63 → 33(`chain.sh` · `rerun.sh`).
  - central 묶음은 두 고정 도메인 잠금(`~/.fleet_manager_tests.lock` → `~/.s1210_pinned.lock` 순서) 안에서 돈다(`full_tests.sh` · `rerun.sh`). 두 잠금을 같이 쥐는 묶음은 central 하나뿐이라 순서가 엇갈리지 않는다.
  - 판정 규칙(0.2절)은 바꾸지 않았다.

## 1. 합친 방법과 충돌 풀이 (12-10 0시 ~ 1시)

### 1.1 두 단계로 합침 [확정]

- 팀 `dev`의 #41(`5fbd6a85`, 12-09 01:00 병합, PR 끝 `43bbe806`)은 12-08 동기화 3절에서 만든 "개인 main의 팀 판"이다. 개인 `main`과 견주면 3131개 파일을 지우고(`results/` · `learning/` · 실험 문서 · `sim/fleet_gz_sim` · RL 패키지 등) 60개 파일을 고쳤다(담기 전 재고 확인 W-40 뺌, `bridge_*` 설정 넷 뺌, RL 시작 옵션 뺌, `test_loc_trust.py`의 지도 대체 등). 이것이 12-08 기록 3.2절의 "넣지 않은 것"이다.
- 팀 `dev`를 한 번에 합치면 #41의 지움 · 뺌이 개인 레포로 들어온다. 시험 삼아 한 번에 합쳐 본 판은 충돌 17개가 #41의 뺌과 12-09 변경을 섞어서 버렸다.
- 그래서 먼저 `git merge -s ours 5fbd6a85`로 #41을 "개인 판 그대로" 기록했다(`5cc57571`, 파일 변화 없음). 그 뒤 팀 `dev` `e175296c`를 합쳤다(`dca3e9a2`). 이 병합의 바탕은 #41이 되어, #41 뒤의 팀 변경 24커밋만 들어온다. 첫 부모 기준으로는 아래 12개다.

| 팀 커밋 | 내용 |
|---|---|
| `61ca217e` | contract 1.7: 관리 명령 abort_trip · manual_ship, 사건 코드 넷, 담당자별 시험 모드 개발 요청서 (TT-87 · TT-88) |
| `c5c97995` | Pode ERROR를 격리로 잇고, 운행 제외 Pode는 다시 격리하지 않음 (RQ-F3 · F-4) |
| `258ccd5c` | 가짜 로봇 강제 입력 키 표: Pode nav_fail · ERROR, 양팔 ERROR, 출고 팔 swap_fail (RQ-F4) |
| `e4a5dbf3` | 수동 출고 완료의 fleet 몫: `/fleet/manual_ship` (RQ-F8) |
| `7e09c4b7` | `/system/mode`를 받기 전 배정 닫기, 로봇 모드가 맞기 전 목표 보류, 가짜 실행에 브리지 대역 (RQ-F2 · F-7) |
| `365426a8` | 노드 시험 Segmentation fault 막기 |
| `846e9854` | 노드가 들고 있던 교환 목표 정리 (RQ-F2 · F8 후속) |
| `25bd6d58` | 도킹 진행 단계가 바뀌면 멈춤 시계를 다시 셈, `dock_stall_s` 130 s (S7-1) |
| `b974ffe0` | `pc.launch.py`의 `dock_node_robots`와 Dock 서버 겹침 알림 (S7-5) |
| `b6dbabdb` | 가짜 Pode Dock 실패 시나리오 둘, 격리 한계 Q-28 (S7-6) |
| `a1d17495` | #55: 느린 PC에서도 관제 · 주행 노드 시험 18건 통과 |
| `e175296c` | #56: 모드를 받기 전 목표 MODE_MISMATCH, 가짜 양팔 fault_resolved를 실물에 맞춤 (RQ-F4 · F-25 ①) |

(그 밖에 팀원의 `lidar_filtered_pub.py` 고침 `55862ea9`.)

### 1.2 충돌 6개 [확정]

| 파일 | 풀이 |
|---|---|
| `.gitignore` | 팀 판의 구획 · 주석에 개인 판의 줄(`build_fw/` · `install_fw/`, RL 정책 onnx · 학습 체크포인트 예외)을 더함 |
| `pc/fleet_manager/fleet_manager/fleet_manager_node.py` | 팀은 담기 · 교환 목표를 "팔 모드가 맞을 때까지 보류"로 바꾸며 이름을 `_held_fills` → `_held_arm_goals`, `_fill_or_hold` → `_arm_goal_or_hold`로 바꿨다. 개인 판은 담기 전에 재고를 확인한다(W-40). 둘을 이어 `_send_arm_goal`을 두었다: 교환은 바로 보내고, 담기는 `_check_then_send`(재고 확인)를 거친다. 보류를 풀 때(`_release_arm_goals`)와 재고 답을 받은 뒤(`_stock_answered`)도 같은 길을 쓴다. 개인 판에만 있는 `test_stock_wiring.py`를 새 이름에 맞춤 |
| `sim/fake_robots/fake_robots/fake_admin.py` | 팀의 키 표(`PODE_KEYS` · `PAIR_ARM_KEYS` · `SHIP_ARM_KEYS`), 판단 순서(대상 → 시험 모드 → 키), NORMAL 때 강제 값 지우기, nav_fail 세기에 개인 판의 시험 훅(`force_hooked`), 락 · 멈춤 · 재시작 · `ARM_STOPPED`를 함께 둠. 키 표가 있으면 훅도 키 표를 먼저 거친다. 강제 ERROR 키가 남은 팔의 `fault_resolved`는 NOT_READY(F-25). NORMAL로 지운 것은 반영 콜백에도 알린다 |
| `sim/fake_robots/fake_robots/fake_arm_node.py` | 팀의 swap_fail 키 표 · 모드 전 MODE_MISMATCH + 개인 판의 락 서버(`fake_admin.mount`) · 상태 칸 `lock` |
| `sim/fake_robots/fake_robots/fake_workcell_node.py` | 개인 판(훅 아홉, 멈춤 · 재시작 · 단계별 진행)을 바탕으로 팀의 강제 ERROR를 옮김: 두 팔 ERROR, 쥔 상품을 쥔 채 멈춤(불확실로 셈), 목표 CANCELED, 결과를 0.5 s 늦춤, `fault_resolved`까지 ERROR. 강제 입력은 두 팔이 모두 TEST일 때만, `mode_gate` 기본 true(#56) |
| `sim/fake_robots/test/test_fake_admin.py` | 두 쪽 시험을 모두 두고 셋을 더함(공용 사전 재시작, 키 표 뒤 훅, 강제 ERROR 중 fault_resolved 거절) |

### 1.3 충돌 밖에서 손본 것 [확정]

- `sim/fake_robots/test/test_ros_workcell.py`: 개인 시험 `test_force_on_one_arm_needs_the_test_mode_and_shows_in_its_state`는 "한 팔만 TEST여도 받고, 키 표에 없는 `grip_fail`도 받는다"를 확인했다. 팀 요청서 2-1 · 2-2(양팔 키는 두 팔이 모두 TEST일 때만, 키 표에 없으면 NOT_FOUND)와 반대라서 `test_a_hook_value_shows_only_on_the_arm_that_took_it`로 바꿨다. 새 시험은 한 팔만 TEST면 NOT_TEST_MODE, 키 표에 없는 키는 NOT_FOUND, 훅 값은 받은 팔에만 보임을 본다. **바뀐 검사(이름을 밝힘):** 옛 시험이 허용하던 "한 팔만 TEST로 받기"를 이제 거절로 본다. 기준을 낮춘 것이 아니라 명세 쪽으로 바꾼 것이다.
- `/system/mode` 연결(`c7fded4d`): 팀 #45로 관제는 모드를 받기 전 배정을 닫는다. 개인 판의 가짜 실행과 Gazebo(`fakes.launch.py` · `gz.launch.py`)는 가짜 브리지(`fake_bridge_node`)를 쓰는데, 이 노드는 모드를 내지 않아 관제가 `MODE_WAIT`에 머문다. 고침:
  - `fake_bridge_node`가 켜질 때 `system_mode`(기본 TEST, 빈 값이면 내지 않음)를 LATCHED로 한 번 낸다. 새 시험 `sim/fake_robots/test/test_ros_fake_bridge.py`.
  - `pc.launch.py`에 `fake_bridge` 인자(기본 true)를 더해 `fakes.launch.py`에 넘긴다. 가짜 브리지를 띄우면 팀의 브리지 대역(`board_trips_stub`)은 띄우지 않는다. 둘을 같이 띄우면 Hello · ReportTrip · ReportCommand 서버가 둘이 되기 때문이다. `fake_bridge:=false`면 팀 판처럼 대역을 띄운다.
  - **바뀐 검사(이름을 밝힘):** 팀 시험 `test_launch_args.py::test_the_bridge_stub_comes_with_the_fake_central_unless_turned_off`는 기본 실행에서 대역이 뜨는지 봤다. 이제 기본에서는 대역이 뜨지 않고(가짜 브리지가 같은 일을 함) `fake_bridge:=false`일 때 뜨는지 본다. 모드가 실제로 나오는지는 새 ROS 시험이 본다. `docs/개발_규칙.md` 실행 절과 `gz.launch.py` 인자 설명도 맞췄다.
- `tools/real_pode/transport_cleaner/` 스크립트 넷(`fleet.sh` · `md5_check.sh` · `robots.sh` · `test_robots.sh`): 개인 `main`에서 실행 권한이 빠져 있었다(100644). 팀 판(100755)대로 되살렸다.
- 느린 PC 시험 고침: `fix/ros-tests-slow-pc-2026-12-09`의 기록 문서 `docs/ros_tests_slow_pc_2026-12-09/README.md`만 가져왔다. 코드는 팀 #55 · #56 판이다. 그 브랜치가 고친 코드 17개 파일 가운데 9개는 팀 판과 같다. 나머지 8개의 차이는 팀에만 있는 기능(RQ-F4 nav_fail, 모드 전 거절) 쪽과 개인 판에만 있는 시험 · 주석 쪽이다. 그 브랜치의 고침(예: `test_ros_arm.py`의 `least_late`, `test_ros_workcell.py`의 서버 안 순서 확인, `dock_wait.py`의 `dock_phases_between`)은 합친 트리에 모두 있다.

### 1.4 판단한 것과 알려진 차이

- 양팔 강제 입력은 팀 요청서 2-1 · 2-2를 따랐다(두 팔 모두 TEST일 때만 받음, 양팔 키 ERROR는 어느 팔로 받아도 두 팔 모두에 걸고 지움). 개인 판 시험 훅 아홉은 키 표에 "값은 훅이 확인"으로 넣어 같은 규칙(두 팔 TEST)을 따르고, 값은 받은 팔에만 남긴다. 명세가 답을 주므로 "어느 쪽이 맞는지 애매한 충돌"로 보지 않았다.
- 강제 ERROR가 걸린 동안 새로 온 담기 목표: 팀 판은 CANCELED로 끝낸다. 합친 판은 개인 판 규칙("fault_resolved 전의 팔에 온 목표는 ARM_FAULT")이 먼저 걸려 ARM_FAULT로 끝난다. 양쪽 시험 모두 이 경우를 보지 않는다. 관제는 팔 ERROR를 보면 새 담기를 보내지 않으므로 보통 흐름에서는 나지 않는다.
- 팀 `tools/sim/run_scenarios.sh`는 대역을 따로 띄우고 `bridge_stub:=false`를 준다. 개인 판 `pc.launch.py`는 가짜 브리지도 띄우므로 이 스크립트로 돌면 브리지가 둘이다(0.3절). 12-08 G3도 같았다.
- 무거운 실행 잠금 `~/ros2camp/.heavy_run.lock`은 이제 `flock` 파일이다. 12-08 `gz1.sh`, 12-02 `run_h4.sh`처럼 같은 경로를 `mkdir`로 잡는 옛 스크립트는 이 파일이 있으면 끝없이 기다린다. 12-09 이후 스크립트는 `flock`을 쓴다.
