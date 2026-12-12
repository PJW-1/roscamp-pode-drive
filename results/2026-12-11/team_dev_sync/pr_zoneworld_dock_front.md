# 팀 PR 본문 초안: fix/zoneworld-dock-front-2026-12-11 → dev

사용자가 직접 낸다(창 2는 팀 레포에 올리지 않음). 브랜치는 개인 저장소 origin에 push함, 팀 dev `d5016ddb`에서 갈라짐, 커밋 11개(끝 `b4964008`). 커밋 메시지는 팀 형식이고 AI 표시가 없다.

---

**제목:** fix(sim, pode_fsm): #61 후속 — ZoneWorld가 도크 앞 자리 Dock을 받고, 무동작 Dock 시험과 주차 y 0.103을 맞춤

## 무엇이 깨졌나

#61(S7 도크 앞 자리)부터 시뮬 기본값이 `dock_front: true`라서, 관제는 도크 앞 자리(W_F 등, 도크에서 0.064 m)에 서서 마커 쪽을 본 뒤 Dock을 보낸다. 그런데 이 동작을 따라가지 못한 곳이 셋 있었다.

1. **헤드리스 세계(ZoneWorld)가 앞 자리 Dock을 거절했다.** `sim/fake_robots/fake_robots/world/apply.py`는 도크 지점 0.05 m 안에서만 Dock을 받았다(`DOCK_NEAR_M`). 그래서 앞 자리에서 보낸 Dock은 명령 위반(I4)으로 실패하고, 관제가 DOCK_FAILED를 세 번 겪은 뒤 로봇을 격리해 주문이 끝나지 않았다. 가짜 Pode(`fake_pode_node.py`)는 이미 앞 자리 도킹을 흉내 내고 있어서 두 대역의 규칙이 달랐다.
2. **pode_fsm 무동작 Dock 시험(`test_ros_no_motion.py`)이 팀 dev에서도 실패했다.** 시험은 P-1 근처에서 Dock을 보내는데, 가짜 Pode는 마커를 못 본 것(dock_blind)으로 실패하고 무동작 pode_fsm은 성공해서 두 결과가 달랐다.
3. **옛 주차 y 0.10 사본이 남아 있었다.** v7 `dock_markers`는 주차 칸 y를 0.103으로 주는데, 시작 자세 기본값과 실행 안내 몇 곳이 0.10(3 mm 차이)이었다.
4. **헤드리스 판정기가 도크에 선 로봇을 갈림목 정지로 잡았다.** `sim/fake_robots/fake_robots/world/invariants.py`는 pass 지점이 있는 구역을 갈림목으로 본다. #61의 앞 자리 W_F · O_F가 kind pass로 WORK_DOCK · OUT_DOCK 안에 있어서 두 도크 구역이 갈림목이 되었고, W · O에 도킹해 선 로봇이 5번 규칙(`I5_STANDING … stands in WORK_DOCK`)에 걸렸다. 예: v7 `hall_obstacle` 씨드 11에서 이런 실패가 여섯 번 났다. #61은 `store_situations.py:45`에서는 도킹 전용 앞 자리(`site.front_only`)를 빼 두었는데 판정기에는 그 처리가 없었다.

## 어떻게 고쳤나

1. **도킹 규칙 하나를 두 대역이 함께 쓴다.** 새 파일 `sim/fake_robots/fake_robots/dock_front.py`(ROS 없음)에 가짜 Pode의 규칙을 옮겼다.
   - 도크 자리 5 cm 안이면 받는다.
   - 마커 표가 있는 도크는 앞 자리 5 cm 안이고 방향 차이가 15° 안이면 받고, 도킹하는 동안 로봇을 도크 자리로 옮긴다.
   - 가짜 Pode는 이 함수를 불러 쓰도록만 바꿨다(동작은 같다).
   - ZoneWorld `apply.py` `_dock_run`도 이 규칙으로 받고, `runs.py` `DockRun`이 `dock_s` 동안 앞 자리에서 도크 자리로 옮긴다. 바퀴 고장(Stuck) 중에는 옮기지 않는다(가짜 Pode와 같음).
   - Dock 목표는 스테이션과 주차 칸만 받는다. 지도의 다른 노드(예: Q1)로 온 Dock은 예전처럼 I4로 거절한다.
2. **무동작 Dock 시험이 도크 앞 자리에서 Dock을 보낸다.** Dock 전에 Q2로 간 뒤 Q2 → Q1 → W_F를 따라가 동쪽(마커 쪽)을 보고 선다. 한 구간이 20 s 결과 한도 안에 들도록 둘로 나눴다. 새 두 단계도 다른 단계처럼 가짜 Pode와 무동작 결과를 정확히 비교한다(`r == f`). 가짜 Pode가 이제 W에 도킹하므로 도킹 뒤 단계의 경로를 P-1 → E-1에서 W → M_E로 바꿨다(두 쪽 모두 연결 허용 0.15 m 안). 비교식은 그대로지만, 이 바꿈으로 "P-1에서 Dock한 직후 출발하는 동작"은 이 시험이 더는 비교하지 않는다(대신 W에서 Dock한 직후 출발을 비교한다).
3. **주차 y 0.10을 0.103으로 맞췄다.** `pode_fsm`의 `loc_trust_ros.py` `V7_SLOTS`, `pode_fsm.launch.py`, `node.py` 기본 `initial_y`, `loc_trust.py` 주석, 두 README, `tools/real_pode`의 `real_pode.launch.py` · `start.sh` · README · `transport_cleaner/robots.sh` · `test_robots.sh`, 관제 통합 시험 실행 안내 HTML, `fleet_map_v7.yaml` 그림 주석. 시험 입력값 · 로그 예시처럼 일부러 0.10을 쓰는 곳은 그대로 두었다.

4. **판정기가 도킹 전용 앞 자리를 갈림목에서 뺀다.** `invariants.py`가 `store_situations.py:45`와 같은 목록(`site.front_only`)에 든 노드만 빼고 갈림목을 정한다. 다른 갈림목 판정은 그대로다. 같은 구역에 진짜 pass 지점이 있으면 그 구역은 여전히 갈림목이다.

`dock_front`를 끄는 옵션은 더하지 않았다.

## 시험

WSL, ROS 2 Jazzy, `python3 -m pytest -q -p no:cacheprovider test`(패키지 폴더에서), localhost.

| 묶음 | 결과(이 브랜치) | 팀 dev `d5016ddb` |
|---|---|---|
| `sim/fake_robots` | 960 passed, 3 skipped | 949 passed, 3 skipped |
| `pode/pode_fsm` | 748 passed, 6 skipped | 1 failed(`test_ros_no_motion`), 747 passed, 6 skipped |
| `pc/fleet_core` | 2303 passed, 5 xfailed | (같음) |
| `tools/real_pode/transport_cleaner/test_robots.sh` | 실패 0 | — |

- fake_robots에서 늘어난 8개는 새 시험 `test_world_dock_front.py`다. 앞 자리 W_F에서 Dock하면 W에 W 방향으로 도킹, 주차 P-1(E-1에서), 도크 자리에서 Dock, 앞 자리지만 30° 틀어 섬(거절), 먼 자리(거절), 도크가 아닌 노드(거절), 바퀴 고장 중 도킹(옮기지 않음), v7 운반 판(시드 1)이 DOCK_FAILED 없이 주문을 모두 끝냄.
- 고치기 전 커밋에서 새 시험이 실패하는 것을 먼저 확인했다(앞 자리 · 주차 · 운반 판 3개 실패).
- fake_robots에서 늘어난 나머지 3개는 `test_world_invariants.py`의 새 시험이다: W · W_F · O · O_F에 선 로봇은 I5가 아님, 진짜 갈림목(W_X, J_E)에 선 로봇은 여전히 I5(앞 자리를 같은 구역에 더한 지도에서도), v7 `hall_obstacle` 씨드 11에 도크 구역 I5가 없음. 고치기 전 판정기로는 앞의 것과 마지막 것이 실패했고(`2 failed, 14 passed`), 고친 뒤 `16 passed`. 앞 자리가 든 구역 전체를 빼는 잘못된 고침은 둘째 시험이 잡는 것도 확인했다.
- 위 표의 fake_robots · pode_fsm 수는 판정기 고침까지 넣은 뒤(fake_robots `b76b9114`, 마지막 커밋 `b4964008`은 시험 하나에 검사 한 줄을 더한 것) 다시 돌린 값이다. fleet_core와 `test_robots.sh`는 판정기 고침 전에 돌린 값이다(판정기 고침은 fake_robots 안의 파일만 바꾼다).
- 개인 쪽 합친 트리(팀 dev + 개인 main)에 이 브랜치를 더한 전체 시험(12-11): 이 PR 전에 합친 트리에서만 실패하던 ZoneWorld 청소 시험 4건(`test_world_cleaner`)과, 팀 dev에서도 실패하던 pode_fsm `test_ros_no_motion::test_zone_goals_give_the_same_sequences_as_fake_pode`가 모두 통과했다. 합친 트리에서만 남은 실패는 개인 쪽 전용 시험 1건(`test_world_local_yield`, 팀 트리에 없음)이고, 이 PR을 더한 뒤에도 실패해 원인을 조사하는 중이다(이 PR의 도킹 변경과 관계가 있는지는 아직 모른다).

## 같이 봐 주면 좋은 것

- 이 PR로 ZoneWorld의 Dock 명령 검사(I4)가 받는 자리가 넓어진다(도크 자리 5 cm → 그에 더해 앞 자리 5 cm · 15°, 주차 칸). #61 뒤 관제가 실제로 보내는 Dock을 받기 위한 것이다.
- 앞 자리에서 받아 도크 자리로 옮겨야 하는 도킹은, 바퀴 고장 중이면 고장이 풀릴 때까지 결과 없이 멈춘다(예전 ZoneWorld는 그대로 끝냈다). 이미 도크 자리에 선 로봇의 도킹은 고장 중에도 예전처럼 끝난다. 가짜 Pode도 고장 중에는 도크로 옮겨 가지 않으므로 그쪽에 맞췄다.
- 고치지 않은 것: `sim/fake_robots/fake_robots/real_dock_wait_node.py:173`도 스테이션이 아닌 Dock id를 거절한다. 이 노드는 실물 로봇을 `DOCK_STUB=1`로 띄우고 `bringup/iponic_bringup/launch/pc.launch.py`의 `dock_wait_robots`에 넣어 PC가 도킹을 대신 받을 때만 돈다. 그 모드에서는 #61(S7-4) 뒤 관제가 주차 칸 앞에서 보내는 `Dock(P-n)`이 P-n이 스테이션이 아니라서 :173에서 abort되고, 관제가 다시 보내다 그 로봇을 격리하므로 주차가 실패한다. 실물 두 대 · 세 대 시험(`scenario:=real_two_orders` / `real_three_orders`, `dock_wait_robots` 사용)이 여기에 걸린다. 로봇의 진짜 도킹 노드로 띄우면 상관없다. 이 PR은 이 노드를 바꾸지 않았다.
- 고치지 않은 것: 가짜 Pode는 스테이션 · 주차 칸이 아닌 id나 마커 표가 없는 도크로 온 Dock을 어디서든 받는다. ZoneWorld와 규칙이 다른 곳이라 따로 볼 만하다.

## 부록: 같이 알릴 것 넷 (12-12, 개인 쪽 Gazebo · 헤드리스 기록에서)

이 PR이 바꾸는 코드와는 따로인 관찰이다. 근거 파일은 개인 저장소 `results/2026-12-11/team_dev_sync/`의 `c_records/README.md`(1 · 2)와 `wf_block/README.md` 4절(3)이다.

1. **주차 P-1에서 몸과 칸막이 사이가 좁다(시뮬 도킹 대역 기준).**
   - 개인 Gazebo 도킹 대역(앞 자리 E-n에서 돌고 곧게 후진)의 주차 궤적을 대역 코드 그대로 모형으로 밟았다. 발자국 사각형(0.116 × 0.112, 회전 중심이 가운데보다 1.8 cm 앞)으로 재면, P-1에서 칸막이 위 끝까지 1.0 ~ 2.8 cm, 벽까지 1.7 ~ 2.2 cm였다. P-2는 진열대 4.5 ~ 5.5 cm, 벽 2.8 ~ 3.2 cm다. 겹침은 없었다.
   - P-1이 좁은 까닭: E-1까지 Nav2 goal 허용치가 0.05 m라 로봇이 칸 축에서 동쪽으로 4 ~ 6 cm 벗어나 선 채 돌고 후진한다. 모형에서 E-1에 정확히 남쪽을 보고 선 이상 출발이면 P-1도 6.4 cm다(자리와 방향을 함께 맞춘 경우이고, 실제 움직임은 확인하지 않았다).
   - 실물은 다를 수 있다. 팀 마커 주차 코드(`pode/podeamr/podeamr/aruco_parking_integrated.py`)는 180° 돌기 전에 옆으로 비켜 축을 맞춘다(903 ~ 904행). 다만 그 노드는 아직 Dock 액션으로 이어져 있지 않다. 실물 설정(`fleet_params_real.yaml`)은 `dock_front: false`라 주차가 Nav2 goal 후진이므로 이 궤적과는 다르다.
   - 제안: 실물 마커 주차를 붙일 때 P-1에서 E-1 허용치(또는 옆 비킴)를 먼저 확인하면 좋겠다.
2. **W 앞 자리 W_F와 진열대 동쪽 끝 사이가 0.263 m다.** planner가 요구하는 0.27 m보다 좁아서, 남쪽 통로가 막혀 있을 때 W_F에 선 로봇이 칸 쪽에서 Q2로 가는 길을 닫는다. 헤드리스 시뮬(도킹 2 s)에서는 한 번에 2 ~ 3 s였고, 실물 Nav2에서는 확인하지 않았다. 실물 도킹이 더 오래 걸리면 닫히는 시간도 길어질 수 있다. 자세한 수치와 제안(W_F를 0.27 m 넘게 떨어지게 옮기기 등)은 위 "4. 팀에 알릴 글 초안"(`wf_block/README.md` 4절)과 같다.
3. **실물에서 도킹을 받을 곳이 아직 없다.**
   - 로봇 pode_fsm의 Dock은 이동을 멈추고 늘 `DOCK_UNAVAILABLE`로 실패한다(`pode/pode_fsm/pode_fsm/core.py` `dock`). `pode/pode_dock`은 빈 패키지라 `pc.launch.py dock_node_robots:=...`는 `dock.launch.py not found`로 멈춘다. 팀 `feat/pode-dock-server`도 아직 goal을 거절한다(S4 전).
   - 그래서 실물은 로봇 `DOCK_STUB=1` + PC `dock_wait_robots`(`real_dock_wait_node`) + `dock_front: false`로만 끝까지 돈다. 이때 W · O 도킹은 도크 지점 0.15 m 안 도착을 시간 대기 뒤 성공으로 치고, 주차는 Dock 없이 Nav2 goal로 들어간다.
   - 위 "고치지 않은 것"처럼 `dock_front: true`를 이 대역과 같이 쓰면 주차 `Dock(P-n)`이 abort되어 로봇이 격리된다. pode_dock이 들어오기 전에는 실물 `dock_front`를 켜지 않는 것이 맞다.
4. **실물 마커 도킹 노드가 아직 없어서, DOCK_STUB 실물을 기본 파라미터로 띄우면 주차가 깨진다.**
   - `pc.launch.py`를 `params_file` 없이 띄우면 `fleet_params.yaml`의 `dock_front: true`가 쓰인다. 그러면 주차도 칸 입구(E-x)에서 `Dock(P-x)`로 보내는데(`traffic/zone/drive.py` `_dock_from_front`), PC 대역 `real_dock_wait_node`는 W · O 말고는 거절한다("dock 'P-1' is not a station", `real_dock_wait_node.py` 171 ~ 174행). 로봇은 `DOCK_FAILED`로 격리되고 주차 자리에 들어가지 못한다.
   - `params_file:=…/fleet_params_real.yaml`(`dock_front: false`)을 주면 주차는 Dock 없이 E-x에서 후진(`bay_in_*`)으로 들어가고, Dock은 W · O에만 간다. 이 경우는 깨지지 않는다.
   - 개인 쪽 헤드리스 확인(12-12, 이 브랜치 7583ac14b, 가짜 로봇 셋의 자체 Dock 서버를 끄고 PC 대역이 모든 Dock을 받게 함, `real_three_orders` 주문 4건): 실물 설정 파일이면 4건 출고 · 세 대 모두 후진 주차 · 대역 거절 0으로 145 s에 시나리오 합격. 기본 파일이면 출고 4건은 끝났지만 대역 거절 9번 · 격리가 나고 주차를 못 해 1800 s에 시간 초과로 불합격.
   - 팀 실물 두 대 · 세 대 시험에서는 `params_file:=<저장소>/pc/fleet_core/fleet_core/data/fleet_params_real.yaml`을 꼭 준다. `pc.launch.py` 첫 머리의 실물 실행 예시에는 이 인자가 없다. 개인 쪽 실물 키트(`tools/real_pode/transport_cleaner/fleet.sh`)는 기본 파일 사본에 `dock_front: false`를 써서 이 문제를 피한다(12-12에 고침. 그 전에는 사본이 기본값 true를 그대로 넘겼다).
