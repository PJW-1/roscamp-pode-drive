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
