# 팀 dev 동기화: 팀 dev(d5016ddb, #62까지) → 개인 레포 (2026-12-11 새벽, 집 PC)

- 사용자 지시(12-11, 창 2 A): 팀 dev에 #51(CI) · #58(C-05 수동 출고) · #60(C-08 · C-15) · #61(도크 S7) · #62(C-01 ① 재시작 복구 브리지, contract 1.8)가 병합됐고 후속 확인을 우리가 맡는다. 팀 dev 최신을 새 병합 브랜치 `merge/team-dev-sync-2026-12-11`에 들이고, 그 위에서 시뮬 회귀(운반 왕복, 수동 출고 manual_hold, 도크, H4 장면, 각 1 ~ 3판)를 돈다. 판 전 기준을 커밋하고, Gazebo는 잠금 순서 3번이다. 깨진 것은 원인과 함께 보고한다(팀 PR은 사용자가 낸다). **개인 main 병합은 사용자가 말할 때.** 같은 실패가 두 번 나면 그 일은 멈추고 보고한다.
- 판 단계는 [시험_단계_안내.md](시험_단계_안내.md)대로 고른다: 관제 판단은 헤드리스, Nav2 · 몸 접촉이 결과를 바꾸는 것만 Gazebo. 동기화 뒤 회귀라 칸마다 1 ~ 3판.

## 0. 판 전 기준 (시험 전에 커밋, 결과를 본 뒤 바꾸지 않음)

### 0.1 비교 대상과 환경

| 트리 | 커밋 | 쓰는 곳 |
|---|---|---|
| main | 개인 `main` `2c2475de` | G1 · G2 바탕 |
| team | 팀 `dev` `d5016ddb`(#62 병합) | G1 · G2 바탕 |
| merged | 판이 시작할 때의 이 브랜치 끝. 코드는 병합 커밋 `2c49c205`이고, 이 문서와 판 도구 커밋은 코드를 바꾸지 않는다. 실제로 꺼낸 커밋은 결과에 적는다 | G1 ~ G5 |

- 병합: 공통 조상이 `e175296c`(12-10 동기화로 개인 main에 들어간 #56)라 `-s ours` 단계 없이 팀 dev를 바로 합쳤다. 충돌 없음(1절).
- 판 도구: `results/2026-12-11/team_dev_sync/scripts/`(12-10 도구에서 경로만 바꾸고, 새 묶음 다섯을 더하고, 무거운 실행 잠금과 Gazebo 단계를 뺌). WSL `~/gg_build/s1211/<트리>/src`(git clone --shared, LF). ROS 도메인 main 31 · team 32 · merged 33. 고정 도메인 묶음은 12-10과 같은 잠금(`~/.fleet_manager_tests.lock`, `~/.s1211_pinned.lock`, central은 둘 다) 안에서 돈다. 창 1이 쓰는 37 · 38 · 143은 쓰지 않는다.
- 잠금: 12-11 사용자 지시대로 시험 · 헤드리스는 무거운 실행 잠금 없이 돌고, `nice -n 10`으로 낮춘다. Gazebo(G4)만 잠금 순서 3번이다.

### 0.2 판정

- **G1 빌드:** 세 트리 사본 전체 `colcon build`가 종료 코드 0이고 실패 패키지 0.
- **G2 전체 시험:** 합친 트리에서만 실패하는 시험 0. 시험 범위 · 이름 맞추기 · 다시 돌기(실패한 시험만 합친 트리와 바탕을 번갈아 3판씩) · 실패율 비교 · `shared_lane_failure` 번갈아 3판은 12-08 0.3절 · 12-10 0.2절과 같다. 판정은 `compare.py`. 12-11에 더한 묶음: `pc/log_ingest` · `pc/log_recorder` · `design/db/tests` · `design/logdb/tests` · `tools/ci`(팀 #57 · #59 · #51). 바탕에 없는 묶음의 실패는 "합친 트리에서만"으로 센다(바탕 team에 있으면 team과 견줌).
- **G3 팀 시나리오(헤드리스):** 합친 트리 빌드에서 팀 `tools/sim/run_scenarios.sh -j 3 -d 100 <결과>` 한 번. `real_*`를 뺀 시나리오 전부가 `scenario PASS`이면 지킴. #61의 `dock_front_orders` · `dock_front_fail_retry`도 포함되며 실제 개수는 결과에 적는다. 판정은 첫 판으로만 한다(12-08 0.4절과 같음). 실패한 시나리오는 원인을 가르려고 같은 방식으로 한 번 더 돌려 기록만 한다. 두 번째에 통과해도 합격으로 세지 않고 "간헐 실패"로 보고하며, 같은 실패가 두 번이면 멈추고 원인과 함께 보고한다.
- **G5 수동 출고(헤드리스, 관제 판단이라 헤드리스):** C-05 설계(`docs/superpowers/specs/2026-12-09-sprint6-c05-manual-ship-design.md`) 1장의 붙잡히는 세 경우(찬 바구니 못 뺌 `swap_fail=TAKE_FULL`, 출고 팔 ERROR, 빈 바구니 못 놓음 `swap_fail=PUT_EMPTY`)를 각 1판. 지금 헤드리스 시나리오에는 `/fleet/manual_ship`을 부르는 방법이 없으므로, 가짜 시나리오 실행기에 운영자 입력 하나를 더하는 시험 도구를 만든 뒤 돈다. 칸마다의 합격 조건(받음 · 붙잡는 동안 도크로 가지 않음 · 승인 뒤 풀림 · 운반 건 결과)은 그 도구와 함께, **G5를 돌기 전에** 이 절 아래 0.5에 커밋한다.
- **G4 Gazebo(잠금 순서 3번):** 좁은 틈 costmap이 개인 main에 들어간 뒤, 그 main을 이 브랜치에 합친 트리로 돈다. 장면은 운반 왕복 · 도크(`dock_front`) · H4 장면, 각 1 ~ 3판. 장면 명령과 합격 조건은 **G4를 돌기 전에** 0.6에 커밋한다(창 3의 costmap 회귀 장면과 맞춘다).
- **그 뒤:** 결과와 원인을 보고한다. 개인 main 병합은 하지 않는다(사용자가 말할 때).

### 0.3 판 전에 알고 있는 것

- #61로 v7 지도의 도크 자리가 바뀌었다: W (1.86 → 1.887, 0.495), O (0.285, 0.882 → 0.887), P-n은 `dock_markers` 표로 계산(y 0.10 → 0.103), 앞 자리 W_F (1.83, 0.465) · O_F (0.315, 0.83). `dock_front`는 시뮬 파라미터(`fleet_params.yaml`) 기본 켬, 실물(`fleet_params_real.yaml`) 기본 끔.
- Gazebo 도킹 대역(`sim/fleet_gz_sim/fleet_gz_sim/dock_stand_in.py`)은 로봇이 도크 자리에서 0.15 m 안이면 몇 초 뒤 성공하고 로봇을 옮기지 않는다. W_F는 W에서 0.064 m라, `dock_front` 켬이면 Gazebo의 로봇은 앞 자리에 선 채 도킹 성공으로 셀 것이다(G4에서 본다).
- 개인 전용 Gazebo 세계 `sim/fleet_gz_sim/worlds/arena_v7.sdf`의 바닥 경로 그림은 옛 좌표(W x 1.86, O y 0.882)로 남아 있다. 그림뿐인지는 G2의 fleet_gz_sim 시험과 G4에서 본다.
- 팀 `run_scenarios.sh`로 돌면 대역과 개인 가짜 브리지가 둘 다 뜬다(12-10 0.3절과 같음).
- 이 PC의 WSL에는 `psycopg`가 없어 `pc/service_bridge` 시험이 세 트리 모두 돌지 못한다(12-10과 같음). DB를 쓰는 새 묶음도 같을 수 있다.

### 0.5 G5 수동 출고 헤드리스 (G5를 돌기 전에 더함)

- **왜 헤드리스인가:** 수동 출고는 관제 판단(받기 · 붙잡기 · 승인 뒤 풀기)이라 Nav2나 몸 접촉이 결과를 바꾸지 않는다. #58(C-05)과 #61(도크 S7)이 같은 파일(calls.py · drive.py · move_orders.py · robots.py)을 고쳤으므로, 바닥은 `dock_front`가 켜진 v7로 한다.
- **도구(팀 코드는 바꾸지 않음):** `scripts/manual_ship_driver.py`가 운영자 역할을 맡는다. 가짜 시나리오 옆에서 `/central/events`를 보고 `/fleet/manual_ship` · `/fleet/force_input` · `/fleet/set_lock`을 부른다. `scripts/g5.sh <경우> <도메인> [판]`은 팀 `run_scenarios.sh`의 `run_one`과 같게 대역(`board_trips_stub`, 시스템 모드 TEST)과 `pc.launch.py use_fake:=true bridge_stub:=false`를 띄우고, 운영자 역할 노드를 더해 돌린다. 판정은 `scripts/g5_check.py <결과 폴더> <경우>`가 한다. 시나리오는 `g5/scenarios/ms_<경우>.yaml`(위치 잡음 0)이다.
- **세 경우(각 1판, 도메인 34 · 35 · 36, 셋을 동시에):** 처음에는 G3 뒤에 돌리려 했으나, 종료 시각을 앞당기려고 G2 팀 트리 시험이 도는 동안 돌린다(판 전에 바꿈, 판정 기준은 그대로).

| 경우 | 시나리오 | 만드는 방법 | 운영자 입력 |
|---|---|---|---|
| 1 찬 바구니 못 뺌 | `ms_take_full`: v7, 세 대, 두 건 | `arm_ship` 강제 `swap_fail=TAKE_FULL` | 처음 `SWAP_FAILED`가 난 Pode에 1 s(벽시계) 뒤 `manual_ship`. 받으면 `swap_fail`을 지운다 |
| 2 출고 팔 락 풀림 | `ms_lock`: v7, 세 대, 한 건 | 강제 고장 없음 | 처음 `ORDER_BOUND`가 난 Pode가 담는 동안 `set_lock(arm_ship, false)`. 그 Pode의 첫 `SWAP_RETRY`나 출고 `DOCKED` + 1 s 가운데 먼저 오는 때에 `manual_ship` |
| 3 빈 바구니 못 놓음 | `ms_put_empty`: v7, 세 대, 두 건 | `arm_ship` 강제 `swap_fail=PUT_EMPTY` | 경우 1과 같음 |

- 경우 2는 설계서의 "출고 팔 ERROR" 대신 "락 풀림"으로 만든다. 가짜 출고 팔에는 오래 남는 ERROR를 거는 강제 키가 없기 때문이다(`fake_admin.SHIP_ARM_KEYS`는 `swap_fail`뿐이고, 무작위 실패 뒤 ERROR는 2 s만 보인다). 그래서 출고 팔 ERROR 쪽은 헤드리스로 확인하지 않는다.
- **판정(한 판마다, 모두 지켜야 그 칸 합격):**
  - G5-a: `manual_ship` 답이 한 번이고 `accepted=true`.
  - G5-b: `MANUAL_SHIP_DONE`이 정확히 한 번이고, 출처가 그 Pode이며, 설명이 `<그 Pode가 묶은 건> SHIPPED`이다. 경우 3은 `no order`도 맞는 것으로 본다(건이 앞서 끝 보고된 뒤라서).
  - G5-b2 경우 확인: 경우 1은 `SWAP_FAILED` 설명에 `PICK_FAILED`(강제 TAKE_FULL의 이유)가 있고 그 Pode가 묶은 건의 `ORDER_SHIPPED`가 `SWAP_FAILED` 뒤에 난다. 경우 3은 `SWAP_FAILED` 설명에 `RECOGNITION_ERROR`(강제 PUT_EMPTY의 이유)가 있고 그 건의 `ORDER_SHIPPED`가 `SWAP_FAILED`보다 먼저 난다. 경우 2는 `set_lock` 답이 `accepted=true`이다. 앞뒤는 `events.csv`의 행 순서(모니터가 받은 순서)로 본다(시각은 같을 수 있음).
  - G5-c 붙잡기: 기준 위치는 실패 사건(경우 1 · 3은 `SWAP_FAILED`, 경우 2는 첫 `SWAP_RETRY`나 출고 `DOCKED`) 시각이나 그 앞의 마지막 보고 위치다. 그때부터 `MANUAL_SHIP_DONE`까지의 보고 위치(2 Hz, 기준 포함 두 개 이상)가 기준에서 0.03 m 넘게 움직이지 않는다. 기준 위치가 없으면(실패 사건 전 보고가 없으면) 불합격이다.
  - G5-d 풀기: `MANUAL_SHIP_DONE` 뒤 60 s(시뮬) 안에 그 Pode가 붙잡힌 자리에서 0.10 m 넘게 떠난다.
  - G5-e 건 결과: 시나리오 판정의 `order_results`(모든 건 SHIPPED)와 `all_orders_finished`가 ok이고, `timed_out`이 false(모든 로봇 주차)이다.
  - G5-f 안전: `zone_holder_max` · `released_without_position_check` · `unheld_zone_pose` · `robots_isolated`(0)가 ok.
  - 기록만 하는 것: `unexpected_errors`의 코드, `SWAP_RETRY` · `SWAP_FAILED` 수, `hold_reasons`, `fifo_violations`, `robot_idle`, 시나리오 판정 전체의 PASS/FAIL. 시나리오 yaml의 `expect`에도 적었지만 G5 합격은 위 a ~ f로만 정한다.
- 불합격 칸은 같은 방식으로 한 번 더 돌린다. 같은 실패가 두 번 나면 멈추고, 원인을 찾아 보고한다.

### 0.6 G4 Gazebo (12-11 19시 사용자 지시 뒤, G4를 돌기 전에 더함)

- **규칙이 바뀜:** 사용자가 12-11 19시에 "좁은 틈 costmap이 main에 들어가기 전에는 Gazebo 금지"를 풀었다. main을 기다리지 않고 costmap 브랜치를 합친 트리로 돈다. 시연도 이 costmap으로 한다.
- **트리:** 판 전용 브랜치 `test/team-sync-g4-2026-12-11` = 이 브랜치 `bcb76d1e` + `feat/narrow-gap-costmap-2026-12-11` `0daa81e5`(충돌 없음, 합친 커밋 `4359376f`). 판을 시작하기 전에 두 가지를 이 판 브랜치에 꼭 합친다: 창 3이 고친 실행기(판 끝 SIGINT를 launch에만 보냄, 창 3이 `feat/narrow-gap-costmap-2026-12-11`에 커밋할 예정)와 이 절을 담은 팀 동기화 브랜치 끝. 둘이 없으면 판을 시작하지 않는다. 실제로 판을 돈 커밋은 결과에 적는다. 팀 동기화 브랜치(이 브랜치)에는 costmap을 합치지 않는다. WSL 빌드는 `~/gg_build/s1211/g4`이다.
- **잠금:** 무거운 작업 잠금 순서 3번. 12-11 19:2x부터 Gazebo 칸이 둘이다(칸 1 `~/ros2camp/.heavy_run.lock`, 칸 2 `~/ros2camp/.heavy_run.lock2`). 칸이 빌 때 19시 순서대로 앞 일이 잡는다. 빌드도 칸 하나를 잡는다. 잡고 놓을 때 창 1 · 창 3에 한 줄씩 알린다. 두 판이 처음 겹칠 때 실시간 비가 판 기준에 못 미치면 그 판은 무효로 다시 돌고 칸 2는 닫힌다(창 3이 알림).
- **도구:** 창 3의 costmap 회귀 도구(`results/2026-12-11/narrow_gap_costmap/scripts/`)의 장면 실행기를 그대로 쓴다. 감싸는 스크립트 `g4/g4_queue.sh`(이 브랜치)가 잡은 칸 안에서 판을 하나씩 부른다: 운반 왕복은 `g4/run_g4.sh 1 <번호>`, H4는 `h4/run_h4.sh 1 <번호>`. 판마다 바로 그 판의 판정(`judge_gz.py` 또는 `h4_judge.py`)과 `dock_check.py`를 돌리고, `g4/g4_judge.py run`이 판정 · 도크 · 시간 · 도메인(`env.txt`의 `ROS_DOMAIN_ID=86`, `run_meta.txt`의 `domain=87`)을 모아 실패 까닭을 낸다. 판정 파일이 없거나 형식이 다르면 그 판은 판정 불가이고 큐를 멈춘다. 끝에 `g4/g4_judge.py final`이 `g4_verdict.json`(G4 판정)을 쓴다. 큐는 시작 전에 칸 잠금 파일이 두 칸 가운데 하나인지, 빌드 소스가 이 절의 커밋과 고친 실행기(`044f5cac`)를 담는지, 실행기가 도메인 환경 변수와 `stop_launch`를 갖는지 확인하고, 하나라도 아니면 시작하지 않는다. 도메인은 창 3의 76 · 77과 겹치지 않게 86(운반 왕복) · 87(H4)이다(고친 실행기의 `G4_DOMAIN` · `H4_DOMAIN`). 무효 판은 그 도구 규칙대로 같은 번호로 두 번까지 다시 돈다. 세 판이 끝나면 창 3의 `regress.py`도 돌려 결과를 남긴다.
- **판 전 확인:** costmap 기준 1단계 시험(`pode_nav_config`, `fleet_core` `test_tuck.py`, `pode_peer_obstacles`, `fleet_gz_sim` 전부, `tools/test/test_real_pode.py`)을 G4 트리 빌드로 돌려 결과에 적는다. 실패가 있으면 원인을 보고, 그 실패가 Gazebo 판의 판정에 영향을 주면 판을 돌지 않는다.

| 장면 | 실행 | 판 수 | 판마다 꼭 채울 것 |
|---|---|---|---|
| 운반 왕복 | `g4/run_g4.sh`(`gz_v7` 주문 8건, 3대 cold start, `sim_dock_stub:=true`) | 3 | `judge_gz.py` 여섯 항목(12-08 · 12-10 G4와 같음): 모든 로봇 IDLE, `START_POSE_SUSPECT` 0, 행동 트리 XML 오류 0, pode_fsm 죽음 0, 출고 8/8, 접촉 0 |
| 도크(dock_front) | 운반 왕복 세 판과 H4 세 판의 `events.csv`(`dock_front`는 시뮬 기본 켬이고 v7 지도에 도킹 마커 표가 있다) | 6 | `g4/dock_check.py`: D1 WORK · OUTBOUND의 `DOCKED`마다 같은 로봇의 바로 앞 도크 사건이 `DOCK_FRONT`이고 그 앞 자리 · 도크가 정확히 W_F · W 또는 O_F · O, D2 도크 실패 0(`DOCK_FAILED`, 설명에 DOCK가 든 `GOAL_RETRY`, `DOCK_REAPPROACH`, `ROBOT_ISOLATED` 모두 0), D3 `DOCKED` WORK ≥ 8 · OUTBOUND ≥ 8 |
| H4 | `h4/run_h4.sh`(운반 2 + 청소 1, H4 켬, `cleaner_follow_wall:=false`) | 3 | 창 3 costmap 기준(`narrow_gap_costmap/criteria.md` 판정 1절 H4 줄) 그대로: 출고 8/8, `CLEAN_STUCK` 0, 벽 · 진열대 최소 틈 0 초과, 판 전체 로봇 사이 발자국 접촉 0, 모든 로봇 IDLE · pode_fsm 죽음 0, 만남이 생긴 판은 접촉 0 · 만남 최소 틈 3.4 cm 초과, 세 판 합 청소 로봇 O_IN 앞 ≤ 274.5 s |

- G4는 세 장면과 시간 항목이 모두 지켜질 때 지킨 것으로 본다. 확인된 실패 항목이 하나라도 있으면 다른 판이 판정 불가여도 G4는 못 지킨 것이다. 실패 없이 판정 불가(무효 세 번, 판정 파일 없음, 판정 못 한 항목)인 판이 있으면 G4는 판정 불가다.
- **시간 항목(창 3 기준 2절과 같은 문턱):** 운반 왕복은 판마다 마지막 출고까지(12-12 덧붙임: 실제 잣대는 `judge_gz`의 `duration_s`, 곧 주문이 끝나고 주차까지 마친 판 끝 시각이며 문턱도 같은 값에서 나왔다) ≤ 235.8 s, H4는 판마다 청소 로봇이 O_IN 앞에 선 초 ≤ 95.8 s. 넘으면 G4의 시간 항목을 못 지킨 것으로 적는다. 창 3 기준의 "옛 main 3판으로 구제"는 쓰지 않는다(판이 더 들고, 이번 비교 대상은 costmap만 바꾼 트리이기 때문). 대신 costmap만 바꾼 창 3 판(운반 왕복 224.4 · 226.6 · 223.4 s, H4 O_IN 88.0 · 82.6 · 22.1 s)과 12-10 G4(222.2 s)에 견준 표와, 늘어난 몫이 팀 #61의 도크 앞 자리 정지에서 오는지 사건 시각으로 가른 결과를 함께 적는다. 운반 왕복의 로봇 사이 최소 틈은 기록만 한다.
- 알고 있는 한계: Gazebo 도킹 대역(`dock_stand_in.py`)은 도크 자리 0.15 m 안이면 성공하고 로봇을 옮기지 않는다. 그래서 이 판은 관제 쪽 앞 자리 도킹 흐름(앞 자리에 서서 마커를 보고 Dock, 실패 · 격리 없음)만 확인하고, 마커를 보고 도크로 들어가는 몸 움직임은 확인하지 않는다.
- 멈춤: 판마다 판정하므로, 한 장면에서 같은 실패 항목(판정 항목 · 도크 항목 · 시간 항목 가운데 하나)이 두 판에서 나오면 `g4_queue.sh`가 다음 판을 돌지 않고 멈춘다. 판정 불가인 판이 나와도 멈춘다. 결과를 push하고 보고한다. 무효 판(실시간 비 미달 등)은 실패가 아니라 다시 잴 판이라, 창 3 도구 규칙대로 실행기 안에서 같은 번호로 세 번까지 돈다. 세 번 모두 무효면 판정 불가로 멈춘다.

### 0.6.1 G4 시도 기록

- **19:33 첫 시작(끊음):** 칸 1에서 판 트리 `b0f7b17a`로 시작했다가, 빌드 중에 창 3 실행기 고침(`0b81cab9`: 실행기가 신호를 받아 끝날 때도 launch에만 SIGINT, `468d3ea9`: G4 precheck가 토픽 목록 조회 실패를 놓치지 않음)을 들이려고 끊었다. 판은 하나도 돌지 않았다.
- **19:35 다시 시작(판 트리 `22d2cba0`):** 빌드 24개 통과, costmap 1단계 시험 통과(pode_nav_config 193 · fleet_core test_tuck 37 · pode_peer_obstacles 38 · fleet_gz_sim 699 · tools test_real_pode 200). 19:13에 칸 없이 돌린 빌드 · 1단계 시험은 WSL 사본이 브랜치를 받지 못해 옛 main `bb8c1697`에서 돌았으므로 쓰지 않는다.
- **운반 왕복 run1 무효(19:44:55 ~ 19:54:51):** RTF 0.857(< 0.9). 칸 2의 창 3 H4와 처음 겹친 판이었고, WSL 부하 평균이 45 ~ 58(16코어)이었다. 창 3 H4 판도 같은 때 RTF 0.85로 무효였다. 이어진 try 2는 앞 판 노드의 `/pode3/...` 토픽이 아직 보여 precheck에서 멈췄고(rc 5), 큐는 판정 불가로 끝났다(`g4/attempt1_1944/`).
- **그 뒤 규칙:** 처음 겹친 판이 RTF를 못 지켰으므로 칸 2는 닫혔다(창 3, 19:58). Gazebo는 칸 1에서 한 번에 하나만 돌고, 칸 2는 빌드 · 헤드리스 시험에만 쓴다. 셈하는 Gazebo 판이 도는 동안 칸 밖 무거운 일은 하지 않는다. 다음 G4는 잠금 순서대로 창 1(2번) 다음에 새 폴더에서 처음부터 돈다. 판 트리에는 창 3의 precheck 대기 고침(`57576cf6`, 무효 판 뒤 1분까지 precheck를 다시 봄)을 합쳤다(`06c7b325`, 제품 코드 변화 없음).
- **20:15 두 번째 시도: G4 못 지킴(원인 확인).** 판 트리 `6edc5677`(동기화 `14d81a17` + main `64e16a2c`, 창 3 실행기 고침 `57576cf6` 포함), 폴더 `~/gz_runs/s1211g4b`, 결과 `g4/attempt2_2015/`. 빌드 24개와 costmap 1단계 시험(193 · 37 · 38 · 699 · 200)은 모두 통과했다. 운반 왕복 run1(20:22 ~ 20:32, RTF 0.995, 유효)에서 Pode 셋이 차례로 격리됐다: Gazebo 도크 대역(`sim/fleet_gz_sim/fleet_gz_sim/stand_in_node.py:153-157`)이 주차 칸 P-1 · P-2 · P-3으로 온 Dock을 `is not a station`으로 거절했고, 관제는 세 번 다시 보낸 뒤 `GOAL_FAILED DOCK_FAILED` → `ROBOT_ISOLATED`로 처리했다. WORK Dock 8번과 OUTBOUND Dock 8번은 모두 성공했으므로 나르기는 끝났을 가능성이 크지만, 주차하러 가던 Pode가 모두 격리돼 시나리오가 끝나지 않았다. 실행기가 시간 상한에서 launch를 끝냈고(rc 143), summary.json · safety.json이 남지 않았다. 그래서 판정 항목 5(주문 8/8)와 항목 6(접촉 0)의 false는 기록이 없어서 나온 값이고, 주문 처리 결과나 접촉 여부를 잰 것이 아니다. G4를 못 지킨 근거는 주차 Dock 거절과 세 로봇의 격리이며(판정기의 항목 1 '모두 IDLE'은 PASS로 나왔다. 격리된 로봇도 상태는 IDLE로 보고하는 것으로 보이나 확인하지 않았다), 이는 launch.log로 확인된다. 큐는 판정 불가 판에서 멈추는 규칙대로 운반 왕복 run2 · H4를 돌지 않았다. 첫 시도(19:44, RTF 무효)의 launch.log에도 같은 거절이 9번 있어 같은 실패가 두 번 난 것으로 보고, 더 돌리지 않았다.
- **원인:** 팀 dev `acaece94`(12-10, S7-2 · S7-4)가 주차를 마커 도킹으로 바꿨다. 로봇이 입구 E-x(y 0.24)에서 남쪽 마커를 보고 서면 관제가 `Dock(P-x)`를 보내고, 실제 도킹 서버가 180° 돈 뒤 후진해 P-x(y 0.103)에 들어간다. 개인 저장소에만 있는 Gazebo 대역은 스테이션 Dock만 받고 로봇을 옮기지 않는다. 스테이션은 도크 앞 자리가 도크에서 6 cm쯤이라 대역의 허용 범위 15 cm(`dock_stand_in.py` REACH_M) 안에 들어 통과했다(run1의 WORK · OUTBOUND Dock 15번 모두 성공, 오차 5 ~ 9 cm). 주차는 Dock 자체를 거절하고, 받게 하더라도 E-x와 P-x가 0.137 m 떨어져 있어 허용 범위의 끝에 걸리며 로봇이 입구(지나가는 갈림 노드)에 남는다. 팀 공유 코드의 `sim/fake_robots/fake_robots/real_dock_wait_node.py:171-175`도 같은 이유로 주차 Dock을 거절한다(ZoneWorld 팀 PR 브랜치에서도 고치지 않았다).
- **정할 것(사용자):** 대역을 고칠 방법. 고친 뒤 G4는 새 폴더에서 처음부터, 잠금 순서에 맞춰 다시 돈다.
  - 사용자 결정(12-11 22:05, 1번 (가)): 개인 저장소의 대역이 주차 Dock을 받으면 cmd_vel로 실제로 180° 돌고 P-x로 후진한 뒤 지금 허용 범위(0.15 m)로 판정한다. 순간이동은 쓰지 않는다. 후진하는 동안 진열대 · 벽 최소 틈을 기록에 남긴다. 팀 코드는 건드리지 않는다.
  - 고침: 개인 브랜치 `fix/gz-stand-in-park-dock-2026-12-11`(끝 `1284ed4e`, origin push, 서브에이전트, Codex 3회 · 확정 결함 모두 고침). 마커 표(`acaece94`)가 동기화 브랜치에만 있어 main만으로는 효과가 없고 동기화 브랜치와 합쳐야 작동한다. 동작 기준은 늦추지 않았고(REACH_M 0.15, 30 s 안에 못 끝내면 실패), 서브에이전트가 새로 쓴 시험 두 개를 통과 전에 완화했다(옆으로 비켜 출발할 때 도착 허용 1 cm → 1 cm + 0.6·|옆 거리|, 대신 후진 중 옆 오차가 커지지 않는 검사를 더함 · 오래된 자세 시각 아래 한계 2.0 → 1.98 s).
- **23:10 세 번째 시도: 판정 불가(메모리 가드가 판을 끊음).** 판 트리 `e9fe9ae0`(동기화 `4f99bf9c` + 대역 고침 `1284ed4e`), 폴더 `~/gz_runs/s1211g4c`, 결과 `g4/attempt3_2310/`. 빌드 24개와 1단계 시험(193 · 37 · 38 · 722 · 200)은 모두 통과했다(fleet_gz_sim은 대역 시험이 늘어 699 → 722). 운반 왕복 run1(23:16:58 시작, RTF 0.997)이 23:23:14에 판 도구의 메모리 가드로 끊겼다: `watch: low memory during a run (Windows 4244 MB, WSL 8504 MB): stopping this run`(`memstop_1211_232314`). 그래서 launch rc 143, `summary.json` · `safety.json`이 없어 5 · 6번이 거짓, 도크 판정은 events.csv가 없어 판정 불가다. 판정 기준과 가드 문턱은 바꾸지 않았다.
  - 끊기기 전까지 본 것(판정에 쓰지 않음, `run1/dock_lines.txt`): WORK · OUTBOUND 도킹 넷이 모두 `DOCK_FRONT`(W_F → W, O_F → O) 뒤 `DOCKED`(오차 5 ~ 9 cm). 주차 칸 Dock 하나가 대역의 새 동작으로 성공했다: `PARK_DOCK robot=pode3 dock=P-1 ok=1 ex_cm=1.9 ey_cm=0.5 min_shelf_m=0.015 min_wall_m=0.023`. 즉 몸(반지름 0.085 m 원)이 돌고 후진하는 동안 진열대와 가장 가까울 때 1.5 cm, 벽과 2.3 cm였다. `is not a station` 거절과 격리는 없었다.
  - 메모리: 판 전 Windows 여유 11866 MB에서 판 6분 만에 4244 MB로 떨어졌다. 창 3도 오늘 19:54 · 20:31 · 23:09에 같은 가드 멈춤(판 시작 5 ~ 6분 뒤, Windows 4.2 ~ 4.4 GB)을 겪었다. 판이 없을 때 Windows 여유는 10 GB쯤이고 vmmemWSL이 7 ~ 9 GB를 쥐고 있다(WSL 안 사용 1.9 GB, 페이지 캐시 4.6 GB).
  - 고쳐 적음(23:3x, 창 3이 짚고 창 2가 guard.log로 확인): 앞의 두 시도도 판이 끝날 때 같은 감시자에 끊겼다. 첫 시도 `~/gz_runs/s1211g4/guard/memstop_1211_195436`(19:54:36, Windows 4293 MB), 두 번째 시도 `~/gz_runs/s1211g4b/guard/memstop_1211_203145`(20:31:45, Windows 4402 MB). 두 번째 시도의 launch rc 143과 `summary.json` · `safety.json` 없음은 이 멈춤 때문이다. 두 번째 시도의 "G4 못 지킴" 근거(주차 Dock 거절 · 격리 셋)는 멈춤 전에 일어난 일이라 그대로다.
  - **사용자 결정(12-11 23:29 창 3 전달, 23:4x 창 2에서 직접 "가드문턱 2기가로 낮춰"): 판 중 Windows 여유 문턱 `GZ_WATCH_WIN_MB`를 4500 → 2048 MB로 낮춘다(안전 검사 완화).** 코드 기본값(`narrow_gap_costmap/scripts/gz_guard.sh:13`)은 그대로 두고 실행 명령 환경 변수로만 준다. 판 시작 전 문턱(`GZ_MIN_WIN_MB` 10000 · `GZ_MIN_WSL_MB` 12000)과 판 중 WSL 문턱(1500)은 그대로다. 메모리 부족으로 멈춘 판은 같은 실패 두 번 판단에서 빼고 이어서 돈다(사용자 지시). G4 다시 판은 새 폴더 `~/gz_runs/s1211g4d`, 판 트리 `e9fe9ae0` 그대로.
  - 다음(처음 적은 판단, 위 고쳐 적음으로 메모리 가드 멈춤은 G4에서 세 번째다): 메모리 가드 멈춤은 G4에서 처음이므로 같은 판을 한 번 더 돈다(창 1 FollowWall 7번 뒤, 7.5번 앞, 새 폴더). 다시 같은 가드로 끊기면 멈추고 보고한다.

- **23:50 네 번째 시도(판 중 Windows 문턱 2048 MB): 운반 왕복 run1은 여섯 항목 · 도크 D1 ~ D3을 지켰지만 시간 항목을 못 지킴(256.2 s > 235.8 s), run2 메모리 가드로 판정 불가, 큐 멈춤.** 판 트리 `e9fe9ae0`, 폴더 `~/gz_runs/s1211g4d`, 결과 `g4/attempt4_2350/`. 빌드 24개와 1단계 시험(193 · 37 · 38 · 722 · 200) 통과. 23:57 판 시작 전 가드가 Windows 5523 MB < 10000으로 캐시를 비우고 60 s 기다린 뒤 통과했다.
  - run1(23:58 ~ 00:03, RTF 0.929): G4 1 ~ 6 모두 PASS(로봇 셋 IDLE, 주문 8/8 출고, pode_fsm 죽음 0, 로봇끼리 접촉 0 · 최소 간격 0.221 m), 도크 D1 ~ D3 모두 PASS(WORK 8 · OUTBOUND 8, 모두 W_F · O_F에서, 도킹 실패 · 격리 0, 최대 x 오차 8.1 cm). 주차 Dock 둘 성공: `PARK_DOCK robot=pode3 dock=P-1 ok=1 ex_cm=3.5 ey_cm=0.5 min_shelf_m=-0.003 min_wall_m=0.023`, `robot=pode1 dock=P-2 ok=1 ex_cm=-0.4 min_shelf_m=0.032 min_wall_m=0.023`. P-1의 진열대 최소 틈 −0.003 m는 몸을 반지름 0.085 m 원으로 볼 때 돌고 후진하는 동안 진열대 사각형 안으로 3 mm 들어갔다는 뜻이다(판정에 쓰지 않는 기록, 원 모형이라 실제 몸 모양과 다름). **시간 항목은 못 지켰다:** `judge_gz` 기록의 `duration_s` 256.2 s가 0.6절 시간 항목 문턱 235.8 s를 넘었다(`time:duration_s>235.8`). (0.6절과 창 3 기준은 이 값을 "마지막 출고까지"라 불렀지만, 실제로는 주문이 모두 끝나고 로봇들이 주차 조건까지 채워 판이 끝난 시각이다(`sim/fake_robots/fake_robots/outcome.py`). 문턱 235.8 s도 같은 `duration_s`(12-08 224.6 s × 1.05)에서 나왔으므로 같은 잣대로 견준 것이다. 사건 기록의 마지막 출고 시각은 239.7 s로 이것도 235.8 s를 넘는다.) (00:2x에 "판 전 기준에 없는 항목이라 판정에 넣지 않는다"고 적었던 것은 틀렸다: 0.6절은 "G4는 세 장면과 시간 항목이 모두 지켜질 때 지킨 것"이라 정했다.) costmap만 바꾼 창 3 판(224.4 · 226.6 · 223.4 s)과 12-10 G4(222.2 s)보다 30 s 남짓 길다. 늘어난 몫이 도크 앞 자리 정지 · 주차 도킹 움직임에서 오는지는 사건 시각으로 따로 가른다.
  - run2(00:04:41 시작, RTF 0.953): 00:17:48 판 중 감시자가 `Windows 2026 MB`(문턱 2048)에서 끊었다(`memstop_1212_001748`). launch rc 143, 그래서 4번(pode_fsm이 깨끗이 끝나지 않음, 죽음이 아니라 SIGINT로 끊김) · 5번 · 6번이 거짓이고 판정 불가다. 끊기기 전 주차 Dock P-1 하나 성공(`min_shelf_m=0.002`).
  - 메모리: 판 뒤 00:18 Windows 프로세스 가운데 가장 큰 것이 `VALORANT-Win64-Shipping`(작업 집합 3794 MB, 개인 5630 MB)와 `vgc`(603 MB)였다. 판 도중 Windows 여유가 떨어진 데 이것이 얼마나 몫을 했는지는 판 도중에 재지 않아 확정하지 못한다.
  - 사용자 일시정지 지시(23:5x, 창 3 전달)로 창 2는 새 판을 띄우지 않았다. run2는 지시 전에 띄운 큐가 이어서 시작한 판이다.
  - G4 판정(0.6절대로): 확인된 실패 항목(시간)이 있으므로 G4는 못 지킨 것이다. 유효하게 끝난 판은 운반 왕복 1판뿐이고 H4는 돌지 못했다.
  - 다음: 사용자 "다시 진행해"(12-12 01:06, 창 3 전달)로 01:07에 새 폴더 `~/gz_runs/s1211g4e`에서 큐를 처음부터 다시 돈다(큐는 새 폴더를 요구하고 이어 돌기를 하지 않는다). 시간 항목이 두 판에서 나오면 큐가 멈춘다.

- **01:07 다섯 번째 시도: 판 전 시험 읽기 결함으로 Gazebo 전에 창 2가 멈춤.** `g4_start.sh`의 1단계 판정이 pytest 출력의 맨 끝 줄(`tail -1`)을 읽었는데, fleet_gz_sim이 요약(722 passed) 뒤에 끝날 때 경고(`The following exception was never retrieved: cannot use Destroyable because destruction was requested`)를 한 줄 더 찍어 통과한 묶음을 실패로 셀 것이 확실했다. 같은 시험을 따로 다시 돌리면 `722 passed`, 경고 없음(드물게 나는 정리 경고). 고침 `e2d6215e` · `e3f37504`: pytest 요약 줄로 판정하고, 끝 코드가 0이 아니거나 요약 줄이 없으면 실패(Codex 2회, 둘째 결함 없음, 가짜 명령 일곱 경우로 확인). 판정을 느슨하게 하지 않았다(더 엄격해짐: 끝 코드도 본다).
- **01:20 여섯 번째 시도: G4 못 지킴(운반 왕복 두 판 모두 시간 항목 초과, 같은 실패 두 번으로 큐 멈춤).** 판 트리 `e9fe9ae0`, `g4_start.sh` `e3f37504`, 폴더 `~/gz_runs/s1211g4f`, 판 중 Windows 문턱 2048 MB, 결과 `g4/attempt6_0120/`. 1단계 시험(193 · 37 · 38 · 722 · 200, 모두 rc 0) 통과. 메모리 가드 멈춤 없음.
  - run1(RTF 1.0): 여섯 항목 PASS · 도크 D1 ~ D3 PASS, 시간(`duration_s`, 판 끝) 320.2 s > 235.8(마지막 출고 304.0 s). 주차 Dock P-1(오차 2.2 cm, 진열대 최소 틈 0.012 m) · P-2(−0.3 cm, 0.032 m) 성공. 마지막 주문 R-008이 304 s에 출고: pode2가 W 쪽에서 O_IN으로 가다 204.4 s에 `BLOCKED_WAIT stands before something on the way to O_IN`, 214.4 s `ZONE_MARKED_BLOCKED Q1->W, Q1->W_F, W->W_X, W->M_E at (1.95, 0.39) in HALL` → `REROUTE backs out to W, then another way`로 돌아갔다. R-007 → R-008 출고 간격이 88.7 s였고, 막힘 없는 run2의 R-008 출고(238.3 s)보다 65.7 s 늦었다. 무엇이 막았는지는 아직 보지 않았다.
  - run2(RTF 1.0): 여섯 항목 PASS · 도크 D1 ~ D3 PASS, 시간(판 끝) 254.3 s > 235.8(마지막 출고 238.3 s). 주차 P-1(3.3 cm, 진열대 최소 틈 **0.000 m**) · P-2(−0.4 cm, 0.031 m) 성공.
  - **시간이 늘어난 몫(0.6절이 요구한 사건 시각 가르기, `g4/time_split.md`, 도구 `g4/g4time.py` · `g4/g4dock.py`):** costmap만 바꾼 창 3 판(`~/gz_runs/ngc1211/g4/run1~3`, 224.4 · 226.6 · 223.4 s)과 견주면, 출고 간격이 평균 20.5 ~ 20.6 s에서 24.0 ~ 24.1 s(막힘 없는 판)로 늘었다. 도크 하나마다 나누면 도착 → DOCKED(대역 도킹)는 둘 다 3.1 s로 같고, **바로 앞 구간 끝 → 도크(앞 자리) 도착 구간이 WORK 1.8 ~ 2.1 → 3.5 ~ 3.6 s, OUTBOUND 5.6 ~ 6.5 → 9.2 ~ 9.8 s로 늘었다**(앞 자리에 서서 마커 쪽으로 도는 몫이 이 구간에 들지만, 구간 안의 이동 · 기다림도 함께 든다), DOCKED → 다음 구간 끝도 14.5 → 15.3 ~ 16.0 s. 마지막 출고 → 판 끝은 15.1 ~ 15.8 s → 16.0 ~ 16.5 s로 거의 같다. [추측] 막힘 없는 판의 30 s 남짓은 주로 팀 #61의 도크 앞 자리 흐름(앞 자리 접근 · 마커 쪽 돌기)에서 오는 것으로 보인다: 늘어난 구간이 바로 그 흐름이 든 구간이다. 다만 마커 쪽 돌기만 따로 재거나 구간별 증가가 전체 출고 지연에 얼마나 들어갔는지는 계산하지 않았다. 주차 도킹 움직임(앞 자리 → DOCKED P 11.4 ~ 12.1 s)도 마지막 출고 전에 다른 로봇 일과 겹쳐 돌므로(예: 여섯 번째 run2의 P-2 주차 225.7 ~ 237.6 s, 마지막 출고 238.3 s) 간접 영향을 판 끝 꼬리 비교만으로 뺄 수는 없다. 여섯 번째 run1이 run2보다 마지막 출고가 65.7 s 늦은 것은 위 막힘 · 우회 한 번 때문이다.
  - G4 판정(0.6절대로): 시간 항목의 확인된 실패가 두 판에서 나와 G4는 못 지킨 것이다. H4는 큐가 멈춰 돌지 않았다. 여섯 항목과 도크 D1 ~ D3은 유효한 운반 왕복 세 판(네 번째 run1, 여섯 번째 run1 · run2)에서 모두 지켰다.
  - 주차 칸 진열대 최소 틈(몸을 반지름 0.085 m 원으로 본 기록, 판정에 쓰지 않음): P-1은 −0.003 · 0.002 · 0.012 · 0.000 m(네 번), P-2는 0.031 ~ 0.032 m, 벽은 모두 0.023 m.

### 0.7 팀 dev H4 3판과 main 병합 조건 (12-12 02:40 사용자 지시, 판을 돌기 전에 더함)

- **사용자 결정(12-12 02:40):** G4는 시간 기준을 고쳐 다시 돌리지 않는다. 판정 "못 지킴(시간 항목)"과 기록은 그대로 둔다. 월요일 배포는 기능 항목(출고 8/8 · 접촉 0 · pode_fsm 죽음 0 · 도크 D1 ~ D3) 통과로 판단한다. 시간 문턱은 팀과 도크 앞 자리 흐름을 정리한 뒤 새 판에서 정한다.
- **장면 · 판 수:** H4 3판만(운반 2 + 청소 1, 0.6절 H4 줄 그대로). 운반 왕복은 돌지 않는다(G4 여섯 번째로 끝).
- **트리:** 판 브랜치 `test/team-sync-h4-2026-12-12` = 개인 main `a3b81e00`(좁은 틈 costmap과 창 3 실행기 · H4 판정 도구 고침 포함) + 이 브랜치 끝(이 절을 담은 커밋) + 대역 주차 고침 `fix/gz-stand-in-park-dock-2026-12-11` `1284ed4e`. 실제로 판을 돈 커밋은 결과에 적는다. 빌드 사본은 `~/gg_build/s1211/g4`, 결과 `~/gz_runs/s1212h4`, 도메인 87.
- **잠금:** 12-12 02:40 잠금 순서 1번. 창 3의 네 계열 사슬이 끝난 뒤 칸 1을 잡는다(사슬 중간에 칸이 잠깐 비어도 넣지 않는다). 잡고 놓을 때 창 1 · 창 3에 알린다.
- **판정(0.6절 그대로):** 판마다 `h4_judge.py` 항목(출고 8/8, `CLEAN_STUCK` 0, 벽 · 진열대 최소 틈 0 초과, 판 전체 로봇 사이 발자국 접촉 0, 만남이 생긴 판은 접촉 0 · 만남 최소 틈 3.4 cm 초과, 모든 로봇 IDLE · pode_fsm 죽음 0), 도크 D1 ~ D3, 시간 항목(판마다 청소 로봇 O_IN 앞 ≤ 95.8 s, 세 판 합 ≤ 274.5 s). 시간 항목이 도크 앞 자리 몫 때문에 걸려도 기준을 바꾸지 않고 그대로 판정해 보고한다. 1단계 시험도 0.6절과 같다.
- **멈춤 규칙 예외(사용자 12-12 02:5x 답):** 시간 항목(`time:*`, `h4:cleaner_o_in_sum_le_274.5`)은 판마다 판정 · 기록하지만 "같은 까닭 두 번" 멈춤 셈에서 뺀다(`g4_queue.sh`의 `TIME_NO_STOP=1`). 기능 · 안전 항목과 도크 항목은 같은 까닭 두 번이면 그대로 멈추고, 판정 불가면 멈춘다. 이 예외가 없으면 시간 항목이 두 번 걸릴 때 3판째를 돌지 못해 아래 병합 조건을 채울 수 없다.
- **main 병합 조건(사용자 미리 승인, 이 조건일 때만):** 세 판 모두 기능 · 안전 항목(위 `h4_judge.py` 항목 가운데 시간 항목을 뺀 것과 도크 D1 ~ D3)을 지킨다. 판정은 `g4/h4_merge_gate.py <R>`(끝 코드 0 = 채움)이 한다. "진열대 · 벽 틈 > 0"은 `h4_judge.py`의 벽 · 진열대 최소 틈 항목만 센다(사용자 12-12 02:5x 답). Gazebo 대역의 주차 후진 틈(`PARK_DOCK` 줄)은 우리 대역의 흉내라 병합 조건이 아니고, 직사각형 몸으로 다시 재서 보고한다. 조건을 채우면 이 브랜치(`merge/team-dev-sync-2026-12-11`)를 개인 main에 병합하고, 결과 · 보고서 · `docs/STATUS.md`를 같은 push에 넣는다. 못 채우거나 판정 불가면 병합하지 않고 보고한다. 대역 주차 고침(`1284ed4e`)은 이 병합에 넣지 않는다(release/demo-1214에 따로 합친다).
- **메모리 가드:** 기본값(판 중 Windows 4500 MB · WSL 1500 MB). 가드 멈춤 판은 실행기 규칙대로 같은 번호로 다시 돌고, 같은 실패 셈에 넣지 않는다.

### 0.7.1 H4 3판 결과 (12-12 04:13 ~ 04:48, 판정 뒤에 더함, 위 기준은 바꾸지 않음)

- 돈 트리: `test/team-sync-h4-2026-12-12` = `83d4875f5`. 빌드 `~/gg_build/s1211/g4/src`, 판 `~/gz_runs/s1212h4`, 도메인 87, 칸 1(04:13:46 잡음 · 04:48:33 놓음). 1단계 시험 모두 통과. 메모리 가드 멈춤 없음.
- 결과 사본과 원인 분석: `results/2026-12-11/team_dev_sync/h4_1212/`(`run/` = 판 기록 · 관문 json, `README.md` = 원인).

| 판 | `g4_queue` 판정 | 청소 로봇 O_IN 앞 | 벽 · 진열대 최소 틈 | 출고 |
|---|---|---|---|---|
| 1 | 사유 없음(합격) | 65.6 s | 0.0256 m | 8/8 |
| 2 | `h4:wall_shelf_gap_over_0` | 36.2 s | **0.0 m** | 8/8 |
| 3 | 판정 불가(`dock.json` 없음) | 68.4 s | 0.024 m | 8/8 |

- `h4_merge_gate.py` = **FAIL**(끝 코드 4). **병합 조건을 채우지 못해 개인 main에 병합하지 않았다.** 시간 항목은 세 판 모두 지켰다(O_IN 합 170.2 s ≤ 274.5).
- 2판 [확정]: 청소 로봇 pode3이 239.8 s에 pode1을 비켜 남쪽 진열대에 붙어 선 뒤(`CLEAN_YIELD tucks in`, (1.341, 0.278)), 265.3 s 다음 줄로 떠나며 제자리에서 −50° → −75° 돌 때 뒤 모서리가 `shelves[2]` 남쪽 면에 최대 2.0 mm 들어갔다. 붙어 서는 틈 0.03 + 반폭 0.056 = 면에서 0.086 m, 뒤 모서리 반경 0.0845 m라 계획 자리에서도 여유가 1.5 mm다. 붙어 서기 코드와 값은 개인 main과 같다(release/demo-1214에도 있음). 팀 dev 변경이 붙어 선 때 · 자리를 바꿨는지는 [추측].
- 3판 [확정]: 판 끝 확인(모든 로봇이 주차 자리에서 IDLE)이 청소 로봇의 IDLE을 못 봤다. 바퀴를 마치자마자 다음 바퀴로 떠났고 잠깐 선 자리가 P-1에서 0.151 m였다(옛 0.15 m 규칙으로도 1 mm 밖). 실행기가 시간 상한으로 판을 끊어 `events.csv` · `summary.json`이 없어 도크 판정이 불가였다. 로봇 쪽 기능 항목은 지켰다.
- 관문 도구 Codex 3회차의 확정 지적 둘(이상한 `reasons` 값 · 앞줄 JSON 오류가 있으면 실패가 판정 불가로 보임)은 고치지 않았다. 둘 다 병합하지 않는 결과는 같고, 이번 판정은 판 기록을 직접 읽어 확인했다.
- 다음에 다시 돌린다면(사용자 결정): 붙어 서기 회전 여유(틈 0.03 → 예: 0.04, 또는 떠날 때 먼저 물러나기)와 판 끝 확인(청소 로봇은 바퀴 끝 사건으로 끝을 본다)을 고친 뒤 H4 3판.

### 0.8 팀 dev H4 3판 다시 (12-12 11:45 사용자 지시 C, 판을 돌기 전에 더함)

- **목표(사용자):** 월요일 실물 배포에 팀 dev 12-11 동기화를 넣고, 합친 상태로 문제가 없게 한다.
- **판 트리:** 판 브랜치 `test/team-sync-h4b-2026-12-12` = 개인 main `a3b81e005` + 이 브랜치(아래 A 고침과 이 절 포함) + 창 1 붙어 서기 고침 `fix/clean-tuck-clear-1212`(`clean_tuck_clear_m` 0.03 → 0.05) + H4 실행기 고침 `fix/h4-runner-2026-12-12`(아래 B) + Gazebo 대역 주차 고침 `fix/gz-stand-in-park-dock-2026-12-11` `1284ed4e`. 실제로 판을 돈 커밋은 결과에 적는다. 빌드 사본 `~/gg_build/s1211/g4`, 판 `~/gz_runs/s1212h4b`, 도메인 87, 칸 1.
- **A(실물 대역 모드 주차):** `dock_front: false`일 때 주차가 Dock 없이 Nav2 길(E → P-x 후진)로 들어가게 하는 관제 고침. 헤드리스 확인 · 시험 · 실물 설정 시나리오는 A 기록에 따로 적는다. Gazebo H4는 `dock_front: true`(시뮬 기본)라 A가 동작을 바꾸지 않아야 한다.
- **잠금:** 12-12 11:45 잠금 순서 2번. 창 1의 붙어 서기 장면 5판(1번)이 끝난 뒤 칸 1을 잡는다. **창 1 5판이 불합격이면 이 판을 돌지 않고 보고한다.**
- **B(실행기 고침, 판정 기준은 그대로):**
  1. 청소 바퀴 수 1: `run_h4.sh`가 설치본 `fleet_params.yaml`에서 `clean_max_laps`만 0 → 1로 바꾼 사본을 판마다 준다(`H4_CLEAN_MAX_LAPS`, 기본 1). 청소 로봇이 첫 바퀴를 마치면 P-1에 서서 판이 스스로 끝난다. 12-12 새벽 3판의 판정 불가(둘째 바퀴로 떠나 장면이 안 끝남)를 막는다. **장면이 바뀌는 점:** 청소 로봇의 둘째 바퀴 구간이 없어진다. 판정 항목 가운데 청소 로봇 O_IN 앞 시간은 시뮬 245 s까지만 세므로 영향이 작지만, 둘째 바퀴 중의 만남 · 틈은 더 이상 보지 않는다.
  2. 칸 가드 감시자가 판 중에 멈춘 판은 무효: `run_h4.sh`가 `MEMSTOP` 줄을 적고, `h4_judge.invalid`가 `guard/guard.log`의 감시자 멈춤 줄(판 시작 ~ launch 끝)도 본다. 무효 판은 실행기 규칙대로 같은 번호로 다시 돌고 같은 실패 셈에 넣지 않는다.
- **판정(0.6 · 0.7절 그대로):** 판마다 `h4_judge.py` 항목, 도크 D1 ~ D3, 시간 항목. 시간 항목은 판정 · 기록만 하고 멈춤 셈에서 뺀다(`TIME_NO_STOP=1`).
- **더한 항목(사용자 12-12 11:45, 기준을 조이는 쪽):** 판마다 청소 로봇 O_IN 앞 시간이 **191.6 s(= 95.8 × 2)를 넘으면 막힘**으로 센다(`g4_judge.py`의 `h4:cleaner_o_in_blocked_gt_191.6`). 시간 항목이 아니라 기능 항목이므로 같은 실패 두 번 멈춤과 병합 조건에 든다. 값은 95.8 s 시간 항목과 같은 `cleaner_o_in_s`(`o_in_wait.py`, **시뮬 245 s까지만** 세고 0.1 s 단위로 반올림)다. 그래서 245 s 뒤에 O_IN 앞에 선 시간은 이 항목이 보지 못한다. 판 끝까지 서 있는 막힘은 `CLEAN_STUCK` · 모든 로봇 IDLE · 판 끝 조건이 잡는다.
- **main 병합 조건(사용자 미리 승인, 이 조건일 때만):** 유효 판 셋 모두 기능 · 안전 항목(출고 8/8, 접촉 0, `CLEAN_STUCK` 0, pode_fsm 죽음 0, 진열대 · 벽 틈 > 0, 모든 로봇 IDLE, 도크 D1 ~ D3, 위 막힘 항목)을 지킨다. 판정은 `g4/h4_merge_gate.py <R>`(끝 코드 0 = 채움). 채우면 이 브랜치(+ A) + 창 1 붙어 서기 고침을 개인 main에 병합하고(사용자 승인 범위 그대로) 결과 · 보고서 · `docs/STATUS.md`를 같은 push에 넣는다. B 실행기 고침(`fix/h4-runner-2026-12-12`, 판 도구)과 대역 주차 고침 `1284ed4e`는 main 병합에 넣지 않는다. B는 브랜치로 두고 보고에 적으며, `1284ed4e`는 release에 따로 합친다. 못 채우거나 판정 불가면 병합하지 않고 보고한다.
- **메모리 가드:** 기본값(판 중 Windows 4500 MB · WSL 1500 MB).

### 0.8.1 A 결과: 실물 대역 모드 주차 (12-12 12:4x, 헤드리스, 코드 고침 없음)

- **결론 [확정]:** 이 브랜치(7583ac14b)에서 `dock_front: false`(`fleet_params_real.yaml`)면 주차는 Dock 없이 Nav2 길(E-x → P-x 후진, `bay_in_*`)로 들어가고, Dock은 W · O(`WORK` · `OUTBOUND`)에만 간다. 실물 대역 `real_dock_wait_node`는 그 둘을 받으므로 주차가 깨지지 않는다. 사용자가 걱정한 실패(주차 Dock을 대역이 거절)는 **`dock_front: true`(기본 `fleet_params.yaml`)로 띄울 때만** 난다. 그래서 지시대로 실패가 맞을 때만 하기로 한 관제 고침은 하지 않았다.
- 코드 근거: `traffic/zone/goals.py:111-120`(`_front`가 `dock_front` 꺼짐이면 빈 값 → `_map_path`만), P-x로 가는 Dock은 `traffic/zone/drive.py`의 `_dock_from_front`(DOCK_IN 구간, 앞 자리 켜짐일 때만 생김)에서만 나간다. 기존 시험 `pc/fleet_core/test/test_zone_dock_front.py:148`(`test_with_the_switch_off_the_robot_drives_to_the_dock_and_backs_into_the_bay`)이 "주차는 후진, Dock은 WORK뿐"을 이미 고정한다.
- 헤드리스 근거(서브에이전트 실행, 기록은 WSL `~/gg_build/realpark/headless_real` · `headless_default`, 창 2가 로그를 다시 셈): `pc.launch.py use_fake:=true fake_robots:=none dock_wait_robots:="pode1 pode2 pode3" map_file:=v7` + `real_three_orders` 사본, 가짜 로봇 셋은 자체 Dock 서버 이름을 바꿔 PC 대역이 모든 Dock을 받게 함(DOCK_STUB=1과 같은 효과).
  - `params_file:=fleet_params_real.yaml`: `scenario PASS: shipped 4 … in 145 s`, 대역 거절("not a station") 0, `DOCK_FRONT` 0, 후진 주차 끝(`RETREAT_DONE`) 줄 6, 격리 0.
  - 기본 파일(`dock_front: true`): `scenario FAIL: shipped 4 … in 1800 s`, 대역 거절 9, `DOCK_FRONT` 34, 격리 15, 후진 주차 0.
- **남은 위험과 키트 고침:** `fleet_params_real.yaml`을 기본으로 읽는 launch · 스크립트가 없다. `pc.launch.py` 머리의 실물 실행 예시에도 `params_file`이 없다. launch 기본을 바꿀지는 팀 공용 파일이라 사용자 결정으로 남긴다(팀 PR 부록 4번).
  - 처음 적은 "개인 키트는 사본에 `dock_front: false`를 써서 피한다"는 release 쪽(`da6927333`의 `fleet_params.sh`, 대역 모드에서 `DOCK_FRONT=true` 거절)에만 맞았다. 이 브랜치와 main의 `tools/real_pode/transport_cleaner/fleet.sh`는 기본 파일에서 `clean_max_laps`만 바꾸고 다른 키의 변경을 거절했다. 그래서 이 동기화를 main에 넣으면 main 키트로 띄운 실물 판의 주차가 `Dock(P-x)` 거절로 깨진다(Codex 검토 [확정], 창 2가 코드로 확인).
  - 고침(이 브랜치): `fleet.sh`가 사본의 `dock_front: true`를 `false`로 바꾸고, 확인 코드가 `clean_max_laps` · `dock_front` 밖의 변경과 켜진 `dock_front`를 거절한다. 시험 `tools/real_pode/transport_cleaner/test_fleet_dock.sh`(임시 저장소 + 가짜 ros2 + 진짜 `load_params`): 고치기 전 FAIL(사본 `dock_front: true`), 고친 뒤 PASS 8/8. release를 다시 만들 때는 release의 `fleet.sh` · `fleet_params.sh`가 이 일을 하므로 충돌이 나면 release 쪽을 쓴다.
- [추측] 실물 로봇의 후진 주차(Retreat)는 개인 main과 같은 길이다. 이번에 실물로 보지는 않았다.

### 0.8.2 C를 돌지 않음 (12-12 13:1x)

- 0.8의 전제 "창 1의 붙어 서기 5판이 합격일 때만"을 채우지 못했다. 창 1 판정(`fix/clean-tuck-clear-1212` `results/2026-12-12/clean_tuck_gz/`, 판 트리 빌드 `8af297af2`, 표는 WSL `~/gz_runs/tuck1212/tuck/tuck_b_table.md`, 창 2가 표를 직접 읽어 확인): 유효 4판(1 · 2 · 3 · 5, 4판은 붙어 서기가 없어 무효). 붙어 서기 틈 · 운반 로봇 접촉 항목은 4판 모두 통과(서 있는 · 떠나는 최소 틈 0.0345 ~ 0.0686 m). 5판만 기준 (3) `CLEAN_LAPS_END`가 없어 불합격: 청소 로봇이 "cannot yield …: no place out of its way"로 집(P-1)에 세 번 갔고, 바퀴를 끝내기 전에 주문이 다 끝나 시나리오가 끝났다(진열대 · 벽 · 로봇 최소 틈 0.0399 · 0.0126 · 0.0922 m, 접촉 0).
- 사용자 11:45 지시 "창 1의 B가 떨어졌으면 C는 돌지 말고 보고"대로 **C를 돌지 않았고, 개인 main에 병합하지 않았다.** release도 다시 만들지 않았다(월요일 후보는 `release/demo-1214` `09793918e` 그대로).
- 준비해 둔 판 트리 `test/team-sync-h4b-2026-12-12`(끝 `3cbd3b46b` = main + 이 브랜치 + 창 1 고침 + H4 실행기 고침 `5a30e9c67` + `1284ed4ed`, 충돌 없음)는 push한 채 남겨 둔다. 다시 돌 때는 0.8 기준 그대로 `REQUIRE`에 이 브랜치 끝을 넣는다.

### 0.8.3 15:00 지시로 이 판을 돈다 (12-12 19:1x, 판을 돌기 전에 더함, 판정 · 병합 조건은 0.8 그대로)

- **사용자 15:00 지시 A:** 이 판을 잠금 1번으로 바로 돈다. 0.8의 전제 "창 1 5판이 불합격이면 이 판을 돌지 않는다"는 이 지시로 없어졌다. 창 1의 0.05 장면 판정 "불합격(끝 조건 빈틈, 붙어 서기 항목은 유효 4판 모두 통과)"은 0.8.2에 적은 그대로 두고, `clean_tuck_clear_m` 0.05는 판 트리에 넣은 채 돈다.
- **판 트리:** `test/team-sync-h4b-2026-12-12` = `3cbd3b46b` + 이 브랜치 끝(이 절) + 창 1 `fix/clean-tuck-clear-1212` `6f96484c8`. `8af297af2`(판 트리에 이미 있음) → `6f96484c8`은 `results/2026-12-12/clean_tuck_gz/`(5판 결과 · 판정 도구)만 바꾸므로 판 동작은 같다. 창 1이 15:00 지시 B · C로 이 브랜치 뒤에 더할 커밋(통로 끝 벽 · 청소 로봇만 plan_keep 끔)은 이 판에 없다. 빌드 사본 `~/gg_build/s1211/g4`, 판 `~/gz_runs/s1212h4b`, 도메인 87, 칸 1, `SCENES=h4`, `TIME_NO_STOP=1`, `REQUIRE`=이 절을 담은 커밋.
- **병합 조건과 범위:** 조건은 0.8 그대로(유효 판 셋 모두 기능 · 안전 항목, `g4/h4_merge_gate.py <R>` 끝 코드 0). 채우면 이 브랜치와 창 1 고침을 **판에서 돈 커밋 `6f96484c8`까지만** 개인 main에 병합한다. 그 뒤 창 1 커밋은 이 판으로 보지 않은 코드라 넣지 않는다. 실행기 고침 `5a30e9c67`과 `1284ed4ed`는 0.8대로 넣지 않는다.
- **멈춤 규칙(15:00 세 창 공통 규칙):** 판정이 떨어져도 뒤의 일(release/demo-1214b 만들기 · 회귀)은 그 결과를 받아 이어서 한다. 판 안의 큐 `g4_queue.sh`는 0.7 · 0.8 그대로 둔다: 시간 항목이 아닌 같은 사유가 두 번이면 남은 판을 돌지 않고, 판정 불가면 그 자리에서 멈춘다. 15:00 규칙은 도구 · 안전 실패가 두 번일 때만 멈추라 하므로, 기능 항목이 두 번 걸리거나 판정 불가가 한 번 나면 이 큐는 규칙보다 일찍 멈춘다. 그때에도 유효 판 셋이 모두 지켜야 하는 병합 조건은 이미 못 채우므로 병합 결정은 같고, 남은 판의 자료만 없다. 판 직전에 큐 도구를 바꾸지 않으려고 이 차이는 고치지 않았다.

### 0.8.4 H4 3판 결과 (12-12 19:13 ~ 19:45, 판정 뒤에 더함, 위 기준은 바꾸지 않음)

- 돈 트리: `test/team-sync-h4b-2026-12-12` = `f2e2149a4`(= `3cbd3b46b` + 이 브랜치 `aeb439e01` + 창 1 `6f96484c8`). 빌드 `~/gg_build/s1211/g4/src`(`.built_head` = `f2e2149a4`), 판 `~/gz_runs/s1212h4b`, 도메인 87, 칸 1(19:13:01 잡음 · 19:45:00 놓음), `REQUIRE="aeb439e01 6f96484c8 5a30e9c67 1284ed4ed"`. 빌드 24 패키지 성공. 1단계 시험 모두 통과(pode_nav_config 193 · fleet_core test_tuck 37 · pode_peer_obstacles 38 · fleet_gz_sim 722 · tools test_real_pode 200). 세 판 모두 첫 시도에 유효(`h4_judge --check` 무효 없음, MEMSTOP 없음, 가드 감시자 멈춤 줄 0). 청소 바퀴 1(`H4_CLEAN_MAX_LAPS=1`), 세 판 모두 `CLEAN_LAPS_END` 1건.
- 결과 사본: `results/2026-12-11/team_dev_sync/h4b_1212/run/`(`g4_start.log` · `g4_queue.log` · `g4_verdict.json` · `h4_judge_all.txt` · `h4_merge_gate.json`, 판마다 `g4_run.json` · `dock.json` · `judge_one.jsonl` · `run_meta.txt` · `fleet_check.json`).

| 판 | `g4_queue` 사유 | 실시간 비 | 출고 | `CLEAN_STUCK` | 벽 · 진열대 최소 틈 | 판 전체 발자국 접촉(최소 틈) | 청소 로봇 O_IN 앞 | 도크 D1 ~ D3 | 붙어 서기 | near(기록만) |
|---|---|---|---|---|---|---|---|---|---|---|
| 1 | `time:cleaner_o_in_s>95.8` | 0.997 | 8/8 | 0 | 0.0199 m | 0 (0.0493 m, pode1-pode3) | 100.4 s | PASS | 1 | 0 |
| 2 | `time:cleaner_o_in_s>95.8` | 0.993 | 8/8 | 0 | 0.0194 m | 0 (0.0271 m, pode1-pode3) | 97.3 s | PASS | 1 | 0 |
| 3 | 없음 | 0.972 | 8/8 | 0 | 0.0202 m | 0 (0.0162 m, pode1-pode3) | 83.2 s | PASS | 0 (비킬 자리 없음 2) | 1 |

- 만남(`met`)은 세 판 모두 없었다(만남 항목은 해당 없음 = 합격). 모든 로봇 IDLE · pode_fsm 죽음 0은 세 판 모두 지켰다. 막힘 항목(O_IN 앞 > 191.6 s)은 세 판 모두 걸리지 않았다.
- 시간 항목: 판마다 95.8 s를 1판 · 2판이 넘었고, 세 판 합 280.9 s > 274.5 s로 `h4:cleaner_o_in_sum_le_274.5`도 못 지켰다. 그래서 `g4_queue`의 종합은 `FAIL`(끝 코드 4)이다. 0.7 · 0.8대로 시간 항목은 판정 · 기록만 하고 멈춤 셈과 병합 조건에서 뺀다.
- `near` 1(3판)은 `h4_judge.py` 머리 주석대로 기록만 하는 항목이다(두 로봇 중심이 0.16 m보다 가까워진 횟수, 발자국 접촉이 아님). 발자국 접촉은 세 판 모두 0이다.
- **`h4_merge_gate.py ~/gz_runs/s1212h4b` = PASS(끝 코드 0, `why` 없음).** 창 2가 판 기록(판마다 `g4_run.json` · `dock.json` · `run_meta.txt` · 세 판 합 줄)을 직접 읽어 같은 결론을 확인했다. **병합 조건을 채웠으므로 0.8.3의 범위(이 브랜치 + 창 1 `fix/clean-tuck-clear-1212` `6f96484c8`까지)를 개인 main에 병합한다.** 실행기 고침 `5a30e9c67`과 `1284ed4ed`는 넣지 않는다.
- 판 전에 알던 것과 견주어: 12-12 새벽 2판의 벽 · 진열대 틈 0(붙어 선 뒤 제자리 회전)은 이번 세 판에서 나오지 않았다(붙어 서기는 1 · 2판에 1건씩, 세 판의 벽 · 진열대 최소 틈은 모두 0.0194 m 이상). 붙어 서기 틈 0.05의 창 1 판정(5판 불합격, 끝 조건 빈틈)은 0.8.2에 적은 그대로다.

## 1. 병합과 판 뒤에 더한 고침

### 1.1 병합 (02:19, `2c49c205`)

- 팀 dev `d5016ddb`를 개인 main `2c2475de`에 합쳤다. 공통 조상은 `e175296c`(12-10에 개인 main으로 들어간 #56)라 `-s ours` 단계가 필요 없었고, 충돌도 없었다. 259개 파일, +23273 / −799.
- 들어온 팀 PR(첫 부모 순): #57 C-04 · C-03 · 통신 기록 1차(7181a001), #59 로그 DB · 기록 노드(ab63030f), #61 도크 앞 자리 · 마커 도킹(acaece94), #51 CI(df23eb6c), #58 C-05 수동 출고(0b072972), #60 C-08 · C-15(2e0f2d9a), #62 C-01 ① 재시작 복구 브리지 · contract 1.8(d5016ddb).
- 자동 병합된 파일: .gitignore, AGENTS.md, CLAUDE.md, docs/개발_규칙.md, params.py, fleet_map_v7.yaml, fleet_params.yaml, fleet_params_real.yaml, test_keepout_mask.py, adapters.py, fleet_manager_node.py, test_adapters.py, test_scenario.py, tools/real_pode/README.md.

### 1.2 판 도구 고침 (판 전, 판정 기준은 그대로)

- `a058afed`: 0절 판 전 기준과 판 도구. 사슬은 이 커밋으로 02:23에 시작했다(`results/.../chain.log`의 merged).
- `e32f3332` · `50a3c6a7` · `5c3218f5`: G5 기준(0.5절)과 운영자 역할 도구, Codex 검토 세 번(1차 6건 중 4건 반영, 2차 2건 반영, 3차 "결함 없음"). G3을 다시 돈 결과로 합격시키던 것은 12-08 기준보다 느슨하다는 지적을 받아 "첫 판으로만 판정"으로 고쳤다.
- `ead8bca6`: G3 · G5도 `nice -n 10`(창 3이 잠금 1번 Gazebo를 돌리는 동안).
- `ea80e31e`: G5를 G3 뒤가 아니라 G2 팀 트리 시험과 같은 때 돌린다(종료 시각을 당기려고, 판 전).
- `ffb1219e`: `g5.sh`의 `set -u`를 뺐다. 04:19 첫 시도는 `net_ds.sh`를 읽다가 스크립트가 바로 끝나 판이 하나도 시작되지 않았다(결과 폴더에 로그 없음). 판으로 세지 않는다.
- `(다음 커밋)`: G5 시나리오를 세 대로. 04:19 둘째 시도는 시나리오에 로봇을 한두 대만 적어, `pc.launch.py`가 기본으로 띄우는 `fake_pode2` · `fake_pode3`이 `KeyError`로 죽고 관제가 세 대의 보고를 기다리며 배정하지 않았다(세 판 모두 출고 0, 사건 `ROBOT_NOT_REPORTING`). 도구 설정 실수라 판으로 세지 않는다. 결과 폴더는 덮어썼고 이 줄과 `launch.log` 요약만 남긴다.

### 1.3 원인을 찾아 고친 것 (서브에이전트, 브랜치 `fix/team-sync-followups-2026-12-11`을 이 브랜치에 fast-forward)

판정은 0절대로 `a058afed`(코드 = 병합 `2c49c205`)로 하고, 아래 고침은 판정에 넣지 않는다. 모두 "개인 쪽 파일이 팀 #61을 못 따라가 낡은 것"이다.

| 커밋 | 고친 것 | 그 고침으로 통과한 시험 |
|---|---|---|
| `7694462a` | `docs/plan_flip_2026-11-24/fleet_params_plan_split.yaml`에 팀이 더한 `dock_front: true` 줄(로더가 빠진 키를 거절) | fleet_core `test_zone_plan_split::test_the_b_params_file…` |
| `f6865ca1` | 생성기 출력으로 `sim/fleet_gz_sim/worlds/arena_v7.sdf`(바닥 경로 그림만 다름) · `maps/arena_v7_keepout.pgm` 다시 만듦. `tools/real_pode/maps/arena_v7_keepout.pgm`은 팀이 이미 같은 바이트로 바꿔 둠 | fleet_core `test_keepout_mask[v7]`, fleet_gz_sim `test_arena[v7]` · `test_arena_v7::test_v7_committed_maps…` |
| `261c0218` | `tools/test/test_real_pode.py`의 kit keepout 해시(팀 acaece94가 바꾼 파일), 주차 시작 자리를 `load_fleet_map("v7")`에서 읽기(P-n이 `nodes`에서 `dock_markers`로 옮김, y 0.103), `tools/real_pode/start.sh` 기본 자리 y 0.103, `test_step_probe`의 W→O 꺾임 기대 90° → 85°(W가 x 1.887로 옮겨 첫 줄이 약 7° 기욺, 허용 폭 ±3° 그대로) | tools/test 5건 |

- 고친 뒤 돌린 것(서브에이전트 사본, 도메인 39): fleet_core `2390 passed, 5 xfailed`, fleet_gz_sim `699 passed`, tools/test `545 passed, 1 skipped`. 느슨하게 만든 검사는 없다.
- 남은 옛 주차 y 0.10 사본(3 mm, 실패와 무관): 팀 공유 `pode/pode_fsm/pode_fsm/loc_trust_ros.py:26` · `pode/pode_fsm/launch/pode_fsm.launch.py:75`, 개인 `tools/real_pode/transport_cleaner/robots.sh:32/34`(`test_robots.sh:136`이 0.10을 기대) · `tools/real_pode/real_pode.launch.py:89` · README · 실행 안내 html. 고치지 않았다.

## 2. 결과 (판정은 `a058afed`, 코드 = 병합 `2c49c205`)

| 관문 | 판정 | 한 줄 |
|---|---|---|
| G1 빌드 | 지킴 | 세 트리 모두 `colcon build` rc 0 |
| G2 전체 시험 | **못 지킴** | 합친 트리에서만 실패 14건. 9건은 개인 쪽 낡은 파일(고침 `261c0218`), 5건은 ZoneWorld가 `dock_front` 앞 자리 도킹을 흉내 내지 못함(결정 필요) |
| G3 팀 시나리오 | 지킴 | `real_*`를 뺀 21개 모두 첫 판 `scenario PASS` |
| G5 수동 출고 | 0.5절 조건으로 지킴(한 칸은 대체) | 찬 바구니 못 뺌 · 빈 바구니 못 놓음은 a ~ f 지킴. 0.2절의 "출고 팔 ERROR"는 가짜 팔로 만들 수 없어 0.5절에서 "락 풀림"으로 바꿔 돌았고 그 칸도 지킴. 출고 팔 ERROR 자체는 확인하지 못함 |
| G4 Gazebo | 돌지 않음 | 잠금 순서 1번(좁은 틈 costmap)이 main에 들어가지 못해(창 3, 03:37) Gazebo 판을 시작하지 않는다는 12-11 규칙대로 |

### 2.1 G1 빌드

`results/2026-12-11/team_dev_sync/g2/summary_<트리>.txt` 첫 줄.

| 트리 | 커밋 | 결과 |
|---|---|---|
| main | `2c2475de` | `Summary: 22 packages finished [3min 47s]` |
| team | `d5016ddb` | `Summary: 21 packages finished [1min 14s]` |
| merged | `a058afed` | `Summary: 24 packages finished [4min 0s]` |

### 2.2 G2 전체 시험

- 사슬: 02:23 시작, merged · main 03:47, team 04:11, `shared_lane_failure` 번갈아 3판 04:17, `compare.py` 04:17(`g2/chain.log`).
- 첫 판 합계(`g2/compare.txt`): main 6687개(통과 6640 · 건너뜀 45 · 실패 2), team 4910개(4885 · 17 · 8), merged 6895개(6829 · 44 · 22).

| 묶음 | main | team | merged |
|---|---|---|---|
| central | 40 passed | 41 passed | 41 passed |
| fleet_core | 2243 passed, 5 xfailed | 2303 passed, 5 xfailed | **2 failed**, 2388 passed, 5 xfailed |
| fleet_manager | 412 passed | 391 passed | 433 passed |
| pode_fsm | 748 passed, 6 skipped | **1 failed**, 747 passed | **1 failed**, 747 passed |
| fake_robots | 1324 passed, 1 skipped, 30 xfailed | 949 passed, 3 skipped | **5 failed**, 1336 passed, 1 skipped, 30 xfailed |
| fleet_gz_sim | 699 passed | 없음 | **2 failed**, 697 passed |
| tools/test | 544 passed, 2 skipped | 없음 | **5 failed**, 540 passed, 1 skipped |
| C++ gtest | 220개 0 실패 | 62개 0 실패 | 220개 0 실패 |

- 표에 없는 merged 묶음은 모두 rc 0이다: pode_avoidance 26 · pode_compute_bench 13 · pode_nav_config 188 · pode_peer_obstacles 38 · pode_plan_keep 50 · pode_scan_filter 23 · fpcr_bench 21 · bridge_unit 25(건너뜀 1) · storyboard_tools 32 · design_tools 11 · `tools/ci` 17(팀 #51 CI, team도 17) · `test_robots.sh` 실패 0.

- 세 트리 모두 실패하거나 바탕에서도 실패해 G2에서 빼는 것(BASE-ALSO):
  - `service_bridge`(세 트리), `log_ingest` · `log_recorder` 3건 · `design_db` · `design_logdb`(바탕 team에도 있음): 모두 이 PC WSL에 `psycopg`가 없어 conftest 단계에서 끝났다(`ModuleNotFoundError: No module named 'psycopg'`). 시험 몸통이 돌지 않았으므로 고정 도메인 노드도 뜨지 않았다.
  - `pode_fsm test_ros_no_motion::test_zone_goals_give_the_same_sequences_as_fake_pode`: 팀 트리 `d5016ddb`에서도 같은 실패다(다시 돌기까지 merged 4/4 · team 4/4 · main 0/4). main에서는 통과한다. 원인은 2.5절 1번(팀 #61의 회귀).
- `shared_lane_failure` 번갈아 3판(`g2/slf_alt.out`): main · merged 모두 3/3 통과(각 56 s 안팎).
- 이름이 바뀌어 main에만 있는 6건: 팀이 이름을 바꾼 것이다. `test_the_contract_is_version_1_7` → `…_1_8`(#62), `test_v7_warns_of_two_paths_beside_a_zone_they_do_not_list` → `…four_paths…`(#61, 새 경로 `express_front` · `out_front` 두 개의 경고를 팀이 시험으로 받아들임), `test_orders_force_partial`의 "cancels" 세 건 → "parks_the_order" 등 · `test_force_ship_with_nothing_placed_cancels` → `…is_refused`(#57의 C-04 · C-03 커밋 `a264190e` · `5b7fd231`: 0개 인식 부족은 취소가 아니라 재배정 대기).
- 바탕 team에만 있는 3건(`pode_nav_config`의 MPPI 값 시험): 12-10 역동기화 때 개인 main이 MPPI L1 값으로 바꾸며 이미 갈라진 것이고, 팀이 그 뒤 이 파일을 바꾸지 않아 이번 병합과는 상관없다.

#### 합친 트리에서만 실패한 14건과 원인

| # | 시험 | 원인 | 처리 |
|---|---|---|---|
| 1 | fleet_core `test_keepout_mask[v7]` | 팀 #61이 실물 keepout 마스크를 바꿨는데 개인 전용 시뮬 마스크 `sim/fleet_gz_sim/maps/arena_v7_keepout.pgm`은 옛 것 | `f6865ca1`에서 다시 만듦 |
| 2 | fleet_core `test_zone_plan_split::test_the_b_params_file…` | 개인 전용 B 파라미터 파일에 팀이 더한 `dock_front` 키가 없음(로더가 거절) | `7694462a` |
| 3 · 4 | fleet_gz_sim `test_arena[v7]` · `test_arena_v7::test_v7_committed_maps…` | 개인 전용 Gazebo 세계 · 마스크가 생성기 출력(팀 도크 좌표)과 다름 | `f6865ca1` |
| 5 | tools/test `test_kit_map_images_are_the_pinned_measured_maps` | 팀 `acaece94`(#61)가 바꾼 kit keepout 마스크의 sha256을 개인 시험이 옛 값으로 고정 | `261c0218` |
| 6 ~ 8 | tools/test `test_no_motion_start_uses_the_robots_parking_spot[pode1 ~ 3]` | #61 뒤 P-n이 `nodes`가 아니라 `dock_markers`에서 만들어져 `KeyError: 'P-1'`, 기본 자리 y 0.10 → 0.103 | `261c0218` |
| 9 | tools/test `test_step_probe::test_planned_path_is_read_from_the_map` | W가 x 1.887로 옮겨 W→O 첫 꺾임이 85.07° | `261c0218`(기대 85° ±3°, 폭 그대로) |
| 10 ~ 13 | fake_robots `test_world_cleaner` 4건 | ZoneWorld가 `dock_front` 앞 자리 도킹을 흉내 내지 못함(2.5절 2번) | 결정 필요 |
| 14 | fake_robots `test_world_local_yield::test_with_the_real_fleet…` | 같음 | 결정 필요 |

- **다시 돌기(04:25 ~ 04:30, `g2/rerun_summary.txt` · `g2/compare2.txt`):** 14건마다 merged와 main을 번갈아 3판씩 더 돌았다. 첫 판까지 합쳐 14건 모두 merged 4/4 실패 · main 0/4 실패라 간헐 실패가 아니다. `compare.py` 판정은 `G2 FAIL`이다. BASE-ALSO 가운데 `log_recorder` 3건은 다시 돌지 않았다(`psycopg`가 없어 conftest에서 끝나므로 결과가 같음, 기준의 "실패한 시험은 번갈아 3판"에서 뺀 것). `pode_fsm` 1건은 04:30 ~ 04:36에 merged · team · main을 번갈아 3판씩 더 돌았다: merged 4/4 실패, team 4/4 실패, main 0/4 실패. 팀 트리의 실패율이 합친 트리와 같아 BASE-ALSO로 빠지고, 원인은 팀 #61이다(2.5절 1번). `compare2.txt`의 `G2 FAIL (and runs missing)`에서 "runs missing"은 다시 돌지 않은 `log_recorder` 3건뿐이다.
- 1 ~ 9는 모두 개인 전용 파일(팀 트리에 없는 시험 · 세계)이 팀 #61의 도크 좌표를 따라가지 못한 것이다. 고친 뒤(서브에이전트 사본, 도메인 39) fleet_core `2390 passed, 5 xfailed`, fleet_gz_sim `699 passed`, tools/test `545 passed, 1 skipped`, pode_fsm `1 failed, 747 passed`(실패는 BASE-ALSO 그 건)였다. 느슨하게 만든 검사는 없다.
- 10 ~ 14도 개인 전용 시험(팀 트리에 없음)이지만, 원인은 팀 공유 코드(`sim/fake_robots`의 ZoneWorld)에 있다.

#### G2 다시 판: ZoneWorld 고침 뒤 (12-11 20:03 ~ 21:02, 칸 2, 결과 `g2b/`)

- **트리:** `78e96129` = 이 브랜치 `af5d713f` + 팀 PR 브랜치 `fix/zoneworld-dock-front-2026-12-11`(`ebb2303f`) 병합(충돌 없음). 첫 G2의 깨끗한 빌드(`a058afed`) 위에 바뀐 패키지 다섯(fake_robots · fleet_core · fleet_gz_sim · pode_fsm · pode_nav_config)만 증분 빌드했다(`g2b.sh`가 바뀐 패키지가 이 다섯 안인지 검사). main · team 바탕은 바뀌지 않았으므로 첫 G2의 결과와 다시 돈 판을 그대로 쓴다. pytest는 한 번에 하나, nice 19, 도메인 33. 창 1 · 창 3의 동의를 받고, Gazebo 판(창 1 사람 모형, 창 2 G4, 창 3 Smac 2D)과 겹쳐 돌렸다. 창 1 판의 RTF는 1.00, G4 판은 0.995였다.
- **`compare.py` 판정: `G2 FAIL (and runs missing)`, 합친 트리에서만 실패 1건**(`g2b/compare_b.txt`). 그 1건은 compare가 요구하는 4판 가운데 1판만 돌았다(다시 돌기 안 함). 시험 밖에서 같은 장면(씨드 11)을 두 번 더 돌려 같은 결과를 보았지만, 시험 자체를 다시 돈 것은 아니다. 합친 트리 6903개: 통과 6851, 건너뜀 44, 실패 8. 실패 8건 가운데 7건은 바탕에서도 실패한다(`psycopg`가 없어 conftest에서 멈추는 DB 묶음 넷과 service_bridge, log_recorder 3건).
- **첫 G2의 14건은 13건이 사라졌다.** 1 ~ 9(개인 파일 고침)와 10 ~ 13(`test_world_cleaner` 4건, ZoneWorld 고침)이 통과했다. 팀 dev에서도 실패하던 pode_fsm `test_ros_no_motion::test_zone_goals_give_the_same_sequences_as_fake_pode`도 통과했다(pode_fsm 748 통과, 6 건너뜀). 그 밖의 묶음: fleet_core 2390 통과 · 5 xfailed, fleet_manager 433, fleet_gz_sim 699, pode_nav_config 188, tools/test 545 통과 · 1 건너뜀, gtest 220. `shared_lane_failure` 번갈아 3판은 main · merged 모두 3/3 통과(`g2b/slf_alt_b.out`).
- **남은 1건: 14번 `test_world_local_yield::test_with_the_real_fleet…`(개인 전용 시험, 팀 트리에 없음).** 첫 G2에서는 10 ~ 13과 같은 원인(ZoneWorld 도크 앞 자리)으로 적었으나, ZoneWorld 고침 뒤에도 실패하므로 **ZoneWorld 도크 앞 자리만으로는 설명되지 않는다**(도킹 변경이 원인에 끼었는지는 아직 모른다). 시험은 `hall_obstacle` v7 씨드 11 장면에서 pode1이 기다림 → 후진 → 다시 시도 → BLOCKED, pode3이 기다림 → BLOCKED가 되기를 기대한다. 같은 장면을 씨드 1 ~ 20(합친 트리는 1 ~ 40)으로 돌려 보니(한 판 1 ~ 5 s, 한 번에 하나):
  - main(`2c2475de`): 씨드 6 · 11 · 12 · 13 · 20에서 기대 순서가 그대로 나오고, 나머지 씨드에는 양보가 없다.
  - 합친 트리(`78e96129`): 40개 씨드 모두에서 Pode들이 WORK 대기 줄 입구 Q2로 가다 2 s씩 막히고(`BLOCKED_WAIT stands before something on the way to Q2`), 후진은 씨드 27에서 한 번만 나온다.
  - 팀 dev(`d5016ddb`, ZoneWorld 고침 전): 20개 씨드 모두 pode2가 기다림 → BLOCKED를 세 번 되풀이하고, 한 판이 5 s쯤 걸린다.
  - **원인(서브에이전트 조사, 창 2가 다시 돌려 확인): 양보 사다리의 판단이 나빠진 것은 확인되지 않았고, 시험이 고정한 장면이 바뀌었다. 다만 W_F에 선 로봇이 길을 막는 것은 #61이 새로 만든 교통 영향이므로 따로 따져야 한다.** hall_obstacle은 남쪽 통로 (1.15, 0.195)에 장애물을 10 ~ 130 s 놓는다(`world/situations.py`, main과 같음). 장애물이 남쪽 통로를 닫으면 Q2로 가는 길은 남쪽 진열대 동쪽 끝 (1.574, 0.404) 옆 하나인데, 팀 #61이 만든 W 앞 자리 W_F(1.830, 0.465)에 도킹 직전 로봇이 서 있으면 그 틈(0.263 m < 필요 0.27 m)이 닫힌다(planner `plan_around`로 확인: W_F에 로봇이 있으면 길 없음, W로 옮기면 길 있음). 막은 것이 앞쪽 로봇이 아니라서 사다리는 규칙대로 후진 없이 BLOCKED로 끝나고(`local_yield.py:159-168`), 이 일이 pode1 · pode3에 먼저 일어나 시험이 기대한 순서가 나올 수 없다. main 씨드 11의 사다리는 가운데 통로에서 pode1과 pode3이 마주친 일이었는데, 합친 트리에서는 시간이 밀려 그 마주침이 생기지 않는다. 씨드 11은 합친 트리에서 주문 6/6을 197.6 s에 끝냈다(main은 local_yield 켬 260.8 s). 이 한 판의 결과만으로 W_F 막힘의 영향이 없다고 볼 수는 없다: 남쪽 통로가 막힌 동안 W에 도킹하는 로봇이 있으면 Q2로 가는 길이 사라지므로, 남쪽 통로 장애물 · 사람 장면에서 따로 평가해야 한다(W_F의 로봇과 진열대 끝 사이 0.263 m는 헤드리스 planner가 요구하는 0.27 m에 모자란다. 실물 Nav2에서도 막히는지는 확인하지 않았다).
  - **고침(`fix/local-yield-hall-scene-2026-12-11` `57248909`를 이 브랜치에 병합):** 시험 장면을 `express_both_ends` d2 씨드 39로 옮겼다(v7 10개 상황 × 씨드 1 ~ 20에서 맞는 장면 0, d2 5개 상황 × 씨드 1 ~ 40에서 하나). 검사는 지우거나 느슨하게 하지 않았다(pode1의 기다림 → 후진 → 다시 시도 → BLOCKED, 다른 로봇의 기다림 → BLOCKED, 로봇마다 wait로 시작해 ends로 끝남). BLOCKED로 서는 로봇만 pode3에서 pode2로 바뀌었다. d2에는 dock_markers가 없어 v7 지도가 또 바뀌어도 흔들리지 않는다. 창 2가 다시 돌린 결과: 이 시험 파일 12개가 합친 트리 install로 `12 passed`, main install로 `12 passed`. Codex 검토 결함 없음.
  - **W_F 막힘 평가(사용자 결정 12-11 22:05의 7번, 결과 `results/2026-12-11/team_dev_sync/wf_block/README.md`):** 헤드리스 ZoneWorld v7, hall_obstacle 장면에서 정지 원(반지름 0.05 m) 사람을 남쪽 통로 y 0.195의 x 0.90 · 1.15 · 1.45에 10 · 30 · 60 s(x 1.15는 10 ~ 130 s도) 세움, 씨드 1 ~ 8, local_yield 켬, 합친 트리 78e96129c와 main 2c2475de6 각 80판 + 사람 없는 기준판 각 8판. 창 2가 원자료 jsonl에서 표를 다시 계산해 맞음을 확인했다.
    - [확정] 시험한 사람 자리 x 1.15(진열대 틈 x ≈ 1.10 ~ 1.22 안)와 x 1.45에서 W_F에 로봇이 서면 E-2 → Q2 가상 경로가 없던 시간이 생겼다(0.5 s 표본의 합, 사람 + WORK 도크 구역 로봇만 둔 검사라 원인을 엄밀히 가른 값도, 로봇이 실제로 기다린 시간도 아니다). 합을 W_F 도킹 112건으로 나누면 한 번에 평균 2.6 s(W_F에서 DOCKED까지 265번 모두 2.0 s), 장면 합은 사람 10 s → 2.2 ~ 2.3 s, 60 s → 7.0 ~ 7.2 s(최대 8.5), 120 s → 11.2 s(최대 13.5). main은 모든 판에서 0.
    - [확정] 사람이 틈보다 서쪽인 x 0.90일 때 W_F 몫 닫힘은 0이었다.
    - [확정] 다른 로봇을 모두 뺀 정적 검사에서는 사람이 없으면 W_F 로봇 한 대만으로 길이 닫히지 않았다(`data/gap_merged.txt`: E-1 · E-2 · E-3 출발, 장애물이 없으면 길 있음, 있으면 NO PATH). 모든 로봇을 둔 판 안의 검사에서는 사람이 떠난 직후에도 최대 6.5 s 닫힌 판이 있고(main도 같은 범위), 처음 열린 뒤 다시 닫힌 판도 있다. 지연 하나하나의 원인은 가르지 않았다.
    - [확정] 교착 없음: 160판 모두 `DEADLOCK_SEEN` 0, 주문 6/6. 모두 함께 멈춘 가장 긴 시간은 merged 12.9 s(main 같은 판도 12.9 s).
    - [확정] merged에서 Q2로 가는 BLOCKED_WAIT 가운데 다른 로봇의 W_F 도킹과 −3 ~ +1 s 안에 난 105건은 모두 다음 사건이 "base to Q1" 지시였고, 그 지시까지 평균 12 ~ 14 s, 최대 20.9 s였다(main은 같은 장면에서 W_F와 무관한 막힘 0 ~ 4건). 시각으로만 묶은 것이라 사람 유무 · 막힘 원인 · 그동안 실제로 서 있었는지는 하나씩 확인하지 않았다. [추측] 어차피 WORK가 빌 때까지 Q2에서 기다릴 로봇이라, 손해는 기다리는 자리가 Q2가 아니라 E 줄이라는 점이다.
    - [확정] 사람이 없어도 merged가 main보다 평균 5.9 s 늦다(160.8 / 154.9 s). merged에는 #61 말고도 팀 dev의 다른 바뀜이 들어 있어 원인은 가르지 않았다. [추측] 씨드 8개로는 잡음과 가를 수 없다.
    - 한계: 움직이는 사람 없음(정지 원만), 사람이 들어오는 시각 하나, 실물 Nav2 · Gazebo 미확인, 시뮬 도킹 2 s(실물 도킹이 길면 한 번의 닫힘도 길어짐), 평가한 main은 2c2475de6(지금 main 64e16a2cf 전), 합친 트리는 판정기 고침 전(I5 도크 오판은 따로 세고 교착 판단에 쓰지 않음), W_F를 옮기자는 제안은 돌려 보지 않음.
    - Codex 검토는 처음에 사용 한도로 받지 못해 서브에이전트가 직접 검토해 판단 4의 근거를 고쳤고(동어반복), 창 2가 원자료로 표를 다시 계산했다. 12-12 01:2x에 Codex 검토(1회)를 받아 확정 지적 여섯(정적 검사 범위, W_F 몫 정의, 105건 묶는 방법, 지시와 실제 이동 구별, x 1.15가 틈 안이라는 좌표 모순, 북쪽만 1 cm는 0.266 m로 모자람)을 README · 팀 글 · 이 기록에 반영했다.
  - **따로 찾은 팀 코드 결함(사용자 결정 12-11 22:05로 팀 PR 브랜치에서 고침, 아래 끝 줄):** ZoneWorld 판정기 `sim/fake_robots/fake_robots/world/invariants.py:49`(팀 dev 46행)는 pass 지점이 있는 구역을 갈림목으로 본다. 팀 #61의 앞 자리 W_F · O_F가 kind pass로 WORK_DOCK · OUT_DOCK 안에 있어, 도크에 도킹해 선 로봇이 5번 규칙(갈림목에 서 있음)에 걸린다. 합친 트리에서 hall_obstacle v7 씨드 11은 local_yield를 켜든 끄든 `I5_STANDING … pode1 stands in WORK_DOCK since 30.3` 같은 실패를 낸다(main은 실패 없음 · `DEADLOCK_SEEN x1`). 같은 #61이 `store_situations.py:45`에서는 `site.front_only`를 빼 두었는데 invariants에는 그 처리가 없다. 팀 dev 트리에도 같은 줄이 있으므로 팀 PR 거리다.
    - 고침: 팀 PR 브랜치 `fix/zoneworld-dock-front-2026-12-11`의 `1eb7aa53`(시험 `5494c58f` · `b76b9114` · `b4964008`, 끝 `b4964008`, origin push). `invariants.py`가 `store_situations.py:45`와 같은 `site.front_only` 목록의 노드만 빼고 갈림목을 정한다. 시험: 도크 · 앞 자리에 선 로봇은 I5 아님, 진짜 갈림목(W_X)은 여전히 I5(같은 구역에 앞 자리를 더한 지도에서도), hall_obstacle v7 씨드 11에 도크 구역 I5 없음. 고치기 전 `2 failed, 14 passed` → 고친 뒤 `16 passed`(창 2가 WSL 사본에서 다시 돌려 확인). fake_robots `960 passed, 3 skipped`, pode_fsm `748 passed, 6 skipped`(서브에이전트, 칸 2). Codex 2회, 둘째 결함 없음. 느슨하게 만든 검사는 사용자가 정한 범위(도크 앞 자리를 갈림목에서 뺌) 밖에는 없다.

### 2.3 G3 팀 시나리오 (04:17 ~ 04:25, `g3/run.log`)

`tools/sim/run_scenarios.sh -j 3 -d 100`. 시나리오 폴더의 23개 가운데 `real_two_orders` · `real_three_orders`를 뺀 21개가 모두 첫 판 `scenario PASS`라 다시 돈 것이 없다.

| 시나리오 | 결과 | 시나리오 | 결과 |
|---|---|---|---|
| arm_fault | 출고 1 · 부분 1 / 2, 121 s | force_pode_error | 출고 1 / 3, 600 s |
| auto_isolation | 4 / 4, 251 s | force_swap_fail | 1 / 1, 600 s |
| basic_orders | 6 / 6, 229 s | force_unknown_key | 2 / 2, 116 s |
| blocked_lane | 6 / 6, 264 s | operator_abort | 출고 1 · 부분 2 / 4, 129 s |
| dock_fail_isolation | 출고 3 · 보류 1 / 4, 400 s | operator_recovery | 4 / 4, 324 s |
| dock_fail_retry | 4 / 4, 207 s | order_burst | 10 / 10, 362 s |
| dock_front_fail_retry (#61) | 1 / 1, 81 s | reinstate | 7 / 7, 361 s |
| dock_front_orders (#61) | 4 / 4, 142 s | shared_lane_failure | 6 / 6, 243 s |
| force_arm_error | 출고 1 · 부분 1 / 2, 134 s | stock_shortage | 출고 2 · 부분 2 / 7, 187 s |
| force_nav_fail_2 | 3 / 3, 140 s | stuck_robot | 2 / 6, 400 s |
| force_nav_fail_3 | 3 / 3, 154 s | | |

- 출고 수가 건 수보다 적은 시나리오는 시나리오의 `expect`가 그렇게 정한 것이다(판정 PASS).

### 2.4 G5 수동 출고 (04:23, 결과 `g5/<경우>-1/`)

| 경우 | a 받음 | b 끝남 한 번 | b2 경우 확인 | c 붙잡기 | d 풀기 | e · f |
|---|---|---|---|---|---|---|
| 1 찬 바구니 못 뺌 | `O-001 SHIPPED` | 60.1 s pode3 `O-001 SHIPPED` | `SWAP_FAILED` 54.9 s `PICK_FAILED`, `ORDER_SHIPPED` 60.2 s(뒤) | 0.000 m, 54.9 ~ 60.1 s, 표본 10 | 0.79 m | 2 / 2 출고, 격리 0 |
| 2 출고 팔 락 풀림 | `O-001 SHIPPED` | 50.4 s pode3 | `set_lock` 받음 | 0.000 m, 49.9 ~ 50.4 s, 표본 2 | 0.85 m | 1 / 1 출고, 격리 0 |
| 3 빈 바구니 못 놓음 | `no order` | 75.4 s pode3 `no order` | `SWAP_FAILED` 70.2 s `RECOGNITION_ERROR`, `ORDER_SHIPPED` 57.9 s(앞) | 0.000 m, 70.2 ~ 75.4 s, 표본 10 | 0.79 m | 2 / 2 출고, 격리 0 |

- 기록만: 세 경우 모두 `unexpected_errors` 0, 경우 1 · 3은 `SWAP_RETRY` 2 · `SWAP_FAILED` 1, `hold_reasons` 없음, 시나리오 판정 PASS.
- 경우 1에서 수동 출고 앞에 `ORDER_HELD … hold_reason=ARM_FAULT placed=A:1`이 났다. 설계대로 운반 건은 보류로 갔다가 수동 출고로 끝났다.
- 경우 2는 첫 `SWAP_RETRY`(`REJECTED`, 락이 풀린 팔이 거절) 0.3 s 뒤에 수동 출고를 받아, 붙잡힌 시간이 짧다(표본 2개, 기준 최소).
- 판 전에 판으로 세지 않은 시도 둘(1.2절): `set -u`로 시작하지 못함, 시나리오에 로봇을 한두 대만 적어 나머지 가짜 Pode가 죽음.
- 확인하지 못한 것: 설계서의 "출고 팔 ERROR" 경우는 가짜 팔에 오래 남는 ERROR 키가 없어 헤드리스로 만들 수 없었다(0.5절).

### 2.5 팀 PR 거리 (사용자가 낸다, 이 브랜치는 팀 코드를 고치지 않음)

1. **팀 #61 회귀: pode_fsm 무동작 Dock이 가짜 Pode와 갈라짐.** 팀 dev `d5016ddb`에서도 실패한다.
   - #61이 가짜 Pode Dock을 바꿨다(`sim/fake_robots/fake_robots/fake_pode_node.py:254-285` `_dock_way` · `_dock_step`). 이제 도크 5 cm 안이거나 앞 자리 5 cm · 15° 안일 때만 성공하고, 그 밖이면 `dock_blind`로 실패한다.
   - 시험 `pode/pode_fsm/test/test_ros_no_motion.py:315`는 P-1 근처에서 `Dock(dock_id="WORK")`를 보낸다. 무동작 pode_fsm(`pode_fsm/no_motion.py`, 자리와 상관없이 3 s 뒤 성공)은 `['IDLE','DOCKING','DOCKED']`이고 결과 True, 가짜 Pode는 `['IDLE','DOCKING','IDLE']`이고 결과 False다(`test_ros_no_motion.py:377`).
   - 고칠 방향 후보: (a) 시험이 W_F로 가서 동쪽을 본 뒤 Dock을 보낸다. 두 쪽 모두 성공하는 흐름이 된다. (b) 무동작 pode_fsm에도 앞 자리 · 마커 확인을 넣는다(동작이 바뀜). (c) 차이로 적고 시험에서 뺀다(검사를 빼는 것이라 느슨해짐).
2. **ZoneWorld(헤드리스 세계)가 `dock_front` 앞 자리 도킹을 흉내 내지 못함.** 팀 공유 코드 `sim/fake_robots/fake_robots/world/apply.py:27` `DOCK_NEAR_M = 0.05`(:179에서 도크 지점과의 거리로 도킹 명령을 받음).
   - `dock_front` 켬(시뮬 기본, #61)이면 관제는 W에서 0.064 m 떨어진 W_F에서 Dock을 보낸다. ZoneWorld는 0.05 m 밖이라 거절하고, Dock 실패 세 번 뒤 로봇이 격리돼 주문이 끝나지 않는다.
   - 개인 전용 시험 5건(2.2절 10 ~ 14)이 이것으로 실패한다. 팀 트리의 fake_robots 시험(949 passed)에서는 이 빈틈으로 실패한 것이 없었다. 팀 시험이 이 경로를 도는지는 확인하지 않았다. 증거: 같은 시험을 `dock_front: false`로 돌리면 주문이 끝나고, 모든 world 시험에서 끄는 플러그인으로 돌리면 25건이 통과했다(서브에이전트 1차).
   - 고칠 방향 후보: (a) ZoneWorld의 DockRun에 앞 자리 도킹(앞 자리 근처면 받아 도크로 옮김)을 넣는다(팀 PR, 헤드리스가 실물 흐름을 따름). (b) 개인 world 시험만 `dock_front=False`로 돈다(적용 범위가 줄어듦).
3. **옛 주차 y 0.10 사본(3 mm, 실패와 무관):** 팀 공유 `pode/pode_fsm/pode_fsm/loc_trust_ros.py:26` · `pode/pode_fsm/launch/pode_fsm.launch.py:75`. 개인 쪽 `tools/real_pode/transport_cleaner/robots.sh:32/34`(`test_robots.sh:136`이 0.10을 기대) · `tools/real_pode/real_pode.launch.py:89` · README · 실행 안내 html도 남았다.

### 2.6 하지 않은 것

- G4 Gazebo(운반 왕복 · 도크 · H4 장면): 잠금 순서 1번 좁은 틈 costmap이 H4 3회차의 "pode_fsm 죽음 0" 판 전 조건을 못 지켜 main에 들어가지 못했다(창 3, 03:37, 사용자 결정 대기). 12-11 규칙("좁은 틈 costmap이 main에 들어가기 전에는 Gazebo 판을 시작하지 않는다")대로 돌지 않았다. 0.6절 판 전 기준도 쓰지 않았다. G4를 돌 때는 창 3의 a1 기본값이 main에 없다는 것도 맞춰야 한다.
- 개인 main 병합, 팀 PR, 실물 · 배포: 하지 않았다.
