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
| 1 찬 바구니 못 뺌 | `ms_take_full`: v7, 두 대, 두 건 | `arm_ship` 강제 `swap_fail=TAKE_FULL` | 처음 `SWAP_FAILED`가 난 Pode에 1 s(벽시계) 뒤 `manual_ship`. 받으면 `swap_fail`을 지운다 |
| 2 출고 팔 락 풀림 | `ms_lock`: v7, 한 대, 한 건 | 강제 고장 없음 | 처음 `ORDER_BOUND`가 난 Pode가 담는 동안 `set_lock(arm_ship, false)`. 그 Pode의 첫 `SWAP_RETRY`나 출고 `DOCKED` + 1 s 가운데 먼저 오는 때에 `manual_ship` |
| 3 빈 바구니 못 놓음 | `ms_put_empty`: v7, 두 대, 두 건 | `arm_ship` 강제 `swap_fail=PUT_EMPTY` | 경우 1과 같음 |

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
