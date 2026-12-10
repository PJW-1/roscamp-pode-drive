# 팀 dev 동기화: 최신 팀 dev → 개인 main (2026-12-08 밤, 집 PC)

- 지시(12-08 밤 계획 세션 "[집 1208 밤] main 정리 + 팀 dev 동기화"): 1) 개인 main을 `ab591b4f`로 올림, 2) 12-07 2단계 방식으로 최신 팀 dev를 개인 main에 합침(G1 ~ G4를 모두 채우면 개인 main에 fast-forward), 3) 개인 main → 팀 dev PR(만들기만).
- 1) 끝: `origin/main`이 `ab591b4f`의 조상임을 `git merge-base --is-ancestor`로 확인한 뒤 `git push origin ab591b4f:main`(`97d5d189..ab591b4f`, fast-forward).
- 작업 브랜치 `merge/team-dev-sync-2026-12-08`(바탕 `ab591b4f`), 작업 폴더 `C:\Users\pjw\ros2camp\wt\sync-1208`.
- 이 세션은 로봇 접속 · 배포, Drive · Jira를 건드리지 않는다. 팀 저장소는 3)의 새 브랜치에만 push한다.
- 표시: [확정] = 이 세션이 명령이나 파일로 직접 확인. [전달] = 앞 보고서의 값을 옮김.

## 0. 판 전 기준 (시험 전에 커밋, 결과를 본 뒤 바꾸지 않음)

판 도구는 `results/2026-12-08/team_dev_sync/scripts/`에 이 절과 같은 커밋으로 둔다.

### 0.1 비교 대상과 환경

| 트리 | 커밋 | 쓰임 |
|---|---|---|
| main | `ab591b4f` (개인 main) | G2 바탕 |
| team | `babd0e6` (팀 `dev`, 12-08 20:37. 지시의 `2cfa08f` 뒤 팀원 ArUco 주차 1커밋) | G2 바탕 |
| merged | 합친 트리 판이 시작할 때의 이 브랜치 끝. 코드는 병합 커밋 `77d65364`에 0.7의 시험 사본 지움 하나를 더한 것(판 도구 · 이 문서 커밋은 코드를 바꾸지 않음). 실제로 복사한 커밋은 결과에 적는다 | G1 ~ G4 |

- 같은 PC(집, WSL2 Ubuntu 24.04, 16코어, 메모리 16 GB, RTX 3080)에서 세 트리를 같은 스크립트로 돈다. 트리마다 `.git`을 뺀 사본 `~/gg_build/s1208/<트리>/src`를 깨끗이 빌드한다(`install`이 사본 안에 생겨 팀 `run_scenarios.sh`가 그대로 돈다).
- ROS: 모든 실행에 `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`. 시험 도메인 main 61 · team 62 · merged 63. 코드에 도메인을 고정한 묶음은 잠금으로 트리 사이에서 한 번에 하나만 돈다: fleet_manager(50 ~ 59 · 56)는 `~/.fleet_manager_tests.lock`, service_bridge(94) · fleet_gz_sim(42 · 44 · 97) · tools/test는 `~/.s1208_pinned.lock`. 실물 도메인 6, 브리지 시험 93 · 94와 겹치는 도메인은 쓰지 않는다. G3은 100 ~ 110, G4는 72.
- 시험은 한 번에 두 트리까지 돌린다. Gazebo(G4)는 시험이 다 끝난 뒤 혼자, 무거운 실행 잠금(`C:\Users\pjw\ros2camp\.heavy_run.lock`) 안에서 12-07 메모리 안전장치(`gz_guard.sh`, 판 앞 여유 메모리 WSL 12000 MB · Windows 10000 MB, 판 중 감시, 판 뒤 판 프로세스 정리)를 켜고 돈다.

### 0.2 G1 전체 빌드

- `colcon build`(사본의 모든 패키지)가 종료 코드 0이고 실패 패키지 0이면 지킴.

### 0.3 G2 전체 시험: 합친 트리에서만 실패하는 시험 0

- 시험 범위(세 트리 같음, 트리에 없는 묶음은 건너뜀): pytest 묶음 `pc/central` · `pc/fleet_core` · `pc/fleet_manager` · `pc/service_bridge` · `pode/pode_avoidance` · `pode/pode_compute_bench` · `pode/pode_fsm` · `pode/pode_nav_config` · `pode/pode_peer_obstacles` · `pode/pode_plan_keep` · `pode/pode_scan_filter` · `sim/fake_robots` · `sim/fleet_gz_sim` · `tools/test` · `tools/fpcr_bench` · `tests/service_bridge/unit` · `design/storyboard_tools/tests` · `design/tools/tests`, `tools/real_pode/transport_cleaner/test_robots.sh`, C++ gtest가 있는 CMake 패키지(`pode_follow_wall` · `pode_timing_shim` · `pode_rl_controller` · `pode_compute_bench`, `colcon test`).
- 뺀 것: `design/db/tests`(PostgreSQL `IFP_PG_DSN`이 있어야 돈다. 이 PC에 없음. 팀 dev와 합친 트리의 파일이 같다), `docs/*` · `learning/*` 아래 실험 기록 시험(12-07 판정 범위에도 없음).
- 시험 이름 = 묶음 + junit classname + name(`compare.py`). 합친 트리의 실패(failure · error)마다 그 이름을 가진 바탕 트리의 결과를 본다.
- 판정 규칙(0.7의 판 전 고침을 넣은 판):
  1. 합친 트리 전체 판에서 실패한 시험은 그 시험만 다시 3판씩 돈다(`rerun.sh`). 합친 트리와 그 시험이 있는 바탕 트리를 번갈아 돈다. xml 없이 종료 코드만 0이 아닌 묶음(시간 초과 · 기동 실패 · 셸 시험 실패)은 그 묶음 전체를 실패 한 번으로 센다.
  2. 합친 트리 실패율 k/n(전체 판 + 다시 돈 판)과 그 시험이 있는 바탕 트리의 실패율을 견준다. 어느 바탕 트리의 실패율이 합친 트리 실패율 이상이면 "바탕에서도 실패"로 보고 G2 판정에서 뺀다. 그렇지 않으면, 합친 트리에서 한 번만 실패했어도 "합친 트리에서만 실패"다(예: 바탕 1/4 · 합친 4/4는 합친 트리에서만 실패). 바탕에 없는 시험(합친 트리에만 있음)이 실패하면 "합친 트리에서만 실패"다.
  3. `shared_lane_failure`(fleet_manager 시나리오 시험)는 전체 판 결과와 상관없이 12-07처럼 바탕 main과 번갈아 3판씩 더 돈다(`slf_alt.sh`). 위 2와 같은 규칙으로 본다.
  4. "합친 트리에서만 실패" 0이면 지킴. 판정은 `compare.py`(전체 판 xml · 묶음 종료 코드 · `rerun/` · `slf_alt/`를 함께 읽음)가 낸다.
- 함께 적기만: 바탕에는 있는데 합친 트리에 없는 시험(지운 시험) 목록.

### 0.4 G3 팀 `tools/sim/run_scenarios.sh`

- 합친 트리 빌드에서 `tools/sim/run_scenarios.sh -j 3 -d 100 <결과>`를 한 번 돈다(시나리오를 주지 않아 `real_*`를 뺀 11개 전부: arm_fault · auto_isolation · basic_orders · blocked_lane · operator_abort · operator_recovery · order_burst · reinstate · shared_lane_failure · stock_shortage · stuck_robot).
- `summary.txt`의 11줄이 모두 `scenario PASS`이면 지킴. 다시 돌리지 않는다. 실패하면 원인을 보려고 팀 dev 빌드에서 같은 시나리오를 돌릴 수 있지만 판정은 바뀌지 않는다.

### 0.5 G4 Gazebo 1판

- 명령: `ros2 launch fleet_gz_sim gz.launch.py layout:=v7 scenario:=gz_v7 sim_dock_stub:=true gui:=false rviz:=none result_dir:=<판 폴더>`. 그 밖의 인자는 주지 않는다(가짜 브리지 대역 켬, pode_fsm 시작 자리 확인 기본 켬, 관제 기본 `fleet_params.yaml`). v7 3대 cold start.
- 환경: 도메인 72 LOCALHOST, 고유 `GZ_PARTITION`, `GALLIUM_DRIVER=d3d12`. 판 앞 `ros2 topic list`가 `/parameter_events` · `/rosout` 밖의 토픽을 보이면 돌지 않는다.
- 합격(모두, `judge_gz.py`):
  1. 3대 모두 IDLE(`all robots IDLE: ['pode1', 'pode2', 'pode3']`).
  2. 헛경보 0: `START_POSE_SUSPECT` 0줄.
  3. `Error loading XML` 0줄.
  4. pode_fsm 죽음 0(`[pode_fsm_node-N]: process has died` 줄 없음).
  5. 주문 8/8: `summary.json` `all_orders_finished` 참, `orders_shipped` 8, `orders_partial` 0, `orders_held` 0.
  6. 접촉 0: `safety.json` `near` 0(두 로봇이 몸 반지름 두 배보다 가까워진 횟수), 그리고 `min_gap_m`이 있음(로봇 사이 거리를 실제로 쟀음).
- 버리는 판: 실시간 비(`fleet_check.json`) < 0.9이거나 없음(`judge_gz.py`가 `G4 INVALID`, 종료 코드 2), 같은 도메인의 남의 프로세스, 메모리 안전장치 멈춤처럼 환경 때문에 판정할 수 없으면 무효로 적고 한 번 다시 돈다. 같은 환경 문제가 두 번이면 멈춘다.
- 적기만: `early`, 최소 간격, 주문 완료 시각, 실시간 비, 정지 횟수, keepout 깊이, launch 종료 코드(판 끝 Nav2 컨테이너 내림으로 1이 나올 수 있음).

- 도구의 한계(Codex 3회차, 같은 변경의 세 번째 고침-검토라 도구는 더 고치지 않고 판정 때 손으로 확인한다):
  1. xml 없는 묶음 실패(`<run>` 키)는 `compare.py`가 다시 돈 횟수를 요구하지 않는다. 이런 실패는 로그를 직접 보고, 환경 탓(예: 모듈 없음)으로 늘 같은 경우가 아니면 손으로 3번 다시 돈다.
  2. `compare.py`는 `rerun/` 안의 모든 xml을 센다. `rerun/`은 이번 판에서 처음 만들고 지우지 않으며, 다시 돈 번호는 시험마다 다르게 준다(같은 묶음의 시험 둘을 같은 번호로 돌면 앞 결과가 덮인다).
  3. `shared_lane_failure` 횟수는 건너뜀(skip)도 센다. 판정 때 네 판 모두 통과 · 실패로 끝났는지 본다.
  4. `rerun.sh`의 gtest 길은 `colcon test` 종료 코드가 `colcon test-result`에 덮인다. gtest를 다시 돌면 로그를 직접 본다.
  5. `gz1.sh`는 판 번호를 인자로 받고 잠금 전에 그 폴더를 지운다. 같은 번호를 동시에 띄우지 않고, 번호 말고 다른 값을 주지 않는다.

### 0.6 그 뒤

- G1 ~ G4를 모두 채우면 개인 `main`을 이 브랜치 끝으로 fast-forward한다(사용자 허락). 하나라도 못 채우면 이 브랜치만 push하고 멈춘다(3) 팀 PR도 하지 않음).

### 0.7 판 전 고침 (2026-12-08 21:42, 어떤 시험 결과도 보기 전)

판 차례는 21:37에 시작했고(바탕 두 트리 빌드 · 시험 중), 합친 트리 판은 아직 시작하지 않았다. Codex 검토(1회)의 지적을 확인해 고쳤다. 모두 기준을 조이는 쪽이다.

| 지적 | 고침 |
|---|---|
| 자동 병합이 `test_params_validate.py`에 `clean_wait_run_mode` 시험 두 함수를 한 번 더 넣었다(363 · 367행과 같은 내용이 파일 끝에) [확정] | 뒤의 사본을 지움. 병합으로 바뀐 Python 파일 전체에 같은 이름의 정의 검사(AST) → 0건 |
| `compare.py`가 xml이 없는 실패 묶음(시간 초과 · 셸 시험 · gtest 종료 코드)을 세지 않는다 [확정] | `summary.txt` 종료 코드를 함께 읽어 실패 한 번으로 셈. `done` 줄이 없으면 실패 |
| 다시 돈 판 · `slf_alt` 판이 판정 도구에 들어가지 않는다 [확정] | `rerun.sh`를 더하고 `compare.py`가 `rerun/` · `slf_alt/`를 함께 읽음 |
| "바탕에서 한 번이라도 실패하면 뺌"은 바탕 간헐 실패가 합친 트리의 늘 나는 실패를 가린다 [확정] | 0.3 규칙 2를 실패율 비교로 바꿈 |
| G4 판정기가 실시간 비 < 0.9를 무효로 하지 않고, `near`만 봐서 잰 자료가 없어도 접촉 0이 된다 [확정] | `judge_gz.py`: 실시간 비 < 0.9 또는 없으면 `G4 INVALID`(종료 코드 2), 접촉 0은 `min_gap_m`이 있을 때만 |
| `gz1.sh` · `scen.sh`가 판정 · 실행기의 종료 코드를 넘기지 않는다 [확정] | 종료 코드를 넘김 |
| `full_tests.sh`가 적은 커밋과 실제 복사한 트리가 같은지 보지 않는다 [확정] | 지금 도는 스크립트라 고치지 않았다(돌고 있는 bash 스크립트를 고치면 실행이 깨질 수 있음). 판 뒤 사본을 그 커밋의 `git archive`와 견주어 같음을 확인하고 결과에 적는다 |
| `full_tests.sh`의 `colcon test` 종료 코드가 `colcon test-result`에 덮인다 [확정] | 위와 같은 까닭으로 고치지 않음. gtest는 `test-result` 종료 코드(실패가 있으면 0이 아님)와 gtest xml로 본다 |
| 2회차(재검토): 미완료 판이 바탕과 견주어 면제될 수 있다 · 다시 돈 횟수를 보지 않는다 · xml 없는 실패의 키에 종료 코드가 들어가 같은 묶음끼리 안 맞는다 · gtest를 다시 돌 수 없다 · Gazebo 같은 번호 판 폴더에 옛 결과가 남는다 [확정] | `compare.py`: `done` 없는 전체 판과 다시 돈 판 4번(전체 1 + 3) 미만은 면제하지 않고 `G2 CANNOT JUDGE YET`, xml 없는 실패 키는 묶음 이름만. `fix_xml.py`: 다시 돈 판이 xml을 못 쓰거나 종료 코드가 0 · 1이 아니면 그 시험 이름으로 실패를 적음(`rerun.sh` · `slf_alt.sh`). `rerun.sh`가 gtest(패키지 `colcon test`)를 돎. `gz1.sh`가 판 폴더를 비우고 시작 |

## 1. 병합 커밋과 충돌

| 커밋 | 내용 |
|---|---|
| `89b170b8` | `origin/merge/main-2026-12-07-1.5`(`810db0fc`, 12-07 2단계 + 구역 놓기 고침 재판정)를 `--no-ff`로 합침. `ab591b4f`가 `810db0fc`의 조상이라 충돌 없음, 트리는 `810db0fc`와 같다 [확정] |
| `77d65364` | 팀 `dev` `babd0e6`을 합침. 공통 조상 `3d0e0db`(12-05 1.5 병합 때 들어온 팀 커밋) [확정: `git merge-base`] |

- 팀 쪽 변경(`3d0e0db..babd0e6`): PR #36(contract 1.5 병합) · #37(개인 레포 동기화 `6bc5fb88`) · #38(ArUco 주차) · #39(보류 · 담은 것 0개 강제 처리 취소 Q-27, 연동 시험 결과) · #40(5회차 결정 문서), 팀원 업로드 · 지움, ArUco 주차 고침 2커밋. 105개 파일.
- 충돌 21개. [확정] 모두 팀 쪽에서는 #37(`6bc5fb88`, PJW-1)만 고친 파일이고 팀원이 고친 줄은 없다(`git log 3d0e0db..team/dev -- <파일>`).

| 파일 | 풀이 | 근거 |
|---|---|---|
| `traffic/zone/base.py` · `calls.py` · `cleaning.py` · `order_answers.py` · `robots.py`, `test_zone_clean_plan.py` · `test_zone_cleaning.py`, `pode_fsm.launch.py` · `params_ros.py` · `test_launch.py`, `transport_cleaner/` 6개(README · conf.sh · fleet.sh · md5_check.sh · robots.sh · test_robots.sh) | 개인 판 | 팀 판 blob이 개인 이력에 그대로 있다(옛 판): `54c2e4ba` · `2e1a4d3c` · `97f5ac55` · `032612d6` · `2347527c` · `53063500` · `1da64ba9` |
| `fleet_params.yaml` | 개인 판 | 팀이 더한 줄(H4 키 3개 · clean_max_laps · clean_wait_run_mode)이 개인 판에 모두 있다. 다른 줄은 battery 주석 하나인데, 개인 판이 고친 뒤의 문구다 |
| `test_node_wiring.py` | 개인 판 | 개인 판에만 시험이 더 있고, 팀 판과 다른 줄은 import 범위뿐이다 |
| `sim/fake_robots/.../world/nav_goal.py` | 개인 판 | 팀이 더한 `plans` 셈이 개인 판에 있고, 개인 판은 청소 로봇 캡슐 피하기가 더 있다 |
| `common/params.py` · `test_params_validate.py` | 둘 다 | 개인 판 + #37에만 있던 `4b13935`(12-04 팀 동기화 브랜치, "move_plan 키가 없는 옛 파라미터 파일로도 관제가 뜨게"): `OPTIONAL`에 `clean_band_from_plan` · `clean_plan_max_age_s` · `clean_plan_off_m`, 시험 `test_an_old_file_without_the_move_plan_keys_still_loads` |

- **느슨해진 검사(이름을 밝힘):** `params.py`의 키 검사가 위 세 키만큼 느슨해진다(파일에 없으면 코드 기본값 true · 60.0 · 0.15를 쓴다). 팀 dev에는 12-05부터 들어 있던 것이고, 개인 main에는 빠져 있었다. 개인 판만 쓰면 3) 팀 PR이 이 호환과 그 시험을 팀에서 지운다. 그래서 둘 다 살렸다.
- 자동 병합 뒤 고친 것: `fleet_manager_node.py`에 같은 `_on_move_plan`이 두 번 들어갔다(개인 판 자리 + #37 판 자리). 두 덩어리가 글자까지 같음을 확인하고 뒤의 것을 지웠다.
- 자동 병합이 개인 소유 파일에 가져온 팀 쪽 변경: `bringup/iponic_bringup/launch/pc.launch.py` 머리말 한 줄(`cleaners` 인자 설명), `tools/real_pode/README.md` 표 한 줄(`transport_cleaner/` 안내). 둘 다 #37의 설명 줄이고 개인 판에 있는 기능을 설명한다.
- 팀 소유 경로(`orders/`, `report_queue.py`, `pc/service_bridge`, `pc/central`, `pode/podeamr`, `design/`, `docs/superpowers`, `docs/설계`, `docs/기능_목록`, `reports/`, `AGENTS.md` · `CLAUDE.md`, `interfaces/`)는 병합 결과가 팀 `dev`와 같다 [확정: `git diff --name-only team/dev HEAD -- <경로>`]. 예외는 `orders/validate.py` 하나(개인 판에 `force_ship_problem`이 있음). 12-05 1.5 병합 2.1절에서 "main 그대로"로 정한 파일이고, `manager.py`가 이 함수를 쓴다.
- `interfaces/`는 팀 dev와 같다. 이번 병합에서 contract는 바뀌지 않는다(1.6 그대로).

## 2. 판 결과 (2026-12-08 21:37 ~ 23:06, 차례 스크립트 `drive.sh`)

### 2.1 시험 사본 확인

| 트리 | 사본을 뜬 때 | 사본 = 커밋 |
|---|---|---|
| main | 21:37 | `ab591b4f` (`git archive` 내용과 `diff -rq` 0) |
| team | 21:37 | `babd0e6` (같은 방법, 0) |
| merged | 21:58:32 | `47b47db9` = 그때 동기화 브랜치 끝. 다른 것은 무시 목록의 `.ruff_cache` 폴더 하나. 코드는 `77d65364` + `ea08b7e6`(중복 시험 지움)과 같고, 그 뒤 `7c793380` · `47b47db9`는 판 도구 · 이 문서만 바꿨다 |

### 2.2 G1 전체 빌드: 지킴

합친 트리 22개 패키지 `colcon build` rc=0(2분 21초). 바탕 main 20개, team 19개도 rc=0.

### 2.3 G2 전체 시험: 지킴

| 묶음 | main `ab591b4f` | team `babd0e6` | merged |
|---|---|---|---|
| central | 없음 | 40 통과 | 40 통과 |
| fleet_core | 2095 통과 · 5 xfail | 1989 통과 · 7 xfail | 2193 통과 · 5 xfail |
| fleet_manager | 361 통과 | 330 통과 | 389 통과 |
| service_bridge | 없음 | rc=4 (psycopg 없음) | rc=4 (같음) |
| pode_avoidance | 26 | 18 | 26 |
| pode_compute_bench | 13 | 없음 | 13 |
| pode_fsm | 746 통과 · 6 건너뜀 | 608 통과 · 6 건너뜀 | 747 통과 · 6 건너뜀 |
| pode_nav_config | 188 | 161 · 2 건너뜀 | 188 |
| pode_peer_obstacles · pode_plan_keep · pode_scan_filter | 38 · 50 · 23 | 38 · 50 · 16 | 38 · 50 · 23 |
| fake_robots | 1254 통과 · 1 건너뜀 · 30 xfail | 881 통과 · 3 건너뜀 · **1 실패** | 1265 통과 · 1 건너뜀 · 30 xfail |
| fleet_gz_sim | 698 | 없음 | 699 |
| tools/test | 526 통과 · **9 실패** | 없음 | 526 통과 · **9 실패** |
| fpcr_bench · bridge_unit · storyboard_tools · design_tools | 21 · 없음 · 없음 · 없음 | 없음 · 25 · 32 · 11 | 21 · 25 · 32 · 11 |
| test_robots.sh | 실패 1 | 실패 1 | 실패 1 |
| gtest | 220, 실패 0 | 62, 실패 0 | 220, 실패 0 |

`compare.py` 판정(전체 판 + 다시 돈 판): 합친 트리에서 한 번이라도 실패한 시험 11개, **합친 트리에서만 실패 0, `G2 PASS`**.

| 실패 | 합친 트리 | 바탕 | 원인과 확인 |
|---|---|---|---|
| `service_bridge` 묶음(xml 없음, rc=4) | 1/1 | team 1/1 | conftest가 `psycopg`를 import하는데 이 PC WSL에 없다. 시험 전에 끝나는 환경 실패라 다시 돌아도 같다 |
| `test_robots.sh`(xml 없음) | 1/1 | main 1/1 · team 1/1 | `md5_check`가 파일 → 링크 바꿈을 잡는지 보는 한 건. 시험 사본에 `.git`이 없어 git 명령이 rc 128. git이 있는 WSL 사본(`git clone --shared` 뒤 checkout, `tr_git.sh`)에서는 main · merged · team · 팀 PR 트리 넷 모두 **실패 0** |
| `tools/test`의 deploy 시험 9개(`test_real_pode.py` 2, `test_real_pode_rl.py` 7) | 4/4 | main 4/4 | 같은 원인: `git ls-files`가 rc 128. 규칙 1대로 main과 번갈아 3번씩 다시 돌았다(`rerun_tools.sh`, 23:08 ~ 23:12, 다시 돈 42판 모두 rc=1). 바탕 실패율이 같아 판정에서 빠진다. git이 있는 사본(`tr_git`)에서는 main · merged 모두 이 두 파일 94개 통과 |

- `shared_lane_failure` 번갈아(규칙 3, `slf_alt.sh`): main 3/3 통과(56.0 · 56.0 · 56.4 s), merged 3/3 통과(56.1 · 55.7 · 55.3 s).
- 지운 시험(적기만): main에만 있는 139개 가운데 133개는 12-07 2단계(`810db0fc`)에서 이미 빠졌다(팀 주문 코어 · 보고 대기열 쪽, 그때 판정). 나머지 6개는 `test_adapters.py`의 두 시험으로, 팀 판에서 매개변수가 늘어 이름이 바뀌었을 뿐 합친 트리에 있다. team에만 있는 3개(`pode_nav_config` `test_nav_config.py`의 MPPI 시험)는 12-02에 팀 저장소용으로(시뮬 파일 없이) 고쳐 쓴 판이고, 합친 트리에는 같은 내용의 개인 판 시험이 다른 이름으로 있다.

### 2.4 G3 팀 `run_scenarios.sh`: 지킴

`-j 3 -d 100`, 11개 모두 PASS(rc=0, 22:51 ~ 22:56).

| 시나리오 | 결과 |
|---|---|
| arm_fault | shipped 1, partial 1, held 0 / 2, 122 s |
| auto_isolation | shipped 4 / 4, 249 s |
| basic_orders | shipped 6 / 6, 230 s |
| blocked_lane | shipped 6 / 6, 261 s |
| operator_abort | shipped 1, partial 2 / 4, 129 s |
| operator_recovery | shipped 4 / 4, 323 s |
| order_burst | shipped 10 / 10, 376 s |
| reinstate | shipped 7 / 7, 359 s |
| shared_lane_failure | shipped 6 / 6, 240 s |
| stock_shortage | shipped 2, partial 2 / 7, 184 s |
| stuck_robot | shipped 2 / 6, 400 s |

(시간은 시뮬 시간이다. shipped가 주문 수보다 적은 시나리오는 그 시나리오의 PASS 조건이 그것이다.)

### 2.5 G4 Gazebo 1판: 지킴

`gz1.sh 1`(23:01 ~ 23:06, 도메인 72, `GALLIUM_DRIVER=d3d12`, 메모리 안전장치 pre WSL 15188 MB · Windows 14871 MB 여유, post 깨끗).

| 기준 | 결과 |
|---|---|
| 1 세 대 IDLE | PASS |
| 2 `START_POSE_SUSPECT` 0 | PASS(로그 0) |
| 3 `Error loading XML` 0 | PASS |
| 4 pode_fsm 죽음 0 | PASS(깨끗이 끝남 3) |
| 5 주문 8/8 | PASS: 8건 모두 shipped, partial 0, held 0, 224.6 s |
| 6 접촉 0 | PASS: near 0, early 0, min_gap 0.218 m, min_release 0.104 m |
| 무효 조건 RTF | 0.976 (≥ 0.9, 유효) |

사건 표(`events.csv`): INFO 230, NOTE 37, **WARN · ERROR 0**(`MOVE_PLAN_STALE` · `NAV_CMD_LOST` 0).

### 2.6 판정

G1 ~ G4 모두 지킴. 0.6절대로 개인 `main`을 이 브랜치 끝으로 fast-forward한다.

결과 요약 파일: [`results/2026-12-08/team_dev_sync/`](../results/2026-12-08/team_dev_sync/)의 `g2/`(묶음 요약 · `compare.txt` · 다시 돈 판 · git 사본 판), `g3/`, `g4/`(판정 · 요약 · 사건 표). 판 도구는 같은 폴더의 `scripts/`.

## 3. 개인 main → 팀 dev PR (2026-12-08 23:16)

- 개인 `main`: `ab591b4f` → `9ece5a83`(fast-forward, 2.6절).
- 팀 PR: [addinedu-roscamp-16th/roscamp-repo-2#41](https://github.com/addinedu-roscamp-16th/roscamp-repo-2/pull/41), 브랜치 `sync/pode-drive-2026-12-08`(팀 `dev` `babd0e6`에서 시작, 끝 `43bbe806`), 병합하지 않음. 커밋 `9562130` → `02f4a68` → `8743dc4` → `454efb8` → `43bbe80`.
- 범위: #37(`6bc5fb88`) 경로 ∪ 12-07 1단계 ∪ 구역 놓기 고침 경로 가운데 제 소유 파일. 81개 파일(`pc/fleet_core` 35, `pc/fleet_manager` 4, `pode/pode_fsm` 29, `pode/pode_nav_config` 7, `tools/real_pode` 6). `interfaces/` 차이 0, 다른 파트 경로(orders, report_queue, service_bridge, central, podeamr, design, docs) 0.

### 3.1 팀 판을 만든 방법과 함정

- **함정(다음 동기화 때도 볼 것):** 12-05 1.5 병합은 공통 조상이 없어 충돌을 개인 판으로 풀었다. 그때 팀 쪽에만 있던 PJW-1 수정(`tools/real_pode/README.md` 실물 지도 경로 `3f284b3f`, `test_nav2_launch.py`의 회피 파일 확인, `pc.launch.py` 기본 시나리오 `real_three_orders`)이 개인 `main`에서 빠졌다. 그래서 개인 판을 통째로 복사하면 팀 판이 옛 내용으로 돌아간다.
- 그래서 파일마다 "팀 판과 가장 가까운 개인 판"을 바탕으로 3방향 병합해(바탕, 팀 `dev`, 개인 판) 팀 쪽에만 있는 내용을 살렸다(`8743dc4`).
- 개인 `main`에는 위 팀 쪽 수정이 아직 없다. 다음 개인 쪽 정리에서 들여올 것.
  - **2026-12-09 들여옴**(`chore/team-only-fixes-2026-12-09`): `pc.launch.py` 기본 시나리오 `real_three_orders`, `test_nav2_launch.py`의 회피 파일 확인(팀 판 그대로), `pode/pode_nav_config/README.md`의 실물 키트 지도 경로. `tools/real_pode/README.md`의 "지도 도구는 팀 레포에 없다" 문장은 개인 저장소에는 도구가 있으므로 들여오지 않았다.

### 3.2 넣지 않은 것

| 무엇 | 까닭 |
|---|---|
| `sim/fleet_gz_sim`, `tools/nav_bench`, `results/`, `learning/`, 실험 문서 | 계획대로 개인 저장소에만 |
| RL 시작 옵션(`start.sh` · README의 `RL_POLICY` 등) | 팀 저장소에 없는 패키지가 필요 |
| `bridge_*` 설정 네 개 | 읽는 코드가 없음(#37과 같음) |
| 담기 전 재고 확인(W-40) | 아래는 **개인 `main`의 동작**이다(팀 `dev`에는 재고 확인 코드가 없고, 팔 모드가 준비되면 확인 없이 담기를 보낸다). Codex [확정], 코드로 확인함(`fleet_manager_node.py` `_stock_unanswered` · `_step_stock_checks`, `arm/jobs.py` `check_timeouts`): 3 s 안에 답이 없으면 IR-40대로 담기를 잡아 두고 다시 보내지 않는다. 잡은 담기는 취소, 또는 팔 ERROR · 초기화로 코어가 작업을 포기할 때만 풀린다. 그런 일이 없으면 코어의 `fill_timeout_s`(1200 s, 팔 PAUSED 시간은 빼고 셈)가 지난 뒤 보내지도 않은 담기에 `ROBOT_TIMEOUT`(결과 모름)이 나고 취소로 끝난다. **잡아 둔 담기를 무엇이 풀지(다시 묻기 · 확인 없이 보내기 · 바로 실패) 정해야 한다** |
| `bringup/iponic_bringup/launch/pc.launch.py` | 팀 판 그대로(기본 시나리오 `real_three_orders`) |
| `sim/fake_robots` | 팀 판 그대로 팀 시나리오 11개가 통과해 바꾸지 않음 |

계획 목록 밖이지만 넣은 것: 명령 유실 감지(감지 기록 켬 · 다시 보내기 끔), 이동 앞 취소 빼기(`skip_cancel_before_move`, 끔), 새 WARN `MOVE_PLAN_STALE`(끄는 설정 없음. Codex [추측]: 정상 순서에서도 날 수 있음. G4 Gazebo 판에서는 0건). PR 본문에 모두 적었다.

### 3.3 팀 트리에서 다시 확인 (`43bbe80`, WSL 도메인 64 · 120 ~ 130, localhost)

| 확인 | 결과 |
|---|---|
| 빌드 | 19개 패키지 rc=0 |
| 전체 시험 | fleet_core 2106 통과 · 5 xfail, fleet_manager 348, central 40, pode_fsm 747 통과 · 6 건너뜀(고친 뒤 다시 돎), pode_nav_config 188 · 2 건너뜀, pode_avoidance 18, pode_peer_obstacles 38, pode_plan_keep 50, pode_scan_filter 16, bridge_unit 25 · 1 건너뜀, design 32 + 11, gtest 62 실패 0 |
| `test_robots.sh` | git 사본(`43bbe80`)에서 실패 0 |
| 실패, 이 PR과 무관 | `sim/fake_robots` `test_ros_workcell.py::test_an_arm_error_shows_only_after_the_result_went_out`: 팀 `dev`와 PR 트리를 번갈아 3번씩 더 돌려 둘 다 4/4 실패(`STATE_ERROR`를 5 s 안에 못 봄). 개인 판(main · merged)에서는 통과. 팀 판 `fake_workcell_node.py`가 개인 판과 588줄 다르다(팀원 수정 `a7600967` 등). 다른 파트 파일이라 이 PR에서 고치지 않음. `pc/service_bridge`: `psycopg` 없음(팀 `dev`도 같음) |
| `tools/sim/run_scenarios.sh` | 11/11 PASS(`454efb8` 사본. 그 뒤 `43bbe80`은 시험 파일 하나만 바꿈) |

- 판 중 고친 것: `test_loc_trust.py`가 팀 저장소에 없는 `sim/fleet_gz_sim/maps/arena_v7_fine.yaml`을 읽어 오류 39 · 실패 1이 났다. 시뮬 지도가 없으면 `tools/real_pode/maps/arena_v7_fine.yaml`(같은 pgm, yaml은 머리 주석만 다름)을 읽게 했다(`43bbe80`, Codex 결함 없음). 개인 판 시험은 그대로다.
