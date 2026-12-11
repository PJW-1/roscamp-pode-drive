# release/demo-1214 회귀 도구 (12-14 월요일 배포, 2026-12-12 작성)

- 대상: 배포 브랜치 `release/demo-1214`. 트리 = 개인 main + `merge/team-dev-sync-2026-12-11`(팀 dev 동기화) + 창 3 `feat/demo-nav-1214`(로봇 주행 스위치, 기본값 그대로) + 창 1 `feat/fw-corner-arc-1214`(관제 `clean_edge_corner_radius_m`, 기본 0) + `1284ed4ed`(Gazebo 도크 대역 주차 고침) + `feat/demo-profile-1214`(실물 키트 프로필 `tools/real_pode/transport_cleaner/demo_1214.conf`, fleet.sh · robots.sh 스위치, 시험 test_robots.sh · test_fleet.sh). 판을 돌 커밋은 스크립트 인자 `REL`로 받고, 결과에 실제로 꺼낸 커밋을 적는다.
- 이 폴더는 도구와 판 전 기준뿐이다. 이 브랜치(`test/release-demo-1214-kit`)는 판을 돌지 않았고, release 트리를 빌드 · 시험하지 않았다.
- 판 단계는 12-11과 같다: 관제 판단은 헤드리스(R0 ~ R4, 잠금 없이 `nice -n 10`), Nav2 · 몸 접촉이 결과를 바꾸는 것만 Gazebo(R5 ~ R7, 칸 하나 안에서).

## 0. 판 전 기준 (판을 돌기 전에 커밋, 결과를 본 뒤 바꾸지 않음)

### 0.1 트리 · 환경 · 도메인

| 무엇 | 값 |
|---|---|
| 빌드 사본 | WSL `~/gg_build/r1214/release/src`(개인 저장소 `.git`에서 `git clone --shared`, LF, 12-11 prep_tree.sh와 같음). install은 src 안 |
| 헤드리스 결과 | `~/gg_build/r1214/`(r0 · release/out · rerun · scen_release · scen_release_rerun · g5 · r2.json · r3.json · r4.json · headless_verdict.json). `~/gg_build/s1211/*`은 건드리지 않는다 |
| Gazebo 결과 | `~/gz_runs/r1214/<새 폴더>`(g4 · h4 · cleaner · guard · r5/r6/r7 판정 · rel_gz_verdict.json) |
| ROS 도메인 | 전체 시험 39, G5 34 · 35 · 36, G3 `-d 100`(시나리오마다 하나씩 100 ~ 100+n-1, 지금 시나리오 수면 100 ~ 120쯤, 143에 닿으면 시작하지 않음), Gazebo R5 86 · R6 87 · R7 88. 다른 창의 97 · 37 · 38 · 143 · 44 · 74 · 75 ~ 79 · 84 · 89 · 146 ~ 148은 쓰지 않는다 |
| 잠금 | 헤드리스는 무거운 실행 잠금 없이 돈다(12-11 사용자 지시). 고정 도메인 시험 묶음은 다른 창과 같은 잠금 파일(`~/.fleet_manager_tests.lock`, `~/.s1211_pinned.lock`) 안에서 돈다. Gazebo는 칸 하나(`~/ros2camp/.heavy_run.lock` 또는 `.heavy_run.lock2`)를 바깥에서 쥐고 R5 ~ R7을 모두 그 안에서 돈다 |
| 메모리 가드 | 창 3 `gz_guard.sh` 기본값(판 전 WSL 12000 · Windows 10000 MB, 판 중 Windows 4500 · WSL 1500 MB). 바꾸려면 실행 환경 변수로만 준다(바꾸면 보고서에 적는다) |

### 0.2 항목

- **R0 프로필:** release 트리에서 `tools/real_pode/transport_cleaner/test_robots.sh`와 `test_fleet.sh`가 끝 코드 0, 마지막 줄 `실패 0`이고, 건너뛴 칸(`건너뜀` 줄)이 없다(test_fleet.sh는 fleet_core를 import하지 못하면 진짜 load_params 칸을 건너뛰므로 그것도 불합격으로 센다). 그리고 `PROFILE=demo_1214.conf`(빈 CONF, 시연 스위치 환경 값 지움)로 `fleet_params.sh`의 `make_params`가 release 트리의 `pc/fleet_core/fleet_core/data/fleet_params.yaml`에서 만든 사본이 진짜 `fleet_core.common.params.load_params`(release 소스)로 읽히고, 원본과 값이 다른 키가 `dock_front: false` · `clean_edge_every: 1` · `clean_edge_corner_radius_m: 0.12` · `clean_max_laps`(fleet_params.sh가 비었을 때 쓰는 1)뿐이며, 앞의 셋은 실제로 원본과 다르다(원본 sim 파일은 dock_front true · 0 · 0). 줄 단위로도 바뀐 줄이 그 네 키뿐이다. 도구: `scripts/r0_profile.sh` · `scripts/r0_params_check.py`(ros2 launch 없음).
- **R1 빌드:** 사본 전체 `colcon build` 끝 코드 0, 실패 패키지 0(`build.log`의 `N packages failed` 없음).
- **R2 전체 시험:** 12-11 0.2절 G2와 같은 범위(`scripts/full_tests_rel.sh`, 원본 full_tests.sh의 묶음 23개 + test_robots.sh + C++ gtest 넷)를 트리 하나로. 합격: 실패한 시험이 모두 아래 0.6의 알려진 실패이거나 환경(psycopg 없음)으로 설명된다. 그 밖의 실패는 그 시험만 한 번 혼자 다시 돈다(`scripts/rerun_rel.sh`, 같은 cwd · 잠금 · 도메인). 다시도 실패하면 불합격, 다시 돌아 통과하면 합격으로 세되 "간헐"로 보고한다. 판정은 `scripts/r2_judge.py`(이름 맞추기 · 묶음 끝 코드는 원본 compare.py의 full_run을 그대로 씀). 전체 판이 끝나지 않았거나(`done` 없음), 묶음이 빠졌거나(`<묶음> absent`), 다시 돈 결과가 없으면 판정 불가. 환경 실패로 빼는 것은 묶음 끝 코드 실패(`<run>`)와 수집 오류뿐이고, 같은 묶음의 보통 시험 실패는 로그에 psycopg 줄이 있어도 다시 돈다.
- **R3 G3 팀 시나리오:** 12-11 0.2절 G3와 같다. release 빌드에서 팀 `tools/sim/run_scenarios.sh -j 3 -d 100` 한 번, `sim/fake_robots/scenarios`의 `real_*`를 뺀 시나리오 전부가 첫 판 `scenario PASS`이면 합격. 판정은 첫 판으로만 한다. 실패한 시나리오는 같은 방식으로 한 번 더 돌려 기록만 한다(통과해도 합격으로 세지 않고 "간헐 실패"로 보고).
- **R4 G5 수동 출고:** 12-11 0.5절의 세 경우(찬 바구니 못 뺌 `take_full`, 출고 팔 락 풀림 `lock`, 빈 바구니 못 놓음 `put_empty`)를 각 1판, 셋을 동시에(도메인 34 · 35 · 36). 판정은 12-11 `g5_check.py`의 G5-a ~ f(b2 포함) 그대로, 셋 모두 `pass` 참이면 합격. 운영자 역할 · 시나리오도 12-11 것 그대로(`scripts/g5_rel.sh`는 빌드 · 결과 경로만 바꿈).
- **R5 Gazebo 운반 왕복 1판:** 창 3 `g4/run_g4.sh`(gz_v7 주문 8건, 3대, `sim_dock_stub:=true`, 도메인 86). `judge_gz.py` 여섯 항목(모든 로봇 IDLE, `START_POSE_SUSPECT` 0, 행동 트리 XML 오류 0, pode_fsm 죽음 0, 출고 8/8, 접촉 0) + 12-11 `dock_check.py` D1 ~ D3(D3: `DOCKED` WORK ≥ 8 · OUTBOUND ≥ 8). 시간(`duration_s`)은 기록만, 판정하지 않는다.
- **R6 Gazebo H4 1판:** 창 3 `h4/run_h4.sh`(운반 pode1 · pode2 + 청소 pode3, H4 켬, `cleaner_follow_wall:=false`, 도메인 87). `h4_judge.py` 기능 항목 여덟: 출고 8/8, `CLEAN_STUCK` 0, 벽 · 진열대 최소 틈 > 0, 판 전체 로봇 사이 발자국 접촉 0, 만남이 생긴 판이면 만남 접촉 0 · 만남 최소 틈 > 0.034 m(만남이 없으면 해당 없음 = 합격), 모든 로봇 IDLE, pode_fsm 죽음 0. 도크 D1 ~ D3: H4 장면은 `scenario:=gz_v7`이라 주문 8건(R-001 ~ R-008)을 운반 로봇 둘이 나르므로 D3는 출고한 주문 수 8과 같은 `DOCKED` WORK ≥ 8 · OUTBOUND ≥ 8이다(dock_check.py 그대로). 청소 로봇 O_IN 앞 초(판마다)와 `h4_judge`의 세 판 합 항목(`cleaner_o_in_sum_le_274.5`)은 기록만 한다.
- **R7 청소 칸 2판:** Gazebo v7, 청소 로봇 pode3 혼자(`scenarios/gz_v7_cleaner_solo.yaml`, 12-10 gap4 것 그대로), RPP(FollowWall 없음), 가장자리 바퀴 켬, 모서리 원호 0.12, 도메인 88. 관제 파라미터 사본은 release 소스의 `fleet_params.yaml`에서 `clean_edge_every 0→1`, `clean_edge_corner_radius_m 0→0.12`, `clean_max_laps 0→1`만 바꾼다(아래 0.5의 판 끝 까닭). 판마다 모두 지켜야 그 판 합격:
  - `fleet_record.jsonl`의 첫 `CLEAN_EDGE_DONE` 설명이 정확히 `lap 1: 4/4 edge legs, skipped []`
  - `CLEAN_LAPS_END`가 있고 설명이 `1 laps done`으로 시작
  - 접촉 0: `/pode3/sim/truth` 표본마다 몸 발자국(fleet_core `FOOTPRINT`) 둘레(1 mm 간격)와 바깥 벽(v7 bounds) 최소 틈 > 0, 시뮬 진열대(v7 `sim_shelves`) 최소 틈 > 0(진열대 꼭짓점이 몸 안이면 0). 셈은 12-01 analyze.py · 12-10 analyze_gap4.py 236 ~ 262행과 같고, gap4의 "진열대 중심에서 0.6 m 밖은 건너뜀"만 뺐다(긴 진열대 끝을 놓치지 않게). 참 자세 표본이 10개 미만이거나 진열대 목록이 비면 판정 불가.
  - 기록만: 벽 · 진열대 최소 틈과 그때 자세, 판 시간(관제 기록 시각으로 시작 → `CLEAN_LAPS_END`), 벽시계 시간, RTF, `CLEAN_STUCK` 수, `CLEAN_LAP_DONE` 설명. 도구: `scripts/cleaner_cell.sh`(판) · `scripts/cleaner_judge.py`(판정).

### 0.3 같은 실패 두 번 · 무효 판

- R5 · R6: 첫 판에 기능 항목(판정 · 도크 항목) 실패가 하나라도 있으면 같은 장면을 한 번 더 돈다(번호 2). 같은 항목이 두 판 모두 실패하면 그 항목 불합격이고 큐가 멈춘다. 두 번째 판에서 통과하면 "간헐"이고 합격으로 세지 않는다(첫 판과 다른 항목이 두 번째 판에서 실패해도 간헐, 합격 아님).
- R7: 늘 두 판(첫 판이 실패해도 두 번째 판을 돈다). 같은 항목이 두 판 모두 실패하면 불합격이고 큐가 멈춘다. 한 판만 실패하면 간헐(합격 아님).
- 무효 판은 실패가 아니라 다시 잴 판이다. 실행기 규칙대로 같은 번호로 다시 돌고 세 번까지 돈다: R5는 `judge_gz.py`의 RTF < 0.9 또는 없음, R6은 `h4_judge.py --check`(fleet_record 없음 · MEMSTOP · RTF < 0.9 또는 없음), R7은 `cleaner_judge.py --check`(fleet_record 없음 · MEMSTOP(실행기 1500 MB 멈춤 또는 가드 감시자 멈춤) · RTF < 0.9 또는 없음. RTF는 참 자세 header 시각 차 / bag 기록 시각 차, 잴 수 없으면 fleet_check.json). 세 번 모두 무효면 그 장면은 판정 불가이고 큐가 멈춘다. 판정 파일이 없거나 형식이 다르거나 판정 못 한 항목이 있어도 판정 불가로 멈춘다.
- 메모리 가드 멈춤이 사슬 전체에서 두 번이면 창 3 가드 규칙(`GZ_MAX_MEMSTOP` 2)대로 사슬이 멈춘다(판정 불가).

### 0.4 종합

- **release 회귀 합격 = R0 ~ R7이 모두 합격이고, 헤드리스(`~/gg_build/r1214/rel_commit.txt`)와 Gazebo(`R/rel_commit.txt`)가 같은 release 커밋에서 돌았다.** 커밋이 다르거나 없으면 판정 불가. 간헐 · 판정 불가 · 돌지 않음은 합격이 아니다. 판을 시작할 때 앞 실행의 판정 파일을 지우므로, 이번 실행이 판정 파일을 못 쓰면 그 항목은 판정 불가다. 시간 항목(R5 `duration_s`, R6 O_IN 앞 초와 그 합, R7 판 시간)과 launch 끝 코드(SIGINT 뒤 gz_server -11 등)는 판정하지 않는다.
- 종합 판정은 `scripts/rel_judge.py final`이 `release_verdict.json`과 보고서용 한글 표 `release_verdict.md`로 쓴다.

### 0.5 알려진 한계 (판 전에 알고 있는 것)

- Gazebo는 시뮬 파라미터로 돈다: `dock_front` 켬(시뮬 기본), Gazebo 도크 대역(`1284ed4ed`의 주차 후진 흉내 포함). 주행은 RPP 기본값이다. 시연 프로필의 주행 스위치(A3g controller · Smac 2D planner · `LOCAL_INFLATION`)는 이 Gazebo 판에서 쓰이지 않는다(R0은 관제 파라미터 사본만 본다).
- 실물 시연은 `dock_front: false`이고 도킹은 PC 대역(`dock_wait`)이 받는다. 이 Gazebo 판은 그 조합을 돌지 않는다.
- RPP에서 모서리 원호 0.12 + 가장자리 틈 3 cm(이 트리의 기본 틈)는 Gazebo에서 처음 돈다. 12-10 gap4의 Gazebo 판은 FollowWall + 틈 4 cm(N2)였고, 원호 0.12 + 3 cm는 headless로만 확인했다(창 1, `83904303c`).
- R7 판 끝: 이 트리의 `gz.launch.py`에는 `end_after_clean_laps` 인자가 없다(gap4 실험 브랜치에만 있음, 12-12 확인: origin/main · demo-nav · fw-corner-arc · demo-profile · 1284ed4ed · 동기화 브랜치 모두 없음). 그래서 관제 파라미터 사본에 `clean_max_laps: 1`을 더해 한 바퀴(줄 + 가장자리) 뒤 `CLEAN_LAPS_END`가 나게 하고, 실행기가 그 뒤 30 s 안에 launch가 스스로 끝나지 않으면 launch에만 SIGINT를 보낸다(한도 20분). 또 `monitor:=false`로 띄운다: 이 트리의 시나리오 모니터는 "주문이 모두 끝나고 모든 로봇이 주차 자리에 IDLE"이면 판을 끝내는데(`sim/fake_robots/fake_robots/outcome.py` `_complete`, `laps.py` `_all_parked`), 주문 없는 이 장면은 pode3이 P-1에 IDLE로 선 시작 순간에 그 조건이 참이라 판이 바로 끝날 수 있다(코드로 읽은 것, 돌려 보지 않음). 모니터는 판정 파일(summary.json · events.csv)만 쓰고 R7 판정은 `fleet_record.jsonl`과 bag의 참 자세로 하므로 판정 항목은 그대로다. 인자 `end_after_clean_laps`가 release 트리에 생기면 `monitor:=false` 대신 `end_after_clean_laps:=1`을 준다. `clean_max_laps 1`은 시연 프로필(fleet.sh)이 쓰는 값과 같다. `cleaner_follow_wall` · `cleaner_follow_wall_options` · `lidar_near_filter`는 주지 않는다(앞의 하나는 기본 false, 뒤의 둘은 이 트리에 없음). 판 첫 시도에서 위 두 끝내기(모니터 끔 · SIGINT)가 생각대로 도는지는 확인하지 못했다: 판이 시작 직후 끝나거나 20분 한도에 걸리면 판정은 규칙대로 적고, 원인이 도구인지 `run_meta.txt` · `launch.log`로 가려 함께 보고한다.
- R6 · R5는 1판이라 12-11 G4의 세 판 판정과 견줄 힘이 약하다. 같은 실패 두 번 규칙으로만 간헐을 가른다.
- 이 PC WSL에는 `psycopg`가 없어 DB 묶음이 conftest에서 끝난다(0.6).

### 0.6 R2 알려진 실패 목록

출처: `results/2026-12-11/team_dev_sync/g2b/compare_b.txt`(12-11 G2 다시 판, 합친 트리 `78e96129`, ZoneWorld 고침 뒤)의 BASE-ALSO 줄, 기록 문서 `docs/merge_team_dev_sync_2026-12-11.md` 2.2절. 모두 `ModuleNotFoundError: No module named 'psycopg'`(conftest 단계)이다. 이 판에서는 그 묶음 로그에 같은 줄이 있을 때만 알려진 실패로 뺀다(줄이 없으면 다른 실패로 보고 다시 돈다).

| 묶음 | 시험 키(묶음 :: classname :: name) |
|---|---|
| service_bridge | `service_bridge::<run>::exit code` |
| log_ingest | `log_ingest::<run>::exit code` |
| log_recorder | `log_recorder::::test.test_node`, `log_recorder::::test.test_writer`, `log_recorder::::test.test_writer_db` |
| design_db | `design_db::<run>::exit code` |
| design_logdb | `design_logdb::<run>::exit code` |

- 같은 다시 판의 MERGED-ONLY 1건 `fake_robots::test.test_world_local_yield::test_with_the_real_fleet_the_steps_become_local_yield_events_in_order`는 `57248909`(시험 장면을 express_both_ends d2 씨드 39로 옮김, 동기화 브랜치에 병합)로 고쳐졌으므로 목록에 넣지 않는다. release 트리에서 실패하면 다른 실패로 다시 돈다.
- 첫 G2의 BASE-ALSO `pode_fsm test_ros_no_motion::test_zone_goals_give_the_same_sequences_as_fake_pode`도 다시 판에서 통과했으므로 넣지 않는다.

## 1. 실행 명령

헤드리스(잠금 없음. 12-11 합친 트리 기준 빌드 4분, 전체 시험 1시간 20분 남짓, G3 8분. Git Bash에서):

```bash
MSYS_NO_PATHCONV=1 wsl -e bash /mnt/c/Users/pjw/ros2camp/wt/relkit-1214/results/2026-12-12/release_demo_1214/scripts/rel_headless.sh <REL>
```

Gazebo(헤드리스가 빌드를 끝낸 뒤, 칸 1을 쥐고. 칸이 차 있으면 기다리지 않고 1로 끝난다. 칸 2는 `SLOT=2`를 WSL 쪽에 줄 때):

```bash
MSYS_NO_PATHCONV=1 wsl -e bash /mnt/c/Users/pjw/ros2camp/wt/relkit-1214/results/2026-12-12/release_demo_1214/scripts/rel_gz_start.sh <REL> a1
# 같은 일(WSL 안에서): flock -n ~/ros2camp/.heavy_run.lock env HEAVY_LOCK=$HOME/ros2camp/.heavy_run.lock HEAVY_LOCK_HELD=1 \
#   REL=<REL> R=$HOME/gz_runs/r1214/a1 bash .../scripts/rel_gz.sh
```

종합 표(둘이 끝난 뒤):

```bash
MSYS_NO_PATHCONV=1 wsl -e bash -c 'python3 /mnt/c/Users/pjw/ros2camp/wt/relkit-1214/results/2026-12-12/release_demo_1214/scripts/rel_judge.py final ~/gg_build/r1214 ~/gz_runs/r1214/a1 --out /mnt/c/Users/pjw/ros2camp/wt/relkit-1214/results/2026-12-12/release_demo_1214/verdict'
```

- `rel_gz.sh`는 시작 전에 칸 잠금 파일이 두 칸 가운데 하나이고 이 셸이 쥐었는지, 빌드 소스 HEAD가 `REL`이고 `install/.built_head`가 같은지, 창 3 실행기가 고친 것(도메인 환경 변수 · `stop_launch`)인지, `R`이 새 폴더인지 본다. 하나라도 아니면 시작하지 않는다.
- 끝 코드: 0 합격, 4 불합격, 5 간헐(Gazebo만), 3 판정 불가, 1 설정 문제.

## 2. 파일

| 파일 | 하는 일 |
|---|---|
| `scripts/rel_headless.sh` | 사본 → R1 빌드 → R0 → (R2 ‖ R4) → R2 다시 돌기 → R3 → R3 기록용 다시 돌기 → `headless_verdict.json` |
| `scripts/full_tests_rel.sh` | R1 · R2(12-11 full_tests.sh를 build · test 두 단계로, 실패 패키지 수와 `.built_head`를 더함) |
| `scripts/r0_profile.sh`, `scripts/r0_params_check.py` | R0 |
| `scripts/r2_judge.py`, `scripts/rerun_rel.sh` | R2 판정 · 다시 돌 목록, 한 시험 다시 돌기(12-11 rerun.sh) |
| `scripts/scen_rel.sh` | R3(12-11 scen.sh) |
| `scripts/g5_rel.sh` | R4 한 경우(12-11 g5.sh + g5_check.py) |
| `scripts/rel_gz.sh`, `scripts/rel_gz_start.sh` | R5 ~ R7 큐(칸 안), 칸 잡고 띄우기 |
| `scripts/rel_gz_judge.py` | Gazebo 판마다 실패 까닭(12-11 g4_judge.py 바탕, 시간 기록만), 같은 실패 두 번 규칙, `rel_gz_verdict.json` |
| `scripts/cleaner_cell.sh`, `scripts/cleaner_judge.py` | R7 판 하나(gap4 run_gap4.sh + 창 3 run_h4.sh 바탕), R7 판정 |
| `scripts/rel_judge.py` | R3 · R4 판정, 헤드리스 종합, 전체 종합과 한글 표 |
| `scripts/tests/test_judges.py` | 판정 도구의 가짜 입력 시험(ROS 없이) |
| `scenarios/gz_v7_cleaner_solo.yaml` | R7 시나리오(12-10 gap4 것, 머리 주석만 더함) |
