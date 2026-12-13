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

- **R0 프로필:** release 트리에서 `tools/real_pode/transport_cleaner/test_robots.sh`와 `test_fleet.sh`가 끝 코드 0, 마지막 줄 `실패 0`이고, 건너뛴 칸(`건너뜀` 줄)이 없다(test_fleet.sh는 fleet_core를 import하지 못하면 진짜 load_params 칸을 건너뛰므로 그것도 불합격으로 센다). 그리고 `PROFILE=demo_1214.conf`(빈 CONF, 시연 스위치 환경 값 지움)로 `fleet_params.sh`의 `make_params`가 release 트리의 `pc/fleet_core/fleet_core/data/fleet_params.yaml`에서 만든 사본이 진짜 `fleet_core.common.params.load_params`(release 소스)로 읽히고, 원본과 값이 다른 키가 월요일 프로필의 키뿐이고 값이 월요일 값이며, 정해진 키는 실제로 원본과 다르다. 줄 단위로도 바뀐 줄이 그 키뿐이다. **키와 값은 시기마다 달랐다:** 12-12 기준은 `dock_front: false` · `clean_edge_every: 1` · `clean_edge_corner_radius_m: 0.12` · `clean_max_laps: 1`(앞의 셋이 실제로 바뀜), 12-13 17시(release `ccb6c0993`)부터 `dock_exit_replan: true`를 더함. 도구: `scripts/r0_profile.sh` · `scripts/r0_params_check.py`(ros2 launch 없음). **지금(12-13 23:45 사용자 결정 뒤) 월요일 값:** `dock_front: false` · `clean_edge_every: 0` · `clean_edge_corner_radius_m: 0` · `clean_max_laps: 1` · `dock_exit_replan: true` · `clean_avoid: true`, 실제로 바뀌어야 하는 키는 dock_front · dock_exit_replan · clean_avoid(가장자리 바퀴 0과 원호 0은 원본 기본값과 같아 "바뀜"에서 뺐고 값만 본다. 창 1 가장자리 바퀴 고침이 합격하면 1 · 0.12로 되돌린다). 값의 출처는 `scripts/r0_params_check.py` WANT.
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

### 0.7 동기화 없는 release로 바꿈 (12-12 05시, H4 3판 불합격 뒤, 판 전)

**까닭:** 팀 dev 동기화의 H4 3판이 병합 조건을 채우지 못했다. 그래서 개인 main에 동기화를 넣지 않는다. release 트리는 `origin/main a3b81e005` + `feat/demo-nav-1214`(끝 SHA 미정, 미리 보기 `26e9a31ea`) + `feat/fw-corner-arc-1214 95590d6e8` + `1284ed4ed` + `feat/demo-profile-1214 b66bc9035`이다. 이 도구 브랜치는 동기화 브랜치 위에 있어 release에 병합하지 않는다. 이 worktree에서 release 빌드를 대상으로 돈다. 0.1 ~ 0.6의 글은 그대로 두고, 맞지 않는 곳은 이 절이 앞선다.

**판 전에 확인한 트리:** `git merge-tree`로 미리 합쳤다(충돌 없음, 커밋하지 않은 임시 객체).
- A `c4666b927`: main + arc + profile
- F `1dd4530ec`: main + demo-nav `26e9a31ea` + arc + `1284ed4ed` + profile

아래 "확인함"은 이 두 트리의 진짜 파일로 본 것이다.

**R0 프로필**
- 바뀐 기준: main의 `fleet_params.yaml`에는 `dock_front` 키가 없다. `fleet_params.sh`는 키가 없으면 파일을 그대로 둔다.
  - 원본과 값이 다른 키는 `clean_edge_every 0→1`, `clean_edge_corner_radius_m 0→0.12`, `clean_max_laps`(값 1)뿐이어야 한다.
  - 앞의 둘은 실제로 바뀌어야 한다.
  - `dock_front`는 원본 · 사본의 어느 줄에도, `load_params` 결과에도 없어야 한다.
  - 0.2의 `dock_front: false` 조건은 이것으로 바꾼다(`scripts/r0_params_check.py`).
- 도구 고침: `test_robots.sh`와 `test_fleet.sh`는 `BASE_REV`가 없으면 앞뒤 비교를 `건너뜀`으로 적는다. 0.2 기준으로는 그것만으로 불합격이었다(동기화와 무관한 도구 결함, 이번 확인에서 찾음). `r0_profile.sh`는 이제 `BASE_REV=a3b81e005`를 준다. 이 커밋은 시연 프로필을 넣기 전 main이고, demo-profile README가 비교 기준으로 적은 값이다.
- 확인함: A와 F 모두 `git clone --shared` 사본에서 `r0_profile.sh`의 R0이 PASS였다.
  - test_robots · test_fleet: 끝 코드 0, `실패 0`, `건너뜀` 0.
  - params_check 차이: `{'clean_edge_every': [0, 1], 'clean_edge_corner_radius_m': [0, 0.12], 'clean_max_laps': [0, 1]}`.
  - 바뀐 줄: 그 세 키만.
  - `dock_front`: 원본에도 사본에도 없음.

**R2 전체 시험**
- 트리에 없는 묶음: 시험 폴더가 release 트리에 없으면 `full_tests_rel.sh`가 `<묶음> not in tree`로 적고 돌지 않는다.
  - `r2_judge.py`가 받는 것은 `NOT_IN_MAIN` 넷(`log_ingest` · `log_recorder` · `design_logdb` · `tools_ci`)이 src에도 정말 없을 때뿐이다. 그 밖의 묶음이나 gtest 패키지가 트리에 없으면 판정 불가다.
  - 받는 넷은 12-11 main G2(`g2/summary_main.txt`, main `2c2475de`)에서도 `absent`였다. 미리 보기 F에도 없음을 확인했다. F에 있는 것: `design/db`, `pc/service_bridge`, gtest 패키지 넷.
  - `absent`는 "트리에 있는데 돌지 않음"으로만 쓴다(gtest 패키지 폴더는 있는데 colcon이 모름 등). 계속 판정 불가다.
- 알려진 실패(0.6을 바꿈): 12-11 G2의 main 쪽(`g2b/compare_b.txt`의 `main 1/1` 열과 `g2/summary_main.txt`)에서 다시 뽑았다. main도 실패한 것은 둘뿐이다.
  - `service_bridge::<run>::exit code`
  - `design_db::<run>::exit code`
  - 둘 다 `psycopg` 없음으로 conftest에서 끝난다(기록 문서 2.2).
  - 0.6의 나머지 다섯(`log_ingest` 1 · `log_recorder` 3 · `design_logdb` 1)은 그 묶음이 트리에 없어 해당 없다.
  - psycopg 줄이 있어야만 빼는 규칙은 그대로다.
- main `2c2475de` → `a3b81e005` 사이의 코드 변경: `fleet_core/tuck.py`, `pode_nav_config`, `fleet_gz_sim` launch, `tools/real_pode`와 그 시험들. 12-11 main G2 뒤라 이 범위의 결과는 이번 판이 처음이다.

**R3 팀 시나리오:** 시나리오 목록은 늘 src에서 읽는다. F에는 `real_*`를 뺀 시나리오가 19개다(동기화 트리는 21개, `dock_front_fail_retry` · `dock_front_orders`가 없음). 도메인은 100 ~ 118이다. 규칙은 그대로다.

**R4 수동 출고: 그대로 돈다(해당 없음 아님).**
- 근거: `git grep manual_ship origin/main`이 `pc/fleet_core/fleet_core/arm/jobs.py`, `common/commands.py`, `manager.py`, `manager_route.py`, `pc/fleet_manager/fleet_manager/fleet_manager_node.py`, `test_manual_ship.py`에 걸린다.
- 계약 1.7에 `/fleet/manual_ship` · `/fleet/force_input` · `/fleet/set_lock`이 있다. `ForceInput` · `RobotCommand` · `SetLock` srv, `service_bridge.tools.board_trips_stub`, 사건 `MANUAL_SHIP_DONE` · `SWAP_FAILED` · `SWAP_RETRY`, 가짜 팔 `swap_fail`도 F에 있다.
- 종합 규칙은 R0 ~ R7 그대로다.
- 한계: 12-11 G5는 합친 트리에서만 돌았고, main 바탕 트리에서는 돈 적이 없다. `ms_*.yaml` 머리 주석의 "dock_front 켬"은 맞지 않는다(시나리오 키가 아니라 판정과 무관).

**R5 · R6 도크 확인**
- D1(WORK · OUTBOUND의 `DOCKED`마다 앞 자리 `DOCK_FRONT`)은 해당 없다. 판정에서 빼고 값만 `dock_d1_not_applicable`로 기록한다(`scripts/rel_gz_judge.py`).
- 근거: `git grep DOCK_FRONT origin/main`과 `git grep dock_front origin/main`이 트리 전체에서 0줄이다. F의 `pc` · `sim` · `interfaces` · `bringup`에서도 0줄이다. 동기화 트리에는 `pc/fleet_core/fleet_core/traffic/zone/drive.py:85`에서 난다.
- D2(도크 실패 0) · D3(`DOCKED` WORK ≥ 8 · OUTBOUND ≥ 8)은 그대로다. F의 `DOCKED` 사건은 `traffic/zone/results.py:90`(`at {dest}:`)이다.

**0.5 첫째 · 둘째 줄을 바꿈:** main에는 `dock_front`가 없다. 그래서 Gazebo도 실물 프로필도 앞 자리 없이 도크로 들어간다. Gazebo 판의 도킹 흐름은 실물 시연과 같은 "dock_front 없음"이다(도크 대역은 Gazebo `sim_dock_stub`, 실물은 PC `dock_wait`로 서로 다르다).

**R7 청소 칸**
- 바꾼 것은 없다.
- 확인함(F):
  - `cleaner_cell.sh`의 사본 만들기가 진짜 `load_params`로 세 키만 바꾼다.
  - `gz.launch.py`에 필요한 인자 아홉과 `monitor`가 있다.
  - `end_after_clean_laps`는 없다. 그래서 `monitor:=false` 판 끝은 0.5대로다.
  - F에도 있는 것: `CLEAN_EDGE_DONE` · `CLEAN_LAPS_END`(`traffic/zone/cleaning.py`), `FOOTPRINT`(`coverage.py`), `sim_shelves` · `bounds`(`fleet_map.py`), `/<robot>/sim/truth`.

**도구를 어디서 읽나**
- 이 worktree에서 읽는 것(동기화 브랜치에만 있음): 12-11 `compare.py` · `fix_xml.py` · `manual_ship_driver.py` · `g5_check.py` · `g5/scenarios` · `g4/dock_check.py`, R7 시나리오.
- 빌드 트리에서 읽는 것: 창 3 `results/2026-12-11/narrow_gap_costmap/scripts`(`common.sh` · `g4/run_g4.sh` · `g4/judge_gz.py` · `h4/run_h4.sh` · `h4/h4_judge.py` · `gz_guard.sh`). 이것은 main `a3b81e005`에 있다(F에서 `DOMAIN=${G4_DOMAIN` · `DOMAIN=${H4_DOMAIN` · `stop_launch()` 각 1줄, `domain_ok` 70 ~ 99).

**느슨해진 기준(이 절로)**
- R5 · R6의 D1을 뺐다(트리에 그 흐름이 없음).
- R2에서 위 넷이 트리에 없어도 판정 불가로 보지 않는다(0.2대로면 `absent` = 판정 불가). main에 없는 묶음이라 시험 범위는 12-11 main G2와 같다.
- R0의 `dock_front: false` 조건을 "키가 없음"으로 바꿨다.

**확인하지 못한 것:** demo-nav 끝 SHA(미리 보기 `26e9a31ea`로만 봤다), main 바탕 트리의 G5 · G3 · 전체 시험 · 빌드, Gazebo 판 전부.

### 0.8 동기화를 넣은 release로 다시 만듦 (12-12 오후, 사용자 11:45 지시 D, 판 전)

**언제 도나:** C(팀 dev H4 3판, 동기화 브랜치 `docs/merge_team_dev_sync_2026-12-11.md` 0.8절)가 병합 조건을 채워 개인 main에 동기화가 들어간 뒤에만 돈다. C가 조건을 못 채우면 이 절은 쓰지 않고, `09793918e`를 월요일 후보로 둔 채 보고한다.

**트리:** 새 main(= `a3b81e005` + `merge/team-dev-sync-2026-12-11`(키트가 사본의 `dock_front`를 끄는 고침 포함) + 창 1 `fix/clean-tuck-clear-1212`(붙어 서기 틈 0.05)) 위에 차례로 합친다.
1. `fix/bag-topics-test-2026-12-12` `798c1e61a` = 창 3 `feat/demo-nav-1214` `eeac89244` + 시험 고침 하나(지난 R2 불합격 원인인 `test_coverage_report.py`의 낡은 토픽 목록 읽기만 고침)
2. 창 1 `feat/fw-corner-arc-1214` `95590d6e8`
3. `fix/gz-stand-in-park-dock` `1284ed4ed`
4. `feat/demo-profile-1214` `b66bc9035`. `tools/real_pode/transport_cleaner/fleet.sh`가 충돌하면 `b66bc9035` 쪽을 쓴다(사본의 `dock_front`를 끄는 일은 그쪽 `fleet_params.sh`가 한다)
5. md5_check 고침 `09793918e`(cherry-pick)
6. H4 실행기 고침 `fix/h4-runner-2026-12-12` `5a30e9c67`(시험 도구만, R6이 쓴다)

1의 시험 고침과 6은 지시 목록 밖이다. 둘 다 시험과 시험 도구만 바꾸고 로봇 · PC 동작은 바꾸지 않는다(자율 결정, 보고에 적는다).

미리 합쳐 본 것(12:48, 버리는 worktree, 새 main 대신 main + 동기화 + 창 1 고침): 4의 `fleet.sh` 하나만 충돌했다. `b66bc9035` 쪽을 쓰면 키트의 `fleet.sh` · `fleet_params.sh`가 `b66bc9035`와 같다. 동기화 브랜치의 새 시험 `test_fleet_dock.sh`는 이 키트로도 통과했다(사본 `dock_front: false`, launch에 대역 셋과 그 사본).

**기준:** 0.7절은 이 release에 쓰지 않는다. 0.1 ~ 0.6을 그대로 쓴다. 동기화가 들어간 트리이므로 원래 기준이 맞다. 도구는 `78df585cf`의 바꿈(R0 · R2 · D1)을 되돌렸고, `r0_profile.sh`의 `BASE_REV=a3b81e005` 고정(`78df585cf` · `dc968747d`)은 동기화와 무관한 도구 결함 고침이라 남겼다. 판정 도구 시험 32개 통과.
- R0: 0.2 그대로. 원본 `fleet_params.yaml`에 `dock_front: true`가 있고 사본은 `false`이며, 값이 다른 키는 `dock_front` · `clean_edge_every` · `clean_edge_corner_radius_m` · `clean_max_laps`뿐이다.
- R2: 0.2 그대로. 묶음이 트리에 없거나 돌지 않으면 판정 불가다. 알려진 실패는 0.6의 다섯(모두 psycopg 없음, 로그에 그 줄이 있을 때만)이다.
- R3: 시나리오 목록은 src에서 읽는다(동기화 트리는 `real_*`를 빼고 21개, 도메인 100 ~ 120).
- R4: 그대로. 이번 트리에는 수동 출고가 있다.
- R5 · R6: D1(DOCKED마다 앞 자리 `DOCK_FRONT`)을 다시 판정한다. Gazebo는 시뮬 기본 `dock_front: true`로 돈다.
- R6: 6의 실행기로 돈다. 청소 바퀴는 1이다(`H4_CLEAN_MAX_LAPS` 기본 1: 첫 바퀴 뒤 P-1에 남는다. 월요일 프로필의 `CLEAN_MAX_LAPS` 1과 같다). 가드 감시자가 판 중에 멈춘 판은 무효다. **지난 R6(바퀴 끝없음)과 장면이 다르다:** 청소 로봇의 둘째 바퀴는 보지 않는다.
- R7 · 0.3 · 0.4: 그대로.
- 결과 폴더: 헤드리스 `~/gg_build/r1214`(지난 `09793918e` 결과는 이 브랜치 `headless/`에 옮겨 두었고, 판을 시작하면 지워진다), Gazebo `~/gz_runs/r1214/a2`. 도메인 · 잠금 · 가드는 0.1 그대로다(Gazebo는 칸 1).

**알려진 한계(판 전):**
- 0.5의 첫 두 줄이 다시 맞다. Gazebo는 `dock_front` 켬 + 시뮬 도크 대역이고, 실물은 `dock_front` 끔 + PC 대역(`dock_wait`)이다. 실물 조합은 R0(사본)과 동기화 브랜치의 헤드리스 확인(0.8.1절, `real_three_orders` 꼴)으로만 본다.
- `fleet_manager` 시험이 지난 두 실행에서 하나씩 다른 시험으로 실패했다(`order_burst` GOAL_RETRY, `test_mode_wiring`). 0.2의 다시 돌기 규칙 그대로 판정한다.

**0.8 결과(12-12 13:1x): 쓰지 않음.** C의 전제(창 1 붙어 서기 5판 합격)가 채워지지 않아 C를 돌지 않았고 main에 동기화가 들어가지 않았다. 그래서 release를 다시 만들지 않았고 이 기준으로 돈 판은 없다. 월요일 후보는 `09793918e` 그대로다(결과는 9절).

### 0.9 release/demo-1214b (12-12 15:00 사용자 지시 B · C, 판 전)

**대상:** 새 배포 후보 브랜치 `release/demo-1214b`. `release/demo-1214`(`09793918e`)는 그대로 두고 두 후보의 결과를 나란히 적는다. 어느 것을 쓸지는 사용자가 고른다.

**트리(바탕은 브랜치 README 맨 위와 10절 결과에 적는다):**
- 바탕: 팀 dev H4 3판(동기화 문서 0.8 · 0.8.3)이 병합 조건을 채워 개인 main에 병합되면 그 새 main, 아니면 `a3b81e005` + `merge/team-dev-sync-2026-12-11` 끝 + 창 1 `fix/clean-tuck-clear-1212` 끝. 창 1 브랜치 끝에는 15:00 창 1 지시의 통로 끝 고침(`tuck.plan`)과 청소 로봇만 plan_keep 끔(gz.launch 새 인자, 키트 `robots.sh`가 청소 로봇에 `PLAN_KEEP=0`)이 들어간 뒤의 커밋을 쓴다.
- 그 위에 0.8의 1 ~ 6을 같은 차례로 합친다: `798c1e61a`(`eeac89244` + 낡은 토픽 시험 고침), `95590d6e8`, `1284ed4ed`, `b66bc9035`(`fleet.sh` 충돌은 `b66bc9035` 쪽), md5_check 고침 `09793918e` cherry-pick, H4 실행기 고침 `5a30e9c67`(시험 도구만, 지시 목록 밖, R6이 씀). 동기화 브랜치의 키트 고침 `ff0747989`(사본의 `dock_front` 끄기)는 `b66bc9035`의 `fleet.sh` · `fleet_params.sh`로 바뀐다. 같은 일을 `fleet_params.sh`가 하고, 동기화 브랜치의 `test_fleet_dock.sh`가 이 키트로 통과한다(19:2x 초안 트리 `3bbc4e5fe`의 깨끗한 WSL 사본에서 `test_robots.sh` · `test_fleet.sh` · `test_fleet_dock.sh` 모두 통과, 창 1 고침 전).
- 월요일 프로필은 `demo_1214.conf` 그대로: `DOCK_MODE=wait`, `DOCK_FRONT=false`, `CLEAN_EDGE_EVERY=1`, `CLEAN_CORNER_R=0.12`, `NAV_CTL=a3g`, `NAV_PLANNER` 빈 값(NavFn), `LOCAL_INFLATION` 빈 값.

**기준:** 0.8과 같다(0.1 ~ 0.6 그대로, 0.7은 쓰지 않음). `09793918e`(9절)와 같은 R0 ~ R7이다. 두 후보를 같은 잣대로 견주려고 항목을 더하거나 빼지 않는다. 다른 점:
- **끝까지 돈다(15:00 세 창 공통 규칙):** 결과마다 합격 · 불합격을 그대로 기록하고 뒤 항목을 이어서 돈다. 헤드리스(`rel_headless.sh`)는 원래 R1 빌드 실패 때만 R2 · R3 · R4를 건너뛴다. Gazebo 큐는 `REL_GZ_ON_FAIL=continue`로 띄운다(`scripts/rel_gz_loop.sh`, 시험 `scripts/tests/test_rel_gz_loop.sh`): 0.3의 "같은 항목 두 번 실패 · 판정 불가면 큐가 멈춘다"를 "그 장면을 불합격 · 판정 불가로 기록하고 다음 장면으로 간다"로 바꾼다. 장면 안의 규칙(R5 · R6 첫 판 실패 때 한 판 더, R7 늘 두 판, 무효 판 다시 재기)과 판정은 그대로다. 판을 돌 수 없을 때(실행기 끝 코드 이상, 장면 끝 코드 1)는 여전히 멈춘다. 종합(0.4)은 그대로다.
- **R0:** 창 1의 plan_keep 고침이 바꾼 `robots.sh` · `test_robots.sh`를 포함해, release 트리에 있는 키트 시험을 그대로 돈다. 관제 파라미터 사본의 다른 키는 0.8과 같은 넷이어야 한다(plan_keep은 로봇 쪽 스위치라 관제 파라미터 사본에 들지 않는다고 본다. 창 1 커밋이 관제 키를 더해 사본이 달라지면 기준대로 불합격으로 적는다).
- **R4:** 동기화로 수동 출고가 들어왔으므로 `09793918e`의 R4(NOT_IMPLEMENTED)와 달리 실제로 판정된다.
- **R6:** 청소 로봇 O_IN 앞 초는 0.2대로 기록만 한다. 11:45 지시의 "191.6 s 넘으면 막힘"은 판정 항목에 넣지 않고(`09793918e`와 같은 잣대), 넘으면 보고에 따로 적는다.
- **결과 폴더:** 헤드리스 `~/gg_build/r1214`(지난 `09793918e` 결과는 이 브랜치 `headless/`에 있고, 판을 시작하면 지워진다), Gazebo `~/gz_runs/r1214/b1`, 종합 표 이 폴더 `verdict_b/`(`rel_judge.py final ~/gg_build/r1214 ~/gz_runs/r1214/b1`). 도메인 · 잠금 · 가드는 0.1 그대로(Gazebo는 15:00 잠금 순서 3번, 칸 1). `REL_GZ_ON_FAIL`을 빈 값으로 주면 기본(stop)이다.

**알려진 한계(판 전):**
- 0.8의 한계 그대로(Gazebo는 `dock_front` 켬 + 시뮬 도크 대역, 실물은 `dock_front` 끔 + PC 대역).
- 청소 로봇 plan_keep 끔은 실물 키트(`robots.sh`) 스위치다. Gazebo R5 ~ R7 실행기는 창 1의 새 gz.launch 인자를 주지 않으므로 Gazebo는 시뮬 기본(plan_keep 켬)으로 돈다. 그 동작은 창 1의 붙어 서기 장면 5판(잠금 2번)이 본다.
- 붙어 서기 틈 0.05는 창 1 5판 판정 "불합격(끝 조건 빈틈, 붙어 서기 항목은 유효 4판 모두 통과)"을 그대로 둔 채 넣는다(사용자 15:00 지시).

### 0.10 기록용 판: 청소 로봇 plan_keep 끔 × 동기화 트리 (12-12 19:5x, 판 전, 판정 없음)

- **왜:** release/demo-1214b의 실물 키트는 청소 로봇에 `PLAN_KEEP=0`을 붙인다(창 1 `231a7d61a`). 회귀 R6 · R7(0.9)은 `09793918e`와 같은 잣대로 시뮬 기본(`cleaner_plan_keep` true)으로 돌고, 창 1의 붙어 서기 5판(잠금 2번)은 `cleaner_plan_keep:=false`이지만 동기화가 없는 트리(옛 main 바탕, P-1 y 0.10, `dock_front` 키 없음)에서 돈다. 그래서 "청소 로봇 plan_keep 끔 × 팀 dev 동기화" 조합을 Gazebo에서 본 판이 없다(창 1 지적).
- **무엇:** 회귀 R5 ~ R7이 끝난 뒤(15:00 잠금 순서 4번 "그 밖", 칸 1) release 빌드 그대로 H4 1판. 실행기는 release 트리 `823741704`의 `run_h4.sh` 사본(`extra_pk0/ngc/`)에서 launch에 `cleaner_plan_keep:=false` 하나만 더한 것이다. 도메인 87, 결과 `~/gz_runs/r1214/b1_pk0`, 띄우기 `extra_pk0/run_pk0.sh`.
- **기록만 한다:** `h4_judge.py` 항목(출고 8/8, `CLEAN_STUCK` 0, 벽 · 진열대 최소 틈 > 0, 판 전체 발자국 접촉 0, 만남 항목, 모든 로봇 IDLE, pode_fsm 죽음 0)과 도크 D1 ~ D3, 청소 로봇 O_IN 앞 초, 그리고 청소 로봇이 실제로 길 유지 없이 떴는지(launch.log). 1판이라 회귀 판정 · 종합(0.4)에 넣지 않는다. 결과는 10절에 그대로 적는다(나쁘게 나와도 다시 돌지 않는다, 무효 판은 실행기 규칙대로 다시 잰다).

### 0.11 959a88d48을 release 끝에 넣는 확인 (12-12 20:0x, 판 전)

- **왜:** 창 1이 `231a7d61a`(1214b에 들어감) 안의 `79b1141d1`에서 결함을 찾았다. `tools/real_pode/real_pode.launch.py` `_fsm()`이 `plan_keep`을 `LaunchConfiguration(...).perform`으로 읽어, `plan_keep`을 선언하지 않고 `_fsm`만 부르는 launch(`tools/test/test_real_pode.py`의 `PROBE_LAUNCH`)에서 pode_fsm이 뜨지 못한다. 그래서 `7a7a03f93`의 R2에서 `test_launch_dock_aside_moves_real_fsm_server` 2건이 떨어질 것으로 본다. 로봇은 `start.sh` → `real_pode.launch.py`가 늘 `plan_keep`을 선언하므로 동작이 같다. 고침은 `fix/clean-tuck-clear-1212` `959a88d48`(선언이 없으면 기본 켬, 시험 하나 더함).
- **회귀는 그대로:** R0 ~ R7은 0.9대로 `7a7a03f93`에서 끝까지 돌고, R2를 포함해 판정을 그대로 적는다. Gazebo R5 ~ R7은 시뮬 launch(`gz.launch.py`)라 `real_pode.launch.py`를 쓰지 않으므로 `7a7a03f93` 빌드로 돈다.
- **헤드리스가 끝난 뒤:** `release/demo-1214b` 끝에 `959a88d48`을 합쳐 새 끝을 만든다. 새 끝에서 확인할 것(모두 기록, 하나라도 어긋나면 그대로 적고 새 끝을 후보로 올리지 않는다):
  1. `git diff --stat 7a7a03f93 <새 끝>`이 `tools/real_pode/real_pode.launch.py` · `tools/test/test_real_pode.py`(그리고 README 설명)뿐이다.
  2. 깨끗한 WSL 사본(`git clone --shared` + `checkout --detach <새 끝>`, 빌드는 R1 빌드 `~/gg_build/r1214/release/src/install` 환경)에서 `python3 -m pytest -q tools/test/test_real_pode.py` 실패 0(시험 도메인은 R2와 같은 잠금 `~/.s1211_pinned.lock` 안).
  3. 같은 사본에서 `tools/real_pode/transport_cleaner/test_robots.sh`(BASE_REV=a3b81e005) 실패 0.
- **README의 두 후보 표:** 1214b 회귀 결과는 `7a7a03f93`의 것이고, 새 끝은 위 셋으로만 더 확인했다고 함께 적는다.
- **더함(21:2x, 판 전, 회귀 R2를 본 뒤):** 창 1의 `fix/corner-arc-ref-1214b` `e21041ecb`도 같은 새 끝에 넣는다. R2의 `fleet_core` `test_coverage_edge.py::test_default_plan_is_the_plan_from_before_the_corner_arc[v7]` 실패는 `95590d6e8`의 기준 파일(원호 전 계획)이 동기화 전 P-1 (0.12, 0.10)으로 만들어졌기 때문이다(소스만 바꿔 돈 결과: `95590d6e8` 통과, `18ea6d86b`부터 실패). 고침은 기준 파일의 v7 `home` 한 값과 시험 주석 한 줄이다. 그래서 확인 1의 허용 파일에 `pc/fleet_core/test/data/coverage_plan_before_corner_arc.json` · `pc/fleet_core/test/test_coverage_edge.py`를 더하고, 확인 4로 같은 사본에서 `pc/fleet_core`의 `python3 -m pytest -q test/test_coverage_edge.py` 실패 0을 더한다.
- **넣지 않는 것:** R2의 `fake_robots` `test_world_cleaner` 4건과 `pode_fsm` `test_ros_no_motion` 1건은 12-11 G2에 적힌 ZoneWorld `dock_front` 문제이고, 고침은 팀 PR 브랜치 `fix/zoneworld-dock-front-2026-12-11`에만 있다(15:00 지시 목록 밖, 팀에 낼 PR 거리). 새 끝에서도 이 5건은 실패로 남고, 그대로 적는다.

### 0.12 실물 설정 Gazebo 여섯 판 (사용자 12-12 21:40 지시 B, 21:4x, 판 전)

- **왜:** 사용자가 ②(release/demo-1214b)를 1순위로 두고, 일요일에 고를 근거로 "실물 설정에서도 R5 · R6이 되는지"를 보게 했다. 회귀 R5 · R6(0.9)은 시뮬 기본(`dock_front` 켬, 청소 로봇 `plan_keep` 켬)으로만 돌았다.
- **트리:** `release/demo-1214b` 새 끝 `d71384f17` = `0cb3a0378` + 21:40 지시 C의 ZoneWorld 시험 · 시뮬 세계 커밋 열 개(팀 PR 브랜치 `fix/zoneworld-dock-front-2026-12-11`에서 cherry-pick, 주차 y 0.103 `9e7a8cc09`는 뺌). `7a7a03f93`과의 차이 13파일은 시험, 헤드리스 세계(`sim/fake_robots`의 `fake_pode_node.py` · `dock_front.py` · `world/`), 원호 기준 파일, `real_pode.launch.py`(0.11)뿐이다. Gazebo launch는 `fake_robots`에서 `scenario` · `battery` · `common`과 가짜 팔만 쓰고 바뀐 파일은 쓰지 않는다(`grep`, 이 절 판 전). 빌드는 `rel_headless.sh d71384f17`이 만든 `~/gg_build/r1214/release/src/install`이다(헤드리스 R0 ~ R4도 그 실행이 같은 커밋으로 다시 잰다. 앞 실행의 폴더는 `~/gg_build/r1214_7a7a03f93`으로 옮겨 둠).
- **판(차례대로, 칸 1, 창 3 잠금 5번 다음):** E에 쓰는 두 장면을 먼저 돈다.
  1. `r5df0` R5 2판, `dock_front: false`(월요일 실물 설정). 실행기 `b2140/ngc/g4/run_g4.sh`는 release 트리 사본에 `G4_DOCK_FRONT=false` 스위치 하나만 더했다. 판마다 설치본 `fleet_params.yaml`에서 `dock_front`만 false로 바꾼 사본을 만들고, 진짜 `load_params`로 다른 키가 그것뿐인지 본 뒤(`params_check.txt`), `fleet_params_file:=`로 준다. 도메인 86.
  2. `r6pk0` R6 2판, `cleaner_plan_keep:=false`(월요일 실물 설정). 실행기 `b2140/ngc/h4/run_h4.sh`는 0.10 사본과 같은 줄 하나만 더했다. 도메인 87.
  3. `r5def` R5 2판, 시뮬 기본(0.9 R5와 같음, `b2140/ngc/g4/run_g4.sh` 스위치 없음).
  - 띄우기: `b2140/run_b.sh d71384f17`(칸 1을 스스로 잡고, 차 있으면 75로 끝남). 결과 `~/gz_runs/r1214/b2140/`.
- **판정(0.9 그대로, 한 곳만 바꿈):**
  - 판마다 `scripts/rel_gz_judge.py run`(0.9: R5는 `judge_gz` 여섯 항목 + D1 ~ D3, R6은 `h4_judge` 기능 항목 여덟 + D1 ~ D3, 시간은 기록만) 뒤 `b2140/b_judge.py run`.
  - **바꾼 곳, `r5df0`의 D1:** D1(WORK · OUTBOUND의 `DOCKED`마다 앞 자리 `DOCK_FRONT`)은 앞 자리를 끈 설정에서는 만들어질 수 없다. 0.4의 앞 예(`dock_front`가 없는 트리에서 D1 뺌)처럼 판정에서 빼고 원래 값은 `d1_raw`로 남긴다. 대신 설정이 실제로 먹었는지를 판정에 넣는다: `events.csv`의 `DOCK_FRONT` 줄 0(출처가 있든 없든 하나라도 있으면 불합격), `params_check.txt`에 `dock_front` true→false 한 키만 다르다는 줄(없으면 판정 불가). D1의 다른 몫인 "출처 없는 도크 사건 0"(`dock_check` `no_source`)은 그대로 판정한다. D2 · D3과 여섯 항목도 그대로다.
  - 판: 판정 불가가 있으면 판정 불가, 이유가 있으면 불합격, 아니면 합격.
  - 장면: 두 판 모두 합격이어야 합격, 한 판이라도 불합격이면 불합격, 그 밖은 판정 불가. 0.9처럼 떨어진 뒤 다시 돌지 않는다(두 판 고정). 무효 판(RTF 등)은 실행기 규칙대로 같은 번호로 다시 잰다.
  - 21:40 지시 E의 B 몫: `r5df0` · `r6pk0` 두 장면이 모두 합격(`b_verdict.json`의 `e_b_part_pass`). `r5def`는 E에 넣지 않고 R5 멈춤이 시뮬 기본에서 다시 나는지 보는 기록이다.
- **멈춤:** 판정이 떨어져도 다음 판으로 간다(15:00 규칙). 판을 돌 수 없음(실행기 끝 코드가 판정 밖: `run_g4.sh`는 0 · 3 · 4 말고 모두, 1 = 설정 · precheck · 가드 · 판정 도구 멈춤 포함. `run_h4.sh`는 0 · 3 · 4 말고 모두)은 같은 판을 한 번 더 띄우고, 또 그러면 멈춘다(같은 실패 두 번). `r5def`는 `G4_DOCK_FRONT`를 빈 값으로 넘겨 바깥 환경이 새지 않게 한다.
- **판 전 고침(21:4x, Codex 검토 셋, 판을 돌기 전):** 위 D1 대체에 출처 검사를 남기고 `DOCK_FRONT`를 `events.csv`에서 직접 셈, R5 실행기 끝 코드 1을 "돌 수 없음"으로, `r5def`의 스위치를 비움. 시험 13개 통과.
- **기록만:** WORK · OUTBOUND 도킹 끝 어긋남(`dock.txt`), Nav2 `failed to plan` 줄 수(`launch.log`), 청소 로봇 O_IN 앞 초, 청소 로봇이 길 유지 없이 떴는지(`pk_evidence.txt`와 launch.log를 판 뒤에 사람이 본다).
- **0.10은 이것으로 갈음한다:** 0.10 기록용 판(`cleaner_plan_keep:=false` × 동기화 트리 H4 1판)은 `r6pk0`과 실행기 줄이 같고, 트리는 Gazebo에 닿는 파일이 같다. 그래서 따로 돌지 않는다.
- **판 전 확인:** `b2140/test_b_judge.py` 10개 통과(고친 뒤 13개).
- **판 뒤 도구 고침(23:1x, 기준은 그대로):** 키트 사본 `b2140/ngc/h4/h4_judge.py`는 저장소 뿌리를 자기 위치에서 세어 `results/2026-12-02/cleaner_h4/gz/analyze_h4.py`를 찾는데, 키트 안에서는 깊이가 달라 `ModuleNotFoundError`로 끝났다. 그래서 `r6pk0` 1판이 "판정 불가(judge_one.jsonl 없음)"가 되었다. 판은 유효하다(DONE, 실시간 비율 검사 통과). 판정기는 release 트리 원본과 바이트까지 같으므로, `b2140/rejudge_h4.sh <번호>`로 원본 자리의 같은 판정기를 써서 `h4_judge` → `rel_gz_judge.py run h4` → `b_judge.py run r6pk0`를 run_b.sh와 같은 차례로 다시 돈다(두 파일이 같은지 `cmp`로 먼저 본다). 돌고 있는 `run_b.sh`는 고치지 않았다(bash가 도는 스크립트를 이어 읽음). 같은 결함이 0.10 사본(`extra_pk0/ngc`)에도 있었지만 그 판은 돌지 않았다. `r6pk0` 2판도 같은 식으로 다시 판정한다. 길 유지 끔 확인(`pk_evidence.txt`의 grep 무늬가 맞지 않아 비어 있음)은 launch.log의 `podeN.plan_keep]` 줄로 본다: `r6pk0` 1판은 pode1 · pode2뿐, 회귀 R6 1판(`b1/h4/1_on`)은 pode3도 있다. 돌연변이 둘(`DOCK_FRONT` 사건을 불합격으로 세지 않음, 장면에서 불합격을 보지 않음)은 각각 시험 1개 · 2개가 잡았다. `bash -n` 통과.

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
# 0.9(release/demo-1214b): 장면이 불합격 · 판정 불가여도 다음 장면으로 가게
MSYS_NO_PATHCONV=1 wsl -e env REL_GZ_ON_FAIL=continue bash /mnt/c/Users/pjw/ros2camp/wt/relkit-1214/results/2026-12-12/release_demo_1214/scripts/rel_gz_start.sh <REL> b1
```

종합 표(둘이 끝난 뒤):

```bash
MSYS_NO_PATHCONV=1 wsl -e bash -c 'python3 /mnt/c/Users/pjw/ros2camp/wt/relkit-1214/results/2026-12-12/release_demo_1214/scripts/rel_judge.py final ~/gg_build/r1214 ~/gz_runs/r1214/a1 --out /mnt/c/Users/pjw/ros2camp/wt/relkit-1214/results/2026-12-12/release_demo_1214/verdict'
# 0.9(release/demo-1214b): Gazebo 폴더 b1, 종합 표는 verdict_b에(09793918e의 verdict/는 그대로 둔다)
MSYS_NO_PATHCONV=1 wsl -e bash -c 'python3 /mnt/c/Users/pjw/ros2camp/wt/relkit-1214/results/2026-12-12/release_demo_1214/scripts/rel_judge.py final ~/gg_build/r1214 ~/gz_runs/r1214/b1 --out /mnt/c/Users/pjw/ros2camp/wt/relkit-1214/results/2026-12-12/release_demo_1214/verdict_b'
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
| `scripts/rel_gz_loop.sh`, `scripts/tests/test_rel_gz_loop.sh` | 장면 큐(`REL_GZ_ON_FAIL=stop` 기본 · `continue`, 0.9)와 그 시험 |
| `scripts/rel_gz_judge.py` | Gazebo 판마다 실패 까닭(12-11 g4_judge.py 바탕, 시간 기록만), 같은 실패 두 번 규칙, `rel_gz_verdict.json` |
| `scripts/cleaner_cell.sh`, `scripts/cleaner_judge.py` | R7 판 하나(gap4 run_gap4.sh + 창 3 run_h4.sh 바탕), R7 판정 |
| `scripts/rel_judge.py` | R3 · R4 판정, 헤드리스 종합, 전체 종합과 한글 표 |
| `scripts/tests/test_judges.py` | 판정 도구의 가짜 입력 시험(ROS 없이) |
| `scenarios/gz_v7_cleaner_solo.yaml` | R7 시나리오(12-10 gap4 것, 머리 주석만 더함) |

## 9. 결과 (release `09793918e`, 판정 뒤에 더함, 위 기준은 바꾸지 않음)

- 판정 표: `verdict/release_verdict.md`(`rel_judge.py final`). **release 회귀: 불합격**(R2 · R4).
- 헤드리스: 12-12 05:04에 시작한 첫 실행은 05:41 Windows 업데이트 재시작(창 3 보고 13절)으로 전체 시험 중간에 끊겼다. 같은 커밋으로 11:31 ~ 12:39에 처음부터 다시 돌았고 그 결과가 `headless/`다. Gazebo(`gz_a1/`)는 05:06 ~ 05:28 첫 실행 그대로다. 두 쪽 커밋이 같아 한 트리의 판정으로 합쳤다.
- R2 불합격 [확정]: `tools_test`의 `test_coverage_report.py::test_sim_record_adds_truth_and_clock_to_the_real_topics`가 혼자 다시 돌아도 실패했다. 창 3 `feat/demo-nav-1214`의 `5e10093fe`가 `bag_record.sh`의 토픽 목록을 `topics='...'` 변수로 옮겨 명령 줄이 `"^/$1/($3)$"`가 되었는데, 이 시험은 명령 줄의 글자를 읽어 `$3`을 토픽 이름으로 보았다. 실물 녹화의 기본 토픽 열 개는 main과 같다(시험의 읽는 방식만 낡음). 고침은 `fix/bag-topics-test-2026-12-12` `798c1e61a`(시험 파일만, 10 passed). 다른 하나 `fleet_manager` `test_mode_wiring`의 시스템 모드 시험은 혼자 다시 돌아 통과해 간헐로 셌다(05시 첫 실행에서는 이 시험이 통과하고 `order_burst` 가짜 판이 GOAL_RETRY 1회로 실패했다. 두 실행 다 수동 출고 세 경우와 동시에 돈 묶음이다).
- R4 불합격 [확정]: 세 경우 모두 `/fleet/manual_ship`이 `NOT_IMPLEMENTED`("주문 쪽 미구현", `pc/fleet_core/fleet_core/manager.py:450`). 수동 출고는 팀 dev 동기화에만 있고 이 release(동기화 없음)에는 없다. main과 같은 상태이고, 월요일 단계에 수동 출고는 없다.
- R0 · R1 · R3(19 시나리오) · R5 · R6 · R7 합격. 숫자는 판정 표.

## 10. 결과 (release/demo-1214b `7a7a03f93`, 판정 뒤에 더함, 0.9 · 0.10 · 0.11 기준은 바꾸지 않음)

- **때:** 헤드리스 19:48:52 ~ 21:13:16(칸 밖, nice 10). Gazebo 20:22:10 ~ 21:08:02(칸 1, 15:00 잠금 순서 3번, `REL_GZ_ON_FAIL=continue`). 두 쪽 모두 커밋 `7a7a03f93990fb518eaae98c53532cda497c7698`(`verdict_b/release_verdict.md` 첫 줄).
- **결과 폴더:** `headless_b/`(헤드리스 로그 · 판정 · 다시 돈 시험 로그), `gz_b1/`(Gazebo 판, bag 자료는 뺌), `verdict_b/`(종합 표).
- **종합: release 회귀 불합격**(`rel_judge.py final` 끝 코드 4). 판정은 아래 그대로다.

| 항목 | 판정 | 근거 (09793918e 때) |
|---|---|---|
| R0 프로필 | 합격 | test_robots · test_fleet 실패 0, 사본 키 차이 `dock_front` true→false · `clean_edge_every` 0→1 · `clean_edge_corner_radius_m` 0→0.12 · `clean_max_laps` 0→1 (합격) |
| R1 빌드 | 합격 | 25개, 실패 0, 5분 12초 (합격) |
| R2 전체 시험 | **불합격** | 통과 7067 · 건너뜀 44 · 실패 17. 알려진 실패 7(psycopg 없는 DB 묶음), 혼자 다시 돌아 통과 2(간헐: `fake_robots` `test_ros_central` 하나, `fleet_manager` `order_burst`), 다시도 실패 8(아래) (불합격: 낡은 bag 토픽 시험 1) |
| R3 팀 시나리오 | 합격 | 21개 첫 판 모두 `scenario PASS` (합격, 19개) |
| R4 수동 출고 | **합격** | `take_full` 2/2 96 s · `lock` 1/1 65 s · `put_empty` 2/2 110 s, `g5_check` 셋 모두 끝 코드 0 (불합격: `NOT_IMPLEMENTED`) |
| R5 Gazebo 운반 | **판정 불가** | 아래 (합격) |
| R6 Gazebo H4 | **간헐(합격 아님)** | 1판 `h4:clean_stuck_sum_0` 실패, 2판 모두 지킴 (합격) |
| R7 Gazebo 청소 칸 | 합격 | 2판 모두 4/4 가장자리 · `CLEAN_LAPS_END` · P-1, 바깥 벽 최소 0.0123 · 0.0134 m, 진열대 최소 0.0329 · 0.0359 m (합격, 0.0177 · 0.0155 / 0.0431 · 0.0380) |

### 10.1 R2 다시도 실패한 8건

소스만 바꿔 돈 갈래 확인(창 2, 21:2x, 요약 줄 `tip_check/r2_bisect_out.txt` · 스크립트 `tip_check/r2_bisect.sh`, pytest 원로그는 남기지 않았다): R1 빌드의 install(`7a7a03f93`)을 메시지 · C++ 노드로 쓰고, 커밋마다 Python 패키지 소스만 바꿔 같은 시험을 돌렸다(`ament` share 자료는 install 것을 읽었을 수 있다는 한계가 있다). `09793918e` · `95590d6e8`은 셋 모두 통과, `823741704`(1214b 코드)는 셋 모두 실패.

1. **`fake_robots` `test_world_cleaner` 4건 + `pode_fsm` `test_ros_no_motion::test_zone_goals_give_the_same_sequences_as_fake_pode` 1건 [확정]:** `852ccde26`(= `a3b81e005` + 동기화)부터 실패한다. 그러니 새 개인 main `64a17e711`에도 있다. 12-11 동기화 기록(`docs/merge_team_dev_sync_2026-12-11.md` 2.2절 · 2.5절 2번)에 이미 적힌 것이다: 헤드리스 세계 ZoneWorld가 팀 #61의 `dock_front` 앞 자리 도킹을 흉내 내지 못한다(`world/apply.py` `DOCK_NEAR_M` 0.05, W_F는 W에서 0.064 m). 고침은 팀 PR 브랜치 `fix/zoneworld-dock-front-2026-12-11`에만 있고, 12-11 G2 다시 판에서 그 고침을 합친 트리는 이 5건이 통과했다. 시뮬 시험 세계의 문제이고 로봇 코드는 아니다. 15:00 지시 목록 밖이라 release에 넣지 않았다.
2. **`fleet_core` `test_coverage_edge.py::test_default_plan_is_the_plan_from_before_the_corner_arc[v7]` 1건 [확정]:** 다른 값은 `home` [0.12, 0.103] ≠ [0.12, 0.1] 하나다. 창 1 `95590d6e8`의 기준 파일이 동기화 전 P-1로 만들어졌다. `95590d6e8` 통과, `18ea6d86b`(새 main + `95590d6e8`)부터 실패. 고침 창 1 `e21041ecb`(시험 자료만), 0.11로 새 끝에 넣음.
3. **`tools_test` `test_real_pode.py::test_launch_dock_aside_moves_real_fsm_server` 2건 [확정]:** 창 1 `231a7d61a` 안의 `real_pode.launch.py` `_fsm()`이 선언되지 않은 `plan_keep`을 읽는다(시험 launch에서만, 로봇은 늘 선언). 고침 창 1 `959a88d48`, 0.11로 새 끝에 넣음.

### 10.2 R5 판정 불가 (1판, 실행기 끝 코드 0, 도크 판정 끝 코드 3)

- 판이 끝나지 않았다. launch가 약 1078 s(벽시계) 뒤 실행기 상한에 끊겨(`launch rc=143`) `events.csv` · 요약이 없고, 도크 판정은 "no single events.csv"로 판정 불가, G4 항목 4 · 5 · 6은 값 없음으로 실패다. RTF 0.992.
- [확정] 판이 시작되고 약 60 s 뒤 WORK에 도킹한 pode1이 O_IN으로 가는 길을 NavFn이 "(1.83, 0.41) → (1.65, 0.55) 계획 실패(tolerance 0.05)"로 8번 내지 못했고, pode1은 RECOVERING → BLOCKED가 되었다. 관제는 W 출구 다섯 이음(Q1→W, Q1→W_F, W_F→M_E, W→W_X, W→M_E)을 (1.91, 0.41) 막힘으로 표시하고 pode1을 W로 물렸다. 그 뒤로 판이 끝날 때까지 "BLOCK_CONFIRMED (1.91, 0.41) still blocked"만 5 s마다 나왔다. pode3은 Q1, pode2는 P-1에서 WORK가 비기를 기다렸다.
- [확정] 동기화가 들어간 트리의 시뮬 WORK 도킹 끝 자리는 x −5.3 ~ −7.1 cm · y −5.7 ~ −7.4 cm다(이 R5 2번, 이 회귀 R6 2판 16번, `f2e2149a4` H4 3판 24번, 모두 `launch.log`의 `DOCKED at WORK`). `09793918e`(`gz_a1/`)의 R5 · R6은 x −1.1 ~ +0.5 cm · y −3.0 ~ −5.7 cm였다(16번). 시뮬은 `dock_front` 기본 true(팀 #61)라 W_F에서 대역 도크로 들어가고, 대역은 로봇을 옮기지 않는다(`dock_stand_in.py`, 허용 0.15 m). NavFn 길 짜기 실패(`failed to plan`)는 이 R5에서 8번, 이 회귀 R6 1판에서 1번((1.73, 0.34) → Q2 (1.66, 0.15)), R6 2판과 `f2e2149a4` H4 3판에서 0번이었다.
- [추측] W_F 근처에 선 로봇에서 M_E로 나가는 길이 costmap에서 막힌다. 실물 키트는 `dock_front`를 끄므로 이 시뮬 도킹 흐름은 실물과 다르다. 원인은 가르지 않았다.

### 10.3 R6 간헐

- 1판(20:4x): 출고 8/8, 판 전체 접촉 0(최소 0.063 m), 벽 · 진열대 최소 0.0236 m, 모든 로봇 IDLE, 도크 실패 0. `CLEAN_HOME goes home to P-1: cannot yield to pode1: no place out of its way` 4번, 그 가운데 2번은 4 ~ 5 s 뒤 `CLEAN_STUCK cannot go home to P-1 for 5 s, stands still`(1 · 2 times). O_IN 앞 52.9 s(기록만).
- 2판(20:57): 모든 항목 지킴. 출고 8/8, 최소 0.068 m, 벽 · 진열대 0.0186 m, O_IN 앞 81.2 s(기록만).
- 창 1의 확인(읽기만, 창 2가 다시 하지 않음): 1판의 "집으로 감" 4번은 `231a7d61a`의 회전 검사를 켜든 끄든 붙어 설 자리가 같았다(서쪽 · 북쪽 끝 세 번은 자리 0, 하나는 운반 로봇 길 거르기로 버림). `CLEAN_STUCK`은 집 쪽 길 문제로 따로 봐야 한다. 비교: 같은 동기화 main에서 `231a7d61a` 없이 돈 H4 3판(`f2e2149a4`)은 `CLEAN_STUCK` 0, 집으로 감 0 · 0 · 2번.

### 10.4 0.11: 회귀 뒤 새 끝 (21:2x)

- 새 끝 `0cb3a0378`(`53d3e4890` = `7a7a03f93` + 창 1 `959a88d48` + 창 1 `e21041ecb`, 그 위 README 설명 한 커밋). push함.
- 확인 1 [확정]: `git diff --stat 7a7a03f93 53d3e4890`은 `tools/real_pode/real_pode.launch.py` · `tools/test/test_real_pode.py` · `pc/fleet_core/test/data/coverage_plan_before_corner_arc.json` · `pc/fleet_core/test/test_coverage_edge.py` 넷뿐이다(4 files, +21 −3).
- 확인 2 ~ 4 [확정](기록 `tip_check/tip_check.out`, 돌린 스크립트 `tip_check/tip_check.sh`. 깨끗한 WSL 사본 `~/gg_build/r1214b_tip`, R1 빌드 install, 도메인 39, 잠금 `~/.s1211_pinned.lock`): `test_real_pode.py` 203 passed, `test_robots.sh`(BASE_REV=a3b81e005) 실패 0, `test_coverage_edge.py` 30 passed. 그래서 새 끝을 후보로 올린다.
- 새 끝에서도 10.1의 1번(ZoneWorld 5건)은 실패로 남는다. 새 끝으로 R0 ~ R7을 다시 돌지는 않았다(바뀐 파일이 Gazebo · 헤드리스 장면이 쓰지 않는 launch 파일과 시험뿐이라서).

### 10.5 0.10 기록용 판 (아직 돌지 않음)

- 0.10의 청소 로봇 plan_keep 끔 × 동기화 H4 1판은 21:2x 현재 돌지 않았다. 15:00 잠금 순서 4번 안에서 창 1(cartq 3판, 사용자 20:10 지시) · 창 3(A3g + Smac 2D, 사용자 20:10 지시)이 먼저 칸 1을 쓰고, 그 뒤에 돈다. 결과는 이 절에 더한다.
- **갈음(21:4x):** 0.12의 `r6pk0`(같은 실행기 줄, Gazebo에 닿는 파일이 같은 트리)으로 갈음했다. 결과는 11절.

## 11. 결과: 0.12 실물 설정 Gazebo (`d71384f17`, 판정 뒤에 더함, 0.12 기준은 바꾸지 않음)

- 판: 12-12 22:41:15 칸 1을 잡음(pid 347896) ~ 23:43:41 `r5def` 1판이 끝나 잠금이 풀림. 원기록은 `b2140/results/`(bag은 뺌), 판정 `b2140/results/b_verdict.json` · 판마다 `b2140/results/<장면>_run<번호>.json`.
- **21:40 지시 E의 B 몫: 아니다**(`e_b_part_pass` false). `r5df0` 합격, `r6pk0` 불합격.

| 장면 | 판정 | 1판 | 2판 |
|---|---|---|---|
| `r5df0` R5, `dock_front: false` | **합격** | 합격. 출고 8/8, 최소 틈 0.217 m, 놓기 최소 0.103 m, RTF 0.967(첫 시도는 RTF 0.805로 무효, 같은 번호로 다시 잼. 그때 창 2가 헤드리스 회귀와 main 시험을 같이 돌려 부하 평균이 23이었다. 22:47에 헤드리스를 껐다) | 합격. 8/8, 0.221 m, 0.105 m, RTF 0.963 |
| `r6pk0` R6, `cleaner_plan_keep:=false` | **불합격** | 합격. 출고 8/8, 판 전체 최소 0.103 m, 벽 · 진열대 0.0239 m, 청소 O_IN 앞 75.4 s(기록), RTF 0.920(첫 시도 RTF 0.877로 무효, 같은 번호로 다시 잼. 그때 창 2 main 시험(nice 10)이 같이 돌았다. 다른 창이 그때 무엇을 돌렸는지는 확인하지 않았다) | 불합격(`h4:clean_stuck_sum_0`). 8/8, 판 전체 최소 0.030 m, 벽 · 진열대 0.0229 m, Q2 틈 0.256 m, O_IN 앞 74.4 s, RTF 0.921 |
| `r5def` R5, 시뮬 기본 | **판정 불가**(1판 판정 불가, 2판 없음) | 판정 불가: 회귀 R5(10.2절)와 같은 W 출구 멈춤이 다시 났다. pode2가 WORK 도킹(x −6.4 · y −6.6 cm) 뒤 O_IN 우회 출구(`ORDER_SENT pode2-14: base to O_IN`)를 받았고, NavFn이 "(1.83, 0.41) → (1.65, 0.55) 계획 실패(tolerance 0.05)"를 8번 냈다. pode2는 RECOVERING → BLOCKED(sim 62.1 s, truth (1.824, 0.420), AMCL (1.832, 0.412)). 그 뒤 `BLOCK_CONFIRMED (1.96, 0.39) still blocked`가 280줄 나왔고, launch는 실행기 상한 25분(23:43:19 INT)에 끊겨 `events.csv` · `DONE`이 없다. WORK 도킹 끝 x −6.3 ~ −6.4 · y −6.6 ~ −7.5 cm(2번) | 돌지 않음(아래 판 큐 사고) |

- **`r5df0` 설정이 먹었는지 [확인]:** 두 판 모두 `params_check.txt` = `params diff {'dock_front': (True, False)}`, `events.csv`의 `DOCK_FRONT` 0, 출처 없는 도크 사건 0. D1은 0.12대로 판정에서 뺐다(`d1_raw`로 남김).
- **기록만: WORK 도킹 끝(`launch.log` `DOCKED at WORK`) [확인]:** `r5df0` 1판 8번 x −0.7 ~ −1.8 cm · y −3.6 ~ −5.2 cm, 방향 0°. 회귀(`dock_front` 켬, 10.2절)의 x −5.3 ~ −7.1 · y −5.7 ~ −7.4 cm보다 W에 가깝다. Nav2 `failed to plan`: `r5df0` 두 판 0, `r6pk0` 두 판 0.
- **`r6pk0` 청소 로봇 길 유지 끔 [확인]:** `pk_evidence.txt`는 grep 무늬가 맞지 않아 비었다. 대신 launch.log의 `podeN.plan_keep]` 줄이 두 판 모두 pode1 · pode2뿐이다(회귀 R6 `b1/h4/1_on`에는 pode3도 있음).
- **`r6pk0` 2판 `CLEAN_STUCK` [확인, 재생]:** `a2140/r6/why_stuck.py`로 `fleet_record.jsonl`을 release 트리 코드에 다시 돌렸다(`replay same: True line 0 inputs 12261`, 출력 `b2140/r6pk0_run2_why_stuck.txt`). pode3(청소)는 남쪽 통로 (0.838, 0.208) → (0.917, 0.195)에서 "pode1에게 비킬 곳이 없어 집으로"(사건 233.548 s)를 냈다. 집 다리는 O_IN · GAP_S · E-1 · P-1(가운데 진열대 틈 → y 0.537 → E-1)이었고, 거절 이유가 "does not leave pode1's base"(232.2 ~ 237.3) → "pode1 stands near"(241.6) → "E-2 is held by pode2"(246.3 ~ 261.6) → "pode2 stands near"(264.1) → "does not leave pode1's base"(266.9)로 바뀌다 269.27에 허락되었다(재생 시계, 약 37 s). STUCK 순간 pode1 (0.376, 0.215) E-2 · P-2 · E-3 · Q2 쥠(Q2로 감), pode2 (0.337, 0.847) O_F · O 쥠. 288.4에 집 칸으로 들어갔다. 회귀 R6 1판 STUCK 1(a2140 2절 3번: 233.7 s, 남쪽 통로 동쪽, 같은 우회 길, 같은 거절 차례)과 같은 모양이다.
- **판 큐 사고 [확인]:** 23:2x에 Claude Code가 메모리 부족으로 큐를 띄운 바깥 셸(b_start.sh → run_b.sh)을 껐다. 그때 돌던 `r5def` 1판의 `run_g4.sh`는 고아로 남아 판을 끝까지 돌았고, 칸 1 잠금(물려받은 fd)은 그 판이 끝날 때 풀렸다. `run_b.sh`가 없어 `r5def` 1판의 판정과 2판은 큐가 하지 않았다. `r5def` 1판은 23:44에 `run_b.sh`와 같은 차례(`dock_check.py` → `rel_gz_judge.py run g4` → `b_judge.py run r5def` → `final`)로 손으로 판정했다(`rejudge.log`). 2판은 시스템 안내(메모리 부족으로 끈 명령을 스스로 다시 띄우지 않음)대로 돌지 않았다. `r5def`는 E에 들지 않는 기록용이고, 물으려던 것("시뮬 기본에서 R5 멈춤이 다시 나는가")은 1판으로 답이 나왔다: 동기화 트리의 시뮬 기본 R5 2판(회귀 R5 · `r5def` 1판) 모두 같은 자리에서 멈췄고, `dock_front` 끔 2판(`r5df0`)은 모두 끝났다. 원인 설명(a2140 1절)은 여전히 추측이다(costmap 기록 없음).
- **판정 도구 사고:** 0.12 "판 뒤 도구 고침" 줄(키트 사본 `h4_judge.py` import 실패 → `rejudge_h4.sh`로 원본 판정기). Codex 검토 세 번: 1회차 [확정] 둘(돌고 있는 큐와 겹쳐 씀, 종합을 다시 만들지 않음) → `54e164a1a`, 2회차 [확정] 둘(큐가 일찍 끝나면 종합 없음, `tee`가 종합 쓰기 실패를 가림) → `26c2700f5`, 그리고 큐 종합과의 경쟁은 운영 순서(큐는 `r6pk0` 판정 뒤 `r5def` 두 판을 더 돌고 종합을 씀)로 고치지 않음. 3회차 [확정] 하나(`rejudge.log`에 쓰기 실패가 끝 코드에 안 나옴)는 판정 파일과 무관한 로그라 고치지 않았다.
- **②에 얹은 ZoneWorld 커밋 확인(21:40 지시 C):** `d71384f17` 빌드 트리에서 `sim/fake_robots/test/test_world_cleaner.py` 13 passed(23:45, 창 1이 `0cb3a0378`에서 4건 실패를 알려 와 확인). 같은 10개를 얹은 main `c30ae0094`에서는 `fake_robots` 1352 · `pode_fsm` 748 · `fleet_gz_sim` 699 passed(main `results/2026-12-12/zoneworld_tests_main/`).
- **헤드리스 R0 ~ R4 다시 돌기(`d71384f17`):** 22:37에 처음부터 다시 시작한 판은 R1 빌드 25개 · R0 합격 · R4 세 경우 합격(lock 70 s · put_empty 116 s · take_full 102 s) 뒤, R2 도중 22:47에 창 2가 껐다(같이 돈 Gazebo 판의 RTF가 0.805로 떨어져서). 23:45부터 nice 19로 처음부터 다시 돌았고 R1 빌드 25개 · R0 합격 · R4 세 경우 합격(62 · 109 · 93 s) 뒤 R2 도중, 12-13 00:10:01에 Windows "Hyper-V 호스트 계산 서비스"(vmcompute)가 예기치 않게 끝나 WSL VM이 통째로 꺼지면서 같이 끝났다(시스템 이벤트 7034, 직전 40분에 메모리 고갈 이벤트 2004는 없음). 00:17에 다시 띄웠으나, 00:21에 창 1 H4 판의 실시간 비가 0.50으로 떨어졌다(부하 평균 33, 이 빌드의 cc1plus와 창 3 훑기가 함께 돎). 창 1의 부탁으로 00:22에 R1 빌드 도중(8/25) 껐다. 창 3 · 창 1 Gazebo 판이 끝난 02:33에 다시 띄웠다(nice 10, 다른 무거운 실행 없음). **결과(02:33 ~ 03:44, `headless_verdict.json` 끝 코드 4): R0 · R1 · R2 · R4 합격, R3 불합격 → 헤드리스 종합 불합격(0.2 · 0.4 그대로).**
  - R1: 25 패키지, 1분 31초. R0: `test_robots` · `test_fleet` 실패 0, 프로필 키 넷(`dock_front` false 등) 확인. R4: lock 63 s · put_empty · take_full 모두 합격.
  - R2: 통과 7088 · 건너뜀 44 · 실패 8. 알려진 실패 7(0.6, psycopg 없음: `design_db` · `design_logdb` · `log_ingest` · `log_recorder` 셋 · `service_bridge`)과 `fleet_manager` `test_fms_restart::test_robots_stop_without_the_fms_and_a_new_one_waits_for_all_of_them` 1건. 그 1건은 혼자 다시 돌아 통과해(03:35) 간헐로 셌다. 10.1절의 ZoneWorld 5건 · 원호 1건 · launch 2건은 모두 사라졌다.
  - R3: 21개 가운데 `order_burst` 하나 불합격. 출고 10/10 · 다른 검사는 모두 지켰고, 사건 수 검사(`GOAL_RETRY` 1, 기대 0: pode3 `NAV_ABORTED, attempt 1`, 253.0 s)만 떨어졌다. 기록용 다시 돌기는 합격(368 s). 9절 `09793918e`의 05시 첫 실행에서도 같은 시나리오가 같은 까닭으로 떨어졌다(가짜 판 간헐).
  - 원기록: `~/gg_build/r1214/`(`r2.json` · `r3.json` · `r4.json` · `headless_verdict.json` · `rel_headless.log`), 키트 사본 `b2140/headless_0233/`.
