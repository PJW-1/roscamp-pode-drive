# TT-75 v2 Gazebo 판 스크립트 (2026-12-05)

판정 기준 `docs/cleaner_static_v2_gz_criteria_2026-12-05.md`(`bdae2fa8`). 12-04 `results/2026-12-04/cleaner_static/scripts/`를 복사해 v2용으로 고쳤다. 12-04 폴더는 바꾸지 않았다.

| 파일 | 하는 일 |
|---|---|
| `scenes.py` | 판 이름(V5 · V8b · V1 · V2 · V3 · V7, 여유 V6) · 장면 · 순서 · 관제 값 · 로봇 쪽 파일 경로 |
| `board_mover.py` | 물체 놓기 · 치우기 · 판 끝(12-04와 같음, 판 이름만 v2) |
| `run_boards.sh` | 판 돌리기 · 버림과 다시 돌기 · 앞 단계 멈춤 · 끝 판정 |
| `analyze.py` | 판정(기준 1.2 · 2 · 3절) |
| `test_analyze.py` | 가짜 입력 시험 |
| `v7_cleaner_alone.yaml` | 청소 혼자 시나리오(12-04와 같음) |

## 1. 실행 명령 (WSL)

판 폴더는 `~/gz_runs/cleaner_v2_gz/<판 이름>/`(예: `v5_1`), 도메인 85, `GZ_PARTITION=fleet_gz_85`, 빌드 폴더 `~/gg_build/w5_tt75gz`다.
스크립트는 저장소 뿌리를 자기 자리에서 찾는다(`results/2026-12-05/cleaner_static_v2_gz/scripts/`의 네 단계 위).

```bash
# 빌드(판 직전, 주 세션). 공통 규칙의 빌드 명령 꼴
source /mnt/c/Users/pjw/AppData/Local/Temp/claude/95f025f67f393570/ed85ca25-6e98-4e0c-9dea-520ff81b1351/scratchpad/env.sh
mkdir -p ~/gg_build/w5_tt75gz && cd ~/gg_build/w5_tt75gz && MAKEFLAGS=-j4 nice -n 10 colcon build \
  --base-paths /mnt/c/Users/pjw/ros2camp/wt/w5-tt75gz \
  --build-base ~/gg_build/w5_tt75gz/build --install-base ~/gg_build/w5_tt75gz/install \
  --packages-up-to fleet_gz_sim pode_follow_wall pode_fsm \
  --packages-skip pode_rl_controller pode_compute_bench --packages-skip-regex 'learning.*'

S=/mnt/c/Users/pjw/ros2camp/wt/w5-tt75gz/results/2026-12-05/cleaner_static_v2_gz/scripts
# 필수 판 모두(V5 -> V8b -> V1 -> V2 -> V3 -> V7, 16판). CODE_SHA는 판을 돌리는 커밋(WSL git은 Windows 작업 폴더를 못 읽는다)
CODE_SHA=<커밋> bash $S/run_boards.sh all
# 여유 판 V6 세 판(all에 들지 않는다)
CODE_SHA=<커밋> bash $S/run_boards.sh spare
# 판 하나 또는 몇 개(순서대로 돈다. 이미 있는 판 폴더는 덮어쓰지 않으므로 다시 돌릴 때는 옮겨 둔다)
CODE_SHA=<커밋> bash $S/run_boards.sh v1_2
# 판정만 다시(run_boards.sh가 끝에 남기는 것과 같다)
python3 $S/analyze.py $(ls -d ~/gz_runs/cleaner_v2_gz/v*_[0-9]) --json ~/gz_runs/cleaner_v2_gz/analysis.jsonl
```

- `--packages-up-to`는 [추측]이다: launch가 쓰는 `fleet_gz_sim`, `pode_follow_wall`, `pode_fsm`과 그 의존을 고른 것이다. 12-04 빌드 명령(주 세션 REPORT2 4절)을 이 저장소에서 찾지 못했다. 다르면 12-04 명령을 따른다.
- `analyze.py`는 ROS 환경(`rosbag2_py`)과 `fleet_core`가 있어야 bag을 읽는다. 위 빌드의 `install/local_setup.bash`를 source한 셸에서 돌린다.
- 무거운 실행 잠금: 판 묶음 내내 `/mnt/c/Users/pjw/ros2camp/.heavy_run.lock`을 쥔다. 12-04 `run_boards.sh` · `tools/nav_bench/run_bench.sh`와 같이 `mkdir` 잠금 폴더 방식이다(`flock`이 아니다. 같은 이름의 다른 작업이 모두 `mkdir`로 잡으므로 그대로 따랐다). 잡혀 있으면 60 s마다 다시 본다. `RUN_BOARDS_LOCK=`로 끈다.
- 판을 시작하기 전에 `sim/fleet_gz_sim/nav_overrides/cleaner_stall_match.yaml`이 없으면 끝 코드 2로 멈춘다. 판 중에는 20 s 뒤부터 `ros2 param get /pode3/controller_server FollowWall.static_watch.progress_mode` · `.detect`를 읽어 `run_meta.txt`에 적고, `match`와 판의 감지 값(V8b `False`, 나머지 `True`)이 아니거나 240 s 안에 못 읽으면 그 판을 멈추고(`PARAMSTOP`) 묶음을 끝 코드 1로 끝낸다.

### 1.1 판 설정이 들어가는 길

| 항목 | 넣는 법 |
|---|---|
| 관제 `clean_static_obstacle: true`, `clean_obstacle_skip_rest: true`, `clean_obstacle_wait_s: 5.0`, `clean_max_laps: 1`, `clean_edge_every`(V5 · V8b · V7 1, 나머지 0) | 12-04와 같이 저장소 `pc/fleet_core/fleet_core/data/fleet_params.yaml`을 판 폴더에 복사해 그 줄 값만 바꾸고(`write_params`, 다섯 값이 모두 바뀌었는지 확인), launch 인자 `fleet_params_file:=`로 넘긴다. 판 폴더 `run_meta.txt`에 바꾼 다섯 줄을 적는다 |
| 로봇 끼임 판정 match | launch 인자 `nav_overrides:=<저장소>/sim/fleet_gz_sim/nav_overrides/cleaner_stall_match.yaml`(모든 판) |
| 감지 켬 · 끔 | launch 인자 `cleaner_static_watch:=true`(V5 · V1 · V2 · V3 · V7 · V6), `:=progress`(V8b, 12-04 G8b와 같은 길) |

- [확정] 이 브랜치(`4717e693`)의 체인에서 두 값이 함께 나온다. `sim_nav_params`가 nav_overrides를 Nav2 설정에 덮고(`sim/fleet_gz_sim/fleet_gz_sim/launch_parts.py:211`), `with_follow_wall`이 그 FollowWall 값을 overlay 위에 다시 덮으며(`pode/pode_nav_config/launch/pode_nav_params.py:93`), `with_static_watch`가 `enabled` · `detect`만 바꾼다(`pode_nav_params.py:114`, 호출 `nav2.launch.py:140-142`). 같은 순서로 파이썬에서 돌린 결과: `true` → `{'enabled': True, 'progress_mode': 'match', 'detect': True}`, `progress` → `{'enabled': True, 'progress_mode': 'match', 'detect': False}`.
- V6은 12-03 G6 판 스크립트가 쓴 값 그대로 `clean_max_laps: 1`이고, 판은 pode3 `CLEAN_LAPS_END`와 출고 8건이 모두 난 3 s 뒤(또는 시뮬 900 s)에 끝난다. 근거는 4.1절.

## 2. 순서와 멈춤

- `all`은 V5(3) → V8b(2) → V1(3) → V2(2) → V3(3) → V7(3)을 한 판씩 차례로 돈다. 판 하나가 끝나 판정(`--check`, 앞 단계 판은 판정까지)이 끝나야 다음 판을 띄운다. 12-04에서 바깥 감시가 늦어 다음 판이 뜬 일(12-04 README 0절)은 감시를 판 돌리기 안에 넣어 없앴다.
- 버림(실시간 비 < 0.9, 물체 자세 기록 없음 · 0.01 m 넘게 다름, V8b 끼임 없음)은 `<판>.discard_<시각>_<시도>`로 옮기고 같은 이름으로 다시 돈다. 까닭을 합쳐 이름마다 두 번까지다(처음 + 두 번 = 세 번). 횟수는 판 폴더에 남은 `<판>.discard_*`까지 센다. 그래서 따로 부른 호출도 합쳐 세 번을 넘지 않는다.
- 앞 단계 멈춤(기준 4절): V5 · V8b 판은 끝나자마자 `analyze.py`로 판정해 본다. 묶음이 바뀔 때마다(`gates_ok`) 순서에서 그 앞의 V5 · V8b 판(V8b 앞은 V5, V1~V7 앞은 둘 다, 여유 V6은 둘 다)을 **판 폴더 전체에서** 본다. 하나라도 불합격 · 판정 못 함 · 판 없음 · `PARAMSTOP` 표식이면 그 판을 띄우지 않는다(끝 코드 5). 앞 단계 판은 볼 때마다 원자료에서 다시 판정한다(분석은 빠르다). 그래서 `v1_2`나 `spare`를 따로 불러도 V5 · V8b가 모두 합격하기 전에는 시작하지 않는다. 같은 묶음의 남은 판은 돈다(12-04 G5처럼 세 판의 꼴을 다 보려는 것). V1 이후의 불합격은 적고 다음 판으로 간다.
- 판 폴더의 `gate.rc` · `gate.txt`는 마지막 판정의 기록일 뿐이고 읽지 않는다.
- launch나 mover가 끼임 판정 값(`check_nav`)을 읽기 전에 끝난 판도 `PARAMSTOP`으로 묶음을 끝 코드 1로 멈춘다.
- `PARAMSTOP` 판 폴더는 남는다(원인 보기). 같은 이름을 다시 부르면 그 폴더를 `<판>.discard_<시각>_paramstop`으로 옮겨 시도 하나로 세고(버림과 합쳐 세 번까지) 다시 돈다. 그 판을 다시 돌기 전까지 다음 단계는 앞 단계 실패로 시작하지 않는다.
- 끝 코드: 0 모두 합격, 1 분석 · 설정 오류(멈춤), 3 세 번 버린 이름이 있음, 4 불합격 · 판정 못 함 · 버림이 있음, 5 앞 단계 멈춤. 멈췄을 때도 돈 판을 모두 판정해 `analysis.jsonl` · `judge.txt`를 남긴다.

## 3. 예상 시간 (12-04 G5 실제 시간 기준)

- 12-04 G5(`results/2026-12-04/cleaner_static/gazebo/*/run_meta.txt`): `CLEAN_LAPS_END`로 끝난 판은 시뮬 227 s · 189 s, 띄우기부터 끝까지 240 s · 200 s, 다음 판 시작까지 47~60 s(내리기 · `--check`). 시뮬 900 s 상한에 닿은 판은 911 s. 실시간 비는 세 판 모두 1.00.
- 그래서 한 판은 끝나면 약 4~5분, 상한에 닿으면 약 16분이다. 상자 판은 기다림 5 s와 다시 시도로 바퀴가 길어진다(헤드리스 바퀴 126~151 s, 상자 없음 100 s). [추측] 한 판 5~6분으로 보면:

| 묶음 | 판 | 예상(모두 끝남) | 모두 상한일 때 |
|---|---|---|---|
| 필수 `all` | 16 | 약 1시간 20분 ~ 1시간 40분 | 약 4시간 20분 |
| 여유 `spare`(V6) | 3 | 약 20~50분(출고 8건까지) | 약 50분 |

- 버려 다시 도는 판, V8b 끼임 없음으로 다시 도는 판이 있으면 그만큼 는다.

## 4. 기준 항목과 스크립트 함수

| 기준 | 스크립트 |
|---|---|
| 1.1 판 설정(관제 값) | `scenes.MANAGER`, `run_boards.sh` `write_params` |
| 1.1 판 설정(nav_overrides, 감지 켬 · 끔) | `scenes.NAV_OVERRIDES` · `Board.watch`, `run_boards.sh` `one`(launch 인자) · `check_nav`(실제 값) |
| 1.1 상자 · 원기둥 놓기 · 치우기, 판 끝 | `board_mover.py` `run` · `plan`, `scenes.SCENES` |
| 1.1 판마다 코드 SHA · 빌드 · 도메인 · 시각 | `run_boards.sh` `run_meta.txt`, `code_<시각>.txt`(`CODE_SHA`) |
| 1.2 버림(실시간 비, 상자 · 원기둥 자세. 반올림 전 차로 비교) | `analyze.discard`, `rtf`, `object_present` |
| 1.2 다시 돌기 한도(까닭 합쳐 두 번, 판 폴더의 버린 판까지), 판 없음 | `run_boards.sh` `run_all` |
| 1.2 · 2 빠진 기록 → 판정 못 함(참 자세, static_watch, robot_state, 관제 사건) | `facts_of`의 `truth_missing` · `watch_missing` · `states_missing` · `events_missing`, `judge`의 `ev` |
| 2 몸 틈 · 접촉 · 상자 최소 틈(Gazebo가 알린 모델 자세로 잼. 자세가 없거나 물체가 선 동안 참 자세가 없으면 판정 못 함. 10 mm와는 반올림 전 값으로 견주고 기록만 0.1 mm로 반올림) | `object_gap`, `solid_gap`, `object_present`(`model_xy`), `facts_of`(`contact`, `object_min_gap`) |
| 2 알림 · 상자 알림 · 헛 알림(점 없는 알림 포함) | `alerts` |
| 2 감지 · 진행 없음 · 막힘 보고 · 끼임 의심 | `rising`(`detections`, `no_progress`, `blocked_reports`, `suspects`) |
| 2 끝낸 줄 / 다시 시도 줄 | `facts_of` `lines_done`(번호 < 14) · `retry_lines_done`(≥ 14), 첫 `CLEAN_LAP_DONE` 전 |
| 2 남긴 부분(줄 번호 · 칸 수) | `v2_records` `rests`(정규식 `SKIP_REST`) |
| 2 다시 시도 수 | `v2_records` → `retries`, `retry_of`(정규식 `RETRY` · `RETRY_ITEM`), `retry_sent` |
| 2 다시 시도 실패 수 | `v2_records` `retry_failed`(정규식 `RETRY_FAILED_LINE` · `RETRY_FAILED_EDGE`) |
| 2 남은 칸 · 남은 칸 목록 · 덮은 비율 | `lap_note`(정규식 `LEFT` · `LEFT_ITEM` · `COVERED`) |
| 2 의심 시각 | `suspect_first`, V8b `suspect_after_onset`(적기만) |
| 3 V5 | `judge` `V5` |
| 3 V8b(끼임(정지 구간 안 어느 1 s 창이든 odom 표본 모두 0.03 m/s 이상, 창 시작이 끼임 시작. 표본 사이 · 창 양 끝 간격이 0.25 s를 넘는 창은 쓰지 않음) · 5 s 안 진행 없음 · `CLEAN_NO_PROGRESS` 1 · edge 1 · 뒤 `CLEAN_SENT` 0) | `stuck_onset`, `_reached_edge1_end`, `judge` `V8b`, 끼임 없음 버림 `discard` |
| 3 V1 · V3 줄 조건 | `_line_checks`(`other_lines_done`, `line<k>_not_done` · `_rest_alert` · `_retry_sent` · `_retry_failed` · `_retry_in_left`) |
| 3 V1 · V3 나머지 | `judge` `V1`/`V3`(`retries_1`, `no_progress_0`, `clean_stuck_0`, `laps_end_in_15_min`) |
| 3 V2 | `judge` `V2`(`line6_rest_alert`, `retry_failed_0`, `cells_left_0`, `lines_done_or_retried`(`retry_done_after`)) |
| 3 V7 | `judge` `V7`(12-03 G7 항목, `backed_off_if_on_edge`(`edge_back_after_defer`), `edge1_deferred`, `edge1_resent_once_after_queue`(`edge_resends`), `edge1_retry_failed`, `edge1_retry_failed_after_resend`, `edge1_retry_failed_cells_gt_0`) |
| 3 V6 | `judge` `V6` |
| 4 순서 · V5 · V8b 멈춤 | `scenes.ORDER` · `GATES`, `run_boards.sh` `gates_ok` · `gate_rc_of` · `run_all` |

### 4.1 기준을 스크립트로 옮기며 정한 것

- V7 "가장자리 큐가 빈 뒤 한 번 다시 보내짐": 큐가 비는 순간을 알리는 사건은 없다(`cleaning.py` `_clean_edge`는 큐가 비면 말없이 미룬 다리를 다시 넣는다. `CLEAN_EDGE_DONE`은 기다림까지 빌 때만 난다). 그래서 `edge_resends`가 사건으로 큐를 되짚는다. 큐는 바퀴 시작에 [0, 1, 2, 3]이다. `CLEAN_SENT edge k`는 큐 앞에서 빼고, `CLEAN_EDGE_LEG_DONE` · `CLEAN_LINE_DEFERRED`(기다림으로) · `CLEAN_LINE_SKIPPED`와 가장자리 `retry failed`(빠짐)는 보낸 다리의 끝이다. 큐가 빈 때 기다리던 다리들을 다시 넣으면, 그 묶음에 든 다리의 전송은 모두 "큐가 빈 뒤 다시 보냄"이다(edge 0 · 1을 함께 다시 넣고 0을 끝낸 뒤 보내는 1도). 끝 · 미룸 사건 없이 같은 다리를 다시 보내면 `_clean_requeue`(비키기 등)가 맨 앞에 되돌린 것으로 보고 세지 않는다. 판정은 첫 `CLEAN_LINE_DEFERRED edge 1` 뒤 그런 다시 보냄이 정확히 한 번인 것이다. 사건이 이 큐로 설명되지 않으면(앞 다리의 끝 없이 다른 다리를 보냄, 큐에 다른 다리가 남았는데 edge 1을 보냄 등) 판정 못 함이다. `edge 1` `retry failed`는 그 다시 보냄 뒤에 나야 한다.
- V7 "미룬 뒤 가장자리 선 위였으면 `CLEAN_EDGE_BACK`": 첫 `CLEAN_LINE_DEFERRED edge 1` 뒤의 `CLEAN_EDGE_BACK`만 센다.
- V1 · V3 "줄 k의 남긴 부분을 다시 시도 줄로 보냄": `CLEAN_OBSTACLE_RETRY`의 `line k as line N`으로 N을 찾고, 그 사건 뒤 첫 바퀴 안에 `CLEAN_SENT line N`이 있는 것으로 본다. `retry failed`는 사건 문구의 `(retry of line k)`로 잇는다.
- V2 "끝내지 못한 줄은 그 다시 시도 줄을 끝냄": `CLEAN_OBSTACLE_RETRY`의 짝으로 찾은 다시 시도 줄이 그 다시 시도 사건 뒤, 첫 `CLEAN_LAP_DONE` 전에 `CLEAN_LINE_DONE`인 것으로 본다.
- 접촉 · 상자 최소 틈은 board_mover가 기록한 첫 모델 자세(`ev: model`의 x, y. 고정 물체)로 잰다. 모델 자세가 없으면 물체 쪽 접촉과 최소 틈은 판정 못 함이다(벽 · 진열대 접촉이 있으면 접촉은 그대로 참). 물체가 선 동안 pode3 참 자세가 없어 최소 틈을 못 구해도 판정 못 함이다. V7 "상자 앞에서 섬"의 틈도 같은 모델 자세로 재고, 자세가 없으면 판정 못 함이다.
- V6 `clean_max_laps`와 판 끝: 12-03 기준은 `clean_max_laps: 1`을 청소 혼자 판에만 적었고(`docs/cleaner_static_obstacle_criteria_2026-12-03.md:28`), G6 칸(같은 문서 `:73`)에는 바퀴 값이 없다. G6을 돌리려고 만든 판 스크립트는 12-04 것 하나다(`results/2026-12-03`에는 `gz_v7` 판 스크립트가 없다). 그 스크립트는 모든 판(g6 포함)의 관제 사본에 `clean_max_laps: 1`을 넣고(`results/2026-12-04/cleaner_static/scripts/run_boards.sh:38-42`), 운반 판은 pode3 `CLEAN_LAPS_END`와 `ORDER_SHIPPED` 8개가 모두 난 3 s 뒤에 끝낸다(`results/2026-12-04/cleaner_static/scripts/board_mover.py:26`, `:198-200`). 값이 1이므로 V6도 1과 그 끝 규칙을 그대로 쓴다(`board_mover.py`는 12-04와 같다).
- 관제 사건 기록이 비었다는 것은 pode3의 `CLEAN_` 사건이 하나도 없는 것으로 본다. 그때 사건으로 세는 항목(알림, 줄, 가장자리, 다시 시도, 남은 칸, `CLEAN_*`, 출고)은 판정 못 함이고, 참 자세 · static_watch로 세는 항목은 그대로 판정한다.
- 바퀴 끝 `obstacles left` 덧붙임이 없는 `CLEAN_LAP_DONE`(관제 v2가 꺼진 판)이면 남은 칸 항목은 판정 못 함이다.
- 사건 문구: 시험이 `cleaning.py`의 f-string(`_clean_skip_rest`, `_edge_skip_rest`, `_clean_retry_rests`, `_lost_note`, `_clean_lap_report`, `_clean_leg_done`, `_clean_send`, `_edge_defer`)을 `ast`로 꺼내 그대로 그려 정규식에 넣는다. 문구가 바뀌면 시험이 깨진다(`test_changing_the_wording_in_cleaning_py_breaks_the_patterns`).

## 5. 시험

```bash
# Windows(저장소 뿌리에서)
PYTHONUTF8=1 python -m pytest -q -p no:cacheprovider results/2026-12-05/cleaner_static_v2_gz/scripts/test_analyze.py
```

- `fleet_core` · `fake_robots`는 저장소 `pc/fleet_core` · `sim/fake_robots`에서 읽는다(설치된 것이 있으면 그것이 앞선다). `run_boards.sh` 시험은 Git bash(`shutil.which("bash")`)로 돌린다.
