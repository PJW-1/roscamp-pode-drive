# 청소 로봇 규칙 줄이기: Gazebo 판 도구 (2026-12-09)

규칙 1(`clean_box_skip`, 상자 앞 남은 줄 "못 닦음")과 규칙 2(`clean_keep_line`, 비킬 자리가 없으면 줄 유지 · 서서 기다림 + 교착 감시)를 확인할 Gazebo 판의 장면, 실행 스크립트, 판정 도구다. 판은 아직 돌리지 않았다. 빌드와 판은 주 세션이 한다.

- 왜 Gazebo인가: 상자 앞 물러남과 좁은 곳 만남은 몸 접촉과 Nav2 움직임이 결과를 바꾼다(`docs/시험_단계_안내.md` 규칙 1). 관제 판단 자체는 헤드리스 · 단위 시험에서 먼저 본다.

## 1. 가져온 곳

| 판 | 브랜치 | 커밋 | 경로 |
|---|---|---|---|
| G9 (상자) | `origin/feat/cleaner-static-v3-2026-12-06` | `f7edc2fc` | `results/2026-12-06/cleaner_static_v3_gz/scripts/` (scenes.py, board_mover.py, run_boards.sh, analyze.py, v7_cleaner_alone.yaml), `results/2026-12-07/cleaner_static_v3_rerun/scripts/run_g9_native.sh`, 기준 `docs/cleaner_static_v3_gz_criteria_2026-12-06.md` |
| G9b (비키기) | `origin/exp/cleaner-yield-v2-strand-gz-2026-12-07` | `681b6a04` | `results/2026-12-06/cleaner_yield_gz/scripts/` (scenes.py, run_yield.sh, end_watch.py, yield_metrics.py, g9b_judge.py, v7_p3_parked.yaml), `results/2026-12-07/cleaner_yield_v2_rerun/scripts/` (run_native.sh, judge.sh, guard.sh), 기준 `results/2026-12-06/cleaner_yield_gz/CRITERIA.md` |

## 2. 파일

| 파일 | 내용 | 바탕 |
|---|---|---|
| `scenes.py` | 상자 장면 · 칸 `box`, 좁은 곳 장면 `fleet8` · `p3park`, 칸 `main` · `keep`, 공통 파라미터, launch 인자 | G9 · G9b scenes.py |
| `board_mover.py` | 상자 판: 첫 `CLEAN_LAP_START` 뒤 청소 로봇이 0.35 m 밖이면 상자를 놓고, `CLEAN_LAPS_END` 3 s 뒤 또는 시뮬 900 s에 끝냄 | G9 board_mover.py |
| `end_watch.py` | 좁은 곳 판 끝: `CLEAN_LAPS_END`와 출고 수(fleet8 8, p3park 0)를 채운 3 s 뒤 또는 시뮬 900 s | G9b end_watch.py 그대로 |
| `gz_common.py` | 두 판정 도구가 함께 쓰는 셈(bag 읽기, 시계, RTF, 발자국 몸 틈, 접촉, 벽 · 진열대 틈, 참 줄 덮음)과 새 사건 정규식 | G9 analyze.py, G9b yield_metrics.py |
| `box_judge.py` | 상자 판 판정 B0 ~ B3 | G9 analyze.py |
| `narrow_judge.py` | 좁은 곳 판 판정 N1 ~ N3, 요약 md | G9b yield_metrics.py · g9b_judge.py |
| `gzrun_lib.sh` | 실행 스크립트 공통 함수(파라미터 사본, 판 전 확인, gz.lock, 재시도 · 멈춤, DRY_RUN) | G9 run_boards.sh · run_g9_native.sh, G9b run_yield.sh · run_native.sh · guard.sh |
| `run_box.sh` | `run_box.sh <N> [첫 번호]` | |
| `run_narrow.sh` | `run_narrow.sh <장면> <칸> <N> [첫 번호]` | |
| `run_all_narrow.sh` | 좁은 곳 묶음 13판 | |
| `v7_cleaner_alone.yaml` | 상자 판 시나리오(pode3 혼자, 주문 0) | G9 그대로 |
| `v7_p3_parked.yaml` | p3park 시나리오(pode1 P-3 · pode2 P-2 서 있음, 주문 0) | G9b 그대로 |
| `test_judges.py` | 합성 입력 pytest 38개(판정 항목, 새 사건 문구, 파라미터 사본, 재시도 · 멈춤 규칙) | |

## 3. 뺀 것과 까닭

- 브랜치의 관제 · 로봇 코드(pode_*, pc/fleet_core, sim/fleet_gz_sim 쪽 변경)는 가져오지 않았다. main 코드와 주 세션의 새 브랜치만 시험한다.
- `nav_overrides/cleaner_stall_match.yaml`과 launch 인자 `nav_overrides:=`: 브랜치에만 있다. main `gz.launch.py`에는 `nav_overrides` 인자 자체가 없다.
- launch 인자 `cleaner_static_watch:=true`: 브랜치에만 있다. main에는 `cleaner_follow_wall`만 있어 그것만 넘긴다.
- 파라미터 덮어쓰기에서 브랜치 전용 키(`clean_static_obstacle`, `clean_obstacle_*`, `clean_meet_eta_s`, `clean_resume_pass_m`, `clean_split_line`, `clean_parked_static`, `clean_edge_back_limit`)를 모두 뺐다. G9b 칸의 `clean_hold_check` · `clean_base_check`도 뺐다(main 기본값 `all`과 같다).
- G9 판정 항목(V1 ~ V8b의 미룸 · 다시 시도 · 가장자리 포기 · 끼임)과 `static_watch` 기록: 브랜치 관제 사건(`CLEAN_OBSTACLE` 등)과 FollowWall static_watch에 매인 것이라 main에 없다.
- G9b 비키기 사건 지표(앞섬 · 다시 감 늦음 · 만남 꼴)와 g9b_judge의 S · W · I 항목: 이번 판 항목(N1 ~ N3)에 들지 않는다.
- G9의 앞 단계 멈춤(V5 gate), 원기둥 · 치우기 장면, PARAMSTOP(static_watch 값 확인): 이번 장면에 해당하지 않는다.
- WSL 전용 부분(`/mnt/c/...` mkdir 잠금, `GALLIUM_DRIVER=d3d12`, `cygpath`, `CODE_SHA`)은 이 PC 네이티브 경로로 바꾸고 뺐다.

## 4. 바꾼 점

- 상자 장면: G9 `scenes.py`의 `line` 장면(V1 · V2가 쓴 줄 위 (1.413, 0.638))만 남겼다. 치우지 않는다(판 끝 기록 뒤에만 다음 판을 위해 치움). 칸 `box` = `clean_box_skip: true`, 다른 새 키는 원본 값.
- 좁은 곳 장면: fleet8(`gz_v7`) · p3park는 G9b 그대로. 칸 `main`(새 키 모두 원본 값 = 끔) · `keep`(`clean_keep_line: true`).
- 모든 판 공통 파라미터: `clean_max_laps: 1`, `clean_edge_every: 0`.
- 경로: `A=/home/ane/ros2camp/academy_1207_pm`, `BUILD_DIR` 기본 `$A/ws_simplify/install`(설치본 폴더 자체, `local_setup.bash`를 source), `RUNS_DIR` 기본 `/home/ane/gz_runs/simplify1209/box` · `/home/ane/gz_runs/simplify1209/narrow`, 도메인 기본 61. ROS 환경은 `simenv.sh <도메인>`(localhost, 고유 GZ_PARTITION)을 쓰고, launch · bag · 감시 도구가 같은 GZ_PARTITION을 물려받는다.
- `PARAMS_SRC` 기본: 설치본에서 import한 `fleet_core` 꾸러미의 `data/fleet_params.yaml`. 칸 키가 원본에 없으면 멈춘다(main 빌드로 `box` · `keep` 칸을 돌리면 멈춤, `main` 칸은 돈다).
- `gz.lock`은 장면 하나(판 묶음) 단위로 쥔다(12-09 오후, 사용자 지시). `run_box.sh`는 5판 묶음, `run_narrow.sh`는 부른 묶음, `run_all_narrow.sh`는 장면(fleet8 7판, p3park 5판)마다 쥐고, 묶음이 끝나면 판정 전에 놓는다. 장면 사이에는 `PASS_S`(기본 90 s) 쉬어 다른 세션에 차례를 준다.
- 잠금은 비어 있고, 메모리가 되고(MemAvailable ≥ 3000 MB), 실제 `gz sim` 프로세스(`pgrep -f '^gz sim( |$)'`)가 없을 때만 쥔다. 잠금을 얻었는데 남의 `gz sim`이 돌면 바로 놓고 기다린다. 묶음 안에서도 메모리가 모자라거나 다른 `gz sim`이 돌면(앞 판이 내려가는 중 포함) 잠금을 놓고 기다린 뒤 다시 쥔다(`lock_pause`). 기다리는 동안은 잠금을 쥐지 않는다.
- 남의 차례는 끝까지 기다린다(10분마다 기록). 옛 도구의 30분 제한(넘으면 설정 실패, 두 번이면 칸 멈춤)은 뺐다. 번갈아 쓰기에서는 남의 묶음이 30분을 넘는 것이 정상이라, 제한이 있으면 차례를 기다린 것만으로 판이 실패로 세진다.
- 부모(`run_all_narrow.sh`)가 쥔 잠금은 fd 9를 넘겨받은 자식(`run_narrow.sh`)만 이어 쓴다. `GZ_LOCK_HELD`가 부모 PID이고 fd 9가 `gz.lock`을 가리키며 쥘 수 있을 때만이다. 판(`one`)도 같은 확인을 통과해야 Gazebo를 띄운다. 잠금 fd는 precheck · Gazebo · bag · 감시 도구에 넘기지 않는다.
- 옛 확인 `pgrep -f "gz sim"`은 남의 셸 명령 줄 안의 글자에도 걸려, 12-09 13:35 G-B 묶음이 MPPI 사슬과 서로 막혔다(`../README.md`).
- 판마다 판 전에 `free -m`(available < 3000 MB면 기다림), `nvidia-smi --query-gpu=name,driver_version --format=csv,noheader` 한 줄, 렌더링 변수, `$A/precheck.sh <도메인>`을 `wrapper.log`에 적는다. precheck rc ≠ 0이면 `STOP_ALL`을 쓰고 멈춘다.
- 감시 도구와 bag을 launch 전에 띄운다. 옛 G9 판 bag 가운데 첫 `CLEAN_LAP_START`를 놓친 판(v2_1)이 있어서다(G9는 mover → launch → bag 차례).
- 판 뒤 판정 도구 `--check`로 RTF를 재서 `wrapper.log`에 적는다.
  - RTF < 0.9: 무효(다른 까닭이 함께 있어도). `<판>.invalid_<k>`로 옮기고 같은 이름으로 다시 돈다(이름마다 두 번까지 다시 = 세 번까지). 무효 판은 실패로 세지 않는다. 세 번 무효면 그 이름은 판정 못 함.
  - 그 밖의 실패(설정 실패, 비정상 끝, MEMSTOP, 상자 자세 기록 없음 · 0.01 m 넘게 다름, 판정 도구 오류): `<판>.fail_<시도>`로 옮기고 한 번 더 돈다. 같은 실패가 두 번이면 `STOP_<장면>_<칸>`(상자는 `STOP_box_box`)을 쓰고 그 칸의 남은 판을 띄우지 않는다(G9b run_native.sh 방식). 다른 실패 둘이면 그 이름만 판정 못 함.
  - 끝까지 돈 판 폴더에는 `DONE`을 쓴다. `DONE`이 있는 폴더는 건너뛰고(끊긴 뒤 이어 돌기), 없는 폴더(끊긴 판)는 `<판>.aborted_<시각>`으로 옮겨 다시 돈다. 끝 판정은 `DONE`이 있는 폴더만 읽는다.
- `DRY_RUN=1`: 할 명령(precheck, flock, 감시 도구, bag, launch, 판정)과 칸 파라미터 사본의 `diff -u`만 찍는다. 판 폴더 · 잠금 · 프로세스를 만들지 않는다.
- 판정 도구는 새 사건이 하나도 없는 판(main 동작)도 같은 항목으로 판정한다. 판정 못 함(None, `undetermined`)과 불합격(`fail`)을 나눠 적는다.

## 5. 판정 항목

### 상자 판 (`box_judge.py`)

| 항목 | 내용 |
|---|---|
| B0 유효 | RTF ≥ 0.9, 상자 모델 자세 기록이 있고 놓은 자리와 0.01 m 안. 아니면 `invalid`(다른 항목을 보지 않음) |
| B1 접촉 0 | 상자가 놓인 동안 청소 로봇 발자국(`fleet_core.coverage.FOOTPRINT`)과 상자 사이 최소 몸 틈 > 0 mm, 상자 모서리가 몸 안에 들지 않음. 값(mm)도 적음 |
| B2 갇힘 0 | `CLEAN_STUCK` 0개 |
| B3 남은 줄 끝까지 | 바퀴 1의 `CLEAN_LAP_DONE`이 시뮬 900 s 안, `CLEAN_LINE_UNCLEANED`로 알린 줄 k를 그 뒤 같은 바퀴(첫 `CLEAN_LAP_DONE` 전, 기록 차례)에 `CLEAN_SENT line k`로 다시 보내지 않음 |

적기만 하는 사실: 못 닦은 줄 수, `CLEAN_BOX_BACKUP` 수, 상자를 만났는지(`BLOCKED_WAIT` 또는 `CLEAN_LINE_UNCLEANED`), 덮음(관제 `covered` · 참 줄 덮음), 바퀴 시간, `CLEAN_LAP_DONE`의 `uncleaned [...]` 목록.
사건 기록에 청소 로봇 `CLEAN_` 사건이 없으면 B2 · B3은 판정 못 함.

### 좁은 곳 판 (`narrow_judge.py`)

판마다: 접촉 수(로봇 쌍 + 벽 · 진열대), 로봇 사이 최소 몸 틈 mm, `CLEAN_DEADLOCK` 수, 900 s 안에 바퀴와 주문을 끝냈는지, 출고 수, `CLEAN_HOME` · `CLEAN_KEEP_LINE` · `CLEAN_HOLD` · `CLEAN_STUCK` 수, 덮음(관제 · 참), 바퀴 시간.
버리는 판(세지 않음, G9b와 같다): RTF < 0.9, end_watch 끝 까닭이 laps_end · limit이 아님, MEMSTOP.

장면별(시험 칸 `--test`, 기본 `keep` / 기준 칸 `--base`, 기본 `main`):

| 항목 | 내용 |
|---|---|
| N1 접촉 합 0 | 시험 칸 판 접촉(로봇 쌍 + 벽 · 진열대) 합 0. 접촉이 확인된 판이 있으면 불합격, 아니면 모르는 판이 있을 때 판정 못 함 |
| N2 교착 0 | 시험 칸 판 모두 `CLEAN_DEADLOCK` 0이고 900 s 안에 끝남. 깨진 판이 확인되면 불합격, 아니면 사건이 빠진 판이 있을 때 판정 못 함 |
| N3 출고 ≥ main | fleet8: 시험 칸 출고 평균 ≥ 기준 칸 출고 평균, 기준 칸 유효 판 2개 이상. p3park: 해당 없음(`n/a`) |

장면마다 시험 칸 유효 판이 5개보다 적으면 불합격이 아닌 한 판정 못 함이다. 돌려 본 장면은 유효 판이 없어도 판정 못 함으로 적는다(`--scenes`). 판 수(유효 5판, fleet8 main 2판)는 명령 줄로 바꿀 수 없다. 같은 판 이름이 두 번 들어오면 입력 오류(끝 코드 2)다. RTF를 못 잰 판은 무효가 아니라 실패로 센다. [추측] 지시의 "장면별 판정"을 바뀐 동작(시험 칸)에 거는 것으로 읽었다. 기준 칸 값은 판마다 표에 남는다.

일찍 멈춤(기준 문서 2절): `run_box.sh`는 판마다 `box_judge.py --early`로 같은 항목(B1 · B2 · B3)이 두 판에서 깨졌는지 보고, 깨졌으면 `STOP_box_box`를 쓰고 남은 판을 돌리지 않는다. `run_narrow.sh`는 keep 판마다 `narrow_judge.py --early`로 같은 항목(N1 · N2)이 그 장면 keep 두 판에서 깨졌는지 보고 `STOP_<장면>_keep`을 쓴다.

### 끝 코드 (G9 · G9b 도구와 같은 뜻)

| 도구 | 0 | 3 | 4 | 5 |
|---|---|---|---|---|
| `box_judge.py` | G-B 합격(유효 5판 모두 합격) | `--check`: 무효(B0). 종합: 판정 못 함 | 불합격 판이 있음 | `--early`: 같은 항목이 두 판에서 깨짐 |
| `narrow_judge.py` | 장면 판정 모두 합격 | `--check`: 버릴 판 | 장면 판정이 하나라도 합격 아님(불합격 · 판정 못 함) | `--early`: 같은 항목이 keep 두 판에서 깨짐 |
| `run_box.sh` · `run_narrow.sh` | 모두 합격 | 판정 못 한 이름이 있음 · 판정 못 함 | 판정 도구 끝 코드 4 | - |

실행 스크립트 끝 코드 1은 설정 · precheck 멈춤, 2는 사용법 오류다.

## 6. 사용법

```bash
cd results/2026-12-09/cleaner_simplify_gz/scripts
# 할 일만 보기
DRY_RUN=1 bash run_box.sh 5
DRY_RUN=1 bash run_all_narrow.sh
# 판(주 세션, gz_turn 차례가 왔을 때)
bash run_box.sh 5                   # box_1 ~ box_5
bash run_all_narrow.sh              # fleet8 main_1, keep_1~3, main_2, keep_4~5, p3park keep_1~5
bash run_narrow.sh fleet8 keep 2 6  # fleet8_keep_6 ~ 7
# 판정만 다시(ROS 환경 + 설치본 source 뒤)
python3 box_judge.py /home/ane/gz_runs/simplify1209/box/box_* --json out.jsonl
python3 narrow_judge.py /home/ane/gz_runs/simplify1209/narrow/{fleet8,p3park}_* --json out.jsonl --summary out.md
# 시험(Gazebo 없음)
python3 -m pytest -q test_judges.py
```

환경 변수: `BUILD_DIR`, `PARAMS_SRC`, `RUNS_DIR`, `DOMAIN`, `DRY_RUN`(`gzrun_lib.sh` 머리말).

## 7. 판당 예상 시간

12-07 학원 PC 옛 판 기록(`/home/ane/gz_runs/a1207pm/g9/wrapper.log`, `g9b/native_order.txt`, 판 `run_meta.txt`)에서 잡았다. 새 규칙으로 바퀴 시간이 달라질 수 있다.

| 판 | Gazebo 시간 | 판 하나 전체(판 전 확인 · 정리 · `--check` 포함) | 묶음 |
|---|---|---|---|
| 상자(box) | 약 2.5분(v1_1 153 s, 바퀴 124 s) | 약 4분 | 5판 약 20분 |
| fleet8 | 약 5.4분(324 ~ 326 s) | 약 6.5 ~ 7분 | |
| p3park | 약 5.3분(315 ~ 317 s) | 약 6.5분 | |
| `run_all_narrow.sh` 13판 | | | 약 90분 + 끝 판정 약 6분(fleet8 판당 약 30 s) |

## 8. 확인한 것 (Gazebo 없이)

- [확정] `pytest test_judges.py`: 38 passed.
- [확정] 옛 판에 판정 도구를 돌려 값이 나온다. 옛 도구 값과 같다.
  - `box_judge.py g9/v1_1 g9/v2_1 g9/v3_1`: v1_1 · v2_1 pass(최소 몸 틈 40.8 · 42.0 mm, G9 analysis.jsonl `object_min_gap_mm`과 같음), v3_1은 다른 자리(wide) 상자라 B0 invalid, 끝 코드 4.
  - `narrow_judge.py g9b/fleet8_baseline_1 g9b/fleet8_stage1_1 g9b/p3park_baseline_1 --test stage1 --base baseline`: fleet8_baseline_1 접촉 0, 최소 몸 틈 87.4 mm, 출고 8, 덮음 0.986 · 0.869, 바퀴 305.2 s(G9b summary와 같음). fleet8 pass, p3park은 시험 칸 판이 없어 판정 못 함, 끝 코드 4.
- [확정] `DRY_RUN=1`로 `run_box.sh` · `run_all_narrow.sh`를 돌려 명령과 파라미터 차이가 나온다. main 원본(새 키 없음)으로 `box` 칸을 부르면 `clean_box_skip not in ...`으로 멈춘다.

## 9. 확인하지 못한 가정

- [추측] 새 사건 문구는 지시서의 확정 문구로 정규식을 짰다. 주 세션 브랜치 코드가 아직 없어 그 f-string과 맞대 보지 못했다(문구가 다르면 `uncleaned_bad_detail`에 남고 B3은 판정 못 함이 된다).
- [추측] `CLEAN_SENT` detail이 main과 같이 `line {k} to ...`로 시작한다고 본다.
- 실제 Gazebo 판(launch, bag, board_mover · end_watch, flock, precheck)은 돌리지 않았다. `one()`은 시험에서 가짜로 바꿔 재시도 · 멈춤 규칙만 확인했다.
- 지시의 "G9 V3 장면"은 좌표 (1.413, 0.638)로 따랐다. 이 좌표는 G9 scenes.py에서 V1 · V2의 `line` 장면이다(V3은 `wide` (0.375, 0.488)).
