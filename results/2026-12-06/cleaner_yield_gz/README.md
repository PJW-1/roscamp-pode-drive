# 청소 로봇 비키기 Gazebo 판과 지표 도구 (G9b-a, 2026-12-06)

- 목적: 청소 로봇(pode3)이 운반 로봇(pode1, pode2)에게 비키는 방식을 고칠 때, 고치기 전(baseline)과 고친 뒤(stage 0, 그 뒤 G9b-b 칸)를 같은 장면 · 같은 지표로 견준다.
- 실물에서 사용자가 본 것(이 도구가 재려는 것): (1) 너무 일찍 비킨다, (2) 운반 로봇이 지나간 뒤 한참 있다가 다시 간다, (3) 너무 멀리 떨어진다, (4) P-3에 로봇이 서 있으면 아래 통로 줄을 다 하지 못한다.
- 이 폴더는 판 도구만 담는다. 관제 동작 코드(`pc/fleet_core`)는 바꾸지 않았다. 판 결과는 주 세션이 돌린 뒤 따로 적는다.

## 1. 장면

| 장면 | 시나리오 | 로봇 | 판 끝 |
|---|---|---|---|
| `fleet8` | `sim/fleet_gz_sim/scenarios/gz_v7.yaml`(주문 8건, 0 ~ 140 s에 20 s 간격) | pode1 P-3, pode2 P-2(운반), pode3 P-1(청소) | CLEAN_LAPS_END와 출고 8건을 모두 받고 3 s 뒤, 또는 시뮬 900 s |
| `p3park` | `scripts/v7_p3_parked.yaml`(주문 0건) | 같은 출발 자리. pode1은 P-3에, pode2는 P-2에 바퀴 내내 서 있다 | CLEAN_LAPS_END 3 s 뒤, 또는 시뮬 900 s |

- `fleet8`은 12-05 V6(`results/2026-12-05/cleaner_static_v2_gz_rerun`)과 같은 조건이다. 운반 로봇이 청소 줄을 가로지르고, 같은 방향으로 따라가고, 마주 오는 만남이 모두 생긴다 [확정: 12-05 V6 세 판 bag을 이 도구로 다시 읽어 셋이 모두 나왔다(7절)].
- `p3park`에서 다른 운반 로봇(pode2)도 쉬게 한 까닭: 관제는 쉬는 운반 로봇에게 주문을 준다. pode2만 일하게 하려 해도 pode1이 주문을 받아 P-3을 떠난다. 시나리오에는 로봇 하나를 주문에서 빼는 방법이 없다(`fleet_setup.py`는 가짜 로봇에만 고장을 넣는다) [확정: `sim/fleet_gz_sim/fleet_gz_sim/fleet_setup.py` 113 ~ 127행]. 그래서 둘 다 쉬게 해 P-3에 선 로봇의 효과만 따로 잰다. 일하는 운반 로봇과의 만남은 `fleet8`이 잰다. P-2의 pode2는 가장 가까운 줄(줄 0, y 0.3125)에서 0.21 m라 관제 겹침 거리 0.18 m 밖이다 [확정: 지도 좌표로 셈].
- P-3(0.64, 0.10)에 선 로봇은 줄 12(y 0.1375, x 0.6875 ~ 1.2875)의 서쪽 끝에서 0.06 m, 줄 13(y 0.2375)의 서쪽 끝에서 0.14 m다 [확정: `coverage.make_plan(v7)`]. 그래서 지표는 이 두 줄을 "P-3 줄"로 따로 본다.
- 로봇 쪽 설정은 두 장면 모두 12-05 V6과 같다: `cleaner_follow_wall:=true cleaner_static_watch:=true`, `nav_overrides:=sim/fleet_gz_sim/nav_overrides/cleaner_stall_match.yaml`, `sim_dock_stub:=true`, headless(`scenes.LAUNCH_ARGS`).

## 2. 칸

모든 칸이 같은 관제 값(`scenes.BASE`, 12-05 V6과 같음): `clean_static_obstacle: true`, `clean_obstacle_skip_rest: true`, `clean_obstacle_wait_s: 5.0`, `clean_max_laps: 1`, `clean_edge_every: 0`. 그 위에 칸 값을 바꾼다.

| 칸 | `clean_hold_check` | `clean_base_check` | 뜻 |
|---|---|---|---|
| `baseline` | `all` | `all` | 지금 기본값: 남이 쥔 지점과 base를 모두 본다 |
| `stage0` | `ahead` | `ahead` | 운반 로봇 지금 위치에서 `clean_conflict_ahead_m`(1.0 m) 안만 본다 |

- 새 칸(G9b-b의 새 플래그): 두 길이 있다. (가) `scripts/scenes.py`의 `CELLS`에 칸을 더한다. (나) 고치지 않고 `EXTRA_PARAMS="키=값 키=값"`을 넘기며 칸 이름을 새로 준다(예: `EXTRA_PARAMS="clean_hold_check=ahead clean_base_check=ahead clean_new_flag=true" run_yield.sh fleet8 g9b1 5`). 칸 이름에는 밑줄을 쓰지 않는다(판 이름 `<장면>_<칸>_<번호>`를 밑줄로 나눈다).
- 관제는 모르는 파라미터 키를 거절한다(`params.py` `load_params`). 그래서 `run_yield.sh`는 원본 파라미터 파일(`PARAMS_SRC`)에 없는 키를 더하지 않고 멈춘다. 새 플래그 칸은 G9b-b 브랜치를 합친 코드로 빌드하고, 그 코드의 `fleet_params.yaml`을 `PARAMS_SRC`로 준다.
- 판 폴더의 `fleet_params.yaml`은 실제로 쓴 사본이고, `run_meta.txt`에 바꾼 줄들이 남는다.

## 3. 판 이름과 폴더

- 판 이름 `<장면>_<칸>_<번호>`(예: `fleet8_baseline_3`). 판 폴더는 `$RUNS_DIR/<판 이름>`(기본 WSL `~/gz_runs/cleaner_yield_gz`).
- 판 폴더: `bag/`(mcap: `/central/events`, `/podeN/state`, `/podeN/sim/truth`, `/podeN/cmd_vel`, `/pode3/odom`), `fleet_record.jsonl`(관제 기록), `fleet_params.yaml`, `end_watch.jsonl`(받은 사건과 끝낸 까닭), `run_meta.txt`, `launch.log`, `mem.txt`, `leftover_ps.txt`.
- 버릴 판(4.4절 "버림")은 `<판>.discard_<월일>_<시각>_<시도>`로 옮기고 같은 이름으로 다시 돈다(이름마다 세 번까지). 12-05 `run_boards.sh`와 같다.

## 4. 지표 정의 (`scripts/yield_metrics.py`)

시각은 모두 시뮬 시각, 위치는 Gazebo 참 자세(`/podeN/sim/truth`), 사건은 `/central/events`(bag에 기록된 차례)다. 상수는 파일 머리에 있다.

### 4.1 비키기 사건

- **연다:** 청소 로봇의 `CLEAN_YIELD`(멈춤 · 후진 · 비킬 점으로 감 · 붙어 서기 · 비키는 길 포기), `CLEAN_LINE_WAIT`, `CLEAN_LINE_DEFERRED`, `CLEAN_LINE_SKIPPED`, `CLEAN_HOME` 가운데 detail에 운반 로봇 이름(pode1, pode2)이 든 사건. 이름 없는 사건(예: 공유 구역 아님, 장애물)은 열지 않는다.
- **종류:** 기다림(`wait`: LINE_WAIT · DEFERRED · SKIPPED) < 비킴(`yield`: CLEAN_YIELD) < 집으로(`home`: CLEAN_HOME). 사건 안에서 가장 센 것.
- **다시 감(resume):** 연 뒤 처음 나오는 CLEAN_SENT 가운데 비키기 다리(`yield`, `edge_back`)가 아닌 것(줄 · 우회 · 가장자리 · 나가기 · 돌아오기 · 집 칸 들어가기)의 시각. 판 끝까지 없으면 None.
- **잇기:** 다시 감 뒤 `MERGE_S` = 2.0 s 안에 다음 비키기 사건이 열리면 앞 사건에 잇는다. 운반 로봇이 다가오는 동안 관제가 같은 줄을 0.1 s마다 거두고 다시 보내는 것(12-05 V6 v6_1 120.0 ~ 120.9 s, `stops for pode2: pode2 closes in`)을 사건 하나로 센다. 이은 횟수는 `merged`.
- **가려던 길 P:** 연 사건이 기다림 · 미룸 · 포기(`CLEAN_LINE_WAIT` · `DEFERRED` · `SKIPPED`)이고 detail이 `line k`로 시작하면(`line k: ...`, `line k (n): ...`, `line k gives up ...`) 줄 k 전체, `edge k`로 시작하면 가장자리 다리 k. 셋 모두 그 줄을 보내지 못한 까닭이 운반 로봇이라는 사건이라 그 줄이 가려던 길이다. 아니면 사건 시작 때 가던 다리로 정한다: 줄 · 우회 다리면 지금 자리의 줄 위 발에서 줄 끝까지, 가장자리 다리면 남은 꺾은선. 그 밖(돌아오기, 선 채)은 사건 시작 때 청소 로봇 자리 한 점.

### 4.2 앞섬과 다시 감 늦음

- **겹침 구역:** P에서 `CONFLICT_M` = 0.18 m 안(관제 `clean_conflict_reach_m` 기본값과 같지만, 칸이 그 값을 바꿔도 지표는 이 값으로 고정해 칸끼리 견준다).
- **닿음 · 떠남:** 운반 로봇 중심이 겹침 구역에 들어온 시각 / 들어온 뒤 0.18 + `EXIT_MARGIN_M`(0.05) = 0.23 m 밖으로 나간 시각. 판 끝까지 안 나가면 떠남은 None.
- **사건의 겹침 구간:** 사건 시작을 품거나, 사건 시작 뒤 `HORIZON_S` = 60 s 안에 시작하는 첫 구간.
- **비키기 앞섬(lead)** = 닿음 − 사건 시작. 운반 로봇은 사건을 연 로봇이다. 클수록 일찍 비켰다(관찰 1). 음수면 운반 로봇이 이미 겹침 구역 안에 있었다(예: P-3에 선 로봇). 구간이 없으면 None이고 "겹침 없는 사건"(`no_conflict`)으로 센다: 운반 로봇이 60 s 안에 P 둘레 0.18 m에 오지 않았다. P가 없거나, 그 운반 로봇의 참 자세 표본이 사건 시작과 창 끝(min(시작 + 60 s, 판 끝)) 둘레 1 s 안에 모두 있지 않으면 겹침을 모르는 사건(`episodes_unknown`)으로 따로 센다(겹침 없음으로 세지 않는다).
- **다시 감 늦음(resume delay)** = 다시 감 − 떠남. 운반 로봇은 다시 감 전에 마지막으로 이름이 나온 로봇(기다림 사슬에서 막는 로봇이 바뀌는 경우)이다. 클수록 늦게 다시 갔다(관찰 2). 음수면 떠나기 전에 다시 갔다(다른 줄로 갔거나 길이 겹치지 않음).
- **사건 길이** = 다시 감 − 사건 시작. **사건 중 정지 시간** = 그 사이 청소 로봇 참 속도 < 0.01 m/s인 시간.
- **사건 중 최소 몸 틈** = 사건 시작 ~ 다시 감 동안 청소 로봇과 사건을 연 운반 로봇의 몸 틈 최솟값(관찰 3 "너무 멀리"의 참고값).

### 4.3 만남 꼴

- 청소 방향 = P의 첫 점에서 끝 점 방향(P가 한 점이면 사건 시작 때 청소 로봇 몸 방향).
- 운반 방향 = 겹침 구간(끝까지 안 떠나면 닿음 ~ 판 끝, 구간이 없으면 사건 시작 ~ 60 s 뒤)에서 운반 로봇이 P에 가장 가까웠던 때의 앞뒤 1 s 이동. 이동이 0.02 m 밑이면 서 있음(`stationary`).
- 두 방향 사이 각이 45도 이하면 같은 방향(`same`), 135도 이상이면 마주 옴(`opposite`), 그 사이면 가로지름(`crossing`).
- **비키기 없는 스침(pass):** 모든 비키기 사건 창(어느 운반 로봇의 사건이든, 사건 시작 ~ 다시 감, 다시 감이 없으면 판 끝) 밖에서 청소 로봇과 운반 로봇 중심 거리가 `PASS_M` = 0.40 m 안인 구간. 가까운 구간이 사건 창에 걸치면 창 밖 부분만 남긴다(그래서 한 번 스침이 둘로 나뉠 수 있다). 꼴은 가장 가까웠던 때의 청소 로봇 몸 방향과 운반 로봇 이동 방향으로 같은 규칙.

### 4.4 판 지표

- **정지 비율** = 첫 바퀴(첫 CLEAN_LAP_START ~ 첫 CLEAN_LAP_DONE) 동안 청소 로봇 참 속도 < 0.01 m/s인 시간 / 바퀴 시간. 속도는 0.1 s 넘게 떨어진 앞 표본과 견준 참 자세 속도(12-05 analyze.py와 같음). 표본 사이 구간이 그 시간과 하나도 겹치지 않으면 None(사건 중 정지 시간도 같다).
- **덮음(관제)** = CLEAN_LAP_DONE의 `covered X of the clean grid`(관제가 끝낸 줄로 센 값).
- **덮음(참 자세)** = 줄마다, 줄을 0.01 m 간격 점으로 나눠 청소 로봇 중심이 0.03 m 안에 온 점의 비율. 줄 · 우회 다리를 가는 동안(CLEAN_SENT line/detour부터 다음 청소 사건 CLEAN_SENT · LINE_DONE · YIELD · HOME · LAP_DONE · EDGE_LEG_DONE · LINE_DEFERRED · OBSTACLE · NO_PROGRESS까지)의 자세만 센다(나가기 · 돌아오기 · 비키기로 지난 것은 세지 않는다). 첫 바퀴 동안만. 전체는 14줄의 길이 가중 비율. 청소 다리 동안의 자세가 하나도 없으면 None.
- **아래 통로 덮음** = 줄 9 ~ 13(가운데 진열대 남쪽, y < 0.30)의 길이 가중 덮음(참 자세). **P-3 줄 덮음** = 줄 12 · 13(관찰 4).
- **서 있는 로봇이 움직인 거리**(p3park) = 첫 바퀴 동안 pode1이 바퀴 시작 때 자리에서 벗어난 최대 거리. 관제가 pode1을 옮기면 0이 아니다(버리지 않고 적는다).
- **로봇 사이 최소 몸 틈** = 로봇 쌍마다 두 발자국(`fleet_core.coverage.FOOTPRINT`) 다각형 사이 최소 거리(겹치면 0)의 판 최솟값. 한 로봇의 표본마다 0.05 s 안의 상대 표본과 짝짓는다. "중심 거리 − 발자국 반경 둘"이 `PAIR_EXACT_M` = 0.30 m보다 크면 그 값(실제보다 작은 값)으로 적는다. 그래서 0.30 m 안의 몸 틈은 정확하다. 짝지을 표본이 하나도 없으면 그 쌍의 최소 틈 · 접촉은 None이고, 판 최소 몸 틈도 None이다.
- **접촉** = 몸 틈이 0.005 m 밑으로 내려간 횟수. 로봇 쌍마다, 또 로봇마다 바깥 벽 · 시뮬 진열대(`sim_shelves`)에 대해. 합이 0이어야 한다. 한 쌍이라도 None이면 합도 None. 벽 · 진열대 몸 틈은 중심이 그것에서 0.12 m 안일 때만 다각형으로 정확히 잰다(그 밖은 몸이 닿을 수 없다).
- **바퀴 시간** = 첫 CLEAN_LAP_DONE − 첫 CLEAN_LAP_START. **출고** = ORDER_SHIPPED 수. **출고 끝** = 출고가 장면 수(fleet8: 8)에 닿았을 때 마지막 ORDER_SHIPPED 시각.
- **버림:** 실시간 비(pode3 참 자세의 시뮬 구간 / bag 받은 시각 구간) < 0.9, `end_watch.jsonl`의 끝 까닭이 `laps_end` · `limit`이 아님(launch가 먼저 죽었거나 끊김), 판 폴더에 `MEMSTOP`(이 둘은 bag을 열기 전에 본다: 덜 쓴 bag을 열다 멈추지 않게). 시뮬 900 s에 못 끝낸 판(`limit`, 교착 등)은 결과이므로 버리지 않는다. 12-05 판 폴더는 `board_mover.jsonl`의 끝 기록을 읽는다.

### 4.5 출력

- 판마다 한 줄 JSON(`--json`): 모든 사실과 사건 · 스침 목록.
- 요약 표(`--summary`, Markdown): 판마다 한 줄과, 장면 · 칸마다 한 줄(사건 지표는 그 칸 모든 사건을 모은 중앙값 · 평균, 판 지표는 판 평균, 최소 몸 틈은 최솟값, 접촉은 합).
- CSV(`--csv`): 판마다 한 줄.

## 5. 돌리는 법 (주 세션)

빌드는 시험할 관제 코드로 한 번 한다(이 브랜치 그대로면 baseline · stage0 모두 같은 빌드).

```bash
# WSL, 이 브랜치 worktree가 /mnt/c/Users/pjw/ros2camp/wt/w6-yieldgz일 때
source /mnt/c/Users/pjw/ros2camp/wt/w6_env.sh
colcon build --base-paths /mnt/c/Users/pjw/ros2camp/wt/w6-yieldgz \
  --build-base ~/gg_build/w6-yieldgz/build --install-base ~/gg_build/w6-yieldgz/install \
  --packages-up-to fleet_gz_sim
```

판(스크립트 파일로 돌린다. 공유 잠금 `/mnt/c/Users/pjw/ros2camp/.heavy_run.lock`을 판 묶음 내내 쥔다):

```bash
S=/mnt/c/Users/pjw/ros2camp/wt/w6-yieldgz/results/2026-12-06/cleaner_yield_gz/scripts
# baseline, stage0 각 N판(장면 fleet8, p3park)
BUILD_DIR=~/gg_build/w6-yieldgz DOMAIN=85 CODE_SHA=<sha> bash $S/run_yield.sh fleet8 baseline 5
BUILD_DIR=~/gg_build/w6-yieldgz DOMAIN=85 CODE_SHA=<sha> bash $S/run_yield.sh fleet8 stage0 5
BUILD_DIR=~/gg_build/w6-yieldgz DOMAIN=85 CODE_SHA=<sha> bash $S/run_yield.sh p3park baseline 3
BUILD_DIR=~/gg_build/w6-yieldgz DOMAIN=85 CODE_SHA=<sha> bash $S/run_yield.sh p3park stage0 3
# 새 플래그 칸(G9b-b를 합쳐 빌드한 뒤)
BUILD_DIR=~/gg_build/<새 빌드> PARAMS_SRC=<그 코드>/pc/fleet_core/fleet_core/data/fleet_params.yaml \
  EXTRA_PARAMS="clean_hold_check=ahead clean_base_check=ahead <새키>=<값>" bash $S/run_yield.sh fleet8 g9b1 5
# 판을 더 돌릴 때는 첫 번호를 준다(예: 6번부터 5판)
bash $S/run_yield.sh fleet8 baseline 5 6
```

- 끝나면 `$RUNS_DIR/summary_<장면>_<칸>.md`(· `.csv` · `.jsonl`)가 생긴다. 두 칸을 한 표로 보려면: `python3 $S/yield_metrics.py ~/gz_runs/cleaner_yield_gz/fleet8_baseline_{1..5} ~/gz_runs/cleaner_yield_gz/fleet8_stage0_{1..5} --summary both.md` (`PYTHONPATH`에 `pc/fleet_core`, ROS 환경과 빌드 source 필요).
- 판 하나 시간: fleet8은 12-05 V6 세 판이 판마다 328 ~ 약 340 s(시뮬 끝 313 s 안팎) 걸렸다 [확정: `results/2026-12-05/cleaner_static_v2_gz_rerun/runs/v6_1/run_meta.txt` "end after 328s"]. 정리 · 분석을 더해 판마다 6 ~ 7분으로 본다 [추측]. p3park는 바퀴가 시뮬 약 290 s(7.3절 맛보기 판: 바퀴 287.5 s, 끝 297.9 s)라 실시간 비 1이면 판마다 약 6분으로 본다 [추측]. 실시간 비가 0.5로 떨어지면 두 배가 걸린다(7.3절).
- 끝 코드: 0 모두 돎, 1 설정 · 분석 오류, 2 사용법(이미 있는 판 폴더 포함), 3 세 번 버린 이름이 있음.

## 6. 파일

- `scripts/scenes.py`: 장면 · 칸 · 관제 기본값 · launch 인자 · 아래 통로 / P-3 줄 번호.
- `scripts/v7_p3_parked.yaml`: p3park 시나리오.
- `scripts/end_watch.py`: 판 끝(12-05 `board_mover.py`에서 물체 놓기를 뺌).
- `scripts/run_yield.sh`: N판 돌리기 · 버림 · 요약(12-05 `run_boards.sh`에서 고침).
- `scripts/yield_metrics.py`: 지표. 몸 틈 · 실시간 비 · bag 읽기는 12-05 `analyze.py`와 같은 방법이다.
- `scripts/test_yield_metrics.py`: 가짜 사건 · 자세로 지표를 시험한다(Gazebo 없이). Windows: `PYTHONUTF8=1 python -m pytest -q -p no:cacheprovider test_yield_metrics.py`.

## 7. 확인한 것

### 7.1 시험

`scripts/test_yield_metrics.py` 44개 통과(Windows, `PYTHONUTF8=1 python -m pytest -q -p no:cacheprovider test_yield_metrics.py`). 가짜 사건 · 자세로 사건 열기 · 다시 감 · 잇기, 가려던 길, 앞섬 · 다시 감 늦음 수치, 세 만남 꼴과 서 있음, 겹침 없음 · 모름, 정지 비율, 참 자세 줄 덮음, 몸 틈 · 접촉, 스침 창, 버림, 판 끝 규칙, 칸 값이 실제 `load_params`를 지나는지, `run_yield.sh`의 파라미터 사본 · 폴더 확인을 본다. 관제 사건 코드 · 다리 이름 · 문구는 `cleaning.py`에서 다시 확인한다.

### 7.2 12-05 V6 세 판 bag을 다시 읽음 (Gazebo를 새로 돌리지 않음)

12-05 V6(운반 2 + 청소 1, `fleet8`과 같은 조건, baseline 칸 값) 판 폴더 WSL `~/gz_runs/cleaner_v2_gz_rerun/v6_{1,2,3}`를 `fleet8_v6ref_{1,2,3}` 이름으로 이어 이 도구로 읽었다(한 판 약 25 ~ 30 s).

| 판 | 바퀴 s | 출고 | 사건(기다림/비킴) | 겹침 없음 | 앞섬 중앙값 s | 다시 감 늦음 중앙값 s | 정지 비율 | 덮음 관제 / 참 | 아래 통로 | P-3 줄 | 최소 몸 틈 mm | 접촉 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| v6_1 | 302.7 | 8 | 2/6 | 3 | 3.2 | 7.1 | 0.600 | 0.986 / 0.872 | 0.785 | 0.766 | 93.5 | 0 |
| v6_2 | 295.8 | 8 | 2/7 | 3 | 4.9 | 4.0 | 0.571 | 0.986 / 0.875 | 0.846 | 0.831 | 79.1 | 0 |
| v6_3 | 298.9 | 8 | 2/6 | 2 | 4.9 | 3.8 | 0.595 | 0.986 / 0.861 | 0.816 | 0.758 | 84.7 | 0 |

- 세 만남 꼴(가로지름 · 같은 방향 · 마주 옴)과 서 있음이 모두 나왔다 [확정: `v6ref.jsonl`의 사건 · 스침 `class`].
- 사건 25개 가운데 8개가 겹침 없음이다. 예: v6_1 120.0 s `stops for pode2: pode2 closes in (0.29 m)`(다섯 번 이어짐)은 pode2가 줄 6의 남은 길 0.18 m 안에 끝내 오지 않았다 [확정]. 관찰 1(너무 일찍 · 쓸데없이 비킴)을 재는 값이 이것이다.
- 바퀴의 약 60 %를 서 있었다(정지 비율 0.57 ~ 0.60) [확정].
- 관제가 적은 덮음(0.986)과 참 자세 덮음(0.86 ~ 0.88)이 다르다. 아래 통로 줄 10 ~ 12가 가장 낮다(v6_1: 0.71, 0.66, 0.65). v6_1 줄 12 다리(241.3 ~ 248.6 s) 동안 청소 로봇 x는 0.745 ~ 1.134였다(줄은 0.6875 ~ 1.2875) [확정: 참 자세]. 줄 12를 보내기 전 청소 로봇은 붙어 선 자리(1.094, 0.278)에 있었으므로, 관제가 줄을 지금 자리 둘레에서 이어 앞부분을 건너뛰었거나 그 부분을 끝낸 것으로 센 것으로 보인다 [추측: 관제 코드에서 확인하지 않음]. 관찰 4와 함께 볼 거리다.

### 7.3 Gazebo 맛보기 두 판 (12-06 04:29 ~ 04:55, 도메인 64, 공유 잠금을 쥐고 돎)

빌드 `~/gg_build/w6-yieldgz`(코드 3688c3fb와 같은 관제 · 로봇 코드), 판 폴더 WSL `~/gz_runs/cleaner_yield_gz_smoke/`. 판마다 12분 상한을 걸었다.

| 판 | 결과 |
|---|---|
| `p3park_baseline_1` | 바퀴를 끝냄(`end_watch` 끝 `laps_end`, 시뮬 297.9 s, 벽시계 673 s). **실시간 비 0.465라 `--check`가 버림(끝 코드 3)** — 같은 때 WSL에서 다른 작업 공간의 colcon 빌드 · 판정 도구가 돌았다 [확정: `ps`]. 판정은 버림이지만 장면 · 지표 확인에 썼다 |
| `fleet8_stage0_1` | 12분 상한에 걸려 시뮬 387 s에 끊김(실시간 비가 낮아 바퀴를 못 끝냄). `--check`가 "run did not end normally (end_watch: None)"로 버림(끝 코드 3) [확정] |

p3park_baseline_1을 지표 도구로 읽은 값(버린 판이라 결과로 쓰지 않는다):
- pode1이 P-3을 쥐고 있어 줄 12 · 13을 기다림 · 미룸을 되풀이하다 줄 12를 `CLEAN_LINE_SKIPPED`로 포기했다(252.8 s). 사건 하나(기다림, 94.3 ~ 273.3 s, 운반 로봇 서 있음, 앞섬 −94.3 s, 떠남 없음이라 다시 감 늦음 None) [확정].
- 참 자세 줄 덮음: 줄 12 0.016, 줄 13 0.161, P-3 줄 0.089, 아래 통로 0.477, 전체 0.744. 관제가 적은 덮음 0.841. 정지 비율 0.692, 서 있는 pode1이 움직인 거리 0.0 m, 접촉 0, 최소 몸 틈 104.3 mm [확정].
- 관찰 4(P-3에 로봇이 서 있으면 아래 통로 줄을 다 못 함)가 이 장면에서 재현된다 [확정: 한 판, 실시간 비 0.465라 시간 값은 믿지 않는다].

확인하지 못한 것: 12분 상한이 판 뒤 단계를 끊어, `run_yield.sh`가 스스로 `--check` → 버림 폴더로 옮김 → 다시 돎 → 요약을 쓰는 길은 Gazebo에서 끝까지 돌려 보지 않았다(`--check`와 요약은 손으로 돌려 확인). fleet8 장면은 실시간 비 0.9 이상으로 끝까지 돈 판이 없다(12-05 V6 bag 재분석으로 대신 확인).

## 8. 0단계 결과 (12-06 06:28 멈춤, 12-07 사용자 결정으로 접음)

**최종 결론 (2026-12-07 01시대 사용자 결정): 설정만(`ahead`)으로는 불합격 확정, 실물에 쓰지 않음.** 남은 10판(fleet8 stage0 4 · 5, baseline 4 · 5, p3park 6판)은 사용자 결정으로 돌리지 않는다. 까닭은 아래 8.3 · 8.6의 시험 칸 접촉 1건(S1 위반)이고, 남은 판을 돌려도 이 결론은 바뀌지 않는다. 판정 도구의 정식 출력은 판 수가 모자라 "판정 못 함"이며(8.4), 이 판을 "불합격 확정"으로 적는 것은 그 출력을 바꾼 것이 아니라 사용자가 정한 결론이다. 자세한 것은 8.8절.

**판정: 판정 못 함(판 수 부족).** fleet8 칸마다 3판만 끝까지 돌았다. CRITERIA 2절은 칸마다 4판 이상을 요구한다. p3park는 한 판도 돌지 못했다. **다만 시험 칸 `stage0`에 접촉(지표 정의: 몸 틈 < 5 mm)이 이미 1건 있다.** 판을 더 돌려도 이 접촉은 지워지지 않으므로, 이 칸은 남은 판 결과와 상관없이 합격할 수 없다(S1은 시험 칸 접촉 합 0을 요구한다) [확정: 규칙과 값에서 바로 나옴]. 같은 규칙을 판 수 기준만 3판으로 낮춰 돌린 참고값도 불합격이다(S1 · S2 · S3 · S4 · W1 걸림). 이 참고값은 판정이 아니다.

### 8.1 판 조건

- 판정 기준: `CRITERIA.md` 커밋 `645f171c`(판 전), 판정 도구 `scripts/g9b_judge.py` 커밋 `2178f599`(판 결과를 보기 전).
- 빌드: WSL `~/gg_build/w6-yieldgz`(관제 · 로봇 코드는 3688c3fb와 같음, 이 브랜치의 장면 도구), 판 코드 표지 `CODE_SHA=645f171c`, 도메인 85, 판 폴더 WSL `~/gz_runs/cleaner_yield_gz/`.
- 칸: `baseline`(`clean_hold_check: all`, `clean_base_check: all`) 대 `stage0`(둘 다 `ahead`, `clean_conflict_ahead_m: 1.0`). 다른 값은 같다(장면 `fleet8` = 시나리오 `gz_v7`, 출고 8건, 청소 로봇 pode3 한 바퀴, 판마다 시뮬 900 s 상한).
- 차례(사슬 `stage0_interim/chain_stage0.sh`): fleet8 baseline 1 → stage0 1, 2 → baseline 2, 3 → stage0 3, 4 → baseline 4, 5 → stage0 5 → p3park baseline 1 → stage0 1, 2 → baseline 2, 3 → stage0 3(16판, ABBA). 판마다 공유 잠금을 쥐고 놓는다.
- 시각(벽시계): baseline_1 04:59 ~ 05:06, stage0_1 05:06 ~ 05:13, stage0_2 첫 판 05:13 ~ 05:33(버림, 아래), stage0_2 다시 05:33 ~ 05:41, baseline_2 05:42 ~ 05:48, baseline_3 05:49 ~ 05:55, stage0_3 05:56 ~ 06:14, stage0_4 06:14 ~ 06:28(끊김).

### 8.2 멈춘 까닭

- 12-06 06:28:04에 시스템 메모리가 모자라서 Claude Code가 백그라운드 셸을 모두 멈췄다. 이 0단계 사슬과, 뒤에 기다리던 사슬 넷(G9 · G9b 1단계 · G10 · G11 ~ G15 차례)이 함께 멈췄다 [확정: 하네스 알림, 끊긴 사슬의 EXIT trap이 만든 표지 세 개의 시각 06:28:04].
- 사슬 셸은 끊겼지만, 돌던 판 `fleet8_stage0_4`의 ROS · Gazebo 프로세스 25개(도메인 85)는 고아로 남아 계속 돌았다. 06:29에 INT를 보내고, 20 s 뒤에도 남은 하나에 KILL을 보내 모두 정리했다. 정리한 뒤 WSL 사용 메모리는 12.2 GB에서 0.8 GB가 되었고, Windows 여유 메모리는 3.7 GB에서 14.9 GB(전체 32.6 GB)가 되었다 [확정: `free -m`, `Win32_OperatingSystem`]. 정리 직후에도 Windows 쪽 큰 몫은 `vmmemWSL` 5.9 GB(WSL 가상 머신이 아직 돌려주지 않은 몫), Claude 프로세스 다섯 합 약 1.9 GB였다(정리 전 값은 재지 못했다).
- 끊긴 판 폴더는 `fleet8_stage0_4.reaped_0628`로 옮겼다(결과로 쓰지 않음). 끊긴 trap이 만든 표지(`g9_all.end` · `g9b1.end` · `g10.end`)는 진짜 끝이 아니므로 스크래치 `w6/seq/stale_0628/`로 치웠다.
- 하네스 안내("메모리가 아직 모자랄 수 있으니 스스로 다시 시작하지 말 것")에 따라 Gazebo는 사용자가 말할 때까지 다시 시작하지 않는다.

### 8.3 판별 결과 (`stage0_interim/s0.csv`, 버린 판 없음)

| 판 | 실시간 비 | 끝 | 바퀴 s | 출고 | 기다림 · 비킴 · 집 | 겹침 없는 사건 | 앞섬 중앙값 s | 다시 감 늦음 중앙값 s | 정지 비율 | 덮음(참) | 아래 통로 | P-3 줄 | 최소 몸 틈 mm | 접촉 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| baseline_1 | 0.905 | laps_end | 303.5 | 8 | 3 · 6 · 0 | 1 | 4.5 | 2.8 | 0.582 | 0.847 | 0.794 | 0.710 | 82.5 | 0 |
| baseline_2 | 0.987 | laps_end | 304.0 | 8 | 3 · 6 · 0 | 2 | 6.4 | 3.8 | 0.598 | 0.852 | 0.790 | 0.702 | 81.2 | 0 |
| baseline_3 | 0.997 | laps_end | 302.8 | 8 | 2 · 6 · 0 | 2 | 4.8 | 4.4 | 0.575 | 0.876 | 0.831 | 0.815 | 79.7 | 2 (pode3 진열대 · 벽) |
| stage0_1 | 0.933 | laps_end | 308.1 | 8 | 4 · 7 · 1 | 5 | 8.5 | 1.0 | 0.519 | 0.772 | 0.522 | 0.573 | 89.4 | 0 |
| stage0_2 | 0.974 | laps_end | 427.5 | 8 | 4 · 4 · 3 | 3 | 17.2 | 1.1 | 0.622 | 0.805 | 0.642 | 0.766 | **0.4** | **1 (pode2-pode3)** |
| stage0_3 | 0.998 | **limit** | - | **5** | 1 · 4 · 2 | 1 | 16.7 | 1.9 | - | 0.661 | 0.259 | 0.073 | 70.1 | 0 |

- 버림: `fleet8_stage0_2` 첫 판은 실시간 비 0.861 < 0.9라 버렸고(`fleet8_stage0_2.discard_1206_053303_1`), 같은 이름으로 한 번 다시 돌았다 [확정: `rtf_runs.txt`].
- 칸 요약: 기준선은 사건 26, 앞섬 중앙값 5.6 s, 다시 감 늦음 중앙값 3.8 s, 덮음(참) 평균 0.858, 아래 통로 0.805, 바퀴 303.4 s다. 0단계는 사건 30, 앞섬 중앙값 8.5 s, 다시 감 늦음 중앙값 1.1 s, 덮음(참) 평균 0.746, 아래 통로 0.474, 바퀴 367.8 s(끝낸 두 판)다 [확정: `s0_summary.md`].
- "집" 사건(`CLEAN_HOME`, 비킬 자리가 없어 P-1로 돌아감)은 기준선 0건, 0단계 판마다 1 · 3 · 2건이다 [확정].

### 8.4 판정 도구 출력

- 정식(`judge.txt`): `fleet8: 시험 칸 유효 3판, 기준선 유효 3판 / 판 수 부족(칸마다 4판 이상) -> 판정 못 함 / 종합 판정 못 함`.
- 참고(`ref_judge.txt`, `ref_judge.py`가 `NEED`만 3으로 바꿔 같은 `judge_scene`을 부름, 판정 아님):
  - S1 접촉 합 시험 1(기준선 판별 0 · 0 · 2) → 걸림. S2 최소 몸 틈 시험 0.4 mm, 기준선 79.7 mm → 걸림. S3 900 s 못 끝냄 시험 1, 기준선 0 → 걸림. S4 출고 8건 채운 판 시험 2, 기준선 3 → 걸림.
  - W1 덮음(참) 시험 0.746, 기준선 0.858, 차이 −0.112(2 SE 0.089, 문턱 0.03) → 나빠짐. W2 · W3 · W4 · I4는 끝내지 못한 판(stage0_3)에 값이 없어 판정 못 함.
  - I1 아님(겹침 없는 사건 시험 9 대 기준선 5로 오히려 늘었고, 앞섬 중앙값도 8.51 s 대 5.60 s로 길어짐). I2 나아짐(다시 감 늦음 중앙값 1.12 s 대 3.83 s).

### 8.5 실패 판 하나씩

**`fleet8_stage0_2`: 운반 로봇 pode2가 서 있는 청소 로봇 pode3에 접촉 문턱(5 mm) 아래까지 다가감(시뮬 250.1 s, 최소 몸 틈 0.4 mm, S1이 접촉 1건으로 셈)** [확정: bag 참 자세, `contact_when.py` · `contact_more.py`]. 계산한 몸 틈이 0보다 크므로 몸이 실제로 겹쳤다는 뜻은 아니다. 지표의 접촉 정의(README 4.4절, 몸 틈 < 0.005 m)로 센 접촉이다.

1. 212.3 s: pode3가 줄 10을 끝내고 `CLEAN_HOME`("cannot yield to pode2: no place out of its way")으로 P-1에 가려 했다.
2. 217.3 s: `CLEAN_STUCK`("cannot go home to P-1 for 5 s, stands still")이 나고, pode3는 (1.632, 0.257), 방향 −3.00 rad에 섰다. 217.3 ~ 258.5 s 동안 pode3는 움직이지 않았다(참 자세 표본 1144개, 표본 사이 최대 0.04 s, 최대 이동 0.0 mm · 최대 회전 0.00°, `still_check.py`).
3. 245.6 s: pode2가 `ZONE_GRANTED HALL+WORK_DOCK to W`를 받고 Q2에서 W 쪽으로 출발했다(250 s 둘레 속도 0.095 ~ 0.104 m/s).
4. 246.3 ~ 251.0 s: 둘 사이 몸 틈이 3 cm 아래로 내려갔고, 250.1 s에 0.4 mm가 되었다(접촉 문턱 5 mm 아래). 그때 pode2는 (1.734, 0.175), 방향 0.49 rad이었다.
5. 258.6 s 이후: pode3가 pode1에게 비키기를 세 번 시도하고 포기한 뒤, 278.6 s에 E-1로 돌아갔다.
- 해석 [추측]: `ahead`에서는 청소 로봇이 운반 로봇 앞 1.0 m 밖의 base · 쥔 지점을 보지 않는다. 그래서 운반 로봇이 곧 지나갈 자리에 들어갔다가 비킬 자리를 잃고 그 자리에 섰다. 그 뒤 운반 로봇의 길이 서 있는 청소 로봇 옆을 지나면서 접촉 문턱 안까지 다가갔다. 기준선(`all`)에서는 "집" 사건도 로봇끼리 접촉도 없었다(기준선 baseline_3에는 pode3의 진열대 · 벽 접촉 2건이 있다, 8.6절).

**`fleet8_stage0_3`: 214 s부터 900 s까지 세 로봇 모두 멈춤(교착), 출고 5건에서 끝남** [확정: bag 참 자세 · 사건]

1. 189.4 s: pode3가 줄 10을 다시 보냈고 Q1을 쥐었다(`holds ['GAP_S', 'Q1']`).
2. 198.1 s: pode2가 `ZONE_WAIT waits for Q1`에 들어갔다. 같은 시각 pode3는 `CLEAN_HOME`("cannot yield to pode2: no place out of its way")을 냈다.
3. 203.2 s: pode3에 `CLEAN_STUCK`("cannot go home to P-1 for 5 s, stands still")이 났다.
4. 214.1 s: pode1이 P-2로 물러나 `DOCK_QUEUED WORK is busy, waits at P-2`에 들어갔다.
5. 258.1 s: pode2의 `has waited 60 s for Q1`이 마지막 사건이다. 그 뒤 900 s까지 사건이 없다. 214.2 ~ 900 s 동안 세 로봇 모두 움직이지 않았다(로봇마다 참 자세 표본 19051개, 표본 사이 최대 0.04 s, 최대 이동 0.0 mm · 최대 회전 0.00°, `still_check.py`). 자리: pode1 (0.396, 0.111), pode2 (1.555, 0.167), pode3 (1.725, 0.248).
- 해석 [추측]: 청소 로봇은 Q1을 쥔 채 집으로 가는 길이 pode2에 막혀 서 있고, pode2는 그 Q1을 기다리며, pode1은 WORK가 빌 때까지 기다린다. 이 고리를 푸는 동작이 640 s 동안 한 번도 나오지 않았다. 판 상한(900 s)이 없었다면 이 상태로 계속 멈춰 있었을 것이다.

**세지 않은 0단계 판 둘에서도 같은 꼴이 보였다** (결과로 세지 않음, `end_watch.jsonl`) [확정]

- `fleet8_stage0_2` 첫 판(실시간 비 0.861이라 버림): 58.5 s · 198.0 s에 `CLEAN_HOME` → `CLEAN_STUCK`이 났고, 900 s 상한까지 출고 5건으로 끝났다(stage0_3과 같은 교착).
- `fleet8_stage0_4`(06:28에 끊김): 166.7 s · 245.6 s에 `CLEAN_HOME` → `CLEAN_STUCK`이 났고, 끊기기 직전 323.3 s에 pode2의 `has waited 60 s for Q1`이 나왔다(같은 교착이 생기던 중).
- 그래서 0단계로 200 s를 넘긴 다섯 판 모두에서 "집으로 가다가 막혀 섬"이 났고, 그중 셋(센 판 하나, 세지 않은 판 둘)은 Q1 교착으로 이어졌다. 계획 규칙 "같은 실패 2번이면 멈추고 적기"에도 이미 걸린다(stage0_3과 버린 stage0_2 첫 판).

### 8.6 [확정] / [추측] 정리

- [확정] 0단계 칸은 S1(지표 정의의 접촉 0)을 이미 어겼다. 남은 판을 돌려도 합격할 수 없다.
- [확정] 0단계는 다시 감 늦음 중앙값을 3.8 s에서 1.1 s로 줄였다(관찰 2 "지나간 뒤에도 한참 뒤 재개"에는 효과가 있다). 반면 앞섬 중앙값(관찰 1 "너무 일찍 비킴")은 5.6 s에서 8.5 s로 오히려 길어졌다.
- [확정] 0단계 세 판 가운데 하나는 교착(limit), 하나는 접촉, 하나는 정상 끝이다. 기준선 세 판은 모두 정상 끝이고 로봇끼리 접촉이 없다.
- [추측] 두 실패 모두 "비킬 자리가 없어 집으로 가다가 막혀 섬"(`CLEAN_HOME` → `CLEAN_STUCK`)에서 시작한다. `ahead`가 멀리 있는 운반 로봇 길을 보지 않아 청소 로봇이 빠져나올 수 없는 자리에 들어가는 것으로 보인다.
- [추측] 기준선 baseline_3의 pode3 진열대 · 벽 접촉 2건은 이번 비교와 관계없는 청소 로봇 가장자리 주행 문제로 보인다(CRITERIA 3.1: 기준선 접촉은 적기만 함).

### 8.7 못 한 것 · 정할 것

- 못 한 것: fleet8 stage0 4 · 5, baseline 4 · 5, p3park 6판. 메모리 부족으로 멈췄고, 하네스 안내에 따라 다시 시작하지 않았다.
- 정할 것 (사용자):
  1. 0단계(설정만 `ahead`)는 접촉 1건 때문에 이미 합격할 수 없다. 남은 10판을 돌려 "판정 못 함"을 정식 "불합격"으로 굳힐지, 0단계는 여기서 접고 1단계 칸(`exp/cleaner-yield-v2-gz-2026-12-06`, 기준 3.5절 `d8806e3e`)으로 넘어갈지. 권고는 1단계로 넘어가는 것이다. 0단계 설정을 실물에 쓰지 않는다는 결론은 남은 판 결과와 상관없이 같다.
  2. Gazebo 사슬을 다시 시작할지. 다시 시작하면 차례는 0단계 남은 판(위 1번에서 고른 대로) → G9 → G9b 1단계 → G10 → G11 ~ G15 → V6이다. 메모리를 아끼려면 Claude 세션 · 브라우저처럼 같이 도는 프로그램을 줄이고 시작하는 편이 낫다.

### 8.8 사용자 결정과 그 뒤 (2026-12-07)

- 12-07 01시대 계획 세션 결정 1: 0단계 남은 10판은 돌리지 않고 접는다. 이 README에 "설정만(`ahead`)으로는 불합격 확정, 실물에 쓰지 않음"으로 정리한다(위 8절 머리).
- 결정 2: `fix/cleaner-stranded-meeting-2026-12-06`(`388978c1`)을 1단계 칸에 넣어 시험한다. 1단계 판 브랜치는 `exp/cleaner-yield-v2-strand-gz-2026-12-07`(1단계 기준 `CRITERIA.md` 3.5.1절)이다.
  - [확정] 0단계 실패 판 둘(접촉 `stage0_2`, 교착 `stage0_3`)에는 그 앞에 `CLEAN_HOME` → `CLEAN_STUCK`이 있었다(8.5). 그것이 실패의 원인이라는 해석은 8.6절의 [추측]이다. 결정 ②의 고침 `45b9582c`는 이 사건을 고치는 것이 아니다 [확정]: 그 고침은 가장자리 다리 서 있음 표시(`edge_stranded`)가 있을 때만 동작하고, 이 장면 공통 설정은 `clean_edge_every: 0`(`scripts/scenes.py:40`)이라 가장자리 다리를 보내지 않는다. 그러므로 1단계 판은 그 고침 자체를 시험하지 못한다. 자세한 것은 1단계 판 브랜치의 기준 3.5.1절과 결과에 적는다.
- 결정 3: Gazebo는 하나의 차례 사슬로 다시 시작한다(12-07 01:47, 메모리 안전장치 `gz_guard.sh`를 판마다 씀, `docs/home-weekend-2026-12-06` 브랜치 `results/2026-12-07/gz_guard/`).
