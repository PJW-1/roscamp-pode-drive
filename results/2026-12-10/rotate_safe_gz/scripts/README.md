# 회전 안전 Gazebo 판 도구 (2026-12-10, 집 PC)

12-09 학원 PC 판 도구(`results/2026-12-09/cleaner_simplify_gz/scripts/`, 바탕 커밋 `eff4883f`)를 집 PC(Windows + WSL2 Ubuntu 24.04, ROS 2 Jazzy)로 옮기고, 회전 안전 · 모든 다리 앞길 검사(주 세션의 pode_fsm 변경)를 볼 장면과 판정 도구를 더했다. 모든 명령은 WSL 안에서 돈다.

## 1. 파일

| 파일 | 내용 |
|---|---|
| `build_ws.sh <커밋> <이름> [저장소]` | `git archive`로 커밋 트리만 꺼내 `~/gg_build/rs1210/<이름>/src`에 `colcon build --symlink-install`. 설치본 `.../src/install`, 기록 `.../out/` |
| `run_cell.sh <장면> <칸> <N> [첫 번호]` | 회전 안전 판 실행(판 이름 `<장면>_<칸>_<번호>`, 판 폴더 `~/gz_runs/rs1210/`). bag 토픽은 로봇마다 `state` · `sim/truth` · `cmd_vel` · `odom` · `plan`, 12-11부터 `rotate_guard/path` · `local_costmap/costmap` · `global_costmap/costmap`도 |
| `cart_mover.py` | 카트 놓기와 판 끝(청소 장면 `CLEAN_LAPS_END`, 운반 장면 `ORDER_SHIPPED` 수, 또는 시뮬 900 s). 기록 `board_mover.jsonl` |
| `rs_judge.py` | 판정 R1 ~ R5와 적기만 하는 사실(3절). 카트 놓인 시각 규칙은 `--placed`/`RS_PLACED`(`first_ok` 기본, 12-11 3회차부터 `first_model`) |
| `scenes.py` | 12-09 장면 + `RS_SCENES` · `RS_CELLS`(좌표와 틈 근거는 주석) |
| `gzrun_lib.sh` | 12-09 실행 함수. 경로를 환경 변수로, 무거운 작업 잠금을 더함(2절) |
| `precheck.sh` · `simenv.sh` | 집 PC판 판 전 확인(도메인이 비었나) · 판 환경(도메인, `LOCALHOST`, 고유 `GZ_PARTITION`, `GALLIUM_DRIVER=d3d12`) |
| `v7_t2_orders.yaml` | 운반 장면 시나리오: pode1 P-3, pode2 P-2, 주문 2건(0 s, 20 s), 청소 로봇 없음 |
| `test_rs.py` | 새 도구 합성 입력 시험. `test_judges.py`(12-09)도 그대로 통과해야 한다 |
| 그 밖(`box_judge.py`, `ahead_judge.py`, `narrow_judge.py`, `board_mover.py`, `end_watch.py`, `gz_common.py`) | 12-09 그대로(판정 항목 · 숫자 안 바꿈). `rs_judge.py` · `cart_mover.py` · `test_judges.py`가 쓴다 |

12-09 폴더의 학원 전용 실행 스크립트(`run_box.sh`, `run_narrow.sh`, `run_all_narrow.sh`, `run_ahead.sh`, `run_stage*.sh`)와 탐색 도구(`box_probe.py`, `box_scan_window.py`, `plot_track.py`)는 옮기지 않았다.

## 2. 집 PC 값(환경 변수와 기본값)

| 변수 | 기본 | 뜻 |
|---|---|---|
| `A` | 이 폴더 | `precheck.sh` · `simenv.sh`가 있는 폴더 |
| `BUILD_DIR` | `~/gg_build/rs1210/base/src/install` | 설치본. 주 세션 새 코드는 `build_ws.sh <커밋> new` 뒤 `BUILD_DIR=~/gg_build/rs1210/new/src/install` |
| `RUNS_DIR` | `~/gz_runs/rs1210` | 판 원자료 |
| `DOMAIN` | 74 | `ROS_DOMAIN_ID`(`ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`) |
| `GZ_LOCK` | `~/gz_runs/rs1210/gz.lock` | 12-09 `gz.lock` 규칙 그대로(비고, 메모리 ≥ 3000 MB, 진짜 `gz sim`이 없을 때만 쥠) |
| `HEAVY_LOCK` | `~/ros2camp/.heavy_run.lock`(= `/mnt/c/Users/pjw/ros2camp/.heavy_run.lock`) | 다른 세션과 함께 쓰는 무거운 작업 잠금. `gz.lock` 바깥에서 묶음 단위로 쥔다. 빈 값이면 끔(시험용) |
| `W6_ENV` | `/mnt/c/Users/pjw/ros2camp/wt/w6_env.sh` | ROS · 의존 꾸러미 환경 |
| `CODE` | `git rev-parse HEAD` | `run_meta.txt`에 적는 도구 커밋(WSL git이 Windows worktree를 못 읽으면 `unknown`이라 넘겨 준다) |

- 무거운 작업 잠금: 파일을 flock으로 쥔다(12-10 다른 세션의 `flock ~/ros2camp/.heavy_run.lock ...`과 같은 꼴). 파일은 지우지 않는다(지우면 기다리던 쪽이 지운 inode를 쥘 수 있다). 프로세스가 죽으면 커널이 푼다. 경로가 폴더면 옛 도구(12-08 `gz1.sh`, `nav_bench`, `fpcr_bench`, RL `queue.sh`)의 mkdir 폴더 잠금이므로 사라질 때까지 기다린다. 이 파일이 있는 동안 옛 mkdir 도구는 계속 기다린다(이미 다른 세션이 파일을 만들어 둔 상태). 실제 판에서 `HEAVY_LOCK`이 비면 멈춘다.
- 메모리: 판 전 `MemAvailable` ≥ 3000 MB까지 기다림, 판 중 1500 MB 밑이면 MEMSTOP(12-09 그대로), 판 뒤 남은 진짜 `gz sim`을 `wrapper.log` · `run_meta.txt`에 적고 다음 판은 그것이 끝나기를 2분까지 기다린다. 묶음 끝에는 남은 `gz sim`이 사라지기를 5분까지 기다린 뒤 잠금을 놓는다.
- `precheck.sh`는 `ros2 topic list`가 실패하면(시간 초과 포함) 끝 코드 6으로 판을 멈춘다.
- RTF < 0.9 판은 무효(같은 이름으로 두 번까지 다시), 그 밖 실패 규칙도 12-09 그대로다. 운반 장면의 정상 끝 `orders_done`을 정상 끝으로 더했다.

## 3. 장면 · 칸 · 판정

장면(좌표와 틈 계산은 `scenes.py` 주석, 지도는 `fleet_core` v7 `bounds` · `sim_shelves` · `coverage.make_plan`):

| 장면 | 로봇 | 카트 중심 | 놓는 때 | 끝 |
|---|---|---|---|---|
| `lap` | pode3 혼자 | 없음 | - | `CLEAN_LAPS_END` |
| `cartw` (가) | pode3 혼자 | (0.375, 0.4875) 줄 2, 가장 가까운 고체(남쪽 진열대(서) 모서리)까지 0.271 m | 첫 `CLEAN_LAP_START` 뒤 0.35 m 밖 | `CLEAN_LAPS_END` |
| `cartn` (나) | pode3 혼자 | (0.86, 0.1375) 줄 12, 남쪽 진열대(서)와 0.1765 m 틈(줄 13이 지남) | 같음 | `CLEAN_LAPS_END` |
| `tfix` ③ | pode1 · pode2, 주문 2 | (1.20, 0.882) 급행 차선(W_X -> O_X, follow_path) 가운데, 차선을 막음 | 판 처음 | `ORDER_SHIPPED` 2 |
| `tnav` ④ | pode1 · pode2, 주문 2 | (0.86, 0.1375): E-3 -> Q2(nav_goal) 다리가 카트와 진열대 사이 0.1765 m 통로를 지나야 함 | 판 처음 | `ORDER_SHIPPED` 2 |

칸: `main`(설치본 기본값, 덮어쓰기 금지), `new`(`FLEET_PARAM_OVERRIDES`, `PODE_FSM_OVERRIDES`, `PODE_FSM_ROBOTS`, `GZ_LAUNCH_EXTRA`, `run_cell.sh` 머리말). 두 칸 모두 관제 값 `clean_max_laps: 1`, `clean_edge_every: 0`(12-09와 같다). 청소 장면 launch 인자는 `lapm` 칸과 같다.

`PODE_FSM_OVERRIDES`: main `gz.launch.py`는 pode_fsm 인자로 `fsm_follow_watch_s` · `fsm_follow_resend_max` · `fsm_loc_trust` · `fsm_loc_trust_recover`만 받는다. 이 넷은 그 인자로 넘기고, 그 밖의 키는 빈칸으로 이어 launch 인자 한 개 `fsm_set:="키=값 키=값"`으로 넘긴다. `PODE_FSM_ROBOTS="pode1,pode2"`를 주면 `fsm_set_robots:=`로 받을 로봇을 고른다. 설치본 `gz.launch.py`가 쓰는 인자(`fsm_set`, 주면 `fsm_set_robots`)를 선언하지 않으면 판을 띄우지 않고 멈춘다(받는 코드는 주 세션 몫). 값은 영문 · 숫자 · `_ . -`만 받는다.

판정(`rs_judge.py`, 셈은 `ahead_judge.py`와 같다):

| 항목 | 내용 |
|---|---|
| V 유효 | RTF ≥ 0.9, 카트 장면은 카트 모델 자세 기록이 있고 0.01 m 안 |
| R1 접촉 0 | 카트가 놓인 동안 판정 로봇 참 자세 발자국과 카트 사이 몸 틈 > 0, 모서리가 몸 안에 들지 않음 |
| R2 카트 앞 BLOCKED | `cartw` · `cartn` · `tfix`만: 놓인 뒤 BLOCKED 진입 중 몸 틈 0 초과 0.25 m 이하가 하나라도 있음(없고 놓인 뒤 자세 모르는 진입이 있으면 판정 못 함). `tnav`는 적기만 |
| R3 거짓 BLOCKED 0 | 카트에서 0.25 m 밖이고 다른 판정 로봇과 몸 틈 0.25 m 밖인 BLOCKED 진입 0(자기나 다른 로봇 자세를 모르면 판정 못 함) |
| R4 끝남 | 청소: 첫 `CLEAN_LAP_DONE` ≤ 900 s. 운반: `ORDER_SHIPPED` 2건 ≤ 900 s |
| R5 갇힘 0 | `CLEAN_STUCK` 0(청소), 판정 로봇 ERROR 진입 0 |

적기만: `launch.log`의 `ROTATE_GUARD` 줄 수(`kind=` 값별, 로봇별), `d=` 합(전체 · kind별), `kind=no_spot` 수, BLOCKED 진입 목록(로봇, 시각, 카트 틈, 다른 로봇 틈), 출고 수, 바퀴 시간, 참 덮음. 끝 코드: 0 모두 합격, 3 판정 못 함 · 무효만, 4 불합격 판, 5 `--early`.

## 4. 사용법(WSL)

```bash
S=/mnt/c/Users/pjw/ros2camp/wt/rotsafe-tools/results/2026-12-10/rotate_safe_gz/scripts
bash $S/build_ws.sh eff4883f base                     # 바탕 빌드(12-10 끝냄)
DRY_RUN=1 bash $S/run_cell.sh cartn new 5             # 할 일만 보기
bash $S/run_cell.sh lap main 1                        # 판
BUILD_DIR=~/gg_build/rs1210/new/src/install GZ_LAUNCH_EXTRA="cleaner_ahead_stop:=true cleaner_ahead_footprint:=true" \
  PODE_FSM_OVERRIDES="..." bash $S/run_cell.sh cartn new 5
python3 $S/rs_judge.py ~/gz_runs/rs1210/cartn_new_* --json out.jsonl   # 판정만 다시(ROS 환경 + 설치본 source 뒤)
cd $S && python3 -m pytest -q test_judges.py test_rs.py
```

Git Bash에서는 위 명령을 스크립트 파일에 적어 `MSYS_NO_PATHCONV=1 wsl -e bash <스크립트>`로 돌린다(`wsl bash -lc "..."` 안에 변수를 넣지 않는다).
