# 12-10 FollowWall 목표 틈 4 cm 결과 폴더

- 계획과 판 전 기준: `docs/follow_wall_gap4_plan_2026-12-10.md`(5절 12-10 판, 8절 다음 판 안).
- 12-10 Gazebo 결과: `gz_result_2026-12-10.md`(판정 "못 채움", N 칸 2b 89.3 % · 86.7 % < 90 %), 숫자는 `gz/`.
- 띠 밖 표본 나눠 보기: `breakdown_2b_2026-12-10.md`, 숫자는 `breakdown/`.
- 덮는 범위: `coverage_gap.txt`(목표 틈별), `corner_round.txt`(8절 모서리 원호).
- 도구: `scripts/`(판 사슬 `chain_gap4.sh`, 판 `run_gap4.sh`, 헤드리스 `headless_gap4.sh`, 셈 · 판정 `analyze_gap4.py`, 빌드 `build_gap4.sh`, 나눠 보기 `breakdown_2b.py` · `est_vs_truth_edge2.py`, 덮음 `coverage_gap.py` · `corner_round.py`, 시험 `test_*.py`).
- main에 병합하지 않고 배포하지 않는다. main 기본값을 바꿀지는 사용자가 정한다.

## 집 PC에서 이어 돌리는 법

학원 PC는 12-10 밤이 이번 주 마지막이다. 다시 돌리는 판은 집 PC에서 한다.

### 0. 지금 어디까지 왔나

- 브랜치 `exp/fw-gap4-2026-12-10`(PJW-1/roscamp-pode-drive)에 모두 push했다. 학원 PC 작업 트리는 `~/ros2camp/wt/fw-gap4-1210`이다.
- 12-10 판(칸 O · N)은 판정 "못 채움"으로 끝났고, 다시 돌리지 않는다.
- 다음 판은 계획서 8절(칸 N2, 벽-벽 안쪽 모서리를 반지름 0.12 m 원호로 보내기)이다. 이 설정과 칸 N2는 아직 코드에 없다. 아래 3 ~ 6은 판 도구 쓰는 법이고, 지금 그대로 부르면 12-10의 O · N 판을 다시 돈다. 그래서 먼저 계획서 8.5의 1 · 2를 만들고(시험 먼저, Codex 검토), 그다음 아래 순서로 돈다.

### 1. 받기

```bash
cd ~/ros2camp/podedrive_ws/src/roscamp-pode-drive   # 집 PC의 pode-drive checkout 자리에 맞춘다
git fetch origin
git worktree add ~/ros2camp/wt/fw-gap4-1210 exp/fw-gap4-2026-12-10   # 이미 있으면 그 작업 트리에서 git pull --ff-only
```

- 작업 트리는 `~/ros2camp/wt/fw-gap4-1210`에 두는 것이 가장 쉽다(빌드 스크립트 기본값, 아래 명령도 이 경로를 쓴다). 다른 자리에 두면 아래 명령의 경로를 모두 그 자리로 바꾸고, 사슬을 부르기 전에 같은 셸에서 `export W=<작업 트리>`를 한다. 내보내지 않으면 빌드 스크립트는 기본 경로를 빌드한다.

### 2. 있어야 하는 것

- ROS 2 Jazzy(`/opt/ros/jazzy`), 겹쳐 쓰는 설치 둘: `~/pinky_pro/install`, `~/ros2_ws/install`. 스크립트가 이 경로를 고정으로 `source`한다. 없으면 사슬이 빌드에서 멈춘다.
- Gazebo(`gz sim`), Python의 numpy와 pytest. bag은 ROS의 `rosbag2_py`로 읽는다(ROS를 `source`한 셸에서만 된다).
- GPU 렌더링은 집 PC 기본 설정을 그대로 쓴다. 바꾸면 판 전 기준 문서에 적는다.

### 3. 빌드 폴더

```bash
mkdir -p ~/gg_build/fw-gap4-1210
cp ~/ros2camp/wt/fw-gap4-1210/results/2026-12-10/fw_gap4/scripts/build_gap4.sh ~/gg_build/fw-gap4-1210/build.sh
```

- 사슬이 `$B/build.sh`를 부른다(`B` 기본 `~/gg_build/fw-gap4-1210`). 빌드는 `fleet_gz_sim`, `pode_follow_wall`, `iponic_bringup`까지다. 빌드가 성공한 뒤에만 `built_commit.txt`(빌드를 시작할 때의 HEAD)와 `built_dirty.txt`를 남기고, 실패하면 두 기록을 지운다. 헤드리스 · 판 스크립트는 이 값이 HEAD가 아니거나 작업 트리가 깨끗하지 않았으면 시작하지 않는다.

### 4. 잠금과 도메인

- 사슬은 두 잠금을 줄 서서 잡는다(경로 고정): `~/ros2camp/.heavy_run.lock`, `~/ros2camp/academy_1207_pm/gz.lock`. 집 PC에 `~/ros2camp/academy_1207_pm`이 없으면 먼저 `mkdir -p`로 만든다(잠금 파일은 `flock`이 만든다).
- 집 PC의 다른 세션이 같은 두 경로를 쓰는지 먼저 물어 맞춘다. 잠금을 잡고 놓을 때 다른 세션에 한 줄 알린다. Gazebo를 띄우기 전에 대화창에 알린다.
- 판 스크립트를 따로 부를 때는 `HEAVY`, `GZLOCK`으로 경로를 바꿀 수 있다(비어 있을 때만 잡는다).
- 도메인: Gazebo 판 61(`DOMAIN`), 단위 시험 · 헤드리스 63, 둘 다 localhost. 사용자가 쓰는 도메인(집 PC에서 57을 쓴 적 있음)과 겹치지 않는지 본다.

### 5. 돌리는 순서

```bash
cd ~/ros2camp/wt/fw-gap4-1210
mkdir -p ~/gz_runs
bash results/2026-12-10/fw_gap4/scripts/chain_gap4.sh 2>&1 | tee ~/gz_runs/chain_$(date +%m%d_%H%M).log
```

- 순서는 `docs/시험_단계_안내.md`와 같다: 두 잠금 → 빌드 → 단위 시험(관제 · 시뮬 · nav 설정 · 판 도구, 도구 시험 제한 600 s) → 헤드리스 → Gazebo 판. 앞 단계를 못 채우면 그 자리에서 멈춘다.
- 작업 트리가 깨끗해야 시작한다. 판이 도는 동안 작업 트리를 고치지 않는다.
- 판 하나는 15분이 상한이다(12-10 판은 launch 191 s, 판 사이 간격까지 한 판에 약 4분).

### 6. 폴더 규칙

- 단위 시험 결과 `~/gz_runs/fw_gap4_1210_unit_<REV>`, 헤드리스 `~/gz_runs/fw_gap4_1210_headless_<REV>`, Gazebo 판 `R`(기본 `~/gz_runs/fw_gap4_1210`) 아래 `<번호>_<칸>`. 헤드리스 폴더와 판 폴더가 이미 있으면 덮어쓰지 않고 멈춘다. 새 계획의 판은 새 `R`을 쓴다.
- `R`에 `STOP_ALL`이 있으면 새 판을 시작하지 않는다. 감시가 죽었거나, 판을 멈춘 뒤 무리가 남았거나, 기준 파일이 바뀐 때 남는다. 까닭을 읽고 사용자에게 알린 뒤, 그 폴더를 지우지 말고 다른 이름으로 옮겨 둔다.
- 판정 다시 보기: `python3 results/2026-12-10/fw_gap4/scripts/analyze_gap4.py judge <R>/analysis.jsonl`. 기준 파일(`criteria_gap4.json`)이 HEAD와 다르면 셈도 판정도 하지 않는다.

### 7. 12-10 판 데이터

- bag과 판 폴더는 학원 PC `~/gz_runs/fw_gap4_1210`(114 MB)에 있고 git에는 없다. 숫자와 셈 결과는 `gz/`, `breakdown/`에 있다. 집에서 bag을 다시 셈하려면 이 폴더를 옮겨야 한다(아직 옮기지 않았다).
- 나눠 보기 다시 돌리기(작업 트리 맨 위에서, ROS와 빌드를 `source`한 셸에서): `PYTHONPATH=$PWD/pc/fleet_core python3 results/2026-12-10/fw_gap4/scripts/breakdown_2b.py <판 폴더>... --csv <출력.csv>`, `R=<판 폴더의 부모> PYTHONPATH=$PWD/pc/fleet_core python3 results/2026-12-10/fw_gap4/scripts/est_vs_truth_edge2.py 2_N 3_N`. 띠는 판 이름의 칸(O · N)에 맞는 라이다 띠로 가른다.
