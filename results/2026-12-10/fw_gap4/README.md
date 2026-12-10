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
- 다음 판은 계획서 8절(칸 N2, 벽-벽 안쪽 모서리를 반지름 0.12 m 원호로 보내기)이다. 12-11 집 PC에서 계획서 8.5의 1 · 2를 만들었다(관제 설정 `clean_edge_corner_radius_m`, 칸 N2, 기준 파일 `scripts/criteria_gap4_corner.json`) [확정]. 판 도구는 `--corner`를 주면 8절 판(칸 O · N2)을, 주지 않으면 12-10 판(칸 O · N)을 돈다. 헤드리스까지의 결과는 `results/2026-12-11/fw_gap4_corner/README.md`에 적는다.

### 0.1 남은 일 (12-10 밤 기준)

1. (12-11 끝) 계획서 8절 코드 만들기(8.5의 1 · 2). 헤드리스까지 돌렸다(`results/2026-12-11/fw_gap4_corner/README.md`). Codex 검토는 메인 세션이 맡는다.
2. 아래 5의 순서로 Gazebo(O 5판, N2 5판)를 집 PC에서 돈다(`chain_gap4.sh --corner`). 결과는 새 결과 폴더 `results/2026-12-11/fw_gap4_corner/`에 적는다.
3. 사용자가 정할 것: 8절 안을 그대로 돌릴지, main 기본값(3 cm → 4 cm), 실물 판(로봇 · 날짜, 6.3절 스크립트), 12-10 bag(학원 PC, 114 MB)을 집으로 옮길지.
4. 판 도구 고침(빌드 기록, 나눠 보기 띠)은 Codex 재검토를 세 번 받고 멈췄다(아래 0.2). 더 고칠지는 사용자가 정한다.

### 0.2 판 도구 고침의 Codex 검토 (12-10 밤)

- 문서 검토 1번(12b89166) → 고침 47d6c356. 코드 재검토 1회차 → 고침 25bf1c26, 2회차 → 고침 5169ce9e, 3회차(마지막)에서 멈췄다.
- 3회차 지적 가운데 고치지 않은 셋과 까닭:
  - `build_gap4.sh`의 두 `mv` 사이에서 멈추면 `built_dirty.txt`만 남는다. `built_commit.txt`가 없으므로 헤드리스 · 판 스크립트의 HEAD 검사가 실패해 판을 시작하지 않는다(안전한 쪽). 두 `mv` 뒤 `tail`이 실패하면 기록이 남지만, 그때는 빌드가 이미 성공해 기록이 설치물과 맞는다.
  - 사슬이 저장소 빌드 스크립트를 부르는지 보는 시험(`test_chain_runs_the_repo_build_script`)과 요약의 `nonfinite` 시험은 문자열만 본다. 시험이 약한 것이고, 사슬과 요약의 동작은 코드에서 확인했다(`chain_gap4.sh:23`).
- 기준을 느슨하게 만든 곳은 세 번 모두 없다는 답이었다.
- 같은 빌드 폴더에 빌드를 동시에 돌리는 경로(2회차 지적)도 고치지 않았다. 사슬은 무거운 작업 잠금 안에서만 빌드한다.

### 1. 받기

```bash
cd ~/ros2camp/podedrive_ws/src/roscamp-pode-drive   # 집 PC의 pode-drive checkout 자리에 맞춘다
git fetch origin
git worktree add ~/ros2camp/wt/fw-gap4-1210 exp/fw-gap4-2026-12-10   # 이미 있으면 그 작업 트리에서 git pull --ff-only
```

- 아래 명령은 작업 트리를 `~/ros2camp/wt/fw-gap4-1210`에 둔다고 보고 쓴 것이다. 다른 자리에 두면 명령의 경로를 그 자리로 바꾼다. 사슬은 자기가 들어 있는 작업 트리를 빌드 스크립트에 `W`로 넘긴다. 빌드 스크립트를 사슬 없이 따로 부를 때만 `W=<작업 트리>`를 준다(주지 않으면 `~/ros2camp/wt/fw-gap4-1210`).

### 2. 있어야 하는 것

- ROS 2 Jazzy(`/opt/ros/jazzy`)와 겹쳐 쓰는 설치. 스크립트는 `scripts/env_gap4.sh`의 `source_deps`로 읽는다(시험 `test_env_gap4.py`) [확정]:
  - 학원 PC: `~/pinky_pro/install`이 있으면 예전 그대로 `~/pinky_pro/install`, `~/ros2_ws/install`.
  - 집 PC: 없으면 `~/ros2_deps_ws/install`, `~/pinky_deps_ws/install`, `~/ort_probe`(`wt/w6_env.sh`와 같은 것).
  - 하나라도 못 읽으면 빌드 · 헤드리스 · 판을 시작하지 않는다.
- 집 PC의 작업 트리는 윈도 git으로 만든 것이라(`.git` 파일의 gitdir가 `C:/...`) WSL git이 그대로는 못 읽는다. 스크립트와 판정 도구는 이때 `/mnt/c/...`로 바꾼 `--git-dir`와 `--work-tree`로 읽는다(`env_gap4.sh`의 `rgit`, `analyze_gap4.py`의 `git_cmd`) [확정]. WSL git으로 처음 `status`를 읽을 때는 색인을 새로 읽느라 1 ~ 2분 걸린다(12-11 집 PC에서 98 s) [확정].
- Gazebo(`gz sim`), Python의 numpy와 pytest. bag은 ROS의 `rosbag2_py`로 읽는다(ROS를 `source`한 셸에서만 된다).
- GPU 렌더링은 집 PC 기본 설정을 그대로 쓴다. 바꾸면 판 전 기준 문서에 적는다.

### 3. 빌드 폴더

```bash
mkdir -p ~/gg_build/fw-gap4-1210
```

- 사슬이 저장소의 `scripts/build_gap4.sh`를 그대로 부른다(`B` 기본 `~/gg_build/fw-gap4-1210`, 빌드 폴더는 미리 있어야 한다). 학원 PC 때처럼 `$B/build.sh`로 복사하지 않는다. 빌드는 `fleet_gz_sim`, `pode_follow_wall`, `iponic_bringup`까지다. 빌드가 성공한 뒤에만 `built_commit.txt`(빌드를 시작할 때의 HEAD)와 `built_dirty.txt`를 남기고, 실패하면 두 기록을 지운다. 헤드리스 · 판 스크립트는 이 값이 HEAD가 아니거나 작업 트리가 깨끗하지 않았으면 시작하지 않는다.

### 4. 잠금과 도메인

- 사슬은 두 잠금을 줄 서서 잡는다(경로 고정): `~/ros2camp/.heavy_run.lock`, `~/ros2camp/academy_1207_pm/gz.lock`. 집 PC에 `~/ros2camp/academy_1207_pm`이 없으면 먼저 `mkdir -p`로 만든다(잠금 파일은 `flock`이 만든다).
- 집 PC의 다른 세션이 같은 두 경로를 쓰는지 먼저 물어 맞춘다. 잠금을 잡고 놓을 때 다른 세션에 한 줄 알린다. Gazebo를 띄우기 전에 대화창에 알린다.
- 판 스크립트를 따로 부를 때는 `HEAVY`, `GZLOCK`으로 경로를 바꿀 수 있다(비어 있을 때만 잡는다).
- 도메인(12-11 바꿈): Gazebo 판 44(`DOMAIN`), 단위 시험 · 헤드리스 38, 모두 localhost [확정]. 집 PC에서 다른 창이 쓰는 도메인을 피한 값이다: `pc/central` 시험이 고정으로 쓰는 57 ~ 66, 다른 창의 31 ~ 36 · 39 · 41 · 43 · 100 ~ 125, fleet_manager 시험 50 ~ 59, 메인 세션 Gazebo 85 · 86 · 94 · 95. 시험 `test_env_gap4.py::test_domain_defaults_stay_off_the_busy_ones`가 이 목록을 본다. 돌리기 전에 그새 다른 창이 38 · 44를 쓰는지 묻는다.
- 집 PC의 `~/ros2camp`는 `/mnt/c/Users/pjw/ros2camp`를 가리키는 링크라 무거운 작업 잠금은 `/mnt/c/Users/pjw/ros2camp/.heavy_run.lock`(flock 파일)이다 [확정].

### 5. 돌리는 순서

집 PC(WSL)에서 8절 판(칸 O · N2):

```bash
cd ~/ros2camp/wt/fw-gap4-1210        # = /mnt/c/Users/pjw/ros2camp/wt/fw-gap4-1210
mkdir -p ~/gz_runs ~/gg_build/fw-gap4-1210 ~/ros2camp/academy_1207_pm
bash results/2026-12-10/fw_gap4/scripts/chain_gap4.sh --corner 2>&1 | tee ~/gz_runs/chain_corner_$(date +%m%d_%H%M).log
```

- `--corner`면 헤드리스는 N2 설정(틈 0.04, 모서리 0.12)과 O 설정(틈 0.03, 모서리 0) 각 1판, Gazebo 판은 O N2 N2 O O N2 N2 O O N2, 기준은 `criteria_gap4_corner.json`(8.4절, 5절과 같고 낮춘 것 없음)이다.
- `R`을 내보내지 않으면 판 폴더는 `--corner`일 때 `~/gz_runs/fw_gap4_corner_1211`, 아닐 때 `~/gz_runs/fw_gap4_1210`(12-10 판 폴더 이름)이다. 사슬은 `R`을 바꾸지 않고 판 스크립트에 그대로 넘긴다.
- 사슬 없이 단계를 따로 돌릴 때(집 PC, 메인 세션이 잠금 순서를 정할 때): `W=$PWD B=~/gg_build/fw-gap4-1210 bash results/2026-12-10/fw_gap4/scripts/build_gap4.sh` → 단위 시험(사슬의 세 묶음과 같게) → `bash results/2026-12-10/fw_gap4/scripts/headless_gap4.sh --corner` → 잠금을 쥔 뒤 `bash results/2026-12-10/fw_gap4/scripts/run_gap4.sh --corner`.
- 순서는 `docs/시험_단계_안내.md`와 같다: 두 잠금 → 빌드 → 단위 시험(관제 · 시뮬 · nav 설정 · 판 도구, 도구 시험 제한 600 s) → 헤드리스 → Gazebo 판. 앞 단계를 못 채우면 그 자리에서 멈춘다.
- 작업 트리가 깨끗해야 시작한다. 판이 도는 동안 작업 트리를 고치지 않는다.
- 판 하나는 15분이 상한이다(12-10 판은 launch 191 s, 판 사이 간격까지 한 판에 약 4분).

### 6. 폴더 규칙

- 단위 시험 결과 `~/gz_runs/<TAG>_unit_<REV>`, 헤드리스 `~/gz_runs/<TAG>_headless_<REV>`(`TAG`는 `--corner`일 때 `fw_gap4_corner_1211`, 아닐 때 `fw_gap4_1210`), Gazebo 판 `R` 아래 `<번호>_<칸>`(칸 O · N 또는 O · N2). 헤드리스 폴더와 판 폴더가 이미 있으면 덮어쓰지 않고 멈춘다. 새 계획의 판은 새 `R`을 쓴다.
- `R`에 `STOP_ALL`이 있으면 새 판을 시작하지 않는다. 감시가 죽었거나, 판을 멈춘 뒤 무리가 남았거나, 기준 파일이 바뀐 때 남는다. 까닭을 읽고 사용자에게 알린 뒤, 그 폴더를 지우지 말고 다른 이름으로 옮겨 둔다.
- 판정 다시 보기: `python3 results/2026-12-10/fw_gap4/scripts/analyze_gap4.py [--corner] judge <R>/analysis.jsonl`. 기준 파일(`criteria_gap4.json`, `--corner`면 `criteria_gap4_corner.json`)이 HEAD와 다르면 셈도 판정도 하지 않는다. `--corner` 판의 셈 줄에는 적기만 하는 값 `leg2_east`(2번 다리 동쪽 벽 2b 표본 수, 참 · 라이다 띠 안 비율, 참 틈 최솟값)와 `fleet_edge_corner_m`이 더 있다.

### 7. 12-10 판 데이터

- bag과 판 폴더는 학원 PC `~/gz_runs/fw_gap4_1210`(114 MB)에 있고 git에는 없다. 숫자와 셈 결과는 `gz/`, `breakdown/`에 있다. 집에서 bag을 다시 셈하려면 이 폴더를 옮겨야 한다(아직 옮기지 않았다).
- 나눠 보기 다시 돌리기(작업 트리 맨 위에서, ROS와 빌드를 `source`한 셸에서): `PYTHONPATH=$PWD/pc/fleet_core python3 results/2026-12-10/fw_gap4/scripts/breakdown_2b.py <판 폴더>... --csv <출력.csv>`, `R=<판 폴더의 부모> PYTHONPATH=$PWD/pc/fleet_core python3 results/2026-12-10/fw_gap4/scripts/est_vs_truth_edge2.py 2_N 3_N`. 띠는 판 이름의 칸(O · N)에 맞는 라이다 띠로 가른다.
