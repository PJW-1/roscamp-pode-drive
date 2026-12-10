# Smac 2D 대 NavFn (RPP 고정) 비교 — 2026-12-10

- 브랜치 `exp/smac2d-2026-12-10`(실물 키트 c9defb04에서 갈라짐). main 병합, 실물, 배포는 하지 않는다.
- 판 전 기준: [`criteria.md`](criteria.md), 커밋 **0f94277b**. Gazebo (나) 전에 판 전 검토를 반영해 **86b08df0**에서 한 규칙을 조이고 설명 둘을 더했다(아래 "판 전 검토"). 결과를 본 뒤에는 바꾸지 않는다.
- Gazebo 사슬 도구는 5fd68b4d에서 더했다(병합 8cac6ae2).

## 지금 상태

| 단계 | 상태 | 결과 |
|---|---|---|
| (가) 헤드리스 25 다리 × 20회 | 끝(20:4x, 도메인 74) | **Smac 2D 실패 다리 0 → (나)로 감**. 아래 표 |
| (나) Gazebo 장면 다섯 × 둘 × 5판 | **시작 안 함**(열 칸 모두 남음) | 12-11 집 PC 잠금 순서 4번이었으나, 좁은 틈 costmap이 main에 들어가지 않아(`feat/narrow-gap-costmap-2026-12-11` README, H4 불합격) 사용자 규칙대로 돌리지 않았다 |
| 12-11 준비 | 끝(04:0x) | costmap 설정 커밋 c66b51f09를 cherry-pick(1585835a7, 충돌 둘은 주석만). 빌드 WSL `~/gg_build/smac2d-1211`(위 1번의 `smac2d-1210` 대신 이 경로. `run_gz.sh`의 기본 설치 경로가 `smac2d-1210`이므로 4번 실행 때 `GZ_INSTALL=~/gg_build/smac2d-1211/install`을 함께 준다). 단위 시험 1285 passed, 2 failed(`test_real_pode.py`의 배포 시험 둘: WSL에서 worktree `.git`이 Windows 경로라 `git ls-files`가 실패. 코드 결함 아님) |

(나)를 시작하지 않은 까닭은 두 가지다. 잠금 차례상 사람 모형 Gazebo(ba)가 먼저였고, ba는 21:05에 두 잠금을 잡아 26칸 판을 돌리고 있었다. 그사이 사용자가 퇴근했고(실물 세션 ros2camp-38이 전한 지시), "돌고 있는 판만 끝까지 돌리고 대기 중인 큐는 끈다"는 지시에 따라 새 사슬을 띄우지 않았다. 학원 PC에는 이 일로 띄운 Gazebo · ROS 노드 · 대기 큐가 없다.

### (가) 헤드리스 결과(기록만, 판정은 실패 다리 0 관문뿐)

| 갈래 | 호출 | 실패 | p50 · p95 · 최대 ms(서버) | 길이 합 m | 장애물까지 최소 m(다리 최소 · 평균) | 끝 10 cm 뺀 최소 m* | 꺾임 수 합 | 꺾임 각 합 ° |
|---|---|---|---|---|---|---|---|---|
| NavFn | 500 | 0 | 0.2 · 0.3 · 0.4 | 13.369 | 0.120 · 0.144 | 0.130 · 0.186 | 32 | 1575 |
| Smac 2D | 500 | 0 | 0.4 · 0.8 · 1.2 | 13.088 | 0.120 · 0.144 | 0.130 · 0.182 | 26 | 827 |

- 다리마다 값: [`headless/runs/summary.md`](headless/runs/summary.md). 원자료는 `headless/runs/`에 있다(길 점과 launch 로그는 gz).
- 계획 시간은 서버 쪽 `planning_time`이다. 액션 왕복을 넣은 벽시계 시간은 두 계획기 모두 중앙값 9 ms 안팎이다.
- \* 판 뒤에 더한 기록(판정과 무관): 장애물까지 최소 거리는 대부분 다리 끝점(노드 자리)이 정해 두 계획기가 같게 나왔다. 그래서 길 양 끝 10 cm를 뺀 값을 따로 적었다.
- 헤드리스에는 카트가 없다(정적 지도만). 카트 쪽으로 붙는지는 (나)에서 본다.

## 판 전 검토(Codex, 한 번)

범위 c9defb04..2953fdd1을 검토했다. 받은 지적 넷은 모두 직접 확인했고, 다음과 같이 처리했다(86b08df0).

| 지적 | 확인 | 처리 |
|---|---|---|
| NavFn 칸이 돌지 않았거나 판정 불가인 장면도 합계에서 빠져, 비교 없이 "Smac 2D 후보"가 날 수 있다 | 맞음(`gz_summary.overall`) | 조임: 그런 경우는 전체 판정 불가. 빼는 것은 NavFn 칸이 끝까지 돌아 판정이 났는데 성공이 없을 때뿐이다. 시험 추가 |
| 커밋한 헤드리스 원자료는 `.paths.jsonl.gz`인데 `summarize.py`가 압축본을 못 읽는다 | 맞음 | 압축본도 읽게 고침. 커밋한 `runs/`로 `summary.md`가 그대로 다시 나오는지 시험 추가 |
| `cost_travel_multiplier` 2.0을 "Nav2 기본"이라 적었으나 Jazzy 코드 기본은 1.0이다 | 맞음(`ros2 param get`으로 1.0 확인. 다듬기 기본값 0.3 · true는 적은 대로) | 값은 판 전에 정한 2.0 그대로 둔다. 까닭만 "Nav2 설정 안내 예시 값, 1.0보다 비싼 칸을 더 피해 장애물에서 떨어지게"로 고침 |
| 깨진 launch를 사슬 전체에서 세어, 다른 칸에서 한 번씩 깨져도 두 번째에 멈춘다 | 도구 동작은 맞음(4차 사슬과 같은 규칙) | 도구는 그대로 둔다. 더 일찍 멈추는 쪽이라 느슨하지 않다. criteria.md에 설명만 더함 |

- 사용자 지시("판 전 검토는 한 번만")에 따라 고친 뒤 다시 검토하지 않았다. 고친 부분은 시험으로 직접 확인했다.
- 시험 결과: 키트 · 배선 · bench · 헤드리스 452 passed(빌드 뒤), 사슬 도구 + 헤드리스 도구 54 passed(고친 뒤).

## 집 PC에서 이어 돌리는 법

학원 PC는 12-10 밤이 이번 주 마지막이다. (나)를 다 못 끝냈으면 집 PC에서 아래대로 잇는다.

1. 브랜치와 빌드
   ```bash
   cd <pode-drive 저장소>
   git fetch origin && git worktree add ~/ros2camp/wt/smac2d-1210 origin/exp/smac2d-2026-12-10   # 이미 있으면 git pull
   cd ~/ros2camp/wt/smac2d-1210
   source /opt/ros/jazzy/setup.bash
   colcon build --base-paths . --build-base ~/gg_build/smac2d-1210/build \
     --install-base ~/gg_build/smac2d-1210/install \
     --packages-up-to fleet_gz_sim pode_timing_shim pode_delay_comp pode_plan_keep pode_nav_config
   ```
2. 사슬 스크립트가 읽는 두 파일을 갖춘다.
   - `~/pinky_deps_ws/install/setup.bash`: 학원 PC와 같은 의존 작업공간. 집 PC 경로가 다르면 링크를 건다.
   - `~/ros2camp/academy_1207_pm/simenv.sh`: 학원 PC에만 있다. 그 폴더가 없으면(집 PC) 사슬이 이 폴더의 [`simenv_academy.sh`](simenv_academy.sh)를 바로 읽는다(복사 필요 없음. 도메인을 지역 전용으로 묶고 실물 도메인 6을 거절한다). 다른 파일을 쓰려면 `SIMENV`로 준다.
3. 잠금. 학원 PC는 launch마다 두 잠금(`~/ros2camp/.heavy_run.lock`, `~/ros2camp/academy_1207_pm/gz.lock`)을 잡는다. `academy_1207_pm` 폴더가 없는 집 PC는 `~/ros2camp/.heavy_run.lock` 하나만 잡는다(`LOCK_A` · `LOCK_B`로 바꿀 수도 있다).
4. 실행(Gazebo는 한 PC에 하나, 도메인 75)
   ```bash
   cd ~/ros2camp/wt/smac2d-1210
   OUT=~/gz_runs/smac2d_2026-12-10/gz      # 학원 PC에서 이어받으면 그 폴더를 그대로 복사해 온다
   bash results/2026-12-10/smac2d/gz/run_gz.sh "$OUT"
   ```
   - `done`이 있는 칸은 건너뛰고 판정만 다시 본다. 남은 칸부터 돈다.
   - `$OUT/STOPPED`가 있으면 거절한다(6). 멈춘 까닭을 읽고, 새 폴더로 돌릴지는 기준(criteria.md 멈춤 규칙)대로 정한다.
   - 요약: `python3 results/2026-12-10/smac2d/gz/gz_summary.py "$OUT"` → 끝 코드 0 Smac 2D 후보, 1 NavFn 그대로, 2 판정 불가.
5. 칸 차례: e3q2_cart_aisle(Smac 2D → NavFn), me_q2(NavFn → Smac 2D), e3q2_cart_side(Smac 2D → NavFn), oo_oi(NavFn → Smac 2D), oi_me(Smac 2D → NavFn). 남은 칸은 아래 표에 적는다.

| 장면 | Smac 2D | NavFn |
|---|---|---|
| e3q2_cart_aisle(3차 통로 카트) | 남음(1번째) | 남음(2번째) |
| me_q2 | 남음(4번째) | 남음(3번째) |
| e3q2_cart_side | 남음(5번째) | 남음(6번째) |
| oo_oi | 남음(8번째) | 남음(7번째) |
| oi_me | 남음(9번째) | 남음(10번째) |

- 한 칸은 launch 하나에 5판이다. 12-10 학원 PC의 3차 · 4차 사슬에서 칸마다 2분 20초 ~ 3분 30초 걸렸다(`~/gz_runs/lattice_gz4_2026-12-10/runs.txt`). 열 칸이면 잠금 대기를 빼고 30 ~ 40분 남짓이다.
- 판정이 나면 위 "지금 상태" 표와 이 표를 채우고, `$OUT/summary.md`와 `runs.txt`를 이 폴더 `gz/runs/`에 복사해 커밋한다.
- 학원 PC 설치(`~/gg_build/smac2d-1210/install`)는 86b08df0의 주석 고침이 빠져 있다. 사슬의 설치 확인이 다르다고 거절하므로, 어느 PC든 판 전에 1번대로 다시 빌드한다.
- 월요일 실물 후보로 올리는 것은 전체 판정이 "Smac 2D 후보"일 때뿐이다. 아니면 NavFn 그대로 간다. 어느 쪽이든 main 병합 · 배포는 사용자 말을 기다린다.
