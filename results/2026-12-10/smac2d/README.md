# Smac 2D 대 NavFn (RPP 고정) 비교 — 2026-12-10

- 브랜치 `exp/smac2d-2026-12-10`(실물 키트 c9defb04에서 갈라짐). main 병합, 실물, 배포는 하지 않는다.
- 판 전 기준: [`criteria.md`](criteria.md), 커밋 **0f94277b**. 결과를 본 뒤 바꾸지 않는다.
- Gazebo 사슬 도구는 5fd68b4d에서 더했다(병합 8cac6ae2). 판 전 Codex 검토는 한 번만 받는다.

## 지금 상태

| 단계 | 상태 | 결과 |
|---|---|---|
| (가) 헤드리스 25 다리 × 20회 | 끝(20:4x, 도메인 74) | **Smac 2D 실패 다리 0 → (나)로 감**. 아래 표 |
| (나) Gazebo 장면 다섯 × 둘 × 5판 | 시작 전 | - |

### (가) 헤드리스 결과(기록만, 판정은 실패 다리 0 관문뿐)

| 갈래 | 호출 | 실패 | p50 · p95 · 최대 ms(서버) | 길이 합 m | 장애물까지 최소 m(다리 최소 · 평균) | 끝 10 cm 뺀 최소 m* | 꺾임 수 합 | 꺾임 각 합 ° |
|---|---|---|---|---|---|---|---|---|
| NavFn | 500 | 0 | 0.2 · 0.3 · 0.4 | 13.369 | 0.120 · 0.144 | 0.130 · 0.186 | 32 | 1575 |
| Smac 2D | 500 | 0 | 0.4 · 0.8 · 1.2 | 13.088 | 0.120 · 0.144 | 0.130 · 0.182 | 26 | 827 |

- 다리마다 값: [`headless/runs/summary.md`](headless/runs/summary.md). 원자료는 `headless/runs/`에 있다(길 점과 launch 로그는 gz).
- 계획 시간은 서버 쪽 `planning_time`이다. 액션 왕복을 넣은 벽시계 시간은 두 계획기 모두 중앙값 9 ms 안팎이다.
- \* 판 뒤에 더한 기록(판정과 무관): 장애물까지 최소 거리는 대부분 다리 끝점(노드 자리)이 정해 두 계획기가 같게 나왔다. 그래서 길 양 끝 10 cm를 뺀 값을 따로 적었다.
- 헤드리스에는 카트가 없다(정적 지도만). 카트 쪽으로 붙는지는 (나)에서 본다.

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
   - `~/ros2camp/academy_1207_pm/simenv.sh`: 이 폴더의 [`simenv_academy.sh`](simenv_academy.sh)를 그 자리에 복사한다(도메인을 지역 전용으로 묶고 실물 도메인 6을 거절한다).
3. 잠금. 사슬은 launch마다 두 잠금을 잡는다. 집 PC 잠금 파일이 다르면 `LOCK_A` · `LOCK_B`로 준다.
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

| 칸 | 상태 |
|---|---|
| (나) 열 칸 모두 | 시작 전 |
