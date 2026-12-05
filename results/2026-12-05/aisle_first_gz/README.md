# 통로 먼저(`aisle_first`) Gazebo 판정 결과 (2026-12-05)

## 판정

- 판정 기준은 판 전에 커밋한 `docs/aisle_first_criteria_2026-12-05.md`(브랜치 `feat/aisle-first-robot-2026-12-05`, 커밋 `719d9c95`, 2026-12-05 03:55:53 +0900)이다. 결과를 본 뒤 기준을 바꾸지 않았다.
- **RPP(`FollowPathGoal`): "통로 먼저, 막히면 우회가 Gazebo에서 된다(RPP)".** [확정] `f_cart` 통로 통과(성공이면서 실제 통로 판 10/10, 성공 10/10, 접촉 판 0)와 `h_block` 막히면 우회(성공 10/10, 접촉 판 0, 성공 판 10판 모두 DETOUR ≥ 1이면서 실제 넓은 곳 판)를 모두 채웠다. 단서는 셋이다.
  - **우회는 되지만 느리다.** 켠 `h_block` 평균 39.34 s에서 끈 `h_block` 평균 23.96 s를 빼면 15.38 s로, 문턱 15 s를 0.38 s 넘었다(5.2절 우회 비용).
  - **10 s 멈춤 판이 문턱(칸마다 2판 이하)을 넘었다.** 켠 `f_cart` 7판, 켠 `h_block` 10판이다. 멈춘 자리와 모드는 아래 "기준을 못 채운 것" 3번에 있다.
  - 오감은 없다. DETOUR 전환이 3번 이상인 판이 두 칸 모두 0판이다.
- **MPPI L1(`FollowPathMPPI_L1`): "통로 먼저, 막히면 우회가 Gazebo에서 된다(MPPI L1)".** [확정] `f_cart` 통로 통과(10/10, 성공 10/10, 접촉 판 0)와 `h_block` 막히면 우회(성공 10/10, 접촉 판 0, 우회 성공 10/10)를 모두 채웠다. 단서는 둘이다.
  - 우회 비용은 문턱 안이다. 기준의 "평균 구간 시간"(성공으로 한정하지 않음, 끈 칸의 TIMEOUT 판 포함)으로 켠 `h_block` 37.60 s − 끈 `h_block` 45.82 s = −8.22 s다. 성공 판만의 평균으로는 37.60 − 40.80 = −3.20 s로, 어느 쪽이든 문턱 안이다.
  - **10 s 멈춤 판이 켠 `h_block`에서 8판으로 문턱을 넘었다.** 켠 `f_cart`는 0판이다. 오감은 없다(DETOUR ≥ 3 판 0).
- **끈 칸과 TT-55 기준선(5.1절): "기준선과 같은 수준".** [확정] 칸 1 · 2가 다섯 조건을 모두 채웠으므로 켠 칸의 결과를 기준선과 견줄 수 있다.
- 실시간 비 0.9 미만 판은 80판 가운데 0판이다(최솟값 1.000). 그래서 4절의 다시 돌기는 없었다. [확정]
- 10판씩이라 1판 차이로 판정이 뒤집힐 수 있다. 특히 RPP 우회 비용은 문턱과 0.38 s 차이다. 실물에 켤지는 사용자가 정한다(이 판정만으로 켜지 않는다).

숫자의 출처: 모든 판별 · 칸별 숫자는 `analysis/analyze.py`가 낸 `analysis/out/summary.txt`, `analysis/out/cells.md`, `analysis/out/legs.md`, `analysis/out/legs_judged.csv`, `analysis/out/modes.txt`에서 왔다. `analyze.py`는 `report.py`가 낸 `~/gz_runs/aisle_{off,on}/report/legs.csv`(성공, 시간, 달린 길, `truth_in_band`, `plan_in_band`, 접촉, 10 s 멈춤, 실시간 비)와 leg JSON(`wall_t0`, `wall_t1`, 실제 궤적), 장면 폴더의 `launch_1.out`(`aisle_first:` 줄)을 읽기만 한다. 이 README의 표는 `build_readme.py`가 그 출력 파일을 그대로 끼워 넣은 것이다.

## 판 조건

| 항목 | 값 |
|---|---|
| 브랜치 · 커밋 | `feat/aisle-first-robot-2026-12-05` `719d9c95`(판 뒤 확인한 worktree `wt/w5-aisle`의 HEAD, `git status` 깨끗함) |
| 빌드 | `~/gg_build/w5_aisle/install`, 2026-12-05 05:48:25~05:49:27 빌드(`build_next.log`, `--packages-up-to fleet_gz_sim pode_aisle_first`, 13 packages, rc=0). 커밋 `719d9c95`(03:55) 뒤의 빌드다 |
| 빌드 확인(6절) | 켠 묶음 `f_cart` · `h_block`의 `launch_1.out` 모두 첫 `aisle_first:` 줄이 `Rules(plan_timeout_s=2.5, progress_m=0.05, stall_s=5.0, resume_m=0.4, goal_change_m=0.2), map -> base_footprint, people_wait people_wait`이다(새 노드). 끈 묶음 로그에는 `aisle_first:` 줄이 없다 |
| 도메인 | 92 |
| 장면 정의 | `docs/mppi_light_2026-11-27/gz_demo.yaml` |
| nav_overrides | `sim/fleet_gz_sim/nav_overrides/mppi_levels_20hz.yaml` |
| 라이다 잡음 | 0.003 m |
| 판 수 | 칸 8개 × 10판 = 80판, 장면마다 Gazebo 하나에 두 controller를 ABBA 차례로 |
| 끈 묶음 시각 | `~/gz_runs/aisle_off`, 09:33:44~10:11:19(`f_cart` 09:33:44~09:47:40, `h_block` 09:50:40~10:11:19) |
| 켠 묶음 시각 | `~/gz_runs/aisle_on`, 10:11:19~10:58:51(`f_cart` 10:11:19~10:28:16, `h_block` 10:31:16~10:58:51) |
| 실행 기록 | 주 세션 `chain_bench.log`(54행 이후), 실행 스크립트 `chain_bench.sh`, 각 묶음의 `runs.txt` |

모든 장면 묶음이 `exit 0, bench <장면>: 10/10 repeats, 19 resets`로 끝났다(`runs.txt`).

## 칸 8개 결과 표

| 칸 | controller | `aisle_first` | 장면 | 성공 | 실제 통로 판(`truth_in_band`) | 실제 넓은 곳 판 | 판정 못 함 | 계획 통로 판(참고) | DETOUR ≥ 1 판 | DETOUR ≥ 3 판 | 우회 성공 판 | 접촉 판 | 10 s 멈춤 판(사건) | 시간 평균 ± sd s (성공 판) | 시간 중앙값 s | 달린 길 중앙값 m | 몸 여유 최솟값 m | 실시간 비 0.9 미만 판 (최솟값) | 시작 모드 우회 판 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 | RPP | 끔 | `f_cart` | 10/10 | 10/10 | 0/10 | 0 | 6/10 | 0 | 0 | 0 | 0 | 0 (0) | 14.19 ± 0.84 | 13.92 | 1.146 | 0.035 | 0 (1.000) | 0 |
| 2 | RPP | 끔 | `h_block` | 10/10 | 0/10 | 10/10 | 0 | 0/10 | 0 | 0 | 0 | 0 | 0 (0) | 23.96 ± 1.85 | 23.92 | 1.827 | 0.054 | 0 (1.000) | 0 |
| 3 | MPPI L1 | 끔 | `f_cart` | 10/10 | 9/10 | 1/10 | 0 | 4/10 | 0 | 0 | 0 | 0 | 0 (0) | 17.41 ± 3.62 | 17.23 | 1.163 | 0.039 | 0 (1.000) | 0 |
| 4 | MPPI L1 | 끔 | `h_block` | 9/10 | 0/10 | 10/10 | 0 | 0/10 | 0 | 0 | 0 | 0 | 5 (17) | 40.80 ± 17.71 | 41.07 | 1.829 | 0.046 | 0 (1.000) | 0 |
| 5 | RPP | 켬 | `f_cart` | 10/10 | 10/10 | 0/10 | 0 | 10/10 | 9 | 0 | 0 | 0 | 7 (7) | 22.79 ± 4.03 | 24.13 | 1.144 | 0.017 | 0 (1.000) | 0 |
| 6 | RPP | 켬 | `h_block` | 10/10 | 0/10 | 10/10 | 0 | 0/10 | 10 | 0 | 10 | 0 | 10 (10) | 39.34 ± 1.50 | 38.85 | 2.086 | 0.013 | 0 (1.000) | 0 |
| 7 | MPPI L1 | 켬 | `f_cart` | 10/10 | 10/10 | 0/10 | 0 | 10/10 | 0 | 0 | 0 | 0 | 0 (0) | 14.45 ± 1.06 | 14.13 | 1.136 | 0.023 | 0 (1.000) | 0 |
| 8 | MPPI L1 | 켬 | `h_block` | 10/10 | 0/10 | 10/10 | 0 | 0/10 | 10 | 0 | 10 | 0 | 8 (8) | 37.60 ± 2.41 | 37.49 | 1.945 | 0.049 | 0 (1.000) | 0 |

- 출처: `analyze.py` → `analysis/out/cells.md`(같은 값이 `analysis/out/summary.txt` 첫 표와 `analysis/out/cells.json`에 있다).
- "실제 통로 판"은 `legs.csv`의 `truth_in_band`가 True인 판 수다. `report.py` 표의 "통로로 간 판"(`in_corridor`)은 쓰지 않았다(3절).
- "우회 성공 판" = 성공 · 실제 넓은 곳 판 · DETOUR ≥ 1(5.2절). 끈 칸은 `aisle_first` 노드가 없어 DETOUR가 늘 0이므로 0으로 나온다.
- "시간 평균 ± sd"는 성공 판만의 평균과 표본 표준편차다(`report.py` 표의 평균과 같은 값이다. `report.py`는 ± 뒤에 SE를 쓴다).
- 실시간 비 0.9 미만 판은 없다. 판별 표에서 0.9 미만 판은 **(0.9 미만)**으로 표시하게 했지만, 해당 판이 없다.
- 시작 모드가 우회인 판은 켠 칸 40판 모두 0판이다. 판을 시작할 때 출발점으로 옮긴 판(`replaced`)은 칸마다 9~10판이다. 벤치가 첫 판 뒤 매 판 출발점으로 순간 이동시켰기 때문이며(`bench.out`의 `teleported to the start (reset n)`, 장면마다 19번), 출발 위치 오차는 모두 0.000 m다. 4절대로 버리지 않았다.

## 5.1 끈 RPP 칸과 TT-55 기준선

| 조건 | 칸 1 (`f_cart`) | 칸 2 (`h_block`) |
|---|---|---|
| 성공 9/10 이상 | 10/10, 채움 | 10/10, 채움 |
| 접촉 판 0 | 0, 채움 | 0, 채움 |
| 구간 시간 중앙값이 TT-55 ±15 % 안 | 13.92 s, 범위 [12.00, 16.24](TT-55 14.12 s), 채움 | 23.92 s, 범위 [20.14, 27.24](TT-55 23.69 s), 채움 |
| 달린 길 중앙값이 TT-55 ±10 % 안 | 1.146 m, 범위 [1.034, 1.264](TT-55 1.149 m), 채움 | 1.827 m, 범위 [1.651, 2.017](TT-55 1.834 m), 채움 |
| 실제 통로 판 수가 TT-55와 2판 이내 | 10/10(TT-55 10/10), 채움 | 0/10(TT-55 0/10), 채움 |

- 출처: `analysis/out/summary.txt`의 "5.1" 절. TT-55 중앙값은 기준 문서의 값이며, 주 세션 임시 폴더의 TT-55 `legs.csv` 사본(저장소 밖)을 짧은 스크립트로 다시 세어도 `f_cart` 14.12 s · 1.149 m · `truth_in_band` 10, `h_block` 23.69 s · 1.834 m · 0으로 같았다(`analysis/out/tt55_medians.txt`).
- 칸 3 · 4(MPPI L1 끔)는 판정하지 않고 숫자만 적는다(이번이 MPPI L1 카트 장면의 첫 기준선이다). 칸 3은 10/10 성공, 실제 통로 판 9/10이다. 칸 4는 9/10 성공이고 10 s 멈춤이 5판에서 17번 있었다.

## 5.2 켠 칸 판정의 세부

| 항목 | RPP | MPPI L1 |
|---|---|---|
| `f_cart` 성공이면서 실제 통로 판(≥ 8, 시작 모드 우회 판 제외) | 10/10 | 10/10 |
| `f_cart` 성공(≥ 9) · 접촉 판(0) | 10/10 · 0 | 10/10 · 0 |
| `f_cart` 통로 통과 | 채움 | 채움 |
| `h_block` 성공(≥ 9) · 접촉 판(0) | 10/10 · 0 | 10/10 · 0 |
| `h_block` 성공 판 가운데 우회 성공이 아닌 판(0) | 0 (우회 성공 10/10) | 0 (우회 성공 10/10) |
| `h_block` 막히면 우회 | 채움 | 채움 |
| 우회 비용(켠 − 끈 `h_block` 평균, ≤ 15 s) | 39.34 − 23.96 = 15.38 s, **넘음: "우회는 되지만 느리다"** | 전체 판 평균 37.60 − 45.82 = −8.22 s(성공 판 평균 −3.20 s), 문턱 안 |
| 오감(DETOUR ≥ 3 판, 칸마다 ≤ 1) | `f_cart` 0, `h_block` 0 | `f_cart` 0, `h_block` 0 |
| 10 s 멈춤 판(칸마다 ≤ 2) | `f_cart` **7**, `h_block` **10**, 넘음 | `f_cart` 0, `h_block` **8**, 넘음 |

- 출처: `analysis/out/summary.txt`의 "5.2" 절.
- 켠 `h_block`에서 DETOUR가 2번인 판이 둘 있다(칸 6의 0번, 칸 8의 6번). 둘 다 두 번째 전환이 goal 바로 앞((1.68, 0.52)과 (1.67, 0.55), goal M_E는 (1.645, 0.55))에서 39~41 s(벽시계, 구간 시작부터)에 일어났고, 판은 성공했다(43.13 s, 40.91 s). goal 앞에서 5 s 동안 0.05 m 넘게 나아가지 못한 것이다. [확정: `analysis/out/modes.txt`] 마지막 방향 맞추기 때문이라는 것은 [추측]이다(cmd 기록으로 확인하지 않았다).

## 판별 결과 (80판, DETOUR 전환 수와 `truth_in_band`)

| 칸 | 판 | 상태 | 성공 | 시간 s | 달린 길 m | `truth_in_band` | `plan_in_band` | DETOUR 전환 | 시작 모드 | 접촉 | 몸 여유 최솟값 m | 10 s 멈춤 | 실시간 비 | goal 오차 m |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 | 0 | SUCCEEDED | 예 | 15.94 | 1.205 | True | False | - (노드 없음) | - | 0 | 0.058 | 0 | 1.000 | 0.040 |
| 1 | 1 | SUCCEEDED | 예 | 13.83 | 1.148 | True | True | - (노드 없음) | - | 0 | 0.055 | 0 | 1.000 | 0.042 |
| 1 | 2 | SUCCEEDED | 예 | 14.45 | 1.139 | True | False | - (노드 없음) | - | 0 | 0.035 | 0 | 1.000 | 0.045 |
| 1 | 3 | SUCCEEDED | 예 | 13.36 | 1.146 | True | True | - (노드 없음) | - | 0 | 0.049 | 0 | 1.000 | 0.040 |
| 1 | 4 | SUCCEEDED | 예 | 14.52 | 1.146 | True | False | - (노드 없음) | - | 0 | 0.053 | 0 | 1.000 | 0.037 |
| 1 | 5 | SUCCEEDED | 예 | 15.12 | 1.151 | True | False | - (노드 없음) | - | 0 | 0.053 | 0 | 1.000 | 0.037 |
| 1 | 6 | SUCCEEDED | 예 | 13.25 | 1.143 | True | True | - (노드 없음) | - | 0 | 0.049 | 0 | 1.000 | 0.047 |
| 1 | 7 | SUCCEEDED | 예 | 13.73 | 1.141 | True | True | - (노드 없음) | - | 0 | 0.052 | 0 | 1.000 | 0.048 |
| 1 | 8 | SUCCEEDED | 예 | 13.65 | 1.144 | True | True | - (노드 없음) | - | 0 | 0.048 | 0 | 1.000 | 0.047 |
| 1 | 9 | SUCCEEDED | 예 | 14.02 | 1.152 | True | True | - (노드 없음) | - | 0 | 0.051 | 0 | 1.000 | 0.043 |
| 2 | 0 | SUCCEEDED | 예 | 26.17 | 1.833 | False | False | - (노드 없음) | - | 0 | 0.066 | 0 | 1.000 | 0.038 |
| 2 | 1 | SUCCEEDED | 예 | 25.20 | 1.827 | False | False | - (노드 없음) | - | 0 | 0.067 | 0 | 1.000 | 0.033 |
| 2 | 2 | SUCCEEDED | 예 | 23.99 | 1.850 | False | False | - (노드 없음) | - | 0 | 0.068 | 0 | 1.000 | 0.029 |
| 2 | 3 | SUCCEEDED | 예 | 22.69 | 1.827 | False | False | - (노드 없음) | - | 0 | 0.069 | 0 | 1.000 | 0.038 |
| 2 | 4 | SUCCEEDED | 예 | 23.85 | 1.824 | False | False | - (노드 없음) | - | 0 | 0.067 | 0 | 1.000 | 0.036 |
| 2 | 5 | SUCCEEDED | 예 | 22.93 | 1.831 | False | False | - (노드 없음) | - | 0 | 0.067 | 0 | 1.000 | 0.036 |
| 2 | 6 | SUCCEEDED | 예 | 26.84 | 1.815 | False | False | - (노드 없음) | - | 0 | 0.065 | 0 | 1.000 | 0.041 |
| 2 | 7 | SUCCEEDED | 예 | 23.53 | 1.823 | False | False | - (노드 없음) | - | 0 | 0.063 | 0 | 1.000 | 0.038 |
| 2 | 8 | SUCCEEDED | 예 | 20.33 | 1.691 | False | False | - (노드 없음) | - | 0 | 0.054 | 0 | 1.000 | 0.058 |
| 2 | 9 | SUCCEEDED | 예 | 24.06 | 1.829 | False | False | - (노드 없음) | - | 0 | 0.067 | 0 | 1.000 | 0.030 |
| 3 | 0 | SUCCEEDED | 예 | 26.27 | 1.817 | False | False | - (노드 없음) | - | 0 | 0.062 | 0 | 1.000 | 0.025 |
| 3 | 1 | SUCCEEDED | 예 | 17.32 | 1.160 | True | True | - (노드 없음) | - | 0 | 0.059 | 0 | 1.000 | 0.048 |
| 3 | 2 | SUCCEEDED | 예 | 13.90 | 1.154 | True | True | - (노드 없음) | - | 0 | 0.053 | 0 | 1.000 | 0.046 |
| 3 | 3 | SUCCEEDED | 예 | 17.57 | 1.148 | True | True | - (노드 없음) | - | 0 | 0.053 | 0 | 1.000 | 0.045 |
| 3 | 4 | SUCCEEDED | 예 | 14.61 | 1.165 | True | False | - (노드 없음) | - | 0 | 0.050 | 0 | 1.000 | 0.048 |
| 3 | 5 | SUCCEEDED | 예 | 17.62 | 1.191 | True | False | - (노드 없음) | - | 0 | 0.039 | 0 | 1.000 | 0.035 |
| 3 | 6 | SUCCEEDED | 예 | 16.28 | 1.147 | True | True | - (노드 없음) | - | 0 | 0.049 | 0 | 1.000 | 0.047 |
| 3 | 7 | SUCCEEDED | 예 | 17.15 | 1.210 | True | False | - (노드 없음) | - | 0 | 0.047 | 0 | 1.000 | 0.049 |
| 3 | 8 | SUCCEEDED | 예 | 19.60 | 1.214 | True | False | - (노드 없음) | - | 0 | 0.054 | 0 | 1.000 | 0.045 |
| 3 | 9 | SUCCEEDED | 예 | 13.80 | 1.139 | True | False | - (노드 없음) | - | 0 | 0.057 | 0 | 1.000 | 0.043 |
| 4 | 0 | SUCCEEDED | 예 | 25.07 | 1.807 | False | False | - (노드 없음) | - | 0 | 0.059 | 0 | 1.000 | 0.036 |
| 4 | 1 | SUCCEEDED | 예 | 51.75 | 1.932 | False | False | - (노드 없음) | - | 0 | 0.062 | 2 | 1.000 | 0.036 |
| 4 | 2 | SUCCEEDED | 예 | 68.46 | 2.215 | False | False | - (노드 없음) | - | 0 | 0.046 | 3 | 1.000 | 0.028 |
| 4 | 3 | TIMEOUT | 아니오 | 91.00 | 1.285 | False | False | - (노드 없음) | - | 0 | 0.048 | 7 | 1.000 | 0.808 |
| 4 | 4 | SUCCEEDED | 예 | 52.21 | 1.878 | False | False | - (노드 없음) | - | 0 | 0.048 | 2 | 1.000 | 0.038 |
| 4 | 5 | SUCCEEDED | 예 | 26.16 | 1.843 | False | False | - (노드 없음) | - | 0 | 0.062 | 0 | 1.000 | 0.038 |
| 4 | 6 | SUCCEEDED | 예 | 25.79 | 1.782 | False | False | - (노드 없음) | - | 0 | 0.051 | 0 | 1.000 | 0.038 |
| 4 | 7 | SUCCEEDED | 예 | 62.13 | 2.015 | False | False | - (노드 없음) | - | 0 | 0.051 | 3 | 1.000 | 0.029 |
| 4 | 8 | SUCCEEDED | 예 | 30.40 | 1.816 | False | False | - (노드 없음) | - | 0 | 0.060 | 0 | 1.000 | 0.037 |
| 4 | 9 | SUCCEEDED | 예 | 25.20 | 1.795 | False | False | - (노드 없음) | - | 0 | 0.051 | 0 | 1.000 | 0.037 |
| 5 | 0 | SUCCEEDED | 예 | 25.04 | 1.149 | True | True | 1 | aisle | 0 | 0.023 | 1 | 1.000 | 0.036 |
| 5 | 1 | SUCCEEDED | 예 | 25.10 | 1.148 | True | True | 1 | aisle | 0 | 0.028 | 1 | 1.000 | 0.037 |
| 5 | 2 | SUCCEEDED | 예 | 27.75 | 1.145 | True | True | 1 | aisle | 0 | 0.028 | 1 | 1.000 | 0.050 |
| 5 | 3 | SUCCEEDED | 예 | 19.60 | 1.140 | True | True | 1 | aisle | 0 | 0.030 | 0 | 1.000 | 0.048 |
| 5 | 4 | SUCCEEDED | 예 | 13.34 | 1.125 | True | True | 0 | aisle | 0 | 0.017 | 0 | 1.000 | 0.044 |
| 5 | 5 | SUCCEEDED | 예 | 20.64 | 1.144 | True | True | 1 | aisle | 0 | 0.019 | 0 | 1.000 | 0.046 |
| 5 | 6 | SUCCEEDED | 예 | 24.13 | 1.149 | True | True | 1 | aisle | 0 | 0.030 | 1 | 1.000 | 0.037 |
| 5 | 7 | SUCCEEDED | 예 | 23.89 | 1.144 | True | True | 1 | aisle | 0 | 0.043 | 1 | 1.000 | 0.040 |
| 5 | 8 | SUCCEEDED | 예 | 24.13 | 1.129 | True | True | 1 | aisle | 0 | 0.024 | 1 | 1.000 | 0.058 |
| 5 | 9 | SUCCEEDED | 예 | 24.28 | 1.139 | True | True | 1 | aisle | 0 | 0.040 | 1 | 1.000 | 0.055 |
| 6 | 0 | SUCCEEDED | 예 | 43.13 | 2.056 | False | False | 2 | aisle | 0 | 0.022 | 1 | 1.000 | 0.037 |
| 6 | 1 | SUCCEEDED | 예 | 39.60 | 2.100 | False | False | 1 | aisle | 0 | 0.019 | 1 | 1.000 | 0.032 |
| 6 | 2 | SUCCEEDED | 예 | 38.02 | 2.100 | False | False | 1 | aisle | 0 | 0.013 | 1 | 1.000 | 0.033 |
| 6 | 3 | SUCCEEDED | 예 | 39.03 | 2.070 | False | False | 1 | aisle | 0 | 0.017 | 1 | 1.000 | 0.038 |
| 6 | 4 | SUCCEEDED | 예 | 40.11 | 2.067 | False | False | 1 | aisle | 0 | 0.024 | 1 | 1.000 | 0.039 |
| 6 | 5 | SUCCEEDED | 예 | 38.09 | 2.077 | False | False | 1 | aisle | 0 | 0.019 | 1 | 1.000 | 0.033 |
| 6 | 6 | SUCCEEDED | 예 | 38.45 | 2.084 | False | False | 1 | aisle | 0 | 0.021 | 1 | 1.000 | 0.038 |
| 6 | 7 | SUCCEEDED | 예 | 39.66 | 2.100 | False | False | 1 | aisle | 0 | 0.016 | 1 | 1.000 | 0.030 |
| 6 | 8 | SUCCEEDED | 예 | 38.68 | 2.118 | False | False | 1 | aisle | 0 | 0.015 | 1 | 1.000 | 0.040 |
| 6 | 9 | SUCCEEDED | 예 | 38.62 | 2.087 | False | False | 1 | aisle | 0 | 0.016 | 1 | 1.000 | 0.034 |
| 7 | 0 | SUCCEEDED | 예 | 16.29 | 1.137 | True | True | 0 | aisle | 0 | 0.039 | 0 | 1.000 | 0.048 |
| 7 | 1 | SUCCEEDED | 예 | 15.30 | 1.130 | True | True | 0 | aisle | 0 | 0.027 | 0 | 1.000 | 0.048 |
| 7 | 2 | SUCCEEDED | 예 | 13.90 | 1.140 | True | True | 0 | aisle | 0 | 0.031 | 0 | 1.000 | 0.045 |
| 7 | 3 | SUCCEEDED | 예 | 14.98 | 1.136 | True | True | 0 | aisle | 0 | 0.028 | 0 | 1.000 | 0.050 |
| 7 | 4 | SUCCEEDED | 예 | 15.68 | 1.144 | True | True | 0 | aisle | 0 | 0.027 | 0 | 1.000 | 0.036 |
| 7 | 5 | SUCCEEDED | 예 | 13.00 | 1.144 | True | True | 0 | aisle | 0 | 0.039 | 0 | 1.000 | 0.033 |
| 7 | 6 | SUCCEEDED | 예 | 14.34 | 1.136 | True | True | 0 | aisle | 0 | 0.044 | 0 | 1.000 | 0.044 |
| 7 | 7 | SUCCEEDED | 예 | 13.50 | 1.132 | True | True | 0 | aisle | 0 | 0.028 | 0 | 1.000 | 0.037 |
| 7 | 8 | SUCCEEDED | 예 | 13.92 | 1.125 | True | True | 0 | aisle | 0 | 0.028 | 0 | 1.000 | 0.051 |
| 7 | 9 | SUCCEEDED | 예 | 13.61 | 1.132 | True | True | 0 | aisle | 0 | 0.023 | 0 | 1.000 | 0.037 |
| 8 | 0 | SUCCEEDED | 예 | 35.67 | 1.859 | False | False | 1 | aisle | 0 | 0.057 | 1 | 1.000 | 0.028 |
| 8 | 1 | SUCCEEDED | 예 | 38.85 | 1.920 | False | False | 1 | aisle | 0 | 0.049 | 1 | 1.000 | 0.040 |
| 8 | 2 | SUCCEEDED | 예 | 37.43 | 1.946 | False | False | 1 | aisle | 0 | 0.065 | 1 | 1.000 | 0.027 |
| 8 | 3 | SUCCEEDED | 예 | 36.47 | 1.952 | False | False | 1 | aisle | 0 | 0.064 | 0 | 1.000 | 0.033 |
| 8 | 4 | SUCCEEDED | 예 | 40.89 | 2.051 | False | False | 1 | aisle | 0 | 0.071 | 1 | 1.000 | 0.028 |
| 8 | 5 | SUCCEEDED | 예 | 39.41 | 1.944 | False | False | 1 | aisle | 0 | 0.068 | 1 | 1.000 | 0.032 |
| 8 | 6 | SUCCEEDED | 예 | 40.91 | 1.958 | False | False | 2 | aisle | 0 | 0.049 | 1 | 1.000 | 0.025 |
| 8 | 7 | SUCCEEDED | 예 | 37.56 | 1.873 | False | False | 1 | aisle | 0 | 0.057 | 1 | 1.000 | 0.035 |
| 8 | 8 | SUCCEEDED | 예 | 34.71 | 1.948 | False | False | 1 | aisle | 0 | 0.068 | 1 | 1.000 | 0.035 |
| 8 | 9 | SUCCEEDED | 예 | 34.08 | 1.892 | False | False | 1 | aisle | 0 | 0.069 | 0 | 1.000 | 0.033 |

- 출처: `analyze.py` → `analysis/out/legs.md`(같은 값과 `wall_t0` · `wall_t1`이 `analysis/out/legs_judged.csv`에 있다).
- DETOUR 전환 수는 켠 묶음 장면 폴더의 `launch_1.out`에서 `aisle_first: detour on` 줄 가운데 앞머리 epoch가 그 판의 `wall_t0` 이상 `wall_t1` 이하인 줄의 수다(6절). 시작 모드는 `wall_t0` 앞의 마지막 모드 줄로 정했다. 끈 묶음에는 `aisle_first` 노드가 없어 "-"로 적었다.

## 판별 DETOUR 줄 (`modes.txt`, 켠 묶음)

11-26 시제품 결과와 같은 형식이다. 줄 앞의 초는 그 판의 `wall_t0`부터 잰 벽시계 초다. 장면 머리줄의 "detour-on lines in the whole run"은 판 사이(출발점으로 돌아가는 동안)의 줄까지 센 로그 전체의 수이고, 판정에는 판 안의 줄만 썼다(`f_cart` 전체 26줄 가운데 판 안 9줄, `h_block` 전체 42줄 가운데 판 안 22줄).

```text
== aisle_on f_cart: 20 legs, 26 detour-on lines in the whole run
f_cart_FollowPathGoal_0            SUCC start_mode aisle  detour_on 1  10s detour on at (0.73, 0.57) after 5.0 s without progress; 20s back to aisle mode (moved 0.42 m) at (1.15, 0.54)
f_cart_FollowPathMPPI_L1_0         SUCC start_mode aisle  detour_on 0  
f_cart_FollowPathMPPI_L1_1         SUCC start_mode aisle  detour_on 0  
f_cart_FollowPathGoal_1            SUCC start_mode aisle  detour_on 1  10s detour on at (0.71, 0.57) after 5.0 s without progress; 19s back to aisle mode (moved 0.40 m) at (1.12, 0.54)
f_cart_FollowPathMPPI_L1_2         SUCC start_mode aisle  detour_on 0  
f_cart_FollowPathGoal_2            SUCC start_mode aisle  detour_on 1  10s detour on at (0.72, 0.57) after 5.0 s without progress; 19s back to aisle mode (moved 0.40 m) at (1.12, 0.55)
f_cart_FollowPathGoal_3            SUCC start_mode aisle  detour_on 1  9s detour on at (0.71, 0.57) after 5.0 s without progress; 14s back to aisle mode (moved 0.41 m) at (1.13, 0.54)
f_cart_FollowPathMPPI_L1_3         SUCC start_mode aisle  detour_on 0  
f_cart_FollowPathGoal_4            SUCC start_mode aisle  detour_on 0  
f_cart_FollowPathMPPI_L1_4         SUCC start_mode aisle  detour_on 0  
f_cart_FollowPathMPPI_L1_5         SUCC start_mode aisle  detour_on 0  
f_cart_FollowPathGoal_5            SUCC start_mode aisle  detour_on 1  10s detour on at (0.73, 0.57) after 5.0 s without progress; 15s back to aisle mode (moved 0.41 m) at (1.13, 0.54)
f_cart_FollowPathMPPI_L1_6         SUCC start_mode aisle  detour_on 0  
f_cart_FollowPathGoal_6            SUCC start_mode aisle  detour_on 1  10s detour on at (0.71, 0.56) after 5.0 s without progress; 19s back to aisle mode (moved 0.41 m) at (1.12, 0.54)
f_cart_FollowPathGoal_7            SUCC start_mode aisle  detour_on 1  10s detour on at (0.70, 0.57) after 5.0 s without progress; 18s back to aisle mode (moved 0.42 m) at (1.11, 0.54)
f_cart_FollowPathMPPI_L1_7         SUCC start_mode aisle  detour_on 0  
f_cart_FollowPathGoal_8            SUCC start_mode aisle  detour_on 1  10s detour on at (0.73, 0.57) after 5.0 s without progress; 19s back to aisle mode (moved 0.40 m) at (1.13, 0.54)
f_cart_FollowPathMPPI_L1_8         SUCC start_mode aisle  detour_on 0  
f_cart_FollowPathMPPI_L1_9         SUCC start_mode aisle  detour_on 0  
f_cart_FollowPathGoal_9            SUCC start_mode aisle  detour_on 1  9s detour on at (0.70, 0.57) after 5.0 s without progress; 19s back to aisle mode (moved 0.41 m) at (1.11, 0.54)
== aisle_on h_block: 20 legs, 42 detour-on lines in the whole run
h_block_FollowPathGoal_0           SUCC start_mode aisle  detour_on 2  9s detour on at (0.70, 0.56) after 5.0 s without progress; 24s back to aisle mode (moved 0.40 m) at (0.74, 0.16); 41s detour on at (1.68, 0.52) after 5.0 s without progress
h_block_FollowPathMPPI_L1_0        SUCC start_mode aisle  detour_on 1  12s detour on at (0.58, 0.58) after 5.0 s without progress; 21s back to aisle mode (moved 0.41 m) at (0.71, 0.19)
h_block_FollowPathMPPI_L1_1        SUCC start_mode aisle  detour_on 1  12s detour on at (0.61, 0.57) after 5.0 s without progress; 22s back to aisle mode (moved 0.40 m) at (0.73, 0.19)
h_block_FollowPathGoal_1           SUCC start_mode aisle  detour_on 1  10s detour on at (0.70, 0.57) after 5.0 s without progress; 24s back to aisle mode (moved 0.40 m) at (0.70, 0.17)
h_block_FollowPathMPPI_L1_2        SUCC start_mode aisle  detour_on 1  10s detour on at (0.61, 0.56) after 5.0 s without progress; 21s back to aisle mode (moved 0.41 m) at (0.75, 0.18)
h_block_FollowPathGoal_2           SUCC start_mode aisle  detour_on 1  10s detour on at (0.70, 0.57) after 5.0 s without progress; 23s back to aisle mode (moved 0.40 m) at (0.70, 0.17)
h_block_FollowPathGoal_3           SUCC start_mode aisle  detour_on 1  9s detour on at (0.69, 0.57) after 5.0 s without progress; 23s back to aisle mode (moved 0.41 m) at (0.71, 0.17)
h_block_FollowPathMPPI_L1_3        SUCC start_mode aisle  detour_on 1  10s detour on at (0.60, 0.58) after 5.0 s without progress; 19s back to aisle mode (moved 0.41 m) at (0.69, 0.18)
h_block_FollowPathGoal_4           SUCC start_mode aisle  detour_on 1  9s detour on at (0.69, 0.57) after 5.0 s without progress; 24s back to aisle mode (moved 0.40 m) at (0.73, 0.17)
h_block_FollowPathMPPI_L1_4        SUCC start_mode aisle  detour_on 1  15s detour on at (0.64, 0.55) after 5.0 s without progress; 24s back to aisle mode (moved 0.41 m) at (0.81, 0.18)
h_block_FollowPathMPPI_L1_5        SUCC start_mode aisle  detour_on 1  12s detour on at (0.60, 0.58) after 5.0 s without progress; 22s back to aisle mode (moved 0.42 m) at (0.74, 0.19)
h_block_FollowPathGoal_5           SUCC start_mode aisle  detour_on 1  9s detour on at (0.70, 0.57) after 5.0 s without progress; 24s back to aisle mode (moved 0.40 m) at (0.72, 0.16)
h_block_FollowPathMPPI_L1_6        SUCC start_mode aisle  detour_on 2  13s detour on at (0.61, 0.58) after 5.0 s without progress; 23s back to aisle mode (moved 0.41 m) at (0.74, 0.20); 39s detour on at (1.67, 0.55) after 5.0 s without progress
h_block_FollowPathGoal_6           SUCC start_mode aisle  detour_on 1  10s detour on at (0.69, 0.56) after 5.0 s without progress; 24s back to aisle mode (moved 0.41 m) at (0.77, 0.16)
h_block_FollowPathGoal_7           SUCC start_mode aisle  detour_on 1  10s detour on at (0.70, 0.57) after 5.0 s without progress; 25s back to aisle mode (moved 0.40 m) at (0.75, 0.17)
h_block_FollowPathMPPI_L1_7        SUCC start_mode aisle  detour_on 1  12s detour on at (0.59, 0.58) after 5.0 s without progress; 22s back to aisle mode (moved 0.40 m) at (0.74, 0.21)
h_block_FollowPathGoal_8           SUCC start_mode aisle  detour_on 1  9s detour on at (0.72, 0.57) after 5.0 s without progress; 24s back to aisle mode (moved 0.40 m) at (0.74, 0.16)
h_block_FollowPathMPPI_L1_8        SUCC start_mode aisle  detour_on 1  10s detour on at (0.62, 0.58) after 5.0 s without progress; 19s back to aisle mode (moved 0.40 m) at (0.68, 0.18)
h_block_FollowPathMPPI_L1_9        SUCC start_mode aisle  detour_on 1  8s detour on at (0.54, 0.59) after 5.0 s without progress; 16s back to aisle mode (moved 0.41 m) at (0.66, 0.19)
h_block_FollowPathGoal_9           SUCC start_mode aisle  detour_on 1  10s detour on at (0.71, 0.57) after 5.0 s without progress; 24s back to aisle mode (moved 0.40 m) at (0.75, 0.17)
```

## 기준을 못 채운 것과 실패 판

1. **칸 4 (MPPI L1, 끔, `h_block`) 3번 판: TIMEOUT.** [확정] 91.00 s에 TIMEOUT으로 끝났다(`bench.out`: `leg h_block_FollowPathMPPI_L1_3.json: TIMEOUT 91.0 s`). 마지막 위치는 (0.935, 0.165)이고 goal 오차 0.808 m, 달린 길 1.285 m, 접촉 0이다. 출발 뒤 4.5 s에 (0.519, 0.450), 9.0 s에 (0.536, 0.391)로 남쪽 넓은 곳으로 나간 뒤, 18~85 s 동안 (0.55~0.60, 0.31~0.38) 안에 머물렀다. 10 s 멈춤이 7번(5.8 s @ (0.53, 0.41)부터 73.3 s @ (0.60, 0.33)까지) 세어졌다(`analysis/out/summary.txt` 판별 줄, `analysis/out/peek_off_mppi_h3.txt`의 4.5 s 간격 궤적). 칸 4는 판정 칸이 아니지만, MPPI L1의 우회 비용 비교 바탕(끈 `h_block` 평균 40.80 s, 성공 판만)에 이 칸의 느린 판들(51.75, 68.46, 52.21, 62.13 s)이 들어 있다는 점을 적어 둔다. 남쪽 넓은 곳에서 오래 머문 까닭은 확인하지 않았다.
2. **RPP 우회 비용 15.38 s(문턱 15 s).** [확정] 켠 `h_block` 10판은 38.02~43.13 s(평균 39.34 s, 달린 길 중앙값 2.086 m)이고, 끈 `h_block` 10판은 20.33~26.84 s(평균 23.96 s, 1.827 m)다. 켠 판은 카트 앞 (0.66~0.67, 0.57~0.58)에서 3.9~4.3 s부터 10 s 넘게 서 있다가(아래 3번) 9~10 s(벽시계)에 우회가 켜지고, (0.70~0.77, 0.16~0.17, 노드 로그의 위치)까지 0.40~0.41 m 벗어난 뒤 23~25 s에 통로 모드로 돌아갔다(`analysis/out/modes.txt`). 끈 RPP는 처음부터 넓은 곳으로 계획해 서지 않는다. 두 칸 모두 10판 전부 성공이므로 성공 판 평균과 전체 평균이 같다.
3. **10 s 멈춤 판이 칸 5 · 6 · 8에서 문턱(칸마다 2판 이하)을 넘었다.** [확정] 사건 수와 멈춘 자리: 모든 사건이 구간 시작 뒤 3.2~5.4 s에 카트 앞(x 0.55~0.69, y 0.57~0.61, 통로 띠 안)에서 일어났다. 모드(근사): 시뮬 시각을 구간 평균 실시간 비로 벽시계에 선형 환산해 launch 로그의 모드 줄과 맞추면, 모든 사건이 통로 모드로 시작해 그 10 s 창 안에서 우회 모드로 바뀌었다. 구간 안 시각 어긋남은 재지 않았으므로 모드 대응은 근사다. 판마다 사건은 1번이다. 우회는 "5.0 s 동안 나아가지 못함"(`stall_s=5.0`)으로 켜지므로, 멈춘 뒤 우회가 켜지고 새 경로로 출발하기까지가 10 s 창을 넘는 것으로 보인다. [추측: 사건 위치 · 모드는 확정이고, 출발까지 걸린 시간의 원인은 cmd · planner 로그로 확인하지 않았다] 창 끝 모드는 sim 시각을 `wall_t0 + (t − t_start) × wall_s / (t_end − t_start)`로 벽시계로 옮겨 정했다(실시간 비가 모두 1.000이라 어긋남은 작다). 끈 칸 4의 사건(MPPI L1, 5판 17번)도 참고로 같은 표에 넣었다. 그 사건은 하나(5.8 s @ (0.53, 0.41), 띠 아래 끝)를 빼면 모두 통로 띠 밖 남쪽(y 0.20~0.37)이다.

| 칸 | 판 | 10 s 멈춤 사건 수 | 사건 (구간 시작부터 sim 초 @ 실제 위치, 창 시작 모드 -> 창 끝 모드) | DETOUR 전환 | 상태 | 시간 s |
|---|---|---|---|---|---|---|
| 4 | 1 | 2 | 8.7s@(0.57,0.31); 18.7s@(0.57,0.31) | - (노드 없음) | SUCCEEDED | 51.75 |
| 4 | 2 | 3 | 8.9s@(0.59,0.32); 18.9s@(0.57,0.30); 43.5s@(1.26,0.20) | - (노드 없음) | SUCCEEDED | 68.46 |
| 4 | 3 | 7 | 5.8s@(0.53,0.41); 21.3s@(0.57,0.36); 33.3s@(0.58,0.34); 43.3s@(0.57,0.35); 53.3s@(0.58,0.35); 63.3s@(0.59,0.34); 73.3s@(0.60,0.33) | - (노드 없음) | TIMEOUT | 91.00 |
| 4 | 4 | 2 | 7.9s@(0.56,0.36); 17.9s@(0.59,0.34) | - (노드 없음) | SUCCEEDED | 52.21 |
| 4 | 7 | 3 | 5.5s@(0.56,0.37); 15.5s@(0.58,0.35); 25.5s@(0.59,0.33) | - (노드 없음) | SUCCEEDED | 62.13 |
| 5 | 0 | 1 | 4.3s@(0.69,0.57) mode=aisle->detour | 1 | SUCCEEDED | 25.04 |
| 5 | 1 | 1 | 4.1s@(0.68,0.57) mode=aisle->detour | 1 | SUCCEEDED | 25.10 |
| 5 | 2 | 1 | 4.2s@(0.67,0.57) mode=aisle->detour | 1 | SUCCEEDED | 27.75 |
| 5 | 6 | 1 | 4.4s@(0.68,0.57) mode=aisle->detour | 1 | SUCCEEDED | 24.13 |
| 5 | 7 | 1 | 4.1s@(0.65,0.57) mode=aisle->detour | 1 | SUCCEEDED | 23.89 |
| 5 | 8 | 1 | 4.3s@(0.68,0.57) mode=aisle->detour | 1 | SUCCEEDED | 24.13 |
| 5 | 9 | 1 | 4.0s@(0.65,0.57) mode=aisle->detour | 1 | SUCCEEDED | 24.28 |
| 6 | 0 | 1 | 3.9s@(0.66,0.57) mode=aisle->detour | 2 | SUCCEEDED | 43.13 |
| 6 | 1 | 1 | 4.2s@(0.66,0.57) mode=aisle->detour | 1 | SUCCEEDED | 39.60 |
| 6 | 2 | 1 | 4.1s@(0.66,0.57) mode=aisle->detour | 1 | SUCCEEDED | 38.02 |
| 6 | 3 | 1 | 4.0s@(0.66,0.58) mode=aisle->detour | 1 | SUCCEEDED | 39.03 |
| 6 | 4 | 1 | 4.1s@(0.66,0.57) mode=aisle->detour | 1 | SUCCEEDED | 40.11 |
| 6 | 5 | 1 | 4.2s@(0.66,0.57) mode=aisle->detour | 1 | SUCCEEDED | 38.09 |
| 6 | 6 | 1 | 4.2s@(0.66,0.57) mode=aisle->detour | 1 | SUCCEEDED | 38.45 |
| 6 | 7 | 1 | 4.0s@(0.66,0.58) mode=aisle->detour | 1 | SUCCEEDED | 39.66 |
| 6 | 8 | 1 | 4.3s@(0.67,0.57) mode=aisle->detour | 1 | SUCCEEDED | 38.68 |
| 6 | 9 | 1 | 4.1s@(0.66,0.57) mode=aisle->detour | 1 | SUCCEEDED | 38.62 |
| 8 | 0 | 1 | 3.2s@(0.55,0.61) mode=aisle->detour | 1 | SUCCEEDED | 35.67 |
| 8 | 1 | 1 | 5.0s@(0.58,0.59) mode=aisle->detour | 1 | SUCCEEDED | 38.85 |
| 8 | 2 | 1 | 3.5s@(0.58,0.58) mode=aisle->detour | 1 | SUCCEEDED | 37.43 |
| 8 | 4 | 1 | 5.4s@(0.61,0.58) mode=aisle->detour | 1 | SUCCEEDED | 40.89 |
| 8 | 5 | 1 | 3.3s@(0.56,0.59) mode=aisle->detour | 1 | SUCCEEDED | 39.41 |
| 8 | 6 | 1 | 3.2s@(0.56,0.60) mode=aisle->detour | 2 | SUCCEEDED | 40.91 |
| 8 | 7 | 1 | 3.4s@(0.56,0.59) mode=aisle->detour | 1 | SUCCEEDED | 37.56 |
| 8 | 8 | 1 | 3.3s@(0.58,0.59) mode=aisle->detour | 1 | SUCCEEDED | 34.71 |

출처: `analysis/out/legs_judged.csv`의 `blocked_where` 칸(`analyze.py`의 `blocked_where()`는 `metrics.py` `blocked_events()`와 같은 셈에 위치만 더한 것이다. 사건 수는 `legs.csv` `blocked`와 판마다 같다).

## 기준 밖에서 본 것 (참고, 판정에 쓰지 않음)

- RPP는 켰을 때 `f_cart`가 느려졌다. 끈 칸 1은 평균 14.19 s(13.25~15.94 s)인데 켠 칸 5는 22.79 s(13.34~27.75 s)다. 켠 10판 가운데 9판이 카트 앞에서 서서 우회가 켜진 뒤 같은 통로 안 카트 남쪽으로 지나갔다(9판 모두 `truth_in_band` · `plan_in_band` True, 우회가 켜지지 않은 4번 판은 13.34 s). [확정: `analysis/out/legs.md`, `analysis/out/modes.txt`] 끈 RPP도 실제 통로 판이 10/10이었으므로(3절 주의), RPP에서 켬은 `f_cart`에 시간만 더한 셈이다. 켰을 때 RPP가 카트 앞에서 서는 까닭이 통로 모드의 전역 경로가 카트를 지나가게 나기 때문이라는 것은 11-26 기록(8d절)에서 본 동작과 같다고 보는 [추측]이다.
- RPP는 켰을 때 몸 여유 최솟값이 줄었다: `f_cart` 0.035 → 0.017 m, `h_block` 0.054 → 0.013 m. 접촉 문턱(0.005 m)은 넘지 않았다. MPPI L1은 `f_cart` 0.039 → 0.023 m, `h_block` 0.046 → 0.049 m다. [확정: `analysis/out/cells.md`]
- MPPI L1은 켰을 때 `f_cart`가 빨라지고 고르게 됐다: 끈 칸 3은 17.41 ± 3.62 s, 실제 통로 판 9/10(0번 판은 넓은 곳으로 26.27 s), 계획 통로 판 4/10인데, 켠 칸 7은 14.45 ± 1.06 s, 실제 · 계획 통로 판 10/10이고 우회가 켜진 판은 0이다. [확정: `analysis/out/cells.md`, `analysis/out/legs.md`]
- 11-26 시제품(5판씩)과 견주면, RPP `f_cart`는 20.9~51.4 s에서 13.34~27.75 s로, RPP `h_block`은 2/5 성공에서 10/10 성공으로 바뀌었다. 판 수와 빌드가 달라 직접 비교는 약하다. [확정: 숫자, 해석은 추측]

## 기준 해석이 애매했던 곳과 처리

- **5.1의 "구간 시간 중앙값", "달린 길 중앙값"**: 칸의 10판 전체 중앙값으로 냈다(TT-55 `final/legs.csv` 중앙값도 10판 전체다). 칸 1 · 2는 10판 모두 성공이라 성공 판만으로 내도 같다.
- **5.2 우회 비용의 "평균 구간 시간"**: 성공 판만의 평균으로 냈다(`report.py` 표의 평균과 같은 정의). 전체 판 평균도 함께 냈다. RPP는 두 칸 모두 10/10 성공이라 둘 다 15.38 s다. MPPI L1은 성공 판 평균 −3.20 s, 전체 판 평균 −8.22 s(끈 칸의 91.00 s TIMEOUT 판 포함)로, 어느 쪽이어도 문턱 안이라 판정이 바뀌지 않는다.
- **`f_cart` 통로 통과의 셈**: "성공 · 실제 통로 판 · 시작 모드가 통로"인 판만 셌다(4절: 시작 모드 우회 판은 통로 판 수에서 뺀다). 시작 모드 우회 판이 0이라 결과는 같다.
- **DETOUR 셈의 경계**: `wall_t0 ≤ t ≤ wall_t1`(양 끝 포함)로 셌다. 판 사이(출발점으로 돌아가는 동안)의 줄은 세지 않았다.
- **10 s 멈춤의 "모드"**: 사건 창의 시작과 끝 시각의 모드를 적었다. sim 시각을 벽시계로 옮기는 데 선형 환산을 썼다(위 3번).
- **켬 끔 비교의 바탕**: 5.1을 채웠으므로 켠 칸을 기준선과 견주어도 된다. 다만 우회 비용은 기준 문서대로 이번 끈 칸(같은 묶음 날)과 견줬다. TT-55의 `h_block` 평균(24.4 s)과 견줘도 RPP는 39.34 − 24.4 = 14.94 s로 문턱 바로 안이 되므로, 비교 바탕에 따라 단서가 바뀔 만큼 가깝다. 판정은 기준 문서의 정의(같은 controller의 끈 `h_block`)를 따랐다.

## 못 한 것

- 판을 다시 돌리지 않았다(4절의 다시 돌기 조건이 생기지 않았고, 이 작업은 기록 분석만 한다).
- 10 s 멈춤과 goal 앞 두 번째 DETOUR, 칸 4 3번 판이 남쪽 넓은 곳에 머문 까닭은 Nav2 · controller 로그로 확인하지 않았다(위 [추측] 표시).
- 궤적 그림은 새로 그리지 않았다. `report.py`가 낸 `~/gz_runs/aisle_{off,on}/report/tracks.png`, `compare.png`가 있다.
- 이 초안은 아직 Codex 검토를 받지 않았다(주 세션이 옮길 때 검토한다).

## 사용자가 정할 것

1. 실물에 `aisle_first`를 켤지. 두 controller 모두 판정 문장은 채웠지만, RPP는 우회 비용 단서(15.38 s, 문턱과 0.38 s 차이)가 붙었다.
2. 10 s 멈춤 단서를 어떻게 다룰지. `gz_demo.yaml`의 10 s 창은 `pode_fsm`의 `blocked_after_s`와 같은 값이라고 적혀 있다. 그렇다면 실물에서 켰을 때 우회가 켜지기 전후의 멈춤(켠 `h_block` RPP 10/10판, MPPI L1 8/10판)이 FSM의 BLOCKED 판단과 겹칠 수 있다. [추측: 실물 FSM 동작은 이 판들에서 보지 않았다] `stall_s`(5.0 s)를 줄일지, FSM 쪽 값을 볼지 정해야 한다.
3. RPP에서 켬이 `f_cart`를 14.19 s에서 22.79 s로 늦춘 것을 받아들일지(끈 RPP도 통로로 지나가므로 RPP에는 `f_cart` 이득이 없다).


## 만든 과정 (주 세션)

- 판은 주 세션의 판 사슬이 돌렸다(12-05 09:33 ~ 10:58). 분석과 이 README 초안은 서브에이전트(기록 분석만, 판 · 저장소를 건드리지 않음)가 `analysis/`의 스크립트로 만들었다. README의 표는 `analysis/build_readme.py`가 `analysis/out/`에서 끼워 넣었다.
- 주 세션이 확인한 것: 칸 8개의 성공 수, 성공 판 평균 시간(14.2 · 17.4 · 24.0 · 40.8 · 22.8 · 14.5 · 39.3 · 37.6 s), 10 s 멈춤 사건 수(0 · 0 · 0 · 17 · 7 · 0 · 10 · 8)가 판 묶음의 `report.py` 출력(주 세션 `chain_bench.log`의 aisle_off · aisle_on 표)과 같다. 5.2절 판정 문장과 단서의 꼴이 기준 문서 5.2절과 맞다. 분석 스크립트를 한 줄씩 다시 읽지는 않았다.
- `analysis/` 안 스크립트의 경로는 주 세션 임시 폴더를 가리킨다. 다시 돌리려면 경로를 바꿔야 한다.

## 검토 반영 (Codex, 문서 1회)

- 우회 비용을 기준 정의(성공으로 한정하지 않은 평균)로 다시 적었다. MPPI L1은 −8.22 s(성공 판만 −3.20 s), RPP는 어느 쪽이든 15.38 s다. 판정과 단서는 바뀌지 않는다.
- 10 s 멈춤의 모드 대응은 선형 환산 근사라고 밝혔다.
- 고치지 않은 것(이번 숫자에 영향 없음): `analysis/analyze.py`는 실시간 비 낮은 판이 칸마다 2판을 넘을 때 다시 돈 묶음으로 판정하는 길(기준 4절)을 구현하지 않았고(이번에는 그런 판 0), 결과 표의 통로 판 수에 우회 모드로 시작한 판을 빼지 않는다(이번에는 그런 판 0). 다른 판 묶음에 이 스크립트를 쓰려면 먼저 고쳐야 한다.
