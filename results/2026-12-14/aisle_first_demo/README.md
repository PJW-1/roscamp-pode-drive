# 통로 먼저(`aisle_first`) 시연 controller(A3g) Gazebo 판 (2026-12-14)

판을 돌리기 전에 1~5절을 커밋한다. 결과를 본 뒤에는 기준을 바꾸지 않는다. 결과와 판정은 6절에 판 뒤에 적는다.

## 1. 무엇을 정하나

- 내일(12-15) 실물 판에서 운반 로봇에 `AISLE_FIRST=1`을 켤지 정한다. **통과 → 켬, 미달 → 끔**(5.3절).
- 대상은 운반 로봇뿐이다. 청소 로봇은 건드리지 않는다(`start.sh`는 `AISLE_FIRST=1`과 `CLEANER=1`을 함께 받지 않는다).
- 기능: 전역 costmap 장애물 층을 끈 채 통로로 가 보고, 주행 중 5 s 동안 0.05 m 못 가면 `pode_aisle_first` 노드가 층을 켜서 우회한다. 멈춘 곳에서 0.40 m 벗어나거나 goal이 끝나거나 새 goal이 오면 다시 끈다.
- 예전 판: `origin/feat/aisle-first-robot-2026-12-05`의 `docs/aisle_first_criteria_2026-12-05.md`(기준), `results/2026-12-05/aisle_first_gz/README.md`(결과: RPP · MPPI L1 모두 통로 먼저 · 막히면 우회가 됨. RPP 우회 비용 15.38 s로 문턱 15 s를 넘음, 켠 칸에 10 s 멈춤 판 많음). 이 판은 그 칸 구성과 지표를 따르되 controller를 지금 시연 controller A3g로 바꾸고 칸마다 5판으로 줄인다.

## 2. 조건

| 항목 | 값 |
|---|---|
| 트리 | 브랜치 `feat/aisle-first-demo-2026-12-14`(바탕 `origin/integ/demo-1215` 55eb0192e). 판은 이 README를 커밋한 뒤의 HEAD로 돈다 |
| 빌드 | `~/ros2camp/build_aisle1215/install`(`--symlink-install`, `--packages-up-to fleet_gz_sim pode_aisle_first pode_delay_comp pode_timing_shim pode_nav_config pode_plan_keep`). `scripts/run.sh check`가 설치본 launch가 이 트리 파일인지, A3g 블록이 있는지 본다 |
| controller | A3g(`FollowPathMPPI_G_settle_A3_e_f_g`, `pode_nav_config/params/nav_ctl_blocks.yaml`, 실물 `NAV_CTL=a3g`와 같은 블록). 시뮬은 `one_pode.launch.py goal_controller:=FollowPathMPPI_G_settle_A3_e_f_g`로 넣는다(`gz.launch.py`와 같은 `launch_parts.pode(goal_controller=)` 길). `mppi_auto:=false`. 잰 구간과 출발점으로 돌아가기 모두 A3g다(controller가 하나) |
| 켜고 끄기 | 끔 = `aisle_first:=false`, 켬 = `aisle_first:=true`(실물 `real_pode.launch.py`와 같은 `nav2.launch.py` 인자) |
| 장면 | `docs/mppi_light_2026-11-27/gz_demo.yaml`의 `f_cart`(통로 안 카트, 남쪽으로 0.24 m 남음), `h_block`(카트 + 옆에 선 사람, 통로로 못 지나감). 출발 O_IN(0.49, 0.625), goal M_E(1.645, 0.55), leg 시간 한도 90 sim s |
| 판 수 | 칸 4개(끔 · 켬 × 두 장면) × 5판 = 20판. 장면마다 Gazebo 하나 |
| 시뮬 조건 | 지금 시뮬 기본(바퀴 `wheel_shape` real, AMCL `sim_amcl` real, 길 유지 켬, 전역 1 cm 지도), 라이다 잡음 0.003 m(`run_bench.sh` 기본) |
| 렌더 | 이 PC RTX 2060 GPU 렌더(소프트웨어 렌더 강제 설정 없음, `run.sh check`가 `LIBGL_ALWAYS_SOFTWARE`를 거절) |
| 격리 | ROS 도메인 61, `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, 판 묶음 전체를 `flock ~/ros2camp/.heavy_run.lock` 아래서 돈다 |
| 출력 | `~/gz_runs/aisle_demo_1214/aisle_{off,on}/`(leg JSON, `launch_1.out`, `report/legs.csv`) |

- 명령: `bash results/2026-12-14/aisle_first_demo/scripts/run.sh run`(check → 잠금 아래 끔 묶음 → 켬 묶음 → `report.py`). 판정 셈은 `scripts/analyze.py`(판 전에 이 README와 함께 커밋. 출력 `out/cells.md` · `out/verdict.txt` · `out/legs.txt`).
- 한계: 이 트리 시뮬에는 12-12 A3g 판의 명령 응답 모형(지연 · 시간 상수) · 각가속도 한계 · odom 30 Hz 설정이 없다(그 판의 실험 브랜치에만 있다). 그래서 A3g 사슬의 지연 보정은 시뮬에서 실물과 다르게 일한다. 로봇 한 대, 칸마다 5판이라 1판 차이가 판정을 뒤집는다.

## 3. 지표 (판마다)

예전 기준 3절과 같다. `report.py`의 `legs.csv`와 leg JSON, 장면 폴더 `launch_1.out`의 `aisle_first:` 줄에서 센다.

| 지표 | 뜻 |
|---|---|
| 성공 | Nav2 SUCCEEDED이면서 실제 위치가 goal에서 0.10 m 안 |
| 접촉 | 몸 다각형과 장애물 면 거리 ≤ 0.005 m인 때가 있으면 접촉 판 |
| 구간 시간 | 출발점에서 goal까지 sim 초 |
| 실제 통로 판 | 실제 궤적의 모든 점이 통로 띠(y 0.404~0.754) 안(`truth_in_band`) |
| 실제 넓은 곳 판 | 실제 궤적이 한 번이라도 띠 밖 |
| 판정 못 함 | `truth_in_band`가 빈 값. 통로 · 넓은 곳 어느 쪽에도 세지 않는다 |
| DETOUR 전환 수 | leg JSON `wall_t0`~`wall_t1` 안의 `aisle_first: detour on` 줄 수 |
| 시작 모드 | `wall_t0` 앞 마지막 모드 줄이 `detour on`이면 우회 모드로 시작한 판(통로 판 수에서 뺀다) |
| 10 s 멈춤 | 10 s 동안 실제 위치가 0.05 m보다 덜 움직인 사건 수(`blocked`) |
| 실시간 비 | `rtf` |
| 계획 통로 판 | 참고만(`plan_in_band`) |

- 우회 성공 = 성공 · 실제 넓은 곳 판 · DETOUR ≥ 1 · 그 판 구간에 층 요청 실패 WARN(`aisle_first: ... failed, retrying` 또는 `refused`) 없음.
- 한계: `detour on` 줄은 층 켜기 요청을 보내기 전에 찍힌다. 서비스가 준비되지 않아 요청을 아직 못 보낸 경우는 로그로 가려낼 수 없다(실패 · 거절만 가려낸다).

## 4. 유효 판과 다시 돌기

- 켠 묶음은 `launch_1.out`에 `aisle_first: Rules(...)` 줄이 있어야 한다(노드가 떴다). 없으면 그 묶음을 버리고 원인을 적는다. 끈 묶음에는 그 줄이 없어야 한다.
- 실시간 비 0.9 미만 판은 버리지 않고 표시한다. 한 칸에 0.9 미만 판이 2판 이상이면 그 장면의 끔 · 켬 두 칸을 새 출력 폴더(`aisle_{off,on}_rerun1`)로 한 번 다시 돌고 다시 돈 묶음으로 판정한다. 다시 돈 묶음에서도 그러면 그 칸은 "판정 못 함"이다.
- `scripts/analyze.py`가 위 조건(칸마다 정확히 5판, `Rules` 줄 켬에만, 실시간 비 0.9 미만 판 2판 이상)을 검사해 하나라도 어기면 판정을 "판정 못 함 → 미달(끔)"으로 낸다. 다시 돈 묶음은 `analyze.py <다시 돈 ROOT>`로 따로 센다.
- 같은 실패(Nav2가 안 뜸, bench 도구 실패)가 두 번 나면 그 항목은 멈추고 기록한다. `run_bench.sh`는 Nav2가 안 뜨면 장면마다 한 번 다시 띄운다.

## 5. 문턱

### 5.1 끈 칸(바탕)

- 끈 `f_cart` · `h_block` 각각 성공 ≥ 4/5여야 켠 칸과 견줄 수 있다. 못 채우면 비교 항목(5.2의 3 · 4)은 "판정 못 함"이다. 숫자는 모두 적는다(A3g 카트 장면의 첫 기준선).

### 5.2 켠 칸

1. **`f_cart` 통로 통과**: 성공 ≥ 4/5, 성공이면서 실제 통로 판(시작 모드 우회 판 제외) ≥ 4/5, 접촉 판 0.
2. **`h_block` 막히면 우회**: 성공 ≥ 4/5, 접촉 판 0, 성공 판 모두 우회 성공. 판정 못 함 판은 우회 성공으로 세지 않는다.
3. **우회 비용**: 켠 `h_block` 평균 구간 시간(성공 여부와 상관없이 기록된 모든 판) − 끈 `h_block` 평균 ≤ 15 s.
4. **통로 비용**: 켠 `f_cart` 평균 구간 시간 − 끈 `f_cart` 평균 ≤ 15 s(막히지 않은 통로에서 켬이 치르는 값).
5. **오감**: DETOUR 전환 ≥ 3인 판이 켠 칸마다 1판 이하.
6. **10 s 멈춤**: 판정에 넣지 않고 단서로 적는다(우회는 5 s 멈춤 뒤에 시작하므로 `h_block`에서 생길 수 있다). 멈춘 자리와 모드를 적는다.

### 5.3 내일 실물 판정

- **통과(내일 `AISLE_FIRST=1` 켬)**: 5.1 바탕 성립 ∧ 5.2의 1~5 모두 채움.
- **미달(끔)**: 하나라도 못 채우거나 판정 못 함. 못 채운 항목과 숫자를 까닭으로 적는다.
- 안전 검사는 풀지 않는다. 판정이 통과여도 실물에 켤지는 최종으로 사용자가 정한다(이 판은 근거를 낸다).

## 6. 결과와 판정

### 6.1 판정: **통과 → 내일(12-15) 운반 로봇 `AISLE_FIRST=1` 켬**

- 5.1 바탕 성립(끈 `f_cart` 5/5, 끈 `h_block` 5/5), 4절 유효성 성립(칸마다 5판, `Rules` 줄은 켠 묶음에만 장면마다 1줄, 실시간 비 최솟값 1.000), 5.2의 1~5 모두 채움.
  1. `f_cart` 통로 통과: 성공 5/5, 성공이면서 실제 통로 판 5/5, 접촉 0. 켠 칸에서 DETOUR 전환 0번(카트 남쪽 틈을 층 없이 그대로 지남).
  2. `h_block` 막히면 우회: 성공 5/5, 접촉 0, 우회 성공 5/5(모두 DETOUR ≥ 1, 넓은 곳, 층 요청 실패 WARN 0).
  3. 우회 비용: 켠 `h_block` 평균 38.98 s − 끈 29.29 s = **+9.68 s**(≤ 15 s). 예전 RPP 판(15.38 s, 문턱 넘음)보다 작다.
  4. 통로 비용: 켠 `f_cart` 13.60 s − 끈 13.84 s = **−0.24 s**.
  5. 오감: DETOUR ≥ 3 판 0.
- 단서(판정에 넣지 않음):
  - **10 s 멈춤**: 켠 `h_block` 4/5판(사건 4), 끈 `h_block` 1/5판. 켠 판의 `detour on`은 모두 카트 앞(x 0.59~0.64, y 0.57~0.59)에서 "5 s 진척 없음"으로 났다. 멈춘 자리 자체는 이 셈이 따로 내지 않는다(추측: 우회 전 5 s 서 있음과 그 뒤 재계획 · 회전이 10 s 창에 겹침). 실물에서도 막힌 통로 앞에서 몇 초 서 있다가 돌아갈 것으로 본다.
  - `h_block` r4는 goal 바로 앞(1.68, 0.53)에서 둘째 `detour on`이 났다(A3g가 goal 앞에서 5 s 넘게 0.05 m 못 움직임 → 층 켬). 판은 그대로 성공했다.
  - 출발점으로 돌아가는 구간(재지 않음)에서도 카트 옆(≈ 1.05~1.11, 0.52~0.57)에서 우회가 났다. 끝나면 다시 통로 모드로 돌아갔다.
  - 칸마다 5판이라 1판 차이가 판정을 뒤집을 수 있다. 시뮬에는 A3g 명령 응답 모형이 없다(2절 한계). 실물에 켤지는 사용자가 마지막으로 정한다.

### 6.2 칸 표 (`scripts/analyze.py` → `out/cells.md`)

| 칸 | 장면 | 판 | 성공 | 실제 통로 판(성공) | 실제 넓은 곳 판 | 판정 못 함 | 계획 통로 판(참고) | DETOUR ≥ 1 | DETOUR ≥ 3 | 우회 성공 | 접촉 판 | 10 s 멈춤 판(사건) | 시간 평균 s(모든 판) | 시간 평균 ± sd s(성공) | 몸 여유 최솟값 m | 실시간 비 < 0.9 판(최솟값) | 시작 모드 우회 | Rules 줄 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| aisle_off | `f_cart` | 5 | 5/5 | 5 | 0 | 0 | 4 | 0 | 0 | 0 | 0 | 0 (0) | 13.84 | 13.84 ± 0.53 | 0.023 | 0 (1.000) | 0 | 0 |
| aisle_off | `h_block` | 5 | 5/5 | 0 | 5 | 0 | 0 | 0 | 0 | 0 | 0 | 1 (1) | 29.29 | 29.29 ± 5.80 | 0.029 | 0 (1.000) | 0 | 0 |
| aisle_on | `f_cart` | 5 | 5/5 | 5 | 0 | 0 | 5 | 0 | 0 | 0 | 0 | 0 (0) | 13.60 | 13.60 ± 0.54 | 0.017 | 0 (1.000) | 0 | 1 |
| aisle_on | `h_block` | 5 | 5/5 | 0 | 5 | 0 | 0 | 5 | 0 | 5 | 0 | 4 (4) | 38.98 | 38.98 ± 3.42 | 0.054 | 0 (1.000) | 0 | 1 |

- 판별 줄: `out/legs.txt`, 판정 셈: `out/verdict.txt`, 원 기록 사본: `raw/`(`report.py`의 `legs.csv`, `runs.txt`, `commits.txt`).

```
4절 유효성: True
5.1 바탕(끈 칸 성공 ≥ 4/5 둘 다): True
1 f_cart 통로 통과: True
2 h_block 막히면 우회: True
3 우회 비용 38.98 - 29.29 = +9.68 s (≤ 15): True
4 통로 비용 13.60 - 13.84 = -0.24 s (≤ 15): True
5 오감(DETOUR ≥ 3 판 ≤ 1, 켠 칸마다): True
층 요청 실패 WARN(켠 칸 판 수): 0
판정: 통과(켬)
```

### 6.3 판 조건 기록

- 판 HEAD `21ae1ec33`(판 전 기준 커밋, 20:47:46), 판 20:48:19 ~ 21:08:15(`raw/commits.txt`, bench rc 0). 셈 스크립트 고침 `e671284a8`(Codex 지적, 20:49:34)은 결과를 보기 전에 커밋했고 `results/` 안만 바꿨다(판에 쓴 코드는 같다).
- 장면마다 `run_bench.sh` 끝 줄: 끔 `f_cart` 5/5 · `h_block` 5/5, 켬 `f_cart` 5/5 · `h_block` 5/5(`raw/*_runs.txt`). Nav2 다시 띄우기 0번.
- Gazebo는 `nvidia-smi pmon`에서 `arena_v7.sdf`가 G(그래픽) 프로세스로 GPU에 올라간 것을 확인했다. 도메인 61, 무거운 잠금 `flock ~/ros2camp/.heavy_run.lock` 아래.
- 판 뒤 `BENCH_RUN` · `GZ_PARTITION=nav_bench_*` 환경을 가진 내 프로세스는 0개였다(`run_bench.sh`가 pid로 내림).

## 7. 로봇 배포 묶음에 들어갈 로봇 쪽 바뀐 파일 (바탕 55eb0192e 대비)

- 새 패키지 `pode/pode_aisle_first/`(전부: `package.xml`, `setup.py`, `setup.cfg`, `resource/`, `pode_aisle_first/{__init__,node,rules}.py`, `test/`, `README.md`). 로봇에서 `colcon build --packages-select pode_aisle_first` 필요.
- `pode/pode_nav_config/launch/nav2.launch.py`(`aisle_first` 인자 · 노드), `pode/pode_nav_config/launch/pode_nav_params.py`(`with_aisle_first`), `pode/pode_nav_config/package.xml`(exec_depend `pode_aisle_first`). pode_nav_config 다시 빌드.
- `tools/real_pode/start.sh`(`AISLE_FIRST=1|0`), `tools/real_pode/real_pode.launch.py`(`aisle_first` 인자 → nav2), `tools/real_pode/deploy.sh`(패키지 목록에 `pode/pode_aisle_first`), `tools/real_pode/README.md`.
- 켜는 법: 운반 로봇만 `AISLE_FIRST=1 NAV_CTL=a3g start.sh ...`(키트 스위치는 다른 갈래의 `robots.sh`가 붙인다). 비우거나 0이면 지금과 같다.

## 8. 판 뒤 코드 고침 (Codex 지적 1)

- 판 뒤에 `pode_aisle_first/node.py`에 요청 응답 시간 한도(`request_timeout_s` 2.0 s, 넘으면 WARN 뒤 다시 냄)를 더했다. 응답이 유실되면 그 뒤 층 끄기 요청을 영영 못 내던 결함이다. 판(커밋 `21ae1ec33`의 코드)에서는 층 요청 실패 · 거절 WARN이 0번이라 이 길을 타지 않았다. 그래서 위 판정은 고친 코드에도 그대로 둔다(정상 길은 바뀌지 않음, 단위 시험 35개 통과). 배포는 고친 코드로 한다.
