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

(판 뒤에 적는다)
