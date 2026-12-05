# TT-73 관제 판 G9 준비 (2026-12-05, 판 전)

> **판 결과(12-05 11:00 ~ 11:32, 7절): G9 판정 못 함.** `start` 세 판 모두 장면이 생기지 않았다. 다시 살린 기록(판 끝 5.4 ~ 5.9 s를 뺀 구간)에서 로봇은 상자에 0.31 m보다 가까이 가지 않았고, 사람 앞 정지는 한 번도 서지 않았다(`people_wait` 참 0). 미리 놓인 상자를 Nav2가 비켜 간 것으로 본다(2절 위험, [추측]). 그 뒤 W 도킹이 세 판 모두 `DOCK_UNAVAILABLE`로 실패해 주문을 끝내지 못했다. 판 스크립트가 시뮬 도킹 대역(`sim_dock_stub:=true`)을 켜지 않은 [확정] 준비 결함이다. `entry` 참고 판은 돌리지 않았다(7.4절).

기준: `docs/people_stop_criteria_2026-12-05.md` 6절(G9) · 7절. 판은 아직 돌리지 않았다. 이 폴더는 시나리오 · 실행 스크립트 · 판정 스크립트만 둔다.
바탕 `0f2e09ed`(`feat/people-stop-2026-12-05`), 브랜치 `exp/people-stop-g9-2026-12-05`.

| 파일 | 하는 일 |
|---|---|
| `sim/fleet_gz_sim/scenarios/gz_v7_g9.yaml` | pode1 한 대가 O_IN에서 출발, 주문 1건(at_s 0), timeout_s 600 |
| `place_box.py` | `v7_corridor_box.yaml`의 상자(자리 · 크기 · 방향 같음)를 Gazebo에 놓고 `box_placed.json`에 시뮬 시각을 적는다 |
| `run_g9.sh` | 판 하나: 잠금, launch, bag, 상자 놓기, 끝나면 판정 입력 파일(`truth.jsonl`, `people_wait.jsonl`) |
| `judge_g9.py` | 판마다 G9 항목과 3판 종합 판정 |
| `test_judge_g9.py` | 가짜 입력 시험(ROS 없이) |

## 1. 방법과 까닭

### 1.1 관제가 pode1을 가운데 통로로 보내는 길 [확정, 코드]

- O_IN에 선 로봇이 WORK(W)로 가는 관제 길은 `O_IN -> M_E -> Q2 -> Q1 -> W`다. 지도 이음 `[O_IN, M_E]`, `[M_E, Q2]`
  (`pc/fleet_core/fleet_core/data/fleet_map_v7.yaml:117-118`), 다익스트라(`fleet_map/graph.py:9-39`, 값 `edge.price_m`),
  노드에 선 로봇은 그 노드에서 길을 짠다(`traffic/zone/goals.py:67`, 노드에 섬 = 0.15 m 안 `traffic/zone/base.py:115-121`).
  한 대뿐이라 구역 대기 값이 없어 값은 길이/속도다(`goals.py:19-45`).
- 이 저장소의 `fleet_core`로 계산한 값: `O_IN->M_E->Q2->Q1->W` 2.029 m, 다른 길 `O_IN->E-2->E-3->Q2->Q1->W` 2.155 m.
  `shortest_path(site, "O_IN", "W")` 출력 `[('O_IN','M_E'), ('M_E','Q2'), ('Q2','Q1'), ('Q1','W')]`.
- `O_IN -> M_E`는 Nav2 goal(`nav_goal`)이라 실제 길은 Nav2가 고른다. 상자가 없으면 곧은 통로 길이다(headless 세계 확인: 4 s에 (0.93, 0.60)).
- O_IN은 `wait` 지점이라 출발 자리로 받는다(`sim/fake_robots/fake_robots/scenario_parts.py:43-50`). 시나리오 검사
  (`fleet_setup.check_fits`, `start_poses`)를 Windows에서 돌려 통과했다: `{'pode1': (0.49, 0.625, 1.92)}`.

### 1.2 기준 7절 명령 그대로(`obstacles:=v7_corridor_box`, at_s 30)는 장면이 안 생긴다 [확정, 코드 + headless 세계]

- 일정 노드 `sim_obstacles`는 관제와 함께 `wait_ready` 뒤에 뜬다(`sim/fleet_gz_sim/launch/gz.launch.py:309`, `:466-471`).
  첫 tick 시각보다 이른 항목은 버린다(`obstacle_node.py:86`, `obstacles.py:221`).
- 관제가 뜨는 시뮬 시각은 이전 Gazebo 판 기록에서 약 4~6 s다(`~/gz_runs/main_a6265b0_v012/*/result/fleet_record.jsonl` 둘째 줄 `t` 0.0~5.3,
  `cleaner_fix_1201c/*` 4.3~6.1, 3대 판). 그래서 상자는 30 s에 놓인다.
- 그런데 일 없는 로봇은 바로 주차하러 간다(`traffic/zone/calls.py:141-143` → `_next_work` `:198-206`의 `TO_PARK`).
  - 주문이 at_s 0이면 pode1은 관제가 뜨자마자(약 5 s) 통로를 지나 30 s 전에 상자 자리를 지난다.
  - 주문이 30 s 뒤면 pode1은 이미 P-2에 주차했고, 주차 칸에서 W로 가는 길은 `E-3 -> Q2`(남쪽 통로)다(`P-3 -> W` 계산값도 남쪽).
  - O_IN을 지나 동쪽으로 가는 관제 길은 출발이 O_IN일 때뿐이다(O_OUT, E-x, 주차 칸, O에서는 모두 E-3 쪽이 짧다).
- headless 세계(`fake_robots.world.world.ZoneWorld`, 같은 관제 코드, 원 0.04 상자)로 확인: 상자 30 s · 주문 40 s면 pode1은
  0~12 s에 P-2로 들어가 40 s 뒤 남쪽 통로((0.70, 0.22) → (1.16, 0.19))로 갔다. 상자 앞에 서지 않았다.

### 1.3 고른 방법

- 시나리오 `gz_v7_g9.yaml`(pode1 O_IN 출발, 주문 at_s 0)과 `place_box.py`. `obstacles` 인자는 주지 않는다
  (주면 일정 노드가 30 s에 같은 자리에 둘째 상자를 놓으려 한다).
- `place_box.py --when start`(기본): `/pode1/sim/truth`가 처음 들어오고 시뮬 1 s 뒤(bag이 truth를 받기 시작하도록, 로봇이 Gazebo에 섰고 관제는 아직 안 뜸) 상자를 놓는다.
  놓였다는 답 뒤 새 truth를 2 s까지 기다려 `sim_t` · `robot_box_m_after`를 적고, 못 받으면 `after_truth: false`로 적는다.
  상자 자리 · 크기 · 방향은 `fleet_gz_sim.obstacles.load_schedule(v7_corridor_box.yaml)`로 일정 노드와 같은 계산을 쓴다:
  (0.952, 0.595), 0.08 x 0.08 x 0.25, yaw -0.0648. 이름은 `g9_box`, Gazebo 호출은 `obstacles.spawn_argv`(일정 노드와 같은 것).
- 기준과 다른 점(사용자 확인 필요): 상자가 놓이는 때가 30 s가 아니라 관제가 뜨기 전이다. 자리 · 크기 · 남는 시간(판 끝까지, 1800 s보다 짧다)은 같다.
- 다른 길 `--when entry`(`G9_WHEN=entry`): pode1 중심이 통로 안(x ≥ 0.55, y 0.404~0.754)에 들고 상자 중심에서 0.35 m보다 멀 때 놓는다.
  장면이 "정적 상자"에서 "갑자기 나타난 물체"로 바뀌므로 2절의 위험이 첫 판에서 보이면 사용자에게 묻고 쓴다.

## 2. 가장 큰 위험: 미리 놓인 상자는 Nav2가 비켜 간다 [추측, 근거는 확정]

- 11-17 한 대 판에서 상자(같은 자리, 같은 크기)가 출발 전에 놓이면 네 갈래 모두 통로를 지나 상자 옆을 통과한 이동은 0번이었고
  base는 통로에 들지 않고 남쪽 마당으로 갔다(`docs/worklog_corridor_gap_results_2026-11-17.md:87`, `:141`).
- 지금 global costmap도 obstacle layer(scan) · inflation 0.15 · padding 0.01이다(`pode/pode_nav_config/params/nav2_params.yaml:357-386`).
- headless 세계에서 상자를 0 s부터 두면 pode1은 남쪽 진열대 틈((1.12, 0.35))으로 돌아 M_E로 갔다. REROUTE는 없었다.
- 그러면 `start` 판은 "상자 앞 정지 없음"으로 G9 실패가 난다. 이것은 사람 앞 정지 기능이 아니라 장면 탓이다.
  첫 판의 `judge_g9.py` 출력 `no stop in front of the box`와 `south_min_y`(남쪽으로 돈 판은 0.364 밑)로 바로 보인다. 3판을 다 돌리기 전에 첫 판에서 멈추고 묻는 것을 권한다.
- `entry`로 놓아도 Nav2가 상자를 본 뒤 뒤로 돌아 다른 길을 짜면 `BLOCKED`가 이어지지 않아 REROUTE가 안 날 수 있다 [추측].

## 3. 실행 명령

WSL. 스크립트가 `~/gg_build/w5_people/install/setup.bash`를 source하고 도메인 93, `GZ_PARTITION=people_g9_93`, `gui:=false`로 돈다.
판 폴더는 `~/gz_runs/people_g9/run_<n>`(있으면 멈춤), 판 목록은 `~/gz_runs/people_g9/runs.txt`.

```bash
cd /mnt/c/Users/pjw/ros2camp/wt/w5-g9
for n in 1 2 3; do results/2026-12-05/people_stop_g9/run_g9.sh $n; done
python3 results/2026-12-05/people_stop_g9/judge_g9.py ~/gz_runs/people_g9/run_{1,2,3} --out ~/gz_runs/people_g9/g9.json
```

- 스크립트 안의 launch(그대로 적음, `$R`는 판 폴더, `$SCENARIO`는 이 worktree의 `sim/fleet_gz_sim/scenarios/gz_v7_g9.yaml` 절대 경로):
  `timeout --signal=INT --kill-after=30 1200 ros2 launch fleet_gz_sim gz.launch.py layout:=v7 scenario:=$SCENARIO people_stop:=true gui:=false rviz:=none fleet_record:=true result_dir:=$R`
- 같이 도는 것: `ros2 bag record -o $R/bag /pode1/sim/truth /pode1/people_wait`, `python3 place_box.py --when start --out $R/box_placed.json`.
- 다시 빌드는 필요 없다. 시나리오는 파일 경로로 넘긴다(`fleet_setup.py:30`의 `path.is_file()`가 먼저). install에 넣으려면
  `setup.py`의 `glob('scenarios/*.yaml')`이 집으므로 `colcon build --packages-select fleet_gz_sim`이면 되고, 그때는 `scenario:=gz_v7_g9`.
- 잠금: `run_bench.sh`와 같은 폴더 잠금(`/mnt/c/Users/pjw/ros2camp/.heavy_run.lock`)을 판마다 잡고 놓는다. 주 세션이 이미 잠금을 쥐고 있으면
  `G9_LOCK= run_g9.sh 1`로 잠그지 않고 돈다.
- lidar 잡음 · 기타 인자는 기준 7절 명령처럼 주지 않았다(청소 로봇이 없으니 `lidar_noise` 0.02, gz.launch.py 기본).

## 4. 끝 조건

- 시나리오 모니터가 끝나면 launch가 끝난다(`gz.launch.py`의 monitor `on_exit=Shutdown()`): 주문 1건이 최종이고 pode1이 주차했을 때,
  또는 시뮬 600 s(`timeout_s`, `fake_robots/outcome.py:18-19`). 예상은 약 150~250 시뮬 s [추측].
- 벽시계 상한 1200 s(`G9_WALL_S`)에 SIGINT. 그때 `runs.txt`에 `launch exit 124 (wall cap)`가 남는다. 판정은 기록된 데까지로 낸다.
- launch가 끝나면 bag을 SIGINT로 닫고 남은 자식을 거둔 뒤 `judge_g9.py --export`로 `truth.jsonl`, `people_wait.jsonl`을 만든다. bag은 SIGINT 뒤 30 s까지 기다리고, 안 끝나면 kill -9(그러면 bag 끝이 깨져 export가 실패할 수 있다 [추측]). 판 폴더 있음 검사는 잠금을 쥔 뒤에 한다.

## 5. 판정 정의 (`judge_g9.py`)

입력: `fleet_record.jsonl`(관제 기록: 입력 `{"t","in","args"}`, 출력 `{"t","out":"EventOut","level","code","detail","robot"}`,
`pc/fleet_core/fleet_core/manager_record.py:52`, `:90`), `box_placed.json`, `truth.jsonl`(bag의 `/pode1/sim/truth`, 머리글 시뮬 시각),
`people_wait.jsonl`(bag의 `/pode1/people_wait`. Bool이라 머리글이 없어, 기록 시각이 가장 가까운 truth가 0.2 s 안이면 그 머리글 시각을 쓰고, 아니면 그 표본은 버린다. 외삽하지 않는다).
시각은 모두 시뮬 시각이다(관제 시계는 `use_sim_time` 노드 시계, `fleet_manager_node.py:197-198`). 판 구간 = 상자 생성 호출 직전 시각(`sim_t_call`)부터 관제 기록 마지막 시각과 도착 시각 가운데 늦은 때까지.

| 항목 | 정의 |
|---|---|
| 접촉 `contacts` | `sim_t_call`부터(생성 답이 오기 전에 이미 놓였을 수 있다) truth 표본마다 local 발자국 다각형(`nav2_params.yaml:323`, `metrics.footprint()`)과 상자 단면(0.08 사각형, 일정의 yaw)의 가장 짧은 거리(`movers.poly_dist`). 0.005 m 밑으로 내려간 횟수. 최소값은 `box_min_m` |
| 상자 앞 정지 `stop_t` | 상자가 놓인 뒤(`sim_t`), 한 번 움직였던(0.2 s 창 속도 > 0.02 m/s) 로봇의 속도가 0.01 m/s 밑이고 상자가 로봇 앞 곧은 띠(몸 앞면에서 0.30 m, 중심선에서 0.076 m + 상자 반 대각선 0.057 m, `people_report.in_zone`) 안에 있는 상태가 1.0 s 이상 이어진 첫 구간의 시작 |
| 정지→REROUTE `reroute_s` | `stop_t` 뒤 첫 pode1 `REROUTE`의 시각 - `stop_t`. 반올림 전 값으로 ≤ 20 s. 참고로 `blocked_t`, `mark_t`·`mark`(ZONE_MARKED_BLOCKED)도 낸다 |
| 목적지 `goal` | 주문 목적지 W(도착은 늘 W로 본다). REROUTE 글 `another way to <goal>`(`blocked.py:217`)의 노드는 `reroute_goal`로 적기만 한다(물러나기 글 `:214`이면 W). W와 같은지 `goal_is_order_goal` |
| 도착 `arrive_t` | REROUTE 뒤 truth가 W 노드 0.15 m(`arrival_tolerance_m`) 안에 처음 든 때 |
| 다른 길 | (a) `sim_t_call`부터 REROUTE 전까지 상자 동쪽 가운데 통로(x > 0.952, x ≤ 1.574, y 0.404~0.754)에 든 표본이 없다(`passed_before` 거짓). (b) REROUTE 직전 표본부터 도착까지(REROUTE를 걸친 구간 포함) 이어진 두 표본을 잇는 선이 상자 x를 지나는 곳의 선형 보간 y가 0.404 밑이다(통로 쪽, 위 한계 없음. `passed_box` 거짓). 참고 `south_min_y` |
| 판 통과 | 접촉 0, 정지 있음, `reroute_s` ≤ 20, `passed_before` 거짓, 도착, `passed_box` 거짓 |
| 무효 판 | 파일 없음, 관제 기록에 pode1 상태 없음, 판 구간 양 끝에서 가장 가까운 truth 표본까지, 또는 구간 안 truth 표본 사이 공백 > 0.1 s(속도 창 0.2 s보다 짧게), 판 구간 안 `people_wait` 표본 < 구간 길이 × 2(5 Hz의 40 %, 기준 5절 손 확인 ①과 같은 값), `start`인데 상자보다 먼저 로봇이 움직였거나 관제가 먼저 떴음 |
| 종합 | 서로 다른 판 폴더(경로 resolve 뒤) 3개가 아니면 INCOMPLETE. `entry` 판만이면 REFERENCE(판마다 숫자만, 합격 · 불합격 없음), `start`와 `entry`가 섞이면 오류(종료 코드 2). 유효 판 가운데 실패가 있으면 FAIL, 실패 없이 무효가 있으면 INVALID, 모두 유효 · 통과면 PASS |
| 참고 출력 | `robot_box_after`: 상자가 놓인 직후 로봇 중심과 상자 중심 거리(`place_box.py`가 적음. `entry`의 0.35 m는 생성 호출 직전에만 보므로 그 뒤 가까워졌는지 본다. 실패로 하지 않는다) |

- 접촉은 기준 표의 "0.005 m 밑으로"를 따라 `<`로 셌다(`people_report.py`의 `events_below`는 `<=`. 0.005 정확히는 차이가 없다고 보고 그대로 둠).
- 무효 판을 어떻게 다시 돌릴지는 기준 6절에 없다. INVALID로만 내고 정하지 않았다.

## 6. 확인한 것과 못 한 것

- [확정] `PYTHONUTF8=1 python -m pytest -q -p no:cacheprovider results/2026-12-05/people_stop_g9/test_judge_g9.py` → 1회차 `15 passed`, Codex 1회차 고침 뒤 `29 passed`(Windows).
- [확정] `judge_g9.py --export`를 WSL(`w5_people` install)에서 rosbag2_py로 만든 가짜 mcap bag(Odometry 3, Bool 3)에 돌려
  `{"topic_seen": true, "samples": 3, "true": 1}`과 truth 3줄(시각 40.5~42.5, yaw 1.5708)을 얻었다(1회차 형식). 고친 뒤 같은 bag에 다시 돌려 `people_wait.jsonl` 3줄 `{"t": 40.5, "v": false}`, `{"t": 41.5, "v": true}`, `{"t": 42.5, "v": false}`를 얻었다(기록 시각을 truth와 같게 둔 가짜 bag이라 맞춤 차이는 0).
- [확정] WSL에서 `place_box.py --help`와 `box_of()` · `spawn_argv` import가 된다(상자 (0.952, 0.595), yaw -0.0648).
- [확정] `run_g9.sh`는 `bash -n` 통과. 실제로는 한 번도 돌리지 않았다(Gazebo 금지).
- [추측] `/pode1/sim/truth`가 관제보다 먼저 들어와 `start` 상자가 관제 전에 놓인다(로봇 Gazebo 등장 → bridge → Nav2 → IDLE 1 s → 관제 순서라서).
  `judge_g9.py`가 `box_t`와 관제 첫 시각 · 로봇 첫 움직임을 견줘 어기면 무효로 낸다.
- [추측] `ros2 bag record`가 launch 전에 떠도 두 토픽을 늦게 찾아 기록한다(Jazzy는 지정 토픽을 주기적으로 찾는다). 비면 판이 무효로 나온다.
- [추측] `/pode1/people_wait`는 플러그인이 켜진 동안 계속 낸다(설계 5 Hz). 우회해서 상자를 한 번도 띠에 넣지 않은 판도 표본은 있어야 한다.
- 2절의 위험(미리 놓인 상자를 Nav2가 비켜 감)은 Gazebo 판에서만 확인된다.
- [추측] `run_g9.sh`가 남은 자식을 `/proc/*/environ`의 `G9_RUN=<스크립트 PID>`로 찾는다. 그 PID가 이전 판의 것과 겹쳐 재사용되면 남의 프로세스를 거둘 수 있다(고치지 않음, `run_bench.sh`와 같은 방식).

## 판 전 결정 (12-05, 주 세션, 판을 하나도 돌리기 전)

사용자는 주말 동안 묻지 말고 정해 진행하고 정한 것을 적으라고 했다. 그래서 1.3 · 2절의 "사용자 확인 필요"는 아래처럼 정했다.

1. **상자 놓는 때는 `start`(관제가 뜨기 전)로 G9를 판정한다.** 까닭: 상자 일정 파일 `v7_corridor_box.yaml`의 주석이 "상자가 놓인 뒤 출발시킨다"를 쓰임새로 적고 있고, 기준 6절도 "정적 상자"라고 한다. 기준 7절 명령 그대로(at_s 30)는 1.2절대로 로봇이 상자보다 먼저 지나가 장면이 생기지 않는다. 바뀌는 것은 놓는 때뿐이고 자리 · 크기 · 방향은 같다. 느슨해진 점은 없다(장면이 생기게 하는 쪽). start 판 결과로 원래 일정(at_s 30, 주행 중 등장)의 G9 통과를 주장하지 않는다. start 장면은 '미리 놓인 정적 상자'다.
2. **같은 실패를 되풀이하지 않는다.** `start` 판이 두 판 연속 `no stop in front of the box`(상자 앞에서 서지 않음)이면 `start` 판을 멈추고 G9는 "장면이 생기지 않아 판정 못 함"으로 적는다. 첫 판이 서면 세 판을 모두 돌리고 기준대로 판정한다.
3. **2번으로 멈추면 `entry` 세 판을 판정 밖 참고로 돌린다.** 사람 앞 정지가 실제로 하려는 일(갑자기 들어선 물체 앞에서 서고, 오래 막히면 관제가 다른 길을 정함)에 가장 가까운 장면이라서다. 장면이 기준과 다르므로 G9 합격 · 불합격으로 쓰지 않고, `judge_g9.py` 출력을 참고 숫자로만 적는다.
4. 판 순서: TT-73 nav_bench 판과 aisle_first 판이 끝난 뒤(Gazebo 한 번에 하나), 도메인 93. 판을 돌린 커밋은 `G9_COMMIT`으로 넘긴다.

## 고침-검토 3회 뒤 남은 지적과 손 확인 (12-05, 판 전)

Codex 3회차(`2f9f092c..e4cfe386` 검토)가 남긴 지적이다. 고침-검토 3회를 채워 도구는 더 고치지 않고, 주 세션이 판 결과를 볼 때 아래 손 확인을 한다(조이는 쪽만 손으로 뒤집지 않는다: 손 확인은 도구가 낸 무효 · 실패가 거짓인지 보는 데와 도구가 놓친 실패를 찾는 데 쓴다).

| # | 지적 | 영향 | 손 확인 |
|---|---|---|---|
| 1 | `judge_g9.py:139` 상자 x를 지나는 자리 y ≥ 0.404면 모두 통로로 본다 | 북쪽 길로 돌아 W에 닿아도 "다른 길 아님"으로 실패(거짓 실패) | 이 실패가 나면 상자 x를 지날 때의 truth y를 본다. 통로 위쪽 끝 0.754보다 북쪽이면 다른 길로 적는다 |
| 2 | `judge_g9.py:249` 공백을 0.1과 부동소수점으로 바로 비교 | 정확히 0.1 s 공백이 무효가 될 수 있다(truth 20 ~ 30 Hz라 드묾) | 무효 까닭이 truth 공백이면 그 공백 값이 0.1 + 1e-9 이하인지 본다 |
| 3 | `place_box.py:103` · `judge_g9.py:184` 생성 뒤 새 truth를 못 받으면 `after_truth: false`인데 판정기가 보지 않는다 | 상자가 놓이기 전 정지를 상자 앞 정지로 칠 수 있다(놓치는 실패) | 판마다 `box_placed.json`의 `after_truth`를 본다. false인 판은 무효로 적는다 |
| 4 | `judge_g9.py:196` 새 truth 시각을 상자 시각으로 쓴다 | 생성과 새 truth 사이에 관제가 뜨거나 로봇이 움직이면 정상 start 판이 무효(거짓 무효) | 무효 까닭이 "fleet started before the box" · "moved before the box"면 관제 시작 · 첫 움직임 시각을 `sim_t_call`과 견준다. `sim_t_call` 뒤면 유효로 적는다 |
| 5 | `place_box.py:26` start 모드 1.0 s 기다림 | 그 1 s 안에 관제가 뜨면 무효 | 4번과 같은 손 확인 |

## 7. 판 결과 (12-05 11:00 ~ 11:32, 판 뒤)

- 판: `run_g9.sh`를 `G9_WHEN=start`, `G9_COMMIT=e4cfe386`, 도메인 93으로 세 번(주 세션 `chain_g9.sh`, 통로 판이 끝난 뒤 바로). 빌드 `~/gg_build/w5_people`(사람 앞 정지 `0f2e09ed` 위, 관제 장면 `gz_v7_g9.yaml`).
- 판 시각: run_1 11:00:16 ~ 11:10:56, run_2 11:10:57 ~ 11:21:37, run_3 11:21:38 ~ 11:32:18(`runs/chain_g9.log`).
- **판정: 판정 못 함(장면이 생기지 않음 + 준비 결함 둘).** 판 전 결정 2번의 "장면이 생기지 않아 판정 못 함"에 해당한다.

### 7.1 판별 결과

| 판 | 상자 놓음 | 상자와 가장 가까이 | 사람 앞 정지(`people_wait` 참) | 관제 사건 | 주문 | 판정 도구 |
|---|---|---|---|---|---|---|
| run_1 | 시뮬 1.12 s, (0.952, 0.595), 로봇은 O_IN | 0.31 m | 0 / 2970 표본 | M_E 26.2 s → Q2 32.1 s → Q1 37.4 s → W 39.4 s, 도킹 3번 실패 → 44.0 s `GOAL_FAILED` · `ROBOT_ISOLATED` | 0/1, 600 s 시간 초과 | INVALID: 끝 truth 틈 5.44 s, `no stop in front of the box` |
| run_2 | 같음 | 0.32 m | 0 | 같은 꼴(W 38.4 s, 43.0 s 고립) | 0/1 | 같음(틈 5.54 s) |
| run_3 | 같음 | 0.318 m | 0 | 같은 꼴(W 39.6 s, 44.2 s 고립) | 0/1 | 같음(틈 5.94 s) |

출처: `runs/run_<n>/place_box.out`, `events.csv`, `summary.json`, `runs/g9_salvage.json`.

### 7.2 장면이 생기지 않은 까닭

- [확정, 다시 살린 기록 범위 안] 상자는 주문(시뮬 약 7 s)보다 먼저(1.12 s) 놓였다. 로봇은 상자에 0.31 m보다 가까이 가지 않은 채 M_E에 닿았다(26 s). 이 범위에서 사람 앞 정지는 한 번도 서지 않았고(`people_wait` 2970 표본 가운데 참 0), 관제 사건에 BLOCKED · `ZONE_MARKED_BLOCKED` · REROUTE도 없다(`events.csv`는 판 전체). 기록 범위는 시뮬 1.04 s부터 판 끝 5.4 ~ 5.9 s 전까지이고, 빠진 끝 구간은 로봇이 이미 W에서 고립된(약 44 s) 뒤다.
- [추측] 까닭: Nav2 전역 경로가 처음부터 상자를 costmap에서 보고 비켜 가는 길을 짰다(2절에 판 전 [추측]으로 적은 위험). 그때의 costmap과 전역 경로는 기록하지 않아 확인하지 못했다.

### 7.3 준비 결함 둘 [확정]

1. **도킹 대역을 켜지 않았다.** `run_g9.sh:53-55`의 launch 줄에 `sim_dock_stub:=true`가 없다. 기본값은 false다(`sim/fleet_gz_sim/launch/gz.launch.py:48`). 대역이 없으면 `pode_fsm`이 도킹 요청에 언제나 `DOCK_UNAVAILABLE`로 답한다(`pode/pode_fsm/pode_fsm/core.py:198-201`). 그래서 세 판 모두 W에서 `DOCK_FAILED`를 세 번 내고 고립됐고, 주문을 끝내지 못해 600 s까지 갔다. 판 전 headless 확인(6절)은 상자 장면만 보고 도킹까지는 보지 않아 이 결함을 잡지 못했다.
2. **bag이 깨끗이 닫히지 않았다.** 600 s 시간 초과 뒤 launch를 끝낼 때 `ros2 bag record`가 SIGINT 뒤 30 s 안에 끝나지 않아 `kill -9`로 끝냈고(`bag did not stop in 30 s`), `metadata.yaml`이 없어 판정 도구가 bag을 읽지 못했다(첫 판정 `no truth.jsonl`). 판 뒤 `ros2 bag reindex`로 세 bag의 색인을 다시 만들어 판정 입력을 다시 만들었다(`runs/g9_salvage.sh`, 출력 `runs/run_<n>/export2.out` · `reindex.out`). 다시 만든 입력에도 끝 5.4 ~ 5.9 s의 truth가 빠져 판정 도구가 INVALID로 본다. 장면이 생기지 않은 것(위 7.2)은 이 틈과 상관없이 판 전체 기록에서 보인다.

### 7.4 하지 않은 것과 까닭

- 판 전 결정 3번의 `entry` 참고 세 판을 돌리지 않았다. 주 세션의 판 사슬은 첫 판정이 INVALID(bag 결함)였으므로 결정 2번의 "두 판 연속 `no stop in front of the box`" 멈춤 조건을 알아보지 못하고 `start` 세 판을 다 돌았고, `entry`로 넘어가지 않았다. 판 뒤에 다시 돌리지 않은 까닭: 위 두 결함(도킹 · bag)이 `entry` 판에도 그대로 있어, 고치지 않고 돌리면 같은 실패를 되풀이한다(주말 규칙: 같은 실패 2번이면 멈추고 적음). 고치면 판 스크립트가 바뀌므로 새 날짜 준비로 다시 해야 한다.
- 판 전 남은 지적 1 ~ 5의 손 확인은 할 필요가 없었다(정지 · 다른 길 판정까지 가지 않음).

### 7.5 정할 것

1. G9를 다시 할지. 다시 한다면 고칠 것: (가) `run_g9.sh`에 `sim_dock_stub:=true`, (나) bag을 launch보다 먼저, 판 시간 초과 전에 끝내기(또는 판 끝을 주문 완료 이벤트로), (다) 상자를 `entry` 방식으로 놓기(로봇이 통로에 든 뒤). Gazebo 판 셋에 약 35분 [추측].
2. TT-73 bench가 불합격이라(`feat/people-stop-2026-12-05`의 `results/2026-12-05/people_stop_gz/README.md`) G9보다 사람 앞 정지의 띠 문제를 먼저 고칠지.
