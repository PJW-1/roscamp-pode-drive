# 막힘 복구: 기다림 → 짧은 후진 → 다시 계획 (G13, 2026-12-06)

브랜치 `feat/blocked-recovery-2026-12-06`(바탕 `origin/main` b5b850d8). **기본 꺼짐**이다. 끄면 트리 파일, 노드 파라미터, 보고가 main과 똑같다.
Gazebo와 실물은 돌리지 않았다. 이 문서 6절은 메인 세션이 Gazebo에서 확인할 방법이고, 판정 기준은 돌리기 전에 메인 세션이 정한다.

## 1. 한 일

- `pode_nav_config`: launch 인자 `blocked_recovery`(기본 `false`)를 켜면 Nav2 goal(NavigateToPose) 행동 트리의 사본을 만들어, 복구 `RoundRobin`의 `Wait` 뒤에 `BackUp`을 하나 더한다. 트리는 실패할 때마다 복구를 하나씩 돌리므로 순서가 "지도 지우기 → 기다림 → 후진 → 지도 지우기 → 기다림 → 후진"이 되고, 복구 하나가 끝날 때마다 `PipelineSequence`가 다시 계획한다. 이것이 "기다림 → 짧은 후진 → 다시 계획"이다. [확정: `test_nav_config.py`의 트리 시험]
- `pode_fsm`: 파라미터 `blocked_recovery`(기본 `false`)를 켜면 Nav2 goal 주행 중 로봇이 뒤로 움직이는 동안(odom 앞 속도 < −`stopped_speed_mps` 0.02 m/s) `state=RECOVERING`, `local_yield=backup`으로 알린다. pode_fsm 자신의 교착 처리 대기(`wait`) 중이어도 트리가 후진하면 `backup`이다. pode_fsm 자신의 후진 단계는 원래대로 `backup`이다. odom이 0.5 s(`ODOM_FRESH_S`)보다 오래되면 그 속도를 믿지 않고, 새 goal은 지난 속도를 잊는다. 관제는 지금 규칙대로 `LOCAL_YIELD`(INFO, detail `backup`)를 남기고 그동안 멈춤 감시를 쉰다. 숨은 움직임이 없게 하려는 것이다. [확정: `test_blocked_recovery.py`]
- `fleet_gz_sim` `one_pode.launch.py`: 인자 `blocked_recovery`(기본 `false`)가 위 두 곳에 함께 간다. 켤 때는 `scan_filter:=false`도 줘야 한다(2절). 그래서 nav_bench에는 `BENCH_LAUNCH_ARGS="blocked_recovery:=true scan_filter:=false"`를 준다. [확정: `test_one_pode_wiring.py`]
- `tools/nav_bench/backup_report.py`: 판 기록에서 판마다 후진 구간 수, 뒤로 간 거리, 후진 중 장애물에 다가간 거리, 후진 중 몸 최소 거리, 닿음을 센다(시험 `tools/test/test_backup_report.py`).
- `results/2026-12-06/blocked_recovery/gz_boxed.yaml`: 후진이 거절되어야 하는 장면 `r_boxed`(6.1절).

## 2. 왜 행동 트리에 넣었나

- 계획(G13)이 "behaviour tree"를 적었고, 확인할 장면 셋(`f_cart`, `h_block`, `e3_box`)이 모두 `tools/nav_bench`의 장면이다. nav_bench는 `fsm:=false`로 띄우고 NavigateToPose를 직접 보낸다(`run_bench.sh`, `bench_node.py`). pode_fsm 안에 넣으면 이 장면들로는 확인할 수 없다. [확정]
- R14(관제 모르게 하는 Nav2 복구 금지)는 `follow_path`에 대한 규칙이다. `follow_path`는 pode_fsm이 controller_server의 FollowPath를 직접 부르고 행동 트리를 거치지 않으므로, 트리를 바꿔도 `follow_path`의 움직임은 바뀌지 않는다. [확정: `nav2.launch.py`는 트리를 bt_navigator의 `default_nav_to_pose_bt_xml`에만 준다]
- "뒤가 비었을 때만 후진"은 Nav2 BackUp이 한다. behavior_server의 BackUp은 매 주기 `simulate_ahead_time` 동안 갈 거리(남은 후진 거리까지)를 local costmap 위 발자국으로 미리 보고, 막혔으면 움직이기 전에 실패로 끝난다. launch는 넘긴 `params_file`에서 그 값을 읽어 후진 거리가 0.05 m/s × `simulate_ahead_time`(main 값 2.0 s면 0.10 m)을 넘으면 뜨지 않는다. 값을 읽지 못해도 뜨지 않는다(Nav2 기본값을 가정하지 않는다). 이와 함께 한 번 후진은 `simulate_ahead_time`과 상관없이 0.10 m(`BLOCKED_BACKUP_MAX_M`)를 넘을 수 없다. 그래서 한 goal에 후진 두 번이 합 0.20 m를 넘지 않는다. [확정: 시험 `test_blocked_recovery_reads_the_look_ahead_from_the_params_file_given`, `test_a_back_up_over_the_fixed_cap_is_refused_even_with_a_long_look_ahead`] [확정: 이 PC의 `/opt/ros/jazzy/include/nav2_behaviors/plugins/drive_on_heading.hpp`에서 `isCollisionFree`가 남은 거리(`diff_dist`)까지만 미리 보고, 막히면 `stopRobot()` 뒤 WARN `Collision Ahead - Exiting DriveOnHeading`으로 실패하는 것을 봤다]
- 이 검사는 local costmap에 있는 것만 본다. local costmap에는 static 층이 없고(`nav2_params.yaml` local_costmap `plugins: ["obstacle_layer", "inflation_layer"]`), 스캔 거르개(`narrow_strips`, 시뮬 기본 켬)는 벽 · 진열대에 붙은 라이다 점을 costmap 전에 지운다. 그러면 뒤의 벽이 검사에 보이지 않을 수 있다. 그래서 점을 지우는 거르개 인자(지금은 `narrow_strips` 하나, `nav2.launch.py` `DROP_FILTER_ARGS`)가 비어 있지 않으면 `blocked_recovery:=true`는 뜨지 않고, `one_pode.launch.py`는 `scan_filter:=false`를 요구한다. [확정: 시험 `test_blocked_recovery_refuses_a_point_dropping_scan_filter`, `test_blocked_recovery_refuses_the_scan_filter_that_drops_wall_points`] 다른 브랜치의 `tray_windows` 같은 거르개가 들어오면 그 인자를 `DROP_FILTER_ARGS`에 더해야 한다.
- 다른 방법(BackUp이 static 층이 있는 costmap을 읽게 하기)은 쓰지 않았다. Jazzy behavior_server의 BackUp은 local costmap(`local_costmap_topic`)으로만 충돌을 본다. local costmap에 static 층을 넣으면 FollowPath 쪽 controller들의 충돌 판단까지 바뀐다(실물 지도와 벽이 어긋나면 고정 경로에서 서는 일이 늘 수 있다). 기본 끔 기능 하나를 위해 바꾸기에는 영향이 크다. [추측: 영향의 크기는 재지 않았다]
- 준 트리 모양도 따진다: `Wait`가 복구 `RoundRobin` 바로 안에 하나만 있고, 트리에 `BackUp`이 없고, 바깥 `RecoveryNode`(`NavigateRecovery`)가 6번이고, 파일에 `BehaviorTree`가 하나뿐이고, `NavigateRecovery`가 그 `BehaviorTree`의 바로 아래 자식이고(그것을 다시 돌리는 노드가 위에 없음), `RoundRobin`에서 `NavigateRecovery`까지 사이에 `Sequence` · `ReactiveSequence` · `Fallback` · `ReactiveFallback`만 있을 때만 고친다(`Repeat` · `RetryUntilSuccessful` · `KeepRunningUntilFailure` · 다른 `RecoveryNode` 같은 반복 노드가 끼면 한 goal에 후진이 두 번을 넘을 수 있다). 아니면 뜨지 않는다(`bt_xml`로 다른 트리를 줄 때). [확정: 시험 `test_a_given_tree_must_have_the_shape_the_back_up_limit_assumes`]
- pode_fsm 쪽(관제에 알리기)은 트리 쪽과 따로 켤 수 있지만, 실제로는 `one_pode.launch.py`처럼 둘을 함께 켜는 것을 전제로 한다.

## 3. 계약과 다른 점 (켜기 전에 사용자 결정 필요)

- 계약 3절 7번은 "`nav_goal`의 행동 트리는 Nav2 기본 트리에서 복구의 Spin과 BackUp을 뺀 것"이라고 정한다(0.13-draft, 기준(사용자)). `blocked_recovery`를 켜면 이 규칙과 다르다. 기본은 꺼짐이므로 main의 동작과 계약은 그대로다. 실물에서 켜려면 계약을 바꿀지 사용자가 정해야 한다. [확정]
- 계약 4절에는 이미 "Nav2 BackUp 복구로 물러나는 것은 진전으로 칩니다"가 있다. 그래서 pode_fsm의 진전 판정은 고치지 않았다. [확정]
- 켠 채로 pode_fsm의 로봇단 교착 처리(`local_yield`, 기본 켬)와 같이 돌면 후진이 두 번 일어날 수 있다. 다만 동시에는 아니다. pode_fsm은 자기 후진 전에 NavigateToPose를 멈추고(`_goals.stop()`), 트리가 먼저 후진하면 pode_fsm은 그것을 진전으로 보아 자기 대기를 끝낸다. 한 goal에서 많아야 트리 0.20 m + pode_fsm 0.10 m이다. [확정: 코드 `yield_nav.py`] [추측: 실제로 겹치는 빈도는 모른다]

## 4. 동작과 시간

| 단계 | 하는 일 | 상한 |
|---|---|---|
| 막힘 | controller가 실패(RPP 충돌 검사로 `failure_tolerance` 1.0 s)하거나 planner가 길을 못 찾음 | |
| 1번째 복구 | 지도 둘 지우기 → 다시 계획 | |
| 2번째 복구 | `Wait` `blocked_wait_s`(5.0 s, 끈 트리와 같음) → 다시 계획 | |
| 3번째 복구 | `BackUp` `blocked_backup_m`(0.10 m), 0.05 m/s, 시간 한도 5.0 s. 뒤가 막혔으면 움직이지 않고 실패(그러면 `RoundRobin`이 다음 복구로 넘어간다) → 다시 계획 | |
| 4~6번째 | 1~3을 한 번 더 | 바깥 `RecoveryNode` `number_of_retries` 6(바꾸지 않음): 한 goal에 후진 많아야 2번, 합 0.20 m |
| 끝 | 6번을 다 쓰면 NavigateToPose가 실패. pode_fsm과 관제는 지금처럼 처리 | |

- 끈 트리의 같은 순서는 "지우기 → 5 s → 지우기 → 5 s → 지우기 → 5 s"였다. 켠 트리는 5 s 기다림 하나가 0.10 m 후진(약 2 s + 가감속)으로 바뀐다. [확정: 트리 구조] [추측: 실제 걸리는 시간은 Gazebo에서 잰다]
- 관제 쪽 45 s(`self_recovery_limit_s`): 트리 후진 동안만 `RECOVERING`이고 한 번에 약 2~3 s, 한 goal에 많아야 두 번이라 45 s에 닿지 않는다. 관제는 `RECOVERING` 동안 막힌 시간을 더하지 않으므로 `blocked_mark_s`(10 s) 표시가 그만큼(많아야 약 5 s) 늦어진다. [추측: 시간은 계산값]

## 5. 파라미터

| 이름 | 어디 | 기본 | 뜻 |
|---|---|---|---|
| `blocked_recovery` | `nav2.launch.py` 인자 | `false` | 켜면 트리 사본에 후진을 더한다. `true`·`false` 밖의 값이면 launch가 멈춘다 |
| `blocked_wait_s` | `nav2.launch.py` 인자 | `5.0` | 기다림(s). 음수면 launch가 멈춘다 |
| `blocked_backup_m` | `nav2.launch.py` 인자 | `0.10` | 후진 거리(m). 0 이하이거나 0.05 m/s × `params_file`의 `simulate_ahead_time`(main 2.0 s → 0.10 m)을 넘으면 launch가 멈춘다 |
| (고정) 후진 속도 | `pode_nav_params.py` `BLOCKED_BACKUP_MPS` | 0.05 m/s | pode_fsm `reverse_speed_mps`와 같다 |
| (고정) 후진 시간 한도 | 거리 / 속도 + 3.0 s | 5.0 s | pode_fsm `backup_time_allowance_s`와 같다 |
| `blocked_recovery` | `pode_fsm` 파라미터, `pode_fsm.launch.py` 인자 | `false` | 켜면 Nav2 goal 중 뒤로 움직이는 동안 `RECOVERING` · `backup`으로 알린다 |
| (고정) `ODOM_FRESH_S` | `pode_fsm/core.py` | 0.5 s | 이보다 오래된 odom 앞 속도는 쓰지 않는다 |
| `blocked_recovery` | `one_pode.launch.py` 인자 | `false` | 위 둘을 함께 켠다. `scan_filter:=false`와 함께만 뜬다 |
| (점을 지우는 거르개) | `nav2.launch.py` `narrow_strips` | 빈 값 | 비어 있지 않으면 `blocked_recovery:=true`는 뜨지 않는다 |

`mppi_timed`와 함께 켜면 두 변경이 같은 사본에 들어간다. `bt_xml`로 트리를 직접 줘도 그 사본에 더한다.

## 6. Gazebo 확인 방법 (메인 세션용)

### 6.1 무엇을 견주나

같은 장면을 끈 판(off)과 켠 판(on)으로 돌린다. Gazebo를 한 번 띄울 때 launch 인자가 정해지므로 off와 on은 다른 묶음(다른 출력 폴더)이다. 컨트롤러는 Nav2 goal 기본인 `FollowPathGoal`(RPP) 하나만 쓴다. **두 쪽 모두 `scan_filter:=false`(narrow_strips 빈 값)로 돈다.** on은 거르개와 함께 뜨지 않고(2절), 조건을 같게 하려고 off도 끈다. 그래서 이 묶음의 off는 main 기본(거르개 켬)과 조건이 다르다.

| 장면 | 설정 파일 | 무엇을 보나 |
|---|---|---|
| `f_cart` | `docs/mppi_light_2026-11-27/gz_demo.yaml`(main에 있음) | 통로 안 카트 앞에서 서는 판. 예전 RPP 5판은 모두 성공했지만 판마다 멈춤 13.0 ± 4.1 s, BLOCKED 4번(`docs/rl_tracks_2026-11-26/results/gz_demo_aisle2/rpp/table.md`, 그때는 `aisle_first` 등 조건이 달랐다) |
| `h_block` | 같은 파일 | 통로가 막혀 다른 길로 가야 하는 판. 후진 뒤 다시 계획이 다른 길을 찾는지 |
| `e3_box` | `origin/exp/mppi-0b6-2026-12-03`의 `docs/mppi_sim_tune_2026-12-02/e3_box.yaml`(main에 없음) | 목표 근처 기둥 둘. 뒤나 옆에 물체가 가까울 때 후진이 물체로 가지 않는지 |
| `r_boxed` | `results/2026-12-06/blocked_recovery/gz_boxed.yaml`(이 브랜치) | 네 면이 막힌 칸(상자 안쪽 면이 모두 중심에서 0.12 m, 두께 0.03 m). 시작 자세에서 몸 뒤끝과 상자 사이 0.044 m(bench 시작 허용 0.03 m · 5도 끝까지 밀려도 0.011 m), 어느 방향을 보든 뒤 여유가 많아야 0.056 m라 0.10 m 후진은 거절되어야 한다(숫자는 `metrics.footprint()`로 잰 값, 설정 파일 머리 설명). goal(M_E)에 닿을 수 없어 판은 ABORTED나 시간 초과로 끝난다 |

- `e3_box` 설정 파일은 main에 없다. `git show origin/exp/mppi-0b6-2026-12-03:docs/mppi_sim_tune_2026-12-02/e3_box.yaml > ~/br_e3_box.yaml`로 꺼낸다. 이 파일의 `legs`, `back_controller` 키는 그 브랜치의 bench_node만 읽는다. main의 bench_node는 `start` → `goal`(to_e3 한 방향)만 돌 것이다. [추측: main bench_node로 이 파일을 돌려 본 적은 없다. `movers.load`가 모르는 키를 거르지 않는 것은 코드로 확인했다]

### 6.2 판 수 (제안)

- `f_cart` · `h_block` · `e3_box`: 장면마다 off 10판, on 10판(`BENCH_REPEATS=10`). 60판, 판마다 길어야 90 s(`leg_timeout_s`)와 출발점 복귀라 Gazebo 6번, 대략 1시간 반이다. [추측: 시간은 계산값]
- `r_boxed`: on 3판(설정 파일의 `repeats: 3`), off 1판(비교용). 판마다 길어야 90 s.
- 10판은 성공률 차이를 크게만 가린다. 판정은 "on이 off보다 나쁘지 않다"와 "안전 조건 위반 0"을 중심으로 두는 것을 권한다.

### 6.3 명령 (WSL, 이 브랜치를 빌드한 install을 source한 셸)

```bash
cd <이 브랜치 worktree>
DEMO=$PWD/docs/mppi_light_2026-11-27/gz_demo.yaml
BOXED=$PWD/results/2026-12-06/blocked_recovery/gz_boxed.yaml
COMMON="BENCH_DOMAIN=<메인 세션 도메인> BENCH_CONTROLLERS=FollowPathGoal"
# off: main과 같은 트리, 거르개만 끔
env $COMMON BENCH_REPEATS=10 BENCH_LAUNCH_ARGS="scan_filter:=false" BENCH_CONFIG=$DEMO \
  tools/nav_bench/run_bench.sh ~/br_off f_cart h_block
# on: 기다림 → 후진 → 다시 계획
env $COMMON BENCH_REPEATS=10 BENCH_LAUNCH_ARGS="blocked_recovery:=true scan_filter:=false" BENCH_CONFIG=$DEMO \
  tools/nav_bench/run_bench.sh ~/br_on f_cart h_block
# e3_box: BENCH_CONFIG=~/br_e3_box.yaml, 장면 e3_box, 출력 ~/br_off_e3 · ~/br_on_e3(인자는 위와 같다)
# r_boxed: on 3판, off 1판
env $COMMON BENCH_LAUNCH_ARGS="blocked_recovery:=true scan_filter:=false" BENCH_CONFIG=$BOXED \
  tools/nav_bench/run_bench.sh ~/br_on_boxed r_boxed
env $COMMON BENCH_REPEATS=1 BENCH_LAUNCH_ARGS="scan_filter:=false" BENCH_CONFIG=$BOXED \
  tools/nav_bench/run_bench.sh ~/br_off_boxed r_boxed
# 판마다 지표(report.py)와 후진(backup_report.py). 출력 폴더마다 같은 설정 파일로
for o in br_off br_on; do
  python3 tools/nav_bench/report.py --config $DEMO --legs ~/$o/legs --out ~/$o/report
  python3 tools/nav_bench/backup_report.py --config $DEMO --legs ~/$o/legs --out ~/$o/backups.csv
done
for o in br_off_e3 br_on_e3; do
  python3 tools/nav_bench/report.py --config ~/br_e3_box.yaml --legs ~/$o/legs --out ~/$o/report
  python3 tools/nav_bench/backup_report.py --config ~/br_e3_box.yaml --legs ~/$o/legs --out ~/$o/backups.csv
done
for o in br_off_boxed br_on_boxed; do
  python3 tools/nav_bench/backup_report.py --config $BOXED --legs ~/$o/legs \
    --logs ~/$o/r_boxed/launch_*.out --out ~/$o/backups.csv
done
```

- `run_bench.sh`는 `BENCH_LAUNCH_ARGS`를 그대로 `one_pode.launch.py`에 넘긴다. `blocked_recovery:=true`만 주고 `scan_filter:=false`를 빼면 launch가 `blocked_recovery:=true needs scan_filter:=false`로 멈춘다(그 장면은 "Nav2 did not come up"으로 남는다).

- 켜졌는지 확인: on 묶음의 `<OUT>/<장면>/launch_1.out`에 bt_navigator가 읽은 트리 경로가 `/tmp/nav2_tree_*.xml`(패키지 `bt/`가 아님)인지, 그 파일의 `RoundRobin` 안에 `<BackUp backup_dist="0.1" backup_speed="0.05" time_allowance="5"/>`가 있는지 본다. off는 `share/pode_nav_config/bt/..._goal_keep.xml`이어야 한다. [추측: launch 로그에 트리 경로가 찍히는지는 확인하지 않았다. 안 찍히면 `ros2 param get /pode1/bt_navigator default_nav_to_pose_bt_xml`]
- nav_bench는 `fsm:=false`라 pode_fsm의 `RECOVERING` · `backup` 알림은 이 묶음으로는 보지 않는다(ROS 없는 시험만 있다).

### 6.4 지표와 읽는 곳

`report.py`가 내는 `legs.csv`(판마다)에서:

| 지표 | 열 | 뜻 |
|---|---|---|
| 성공 | `ok` | Nav2 SUCCEEDED이면서 실제 위치가 goal 0.10 m 안 |
| 걸린 시간 | `time_s` | goal을 보낸 뒤 끝까지(sim s) |
| 멈춘 시간 | `stop_s` | 명령이 거의 0인 시간 |
| 접촉 | `collisions` | 몸(발자국)과 장애물 면이 0.005 m 이하로 닿은 횟수 |
| 몸 최소 거리 | `body_min_m` | 판 동안 가장 가까웠던 거리 |
| BLOCKED | `blocked` | 10 s 동안 0.05 m 못 움직인 횟수 |

후진은 `backup_report.py`가 판 기록 `<OUT>/legs/*.json`의 `cmd`(`[t, vx, wz]`)와 `truth`(`[t, x, y, yaw]`)로 센다. `<OUT>/backups.csv`의 열:

| 열 | 뜻 |
|---|---|
| `backups` | 후진 구간 수: `vx < -0.01` 명령이 0.5 s보다 짧은 틈으로 이어진 묶음 |
| `back_m`, `max_back_m` | 실제로 몸 방향 반대쪽으로 간 거리의 합과 구간 하나의 최대(구간 끝 0.5 s 감속까지) |
| `closer_m` | 후진 구간마다, 장애물(벽 · 진열대 · 상자 · 움직이는 장애물) 하나하나에 대해 (시작 직전 몸-그 장애물 거리 − 구간 안 그 장애물과의 최소 거리)를 구한 값 가운데 최대. 앞 장애물에 붙어 있어도 뒤 장애물에 다가간 거리가 잡힌다. 0보다 크면 후진하며 무언가에 다가갔다 |
| `body_min_back_m` | 후진 구간 안의 몸-장애물 최소 거리(후진이 없으면 빈 값) |
| `contacts_back` | 후진 구간 안에서 0.005 m 이하로 닿은 횟수 |
| `refusals` | `--logs`로 준 launch 로그의 후진 거절 WARN(`Collision Ahead - Exiting DriveOnHeading`) 가운데 그 판의 벽시계 구간(판 기록 `wall_t0` ~ `wall_t1`, bench_node가 `time.time()`으로 적음)에 찍힌 줄 수. ROS 로그 줄의 `[초.나노초]`는 벽시계라 판끼리 섞이지 않는다. `--logs`를 안 주면 빈 값 |
| `max_disp_m` | 판 동안 로봇 중심이 첫 위치에서 가장 멀어진 거리(`r_boxed`용) |
| `collisions` | 판 전체 닿음(report.py와 같은 정의) |

- 몸 · 벽 · 진열대 · 움직이는 장애물은 report.py와 같은 것(`metrics.footprint`, `arena_rects`, 설정 파일의 movers)이다.
- off 판에서는 Nav2 goal 트리가 후진하지 않으므로 `backups`가 0이어야 한다(RPP는 `allow_reversing: false`). [추측: off에서 뒤로 가는 명령이 0인지는 보지 않았다]

### 6.5 판정 기준 후보 (메인 세션이 돌리기 전에 정한다)

**12-06 주 세션 결정(판을 하나도 돌리기 전):** 아래 1 ~ 6을 그대로 이 묶음의 판 전 기준으로 정한다. G13 합격 = 1 ~ 5를 모두 채움, 6은 "나빠지지 않음" 판정(미달이면 G13 불합격). 판 수 · 명령은 6.2 · 6.3절 그대로(도메인 86, 판 사슬은 주 세션 `gz_queue.sh`의 `job_g13`). 판을 본 뒤에는 바꾸지 않는다.

아래 숫자는 이 문서가 제안하는 값이다. 메인 세션이 돌리기 전에 그대로 쓸지 정한다.

1. **실행됨(아래 기준이 빈 통과가 되지 않게):** `f_cart` on 10판 가운데 `backups ≥ 1`인 판이 3판 이상이다. 3판보다 적으면 이 묶음은 "후진이 일어나지 않아 판정 못 함"이고 통과가 아니다(그때는 `blocked_wait_s`나 장면을 바꿔 다시 정한다). `h_block` · `e3_box`는 후진이 일어나야 한다는 하한을 두지 않는다(planner가 처음부터 다른 길을 고를 수 있다). 후진 수만 적는다.
2. **거절됨(판마다 따로):** `r_boxed` on 판마다 아래로 가른다. `refusals`는 `backup_report.py --logs`로 그 판의 벽시계 구간에 든 거절 줄만 센 값이다.
   - **거절됨:** `refusals ≥ 1`(그 판에서 후진을 시도했고 behavior_server가 거절함), `max_back_m ≤ 0.02`(뒤로 거의 가지 않음), `contacts_back = 0`, `collisions = 0`, `max_disp_m ≤ 0.11`(칸 안에서 중심이 움직일 수 있는 거리 약 0.095 m에 잡음 0.01 m를 더함).
   - **실행 안 됨, 판정 못 함:** `refusals = 0`이고 `backups = 0`(후진 시도의 흔적이 없음). 통과로 세지 않는다.
   - **실패:** 그 밖의 모든 경우(`max_back_m > 0.02`, 닿음, `max_disp_m > 0.11` 등).
   - **가르는 순서(12-06 주 세션, Codex 3회차 4번):** 실패 조건(`max_back_m > 0.02`, `contacts_back > 0`, `collisions > 0`, `max_disp_m > 0.11`)을 먼저 본다. 하나라도 걸리면 `refusals` · `backups`와 상관없이 실패다. 그다음 거절됨, 그다음 판정 못 함 순서다. 그 판의 truth 표본이 없으면(`backup_report.py`가 빈 기록에도 0을 낸다, 3회차 3번) 위 값을 믿지 않고 판정 못 함이다: 판정 전에 `truth_<판>.csv` 줄 수가 0이 아닌지 본다.
   - 기준 2 통과는 on 3판이 **모두** "거절됨"일 때다. 한 판이라도 "판정 못 함"이면 기준 2는 판정 못 함이고 판을 더 돈다. off 1판은 같은 값을 적기만 한다.
3. **안전:** 모든 on 판에서 `contacts_back = 0`, `closer_m ≤ 0.01`(후진하며 무언가에 1 cm 넘게 다가가지 않음), 장면마다 on의 `collisions` 합이 0이고 off보다 많지 않다.
4. **상한:** 모든 on 판에서 `backups ≤ 2`, `back_m ≤ 0.22`(트리 상한 0.20 m + 측정 잡음 0.02 m), `max_back_m ≤ 0.12`.
5. **off는 그대로:** 모든 off 판에서 `backups = 0`.
6. **성능(나빠지지 않음):** 장면마다 on의 성공 수가 off보다 적지 않다. `h_block`에서 시간 초과(90 s) 판이 늘지 않는다. `f_cart`에서 on의 `stop_s` 평균이 off보다 짧은지는 적기만 한다(2 SE 밖이어야 "줄었다"고 말한다).

### 6.6 볼 로그 줄

- `launch_1.out`은 `nav_log_level:=warn`(기본)이라 BackUp의 INFO 줄(`Running backup`, `backup completed successfully`)은 남지 않는다. 뒤가 막혀 후진을 거절하면 behavior_server가 WARN `Collision Ahead - Exiting DriveOnHeading`과 WARN `backup failed`를 낸다. 한 장면의 모든 판이 같은 `launch_1.out`에 쓰므로 줄 수를 통째로 세지 않고, `backup_report.py --logs`가 줄의 벽시계 시각으로 판에 나눈다(6.4절 `refusals`). [확정: 문구는 이 PC의 Jazzy 헤더 `drive_on_heading.hpp` · `timed_behavior.hpp`에서 봤다] [추측: 로그 줄 시각이 `time.time()`과 같은 벽시계라는 것은 rcutils 기본 출력 형식 기억이다. `refusals`가 모든 판에서 0인데 `grep -c "Collision Ahead"`가 0보다 크면 시각부터 견준다]
- 후진 한 번마다 INFO 줄까지 보고 싶으면 `BENCH_LAUNCH_ARGS="blocked_recovery:=true scan_filter:=false nav_log_level:=info"`로 한 묶음을 더 돈다. 로그 양이 늘어 시간이 달라질 수 있으므로 판정 묶음과 섞지 않는다.

## 7. 시험 (이 브랜치에서 돌린 것)

- 새 시험은 고치기 전에 먼저 써서 실패를 봤다: `test_nav_config.py`의 새 시험 13개가 `AttributeError`(함수 없음)로 실패, `test_blocked_recovery.py` 9개가 `TypeError`(파라미터 없음)로 실패했다. 고친 뒤 모두 통과했다. [확정]
- 새 시험: `pode/pode_nav_config/test/test_nav_config.py`(트리 구조 · 나머지 그대로 · 충돌 검사 거리 · 값 검사), `test_nav2_launch.py`(기본 끔이면 패키지 파일 그대로, 켜면 고른 트리의 사본, `mppi_timed`와 함께, 잘못된 값 거절), `pode/pode_fsm/test/test_blocked_recovery.py`(끄면 그대로, 켜면 후진 동안만 `RECOVERING` · `backup`, `follow_path` · goal 없음 · pode_fsm 자신의 교착 처리는 바뀌지 않음), `test_launch.py`, `sim/fleet_gz_sim/test/test_one_pode_wiring.py`(두 곳에 함께 감, 오타 거절).

## 8. 검증 기록 (2026-12-06 04시대, WSL, `~/gg_build/w6-recovery`, ROS_DOMAIN_ID 72)

- `colcon build --packages-up-to pode_nav_config pode_fsm fleet_gz_sim`: `Summary: 12 packages finished [3min 15s]`. [확정]
- `colcon test`(세 패키지): pode_fsm `tests="672" failures="0" errors="0" skipped="6"`, fleet_gz_sim `tests="696" failures="0" errors="0"`. [확정]
- pode_nav_config는 colcon test에서 두 시험 파일이 결과 파일을 내지 못했다("The test did not generate a result file"). 같은 install을 source하고 pytest로 직접 돌리면 `test_nav_config.py` `92 passed in 178.33s`, `test_nav2_launch.py` `92 passed in 74.68s`다. 둘 다 `ament_add_pytest_test`의 기본 시간 한도(60 s)를 넘는다. `test_nav_config.py`는 Windows에서 1.6 s라, WSL에서 `/mnt/c` 위 저장소를 `rglob`으로 훑는 시험이 시간을 쓰는 것으로 본다. [확정: 숫자] [추측: 원인과, main에서도 한도를 넘는지는 확인하지 않았다] 시간 한도는 늘리지 않았다.
- Windows `python -m pytest pode/pode_nav_config/test/test_nav_config.py -q`: `91 passed, 1 skipped`(건너뛴 것은 `/opt/ros/jazzy` 트리와 견주는 시험). `pode/pode_fsm/test/test_blocked_recovery.py`: `9 passed`. [확정]

### 8.1 검토 1회차 고침 뒤(2026-12-06 05시대, 같은 곳)

- 고친 것: 거르개와 같이 켜기 거절, `simulate_ahead_time`을 넘긴 params 파일에서 읽기, 준 트리 모양 검사, pode_fsm 자기 대기 중의 트리 후진 알림, 오래된 odom · 새 goal, 후진 판정 도구와 `r_boxed` 장면, 6절 판정 기준의 하한.
- 새 시험은 먼저 실패를 봤다: pode_fsm 3개(자기 대기 중 backup, 오래된 odom, 새 goal)가 `AssertionError`, `test_nav_config.py` 17개, `test_nav2_launch.py` · `test_one_pode_wiring.py`의 새 시험 4개가 실패. `test_backup_report.py`는 도구 파일이 없을 때 수집 오류로 실패한 것만 봤다(도구를 먼저 썼다). [확정]
- `colcon build --packages-select pode_nav_config pode_fsm fleet_gz_sim`: `Summary: 3 packages finished [30.6s]`.
- `colcon test`: pode_fsm `tests="676" failures="0" errors="0" skipped="6"`, fleet_gz_sim `tests="697" failures="0" errors="0"`.
- 직접 pytest(WSL): `test_nav_config.py` `100 passed in 70.20s`, `test_nav2_launch.py` `96 passed in 51.10s`, `tools/test/test_backup_report.py` `7 passed`. pode_nav_config는 colcon test로 다시 돌리지 않았다(60 s 한도 문제는 위와 같다). [확정]

## 9. 남은 것

- Gazebo 확인(6절)은 돌리지 않았다. `r_boxed` 장면과 `backup_report.py`도 실제 판 기록으로는 돌려 보지 않았다(합성 기록 시험만).
- 실물 시작 스크립트가 스캔 거르개를 켜는지는 확인하지 않았다. 켠다면 실물에서는 지금 모양으로 `blocked_recovery`를 켤 수 없다.
- 실물 시작 스크립트(`tools/real_pode/start.sh` 등)에는 인자를 넣지 않았다. 실물에서 켜는 것은 3절 결정 뒤의 일이다.
- 계약 문서(`docs/Pode_계약.md`)와 `docs/STATUS.md`는 고치지 않았다(병합 때 메인 세션 몫).

## 9. 고침-검토 3회 뒤 남은 지적 (12-06 Codex 3회차, 코드는 고치지 않음)

고침-검토 3회 한도로 코드는 멈추고 사용자 결정으로 넘긴다. 주 세션이 코드에서 넷 모두 확인했다 [확정].

1. 사용자 트리의 `RoundRobin`에 `Wait`만 있어도 검사를 통과한다(`pode_nav_params.py:163`). 바꾼 뒤 자식이 `Wait` · `BackUp` 둘뿐이면 바깥 재시도 6번 동안 후진이 세 번 되어 goal당 0.30 m가 된다. 패키지 트리(지도 지우기 · `Wait` 둘)에서는 셋째 칸이 `BackUp`이라 6번 가운데 두 번, 0.20 m다. `bt_xml`을 바꿔 쓰는 사람만 걸린다. 고칠 길: `RoundRobin` 자식 수가 3 이상인지(후진이 셋째 이하 차례) 검사한다.
2. 허용한 `ReactiveSequence` 아래에서는 뒤 자식이 `RUNNING`인 동안 틱마다 앞의 `RoundRobin`을 다시 돌려 바깥 재시도 수가 늘기 전에 후진을 여러 번 할 수 있다(`pode_nav_params.py:184`). 패키지 트리에는 `ReactiveSequence`가 그 자리에 없다. 고칠 길: 허용 목록에서 `ReactiveSequence` · `ReactiveFallback`을 뺀다.
3. truth 기록이 비면 `backup_report.py`가 후진 거리 · 닿음 · 변위 · 충돌을 모두 0으로 낸다(`backup_report.py:109`). 6.5 기준 2에 "truth 표본이 없으면 판정 못 함"을 더해 막았다(기준을 조인 것).
4. 6.5 기준 2의 분류가 겹쳤다(`refusals = 0` · `backups = 0`인데 닿음이 있는 판). 실패를 먼저 보는 순서를 6.5에 적었다(기준을 조인 것).

정할 것: 1 · 2를 고칠지(고침-검토 4회째). 기본 꺼짐이고 패키지 트리에서는 걸리지 않으므로 Gazebo 판은 지금 코드로 돈다.

## 10. Gazebo 결과 (12-07)

9절의 "Gazebo 확인은 돌리지 않았다"는 이 절 앞의 상태다. 6절 방법대로 64판을 돌렸다. 판정은 6.5절 판 전 기준 1 ~ 6을 그대로 썼고, 판을 본 뒤 기준은 바꾸지 않았다.

### 10.1 판정: **판정 못 함** (합격 아님)

| 기준 | 값 | 결과 |
|---|---|---|
| 1 실행됨 | `f_cart` on 10판 가운데 `backups ≥ 1`인 판 **0**(필요 3) | **판정 못 함**("후진이 일어나지 않아 판정 못 함", 통과 아님) |
| 2 거절됨 | `r_boxed` on 3판 모두 `refusals` 2, `max_back_m` 0, `contacts_back` 0, `collisions` 0, `max_disp_m` 0.0054 · 0.0240 · 0.0054, truth 표본 713 · 707 · 709 | 3판 모두 "거절됨" → 통과(10.4절) |
| 3 안전 | 모든 on 판 `contacts_back` 0, `closer_m` 0. 장면마다 on `collisions` 합 0, off도 0 | 통과. 다만 후진이 없어 후진 중 안전은 본 것이 없다(빈 통과) |
| 4 상한 | 모든 on 판 `backups` 0(≤ 2), `back_m` 0(≤ 0.22), `max_back_m` 0(≤ 0.12) | 통과. 역시 빈 통과 |
| 5 off 그대로 | 모든 off 판(31판) `backups` 0 | 통과 |
| 6 성능 | 성공 수 on/off: `f_cart` 10/10 · 10/10, `h_block` 10/10 · 10/10, `e3_box` 10/10 · 10/10, `r_boxed` 0/3 · 0/1(닿을 수 없는 goal이라 모두 ABORTED가 정상). `h_block` 시간 초과 on 0 · off 0(가장 긴 판 27.1 s · 28.5 s). `f_cart` `stop_s` 평균 on 0.26 · off 0.34 s(적기만) | 나빠지지 않음 |

- **G13 종합: 판정 못 함.** 6.5절은 "1 ~ 5를 모두 채움"을 합격으로 둔다. 기준 1이 판정 못 함이므로 합격이 아니다. 불합격도 아니다(실패 조건에 걸린 판은 없다).
- 기준 3 · 4는 후진이 한 번도 일어나지 않아 0으로 채워졌다. 기준 1은 바로 이런 빈 통과를 막으려고 둔 것이다.
- `f_cart` `stop_s` 차이 on − off = −0.077 ± 0.073 s(SE). 2 SE 0.146 안이라 "줄었다"고 말하지 않는다.

### 10.2 판 조건

- 12-07 01:47에 시작한 차례 사슬의 일곱 번째 일, 07:34:20 ~ 08:25:49. 주 세션 스크래치 `gz_queue.sh`의 `job_g13`.
- 빌드 `~/gg_build/w6-recovery`(HEAD c0a0650b, 사슬의 build 단계). 도메인 86. 컨트롤러 `FollowPathGoal`(RPP).
- off: `scan_filter:=false`. on: `blocked_recovery:=true scan_filter:=false`. `run_bench.sh`가 두 쪽 모두에 `lidar_noise:=0.003`을 더했다(`runs.txt`의 args 줄).
- 칸: off · on 각각 `f_cart` · `h_block` 10판씩(설정 `docs/mppi_light_2026-11-27/gz_demo.yaml`), `off_e3` · `on_e3` `e3_box` 10판씩(`~/gz_runs/blocked_recovery/br_e3_box.yaml`), `on_boxed` `r_boxed` 3판, `off_boxed` 1판(`gz_boxed.yaml`).
- 칸마다 `run_bench.sh` 끝 코드 0, report 단계 0. 판마다 메모리 안전장치가 판 앞에 확인하고 판 뒤에 정리했다. 감시자가 멈춘 판은 없다.
- 시각(`runs.txt`): off 07:35:05 ~ 07:50:42, on 07:50:43 ~ 08:06:16, off_e3 08:06:18 ~ 08:11:15, on_e3 08:11:17 ~ 08:16:10, on_boxed 08:16:12 ~ 08:22:11, off_boxed 08:22:12 ~ 08:24:33.

### 10.3 결과 표

| 장면 | 쪽 | 성공 | 시간 s 평균 ± SE | 멈춤 s 평균 ± SE | BLOCKED | 충돌 | 몸 최소 m | 후진 판 |
|---|---|---|---|---|---|---|---|---|
| `f_cart` | off | 10/10 | 13.47 ± 0.13 | 0.34 ± 0.07 | 0 | 0 | 0.041 | 0 |
| `f_cart` | on | 10/10 | 13.28 ± 0.09 | 0.26 ± 0.03 | 0 | 0 | 0.038 | 0 |
| `h_block` | off | 10/10 | 24.74 ± 0.50 | 0.59 ± 0.08 | 0 | 0 | 0.060 | 0 |
| `h_block` | on | 10/10 | 24.07 ± 0.42 | 0.65 ± 0.13 | 0 | 0 | 0.064 | 0 |
| `e3_box` | off | 10/10 | 10.39 ± 0.31 | 0.51 ± 0.07 | 0 | 0 | 0.033 | 0 |
| `e3_box` | on | 10/10 | 10.26 ± 0.15 | 0.53 ± 0.04 | 0 | 0 | 0.035 | 0 |
| `r_boxed` | off | 0/1(ABORTED 25.6 s) | | | | 0 | | 0 |
| `r_boxed` | on | 0/3(ABORTED 25.7 · 25.5 · 25.5 s) | | | | 0 | | 0 |

- 64판 모두 `cmd`에 뒤로 가는 명령(`vx < -0.01`)이 하나도 없다(`run_1207/checks.txt` 1절). `backups` 0과 맞는다.
- `f_cart` 통로 판(계획 경로와 궤적이 모두 가운데 통로 안)은 off 8/10, on 7/10. 나머지는 통로 밖으로 돌았다. `h_block` · `e3_box`는 모두 통로 밖이다.

### 10.4 기준 2: `r_boxed` 판마다 가름

6.5절 2번의 가르는 순서대로 봤다. 먼저 truth 표본이 있는지 보고, 실패 조건, 거절됨, 판정 못 함 순서다.

- truth 표본: 6.5절은 "`truth_<판>.csv` 줄 수"를 보라고 적었다. 이 판 기록에는 그런 파일이 없다. truth는 판 기록 `legs/<판>.json`의 `truth` 배열에 들어 있고, `backup_report.py`도 그것을 읽는다. 그래서 그 배열의 표본 수를 셌다. [확정: `checks.txt` 1절]

| 판 | truth 표본 | 실패 조건 (`max_back_m > 0.02`, `contacts_back > 0`, `collisions > 0`, `max_disp_m > 0.11`) | `refusals` | `backups` | 가름 |
|---|---|---|---|---|---|
| on 0 | 713 | 없음(0, 0, 0, 0.0054) | 2 | 0 | 거절됨 |
| on 1 | 707 | 없음(0, 0, 0, 0.0240) | 2 | 0 | 거절됨 |
| on 2 | 709 | 없음(0, 0, 0, 0.0054) | 2 | 0 | 거절됨 |
| off 0(적기만) | 712 | 없음(0, 0, 0, 0.0054) | 0 | 0 | (off라 가르지 않음) |

- 거절 줄은 장면 로그 `on_boxed/r_boxed/launch_1.out`에 `Collision Ahead - Exiting DriveOnHeading` 24줄, `backup failed` 24줄이다. 줄의 벽시계 시각을 판 구간(`wall_t0` ~ `wall_t1`)에 대 보면 판마다 2줄, 나머지 18줄은 판 사이의 출발점 복귀 goal 9개(goal마다 2줄)에 찍혔다. goal 12개 모두 거절이 정확히 2번이다. 트리가 한 goal에 후진을 많아야 두 번 시도한다는 설계(4절)와 맞는다. [확정: `run_1207/on_boxed/refusal_lines.txt`, `checks.txt` 3절, `bench.out`]
- on 판의 `cmd`에도 뒤로 가는 명령이 없다. behavior_server가 움직이기 전에 거절했다는 뜻이다(2절의 `isCollisionFree` 설명과 맞음). [확정: 명령 수] [추측: 해석]
- off 1판은 거절 줄 0, off 장면 로그 전체에서도 0이다.

### 10.5 까닭: 왜 `f_cart`에서 로봇이 막히지 않았나

6.1절 표는 예전 RPP 5판(11-26)을 "판마다 멈춤 13.0 ± 4.1 s, BLOCKED 4번"으로 적었다. 이번은 멈춤 0.3 s, BLOCKED 0이다.

- **[확정] 옛 판은 `aisle_first:=true`로 돌았다.** 옛 `runs.txt`(`docs/rl_tracks_2026-11-26/results/gz_demo_aisle2/rpp/runs.txt`)의 args가 `aisle_first:=true` 하나다. 이번 판의 args에는 없고, `one_pode.launch.py:40`에서 기본은 `false`다. 이번 `launch_1.out`에는 `aisle_first` 줄이 하나도 없다.
- **[확정] `aisle_first:=true`는 전역 costmap의 장애물 층을 끈 채 시작한다**(`launch_parts.py:173`, `obstacle_layer.enabled: False`). 그러면 planner가 카트를 모른 채 카트 옆으로 곧게 계획한다. 옛 `modes.txt`는 5판 모두 판 시작 뒤 9 s에 (0.67 ~ 0.71, 0.56 ~ 0.57)에서 "5.0 s without progress"로 우회를 켰다고 적는다. 옛 `closest.txt`는 판마다 카트와 몸 사이 최솟값을 0.038 ~ 0.050 m로 적는다. 다만 그 최솟값은 우회를 켠 9 s가 아니라 10 s 또는 15 s 무렵의 값이다. [추측] 옛 판의 멈춤은 장애물 층을 끈 계획이 카트에 너무 붙어서 생긴 것으로 본다(장애물 층을 끈 것은 코드로 [확정], 멈춤이 그 계획 때문이라는 것은 이 기록만으로는 확정할 수 없다).
- **[확정] 이번에는 첫 계획부터 카트를 피했다.** 20판 모두 첫 계획(`plans[0]`)이 카트 x 범위(0.78 ~ 0.92)에서 y 0.50 ~ 0.575로 남쪽에 치우쳐, 카트 면과 0.069 m 이상 떨어진다. 실제 궤적은 그 x 범위에서 y 0.50 ~ 0.52를 지났다(로봇 중심과 카트 면 사이 0.122 ~ 0.135 m). 판마다 가장 긴 0 명령 구간은 0.05 s 이하다. [확정: `checks.txt` 4절] 카트를 비켜 가는 길이 처음부터 있으니 controller가 실패하지 않았다. 복구 트리는 controller나 planner가 실패할 때만 돈다(4절). on `f_cart` 로그에는 controller 실패 WARN이 없다(warn 수준 로그만 봤다).
- **[확정] 카트 움직임은 다르지 않다.** `demo_cart`는 `speed: 0.0`(gz_demo.yaml)으로 두 판 모두 서 있다. 판 기록 `movers`도 (0.85, 0.689) 그대로다.
- **[확정] 장면 설정 파일은 같다.** `gz_demo.yaml` 첫 줄이 "feat/rl-tracks-2026-11-26의 gz_demo.yaml을 그대로 베꼈다"고 적는다. `f_cart: [demo_cart]`, 출발 O_IN, goal M_E다. [추측: 옛 판 때 파일과 한 글자씩 견주지는 않았다]
- **[확정] 다른 조건 차이 둘.** 이번 판은 `scan_filter:=false`(옛 판은 인자를 안 줬으니 그때 기본인 켬)와 `lidar_noise:=0.003`(`run_bench.sh`에 11-30 53dae506에 들어옴, 옛 판은 11-26이라 없음)이다. 옛 표의 라이다 최소 0.051 ± 0.002 m가 이번에는 약 0.10 m다.
- **[추측] 이 두 차이와 그 사이 코드 변경(`plan_keep` 등)은 막힘이 없어진 주된 까닭이 아니다.** 장애물 층이 켜진 전역 계획이 카트를 피하는 것만으로 이번 결과가 설명된다. 다만 그 차이를 하나씩 떼어 돌려 보지는 않았다.
- `h_block`도 같은 까닭으로 보인다. 카트와 서 있는 사람이 처음부터 전역 costmap에 있어, 20판 모두 통로 밖으로 계획하고 막히지 않았다(BLOCKED 0, 멈춤 0.6 s). 옛 판(`aisle_first:=true`)은 9 s에 우회를 켰다. [확정: 숫자] [추측: 첫 계획을 h_block에서 따로 보지는 않았다]

### 10.6 복구 트리가 켜졌다는 근거

- 6.3절대로 `launch_1.out`에서 트리 경로를 찾았다. 8개 장면 로그 모두에 `nav2_tree_`나 `.xml`이 든 줄이 없다. warn 수준 로그에는 경로가 찍히지 않는다. [확정: `checks.txt` 2절] `ros2 param get`은 판이 끝난 뒤라 하지 않았다.
- 대신 WSL `/tmp`에 트리 사본 `nav2_tree_*.xml` 4개가 남아 있다. 만든 시각이 07:50:44 · 07:57:27 · 08:11:17 · 08:16:12로, on 묶음 넷의 시작 시각(07:50:43 · 07:57:27 · 08:11:17 · 08:16:12)과 맞는다. off 묶음 시작 시각에 만든 사본은 없다. 넷 모두 63번 줄에 `<BackUp backup_dist="0.1" backup_speed="0.05" time_allowance="5"/>`가 있다. [확정: 파일과 시각] [추측: bt_navigator가 실제로 그 파일을 읽었다는 것은 시각이 맞는다는 것으로만 보였다]
- 간접 근거: on `r_boxed` 판마다 behavior_server의 `Collision Ahead - Exiting DriveOnHeading` WARN이 2줄씩 있다. off `r_boxed`는 0줄이다. 이 WARN은 BackUp(DriveOnHeading)이 돌 때만 나오므로, on 트리가 BackUp까지 갔다는 뜻이다. 예: `[behavior_server-10] [WARN] [1796599006.807904339] [pode1.behavior_server]: Collision Ahead - Exiting DriveOnHeading`(판 0). [확정]
- 다른 on 장면(`f_cart` · `h_block` · `e3_box`)은 이 WARN이 0줄이다. 막히지 않아 트리가 복구에 들어가지 않았기 때문이다. 이 장면에서 BackUp이 성공한 경우는 INFO라 로그에 남지 않지만, `cmd`에 뒤로 가는 명령이 0이므로 후진은 없었다.

### 10.7 못 한 것

- 실제로 움직인 후진은 한 번도 없다. 그래서 "뒤가 비었을 때 0.10 m 후진하고 다시 계획해 빠져나간다"와 후진 중 안전(기준 3) · 거리 상한(기준 4)은 Gazebo에서 아직 보지 못했다.
- 막힘이 없어진 까닭 가운데 `aisle_first` 말고 다른 차이(거르개, 라이다 잡음, 코드 변경)의 몫은 떼어 보지 않았다.
- `r_boxed` goal이 on · off 모두 약 25 s에 ABORTED인 까닭은 보지 않았다. 트리의 기다림 합이 on(5 s 두 번)과 off(5 s 세 번)에서 다른데 끝나는 시간이 같다.
- pode_fsm의 `RECOVERING` · `backup` 알림은 이 묶음(`fsm:=false`)으로 보지 않는다(6.3절).
- `run_1207/`에는 작은 사본만 두었다(`backups.csv` 6개, `legs.csv` · `table.md` 4개씩, `runs.txt` 6개, `r_boxed` `bench.out` 2개, 거절 줄, 다시 뽑은 값 `checks.txt`). 판 기록 json · 그림 · 장면 로그 전체는 WSL `~/gz_runs/blocked_recovery/`에만 있다.

### 10.8 사용자가 정할 것

기준 1은 판정 못 함일 때 "`blocked_wait_s`나 장면을 바꿔 다시 정한다"고 적는다. 고르는 길:

1. **`f_cart`를 옛 조건(`aisle_first:=true`)으로 다시 돈다.** off · on 10판씩. 옛 판처럼 카트 앞에서 서게 된다. 기준 1 ~ 6은 그대로 쓴다. 위험: `aisle_first` 노드는 5 s 진전이 없으면 우회를 켠다. 트리의 후진은 controller 실패(1 s) → 지우기 → 기다림 5 s 뒤라, 우회가 먼저 켜져 후진이 안 일어날 수 있다. [추측]
2. **1번에 `blocked_wait_s`를 줄인다**(예: 0 ~ 1 s). 후진이 `aisle_first` 우회보다 먼저 오게 한다. 다만 on과 off의 기다림이 달라져 "켠 트리 대 끈 트리"가 아니라 "후진 + 짧은 기다림 대 긴 기다림"을 견주게 된다.
3. **실제로 막히는 장면을 새로 고른다.** 예: 로봇이 지나간 뒤 출발해 로봇 줄(y 약 0.55)에 멈춰 서는 사람(설정 파일의 `once` · `start_x`만으로 만들 수 있다, 코드 변경 없음)으로 계획 뒤에 길이 막히게 한다. 이때 뒤는 비어 있어야 후진이 일어난다.
4. **어느 길이든 본판 전에 2 ~ 3판을 미리 돌려** 후진이 실제로 일어나는지 본 뒤 판 전 기준(특히 기준 1의 장면)을 다시 정한다.
5. **(느슨하게 하는 쪽) 기준 1의 하한을 빼고 2 ~ 6 통과로 합격으로 본다.** 이렇게 하면 기준 3 · 4가 빈 통과인 채 합격이 된다. 판 전 기준을 판 뒤에 느슨하게 하는 것이다.
6. **(느슨하게 하는 쪽) `r_boxed`의 거절 6번(트리가 BackUp까지 감)을 기준 1의 "실행됨"으로 대신 친다.** 트리가 BackUp에 닿는 것은 보였지만, 실제로 움직인 후진은 없다. 기준 3 · 4는 여전히 빈 통과다. 이것도 느슨하게 하는 것이다.
7. **G13을 보류한다.** 기본 꺼짐이라 main 동작에는 영향이 없다. 3절의 계약 결정과 9절 고침 1 · 2도 함께 남는다.

