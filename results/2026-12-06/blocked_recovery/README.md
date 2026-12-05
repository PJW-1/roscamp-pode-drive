# 막힘 복구: 기다림 → 짧은 후진 → 다시 계획 (G13, 2026-12-06)

브랜치 `feat/blocked-recovery-2026-12-06`(바탕 `origin/main` b5b850d8). **기본 꺼짐**이다. 끄면 트리 파일, 노드 파라미터, 보고가 main과 똑같다.
Gazebo와 실물은 돌리지 않았다. 이 문서 6절은 메인 세션이 Gazebo에서 확인할 방법이고, 판정 기준은 돌리기 전에 메인 세션이 정한다.

## 1. 한 일

- `pode_nav_config`: launch 인자 `blocked_recovery`(기본 `false`)를 켜면 Nav2 goal(NavigateToPose) 행동 트리의 사본을 만들어, 복구 `RoundRobin`의 `Wait` 뒤에 `BackUp`을 하나 더한다. 트리는 실패할 때마다 복구를 하나씩 돌리므로 순서가 "지도 지우기 → 기다림 → 후진 → 지도 지우기 → 기다림 → 후진"이 되고, 복구 하나가 끝날 때마다 `PipelineSequence`가 다시 계획한다. 이것이 "기다림 → 짧은 후진 → 다시 계획"이다. [확정: `test_nav_config.py`의 트리 시험]
- `pode_fsm`: 파라미터 `blocked_recovery`(기본 `false`)를 켜면 Nav2 goal 주행 중 로봇이 뒤로 움직이는 동안(odom 앞 속도 < −`stopped_speed_mps` 0.02 m/s, pode_fsm 자신의 교착 처리가 아닐 때) `state=RECOVERING`, `local_yield=backup`으로 알린다. 관제는 지금 규칙대로 `LOCAL_YIELD`(INFO, detail `backup`)를 남기고 그동안 멈춤 감시를 쉰다. 숨은 움직임이 없게 하려는 것이다. [확정: `test_blocked_recovery.py`]
- `fleet_gz_sim` `one_pode.launch.py`: 인자 `blocked_recovery`(기본 `false`)가 위 두 곳에 함께 간다. 그래서 `tools/nav_bench/run_bench.sh`에 `BENCH_LAUNCH_ARGS="blocked_recovery:=true"`만 주면 켜진다. [확정: `test_one_pode_wiring.py`]

## 2. 왜 행동 트리에 넣었나

- 계획(G13)이 "behaviour tree"를 적었고, 확인할 장면 셋(`f_cart`, `h_block`, `e3_box`)이 모두 `tools/nav_bench`의 장면이다. nav_bench는 `fsm:=false`로 띄우고 NavigateToPose를 직접 보낸다(`run_bench.sh`, `bench_node.py`). pode_fsm 안에 넣으면 이 장면들로는 확인할 수 없다. [확정]
- R14(관제 모르게 하는 Nav2 복구 금지)는 `follow_path`에 대한 규칙이다. `follow_path`는 pode_fsm이 controller_server의 FollowPath를 직접 부르고 행동 트리를 거치지 않으므로, 트리를 바꿔도 `follow_path`의 움직임은 바뀌지 않는다. [확정: `nav2.launch.py`는 트리를 bt_navigator의 `default_nav_to_pose_bt_xml`에만 준다]
- "뒤가 비었을 때만 후진"은 Nav2 BackUp이 이미 한다. behavior_server의 BackUp은 매 주기 `simulate_ahead_time`(2.0 s) 동안 갈 거리(남은 후진 거리까지)를 local costmap 위 발자국으로 미리 보고, 막혔으면 움직이기 전에 실패로 끝난다. 후진 속도 0.05 m/s × 2.0 s = 0.10 m라서 0.10 m 후진은 첫 주기에 끝까지 본다. 그래서 후진 거리 상한을 0.10 m로 두고 넘으면 launch가 뜨지 않게 했다. [확정: 상한과 시험 `test_the_whole_back_up_is_collision_checked_before_the_robot_moves`] [추측: Jazzy `DriveOnHeading::isCollisionFree`가 남은 거리까지만 본다는 것은 Nav2 소스 기억이고 이 PC에서 소스를 다시 보지는 않았다]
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
| `blocked_backup_m` | `nav2.launch.py` 인자 | `0.10` | 후진 거리(m). (0, 0.10] 밖이면 launch가 멈춘다 |
| (고정) 후진 속도 | `pode_nav_params.py` `BLOCKED_BACKUP_MPS` | 0.05 m/s | pode_fsm `reverse_speed_mps`와 같다 |
| (고정) 후진 시간 한도 | 거리 / 속도 + 3.0 s | 5.0 s | pode_fsm `backup_time_allowance_s`와 같다 |
| `blocked_recovery` | `pode_fsm` 파라미터, `pode_fsm.launch.py` 인자 | `false` | 켜면 Nav2 goal 중 뒤로 움직이는 동안 `RECOVERING` · `backup`으로 알린다 |
| `blocked_recovery` | `one_pode.launch.py` 인자 | `false` | 위 둘을 함께 켠다 |

`mppi_timed`와 함께 켜면 두 변경이 같은 사본에 들어간다. `bt_xml`로 트리를 직접 줘도 그 사본에 더한다.

## 6. Gazebo 확인 방법 (메인 세션용)

### 6.1 무엇을 견주나

같은 장면을 끈 판(off)과 켠 판(on)으로 돌린다. Gazebo를 한 번 띄울 때 launch 인자가 정해지므로 off와 on은 다른 묶음(다른 출력 폴더)이다. 컨트롤러는 Nav2 goal 기본인 `FollowPathGoal`(RPP) 하나만 쓴다.

| 장면 | 설정 파일 | 무엇을 보나 |
|---|---|---|
| `f_cart` | `docs/mppi_light_2026-11-27/gz_demo.yaml`(main에 있음) | 통로 안 카트 앞에서 서는 판. 예전 RPP 5판은 모두 성공했지만 판마다 멈춤 13.0 ± 4.1 s, BLOCKED 4번(`docs/rl_tracks_2026-11-26/results/gz_demo_aisle2/rpp/table.md`, 그때는 `aisle_first` 등 조건이 달랐다) |
| `h_block` | 같은 파일 | 통로가 막혀 다른 길로 가야 하는 판. 후진 뒤 다시 계획이 다른 길을 찾는지 |
| `e3_box` | `origin/exp/mppi-0b6-2026-12-03`의 `docs/mppi_sim_tune_2026-12-02/e3_box.yaml`(main에 없음) | 목표 근처 기둥 둘. 뒤나 옆에 물체가 가까울 때 후진이 물체로 가지 않는지 |

- `e3_box` 설정 파일은 main에 없다. `git show origin/exp/mppi-0b6-2026-12-03:docs/mppi_sim_tune_2026-12-02/e3_box.yaml > ~/br_e3_box.yaml`로 꺼낸다. 이 파일의 `legs`, `back_controller` 키는 그 브랜치의 bench_node만 읽는다. main의 bench_node는 `start` → `goal`(to_e3 한 방향)만 돌 것이다. [추측: main bench_node로 이 파일을 돌려 본 적은 없다. `movers.load`가 모르는 키를 거르지 않는 것은 코드로 확인했다]

### 6.2 판 수 (제안)

- 장면마다 off 10판, on 10판(`BENCH_REPEATS=10`). 세 장면 × 2 = 60판, 판마다 길어야 90 s(`leg_timeout_s`)와 출발점 복귀라 Gazebo 6번, 대략 1시간 반이다. [추측: 시간은 계산값]
- 10판은 성공률 차이를 크게만 가린다. 판정은 "on이 off보다 나쁘지 않다"와 "안전 조건 위반 0"을 중심으로 두는 것을 권한다.

### 6.3 명령 (WSL, 이 브랜치를 빌드한 install을 source한 셸)

```bash
cd <이 브랜치 worktree>
# off: main과 같은 트리
BENCH_DOMAIN=<메인 세션 도메인> BENCH_REPEATS=10 BENCH_CONTROLLERS="FollowPathGoal" \
BENCH_CONFIG=$PWD/docs/mppi_light_2026-11-27/gz_demo.yaml \
  tools/nav_bench/run_bench.sh ~/br_off f_cart h_block
# on: 기다림 → 후진 → 다시 계획
BENCH_DOMAIN=<메인 세션 도메인> BENCH_REPEATS=10 BENCH_CONTROLLERS="FollowPathGoal" \
BENCH_LAUNCH_ARGS="blocked_recovery:=true" \
BENCH_CONFIG=$PWD/docs/mppi_light_2026-11-27/gz_demo.yaml \
  tools/nav_bench/run_bench.sh ~/br_on f_cart h_block
# e3_box: 위 두 줄에서 BENCH_CONFIG=~/br_e3_box.yaml, 장면 e3_box, 출력 ~/br_off_e3 · ~/br_on_e3
python3 tools/nav_bench/report.py --config docs/mppi_light_2026-11-27/gz_demo.yaml --legs ~/br_off/legs --out ~/br_off/report
python3 tools/nav_bench/report.py --config docs/mppi_light_2026-11-27/gz_demo.yaml --legs ~/br_on/legs --out ~/br_on/report
```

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

후진은 `report.py`가 따로 세지 않는다. 판 기록 `<OUT>/legs/*.json`의 `cmd`(`[t, vx, wz]`)와 `truth`(`[t, x, y, yaw]`)로 센다:

```python
import glob, json, math
for f in sorted(glob.glob("legs/*.json")):
    r = json.load(open(f)); t0, t1 = r["t_start"], r["t_end"]
    cmd = [c for c in r["cmd"] if t0 <= c[0] <= t1]
    tr = [p for p in r["truth"] if t0 <= p[0] <= t1]
    back_s = sum(b[0] - a[0] for a, b in zip(cmd, cmd[1:]) if a[1] < -0.01)
    # 실제로 뒤로 간 거리: 몸 방향 반대쪽 이동만 더한다
    back_m = sum(max(0.0, -((q[1] - p[1]) * math.cos(p[3]) + (q[2] - p[2]) * math.sin(p[3])))
                 for p, q in zip(tr, tr[1:]))
    print(f, r["status"], f"back {back_s:.1f}s {back_m:.3f}m")
```

- 후진 횟수는 `vx < -0.01`인 명령이 이어진 구간 수다. 트리 구조상 한 판(한 goal)에 많아야 2번, 합 0.20 m여야 한다. 넘으면 결함이다(정해진 상한이므로 판정 후보로 권한다).
- off 판에서는 Nav2 goal 트리가 후진하지 않으므로 `back_s`가 0이어야 한다(RPP는 `allow_reversing: false`). 0이 아니면 다른 원인이므로 따로 본다. [추측: off에서 뒤로 가는 명령이 0인지는 보지 않았다]

### 6.5 판정 기준 후보 (메인 세션이 돌리기 전에 정한다)

1. 안전: on의 `collisions` 합이 0, 그리고 off보다 많지 않다. 후진 구간 안의 몸 최소 거리가 후진 시작 때보다 줄지 않는다(뒤로 물체에 다가가지 않는다).
2. 상한: 판마다 후진 2번 이하, 합 0.20 m 이하(측정 잡음으로 +0.02 m 여유를 둘지는 미리 정한다).
3. 성능: 장면마다 on의 성공 수가 off보다 적지 않다. `f_cart`에서 on의 `stop_s` 평균이 off보다 짧은지(2 SE 밖이어야 "줄었다"고 말한다).
4. `h_block`: on의 성공이 off와 같거나 많고, 시간 초과(90 s)가 늘지 않는다.
5. `e3_box`: 기둥에 닿는 판이 늘지 않는다(1번과 같은 기준).

### 6.6 볼 로그 줄

- `launch_1.out`은 `nav_log_level:=warn`(기본)이라 BackUp의 INFO 줄은 남지 않는다. 뒤가 막혀 후진을 거절하면 behavior_server가 WARN `Collision Ahead - Exiting DriveOnHeading`을 낸다. [추측: 문구는 Nav2 Jazzy 기억이다. 이 줄이 있으면 "뒤가 막혀 후진하지 않음"이 제대로 된 것이다]
- 후진 한 번마다 INFO 줄까지 보고 싶으면 `BENCH_LAUNCH_ARGS="blocked_recovery:=true nav_log_level:=info"`로 한 묶음을 더 돈다. 로그 양이 늘어 시간이 달라질 수 있으므로 판정 묶음과 섞지 않는다.

## 7. 시험 (이 브랜치에서 돌린 것)

- 새 시험은 고치기 전에 먼저 써서 실패를 봤다: `test_nav_config.py`의 새 시험 13개가 `AttributeError`(함수 없음)로 실패, `test_blocked_recovery.py` 9개가 `TypeError`(파라미터 없음)로 실패했다. 고친 뒤 모두 통과했다. [확정]
- 새 시험: `pode/pode_nav_config/test/test_nav_config.py`(트리 구조 · 나머지 그대로 · 충돌 검사 거리 · 값 검사), `test_nav2_launch.py`(기본 끔이면 패키지 파일 그대로, 켜면 고른 트리의 사본, `mppi_timed`와 함께, 잘못된 값 거절), `pode/pode_fsm/test/test_blocked_recovery.py`(끄면 그대로, 켜면 후진 동안만 `RECOVERING` · `backup`, `follow_path` · goal 없음 · pode_fsm 자신의 교착 처리는 바뀌지 않음), `test_launch.py`, `sim/fleet_gz_sim/test/test_one_pode_wiring.py`(두 곳에 함께 감, 오타 거절).

## 8. 검증 기록 (2026-12-06 04시대, WSL, `~/gg_build/w6-recovery`, ROS_DOMAIN_ID 72)

- `colcon build --packages-up-to pode_nav_config pode_fsm fleet_gz_sim`: `Summary: 12 packages finished [3min 15s]`. [확정]
- `colcon test`(세 패키지): pode_fsm `tests="672" failures="0" errors="0" skipped="6"`, fleet_gz_sim `tests="696" failures="0" errors="0"`. [확정]
- pode_nav_config는 colcon test에서 두 시험 파일이 결과 파일을 내지 못했다("The test did not generate a result file"). 같은 install을 source하고 pytest로 직접 돌리면 `test_nav_config.py` `92 passed in 178.33s`, `test_nav2_launch.py` `92 passed in 74.68s`다. 둘 다 `ament_add_pytest_test`의 기본 시간 한도(60 s)를 넘는다. `test_nav_config.py`는 Windows에서 1.6 s라, WSL에서 `/mnt/c` 위 저장소를 `rglob`으로 훑는 시험이 시간을 쓰는 것으로 본다. [확정: 숫자] [추측: 원인과, main에서도 한도를 넘는지는 확인하지 않았다] 시간 한도는 늘리지 않았다.
- Windows `python -m pytest pode/pode_nav_config/test/test_nav_config.py -q`: `91 passed, 1 skipped`(건너뛴 것은 `/opt/ros/jazzy` 트리와 견주는 시험). `pode/pode_fsm/test/test_blocked_recovery.py`: `9 passed`. [확정]

## 9. 남은 것

- Gazebo 확인(6절)은 돌리지 않았다.
- 실물 시작 스크립트(`tools/real_pode/start.sh` 등)에는 인자를 넣지 않았다. 실물에서 켜는 것은 3절 결정 뒤의 일이다.
- 계약 문서(`docs/Pode_계약.md`)와 `docs/STATUS.md`는 고치지 않았다(병합 때 메인 세션 몫).
