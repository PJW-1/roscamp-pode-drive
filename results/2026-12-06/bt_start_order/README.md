# G12 bt_navigator 켜는 순서 고침 (2026-12-06)

## 문제와 원인

- [확정] 실물에서 가끔 bringup이 실패했다. bt_navigator가 activate할 때 행동 트리(`navigate_to_pose_w_replanning_and_recovery_goal_keep.xml`)를 읽고, 트리의 `ComputePathToPose`(`server_name="compute_path_keep"`)를 만들면서 그 action 서버를 `wait_for_service_timeout`(Nav2 기본 1초)만 기다린다. 서버가 없으면 예외가 나고 `Error loading XML file`이 찍히고, bt_navigator activate가 실패해 `lifecycle_manager_navigation`이 "Failed to bring up all requested nodes. Aborting bringup."으로 멈춘다(Jazzy `bt_action_node.hpp` 102~107행, `bt_action_server_impl.hpp` 203행).
- [확정] `compute_path_keep`은 lifecycle이 아닌 rclpy 프로세스 `plan_keep`(`pode_plan_keep`)이 낸다. 옛 `nav2.launch.py`는 이 노드와 Nav2 노드를 동시에 띄우고, 주행 쪽 manager는 autostart로 controller, planner, behavior, bt_navigator를 차례로 켰다. 둘 사이에 순서가 없어서, Pi4에서 rclpy 노드가 늦게 뜨면 bt_navigator가 먼저 켜졌다.

## 고침

- 새 순서가 기본이다(결함 고침). `plan_keep:=true`이고 `autostart:=true`이면 `lifecycle_manager_navigation`은 autostart 없이 뜨고, launch 안의 `StartAfterServer`(`pode/pode_nav_config/launch/start_order.py`)가 `/<ns>/compute_path_keep` action 서버를 본 뒤에 `manage_nodes`로 STARTUP(0)을 보낸다. 위치 쪽(map_server, AMCL)은 전과 같이 바로 뜬다.
- 왜 이 방법인가:
  - Nav2 파라미터(`wait_for_service_timeout`, `bt_loop_duration` 등)와 행동 트리는 바꾸지 않는다. Nav2에는 lifecycle이 아닌 바깥 서버를 기다리는 기능이 없으므로, Nav2가 하는 대로 manager의 `manage_nodes` 서비스로 켠다. 이 방법은 이미 있던 `navigation_delay_s`(늦게 켜기)와 같은 방법이다.
  - manager를 둘로 나누지 않았다. `pode_fsm`과 `tools/avoid_regression.sh`가 `lifecycle_manager_navigation/is_active`로 "Nav2가 켜졌는가"를 본다. bt_navigator만 다른 manager로 옮기면 bt_navigator가 실패해도 `is_active`가 참이 된다.
  - 기다리는 일은 새 프로세스가 아니라 launch 프로세스의 ROS 노드(launch_ros, `LoadComposableNodes`와 같은 방식)로 한다. [확정] Gazebo 세 대는 LOCALHOST DDS 참여자 한도(약 32, `test_launch_wiring.py`의 예산 시험)에 가까워 로봇마다 프로세스를 하나씩 더하지 않았다.
  - [확정] 일을 마치고 끝나는 별도 프로세스였다면 실물 묶음이 함께 내려갔을 것이다. `tools/real_pode/real_pode.launch.py` 156~158행은 프로세스가 하나라도 끝나면 launch 전체를 내린다.
  - 주행 쪽 넷 모두가 서버를 기다린다. [추측] 정상일 때 `plan_keep`은 실물에서도 몇 초 안에 뜨므로 늦어지는 시간은 그만큼이다. WSL에서는 0.5초였다(아래).
- `navigation_delay_s`를 함께 주면 `StartAfterServer`가 그 시간을 먼저 기다린다(STARTUP을 두 번 보내지 않는다).
- `StartAfterServer`는 STARTUP 바로 앞에서 서버를 한 번 더 본다. 그 사이 서버가 내려가면(`plan_keep`은 respawn한다) 다시 기다린다. manager의 답(STARTUP과 RESET)은 시간 상한 없이 같은 요청의 답을 기다리고, 5초마다 `... has not answered after N s, still waiting` 경고를 찍는다(launch를 멈추면 기다림도 끝난다). STARTUP을 다시 보내는 것은 manager가 실패(success=false)로 답했을 때뿐이다. 그때 먼저 RESET(3)을 보내고, RESET이 성공으로 답해야 서버를 다시 기다려 STARTUP을 다시 보낸다. RESET도 실패로 답하면(또는 답 대신 오류가 오면) 더 하지 않고 `... reset failed too: navigation stays off, restart the robot launch` ERROR를 찍는다. 이때 주행 쪽은 꺼진 채이고, 로봇 launch를 다시 띄워야 한다. 한 번 성공하면 STARTUP을 다시 보내지 않는다. [확정] 실패한 bringup 뒤 RESET과 STARTUP을 보내면 실제 Nav2(Jazzy)에서 넷 모두 `active [3]`가 됐다(`wsl/reset_retry.log`, `wsl/reset_check.sh`).
- 서버가 끝내 뜨지 않을 때:
  - 실물(`real_pode.launch.py`)과 한 대 Gazebo(`one_pode.launch.py`): 시간 상한이 없다. 주행 쪽은 켜지지 않은 채 5초마다 `... or .../manage_nodes is not up after N s, ... waits` 경고를 찍고, 위치 쪽만 돈다. pode_fsm은 `LOCALIZING`에 머문다. 옛 순서에서는 이때 bringup이 실패로 끝났다.
  - 세 대 Gazebo(`gz.launch.py`): [확정] `wait_ready`(`fleet_gz_sim/stand_in_node.py` 239~271행, 기본 `timeout_s` 180초)가 세 대 모두 IDLE이 되기를 기다린다. pode_fsm은 주행 쪽이 active가 되어야 IDLE이 된다. 그래서 180초 안에 켜지지 않으면 `robots not IDLE after 180 s`를 찍고, `fleet_gz_sim: 로봇이 IDLE이 되지 않아 끝낸다`와 함께 launch 전체가 끝난다(`fleet:=false`여도 같다). 이 고침은 `wait_ready`를 바꾸지 않았다.

### launch 인자

| 인자 | 기본 | 뜻 |
|---|---|---|
| `bt_after_plan_keep` | `true` | `false`면 예전 순서(manager autostart, 기다리지 않음). `nav2.launch.py`, `tools/real_pode/real_pode.launch.py`, `sim/fleet_gz_sim/launch/one_pode.launch.py`에 있다 |
| `plan_keep_delay_s` | `0` | 시험용. 0보다 크면 `nav2.launch.py`가 띄우는 `plan_keep` 노드를 이만큼(초) 늦게 띄운다(경합 재현). `nav2.launch.py`, `one_pode.launch.py`에 있다. `plan_keep_node:=false`면(Gazebo 세 대는 `sim_stand_in` 안에서 돈다) 아무 일도 하지 않는다 |

## WSL 재현(Gazebo 없음, ROS_DOMAIN_ID 68)

`wsl/repro.sh`로 `nav2.launch.py`(namespace pode1, `use_composition:=true`, 실물 지도 `tools/real_pode/maps/arena_v7_a.yaml`·`arena_v7_fine.yaml`)와 정적 TF 둘(map→odom→base_footprint)만 띄우고 60초 뒤 `ros2 lifecycle get`으로 상태를 읽었다. 기록은 `wsl/*.log`(색 코드를 지움).

| 기록 | 코드와 인자 | 결과 |
|---|---|---|
| `wsl/base_late.log` | 고치기 전 main(b5b850d8). `plan_keep_node:=false`로 띄우고 `plan_keep`은 손으로 40초 뒤 | [확정] `"compute_path_keep" action server not available after waiting for 1.00s`, `Error loading XML file`, `Failed to bring up all requested nodes. Aborting bringup.` bt_navigator `inactive [2]` |
| `wsl/old_late.log` | 고친 코드, `bt_after_plan_keep:=false plan_keep_delay_s:=30` | [확정] 위와 같은 실패. bt_navigator `inactive [2]` |
| `wsl/new_late.log` | 고친 코드, `plan_keep_delay_s:=30`(새 순서 기본) | [확정] 5초마다 기다림 경고, `compute_path_keep is up after 31.7 s`, 그 뒤 `Activating bt_navigator`, `Managed nodes are active`, `startup succeeded`. bt_navigator `active [3]` |
| `wsl/new_default.log` | 고친 코드, 인자 없음 | [확정] `compute_path_keep is up after 0.5 s`, `Managed nodes are active`, bt_navigator `active [3]` |

`check_log.sh --expect 1`의 판정: `base_late` FAIL, `old_late` FAIL, `new_late` PASS, `new_default` PASS.
기록 끝의 SIGSEGV와 heartbeat 오류는 repro.sh가 launch를 SIGINT 뒤 5초 만에 SIGKILL로 끝내서 생긴 것이다. 판정에 쓰는 줄은 모두 그 전에 찍혔다.

## 기록 검사 도구

`check_log.sh [--expect N] [--idle] LOG...`는 실패 표지 여섯(`Error loading XML`, `action server not available after waiting`, `Failed to change state for node: bt_navigator`, `Failed to bring up all requested nodes`, 그리고 `wait_ready`가 찍는 `robots not IDLE after`와 `로봇이 IDLE이 되지 않아 끝낸다`)을 세고, 주행 쪽 manager가 `Managed nodes are active`를 찍은 namespace를 모은다. 표지가 하나라도 있거나 active인 로봇 수가 N보다 적으면 FAIL, 종료 코드 1이다. `--idle`(세 대 cold start용)을 주면 `wait_ready`의 성공 줄 `all robots IDLE`도 있어야 하고, 없으면(판정 전에 잘린 기록 포함) FAIL이다. 시험은 `bash test_check_log.sh`(가짜 기록 여섯 경우). `Managed nodes are active`는 INFO라서 `nav_log_level:=info`로 띄워야 찍힌다(Gazebo 기본 `warn`에서는 실패 표지만 볼 수 있다).

## 본 세션이 할 Gazebo 확인

Gazebo 잠금과 격리(도메인, `require_isolated`)는 본 세션 규칙대로 한다. 기록마다 `check_log.sh`를 돌린다. `C=results/2026-12-06/bt_start_order/check_log.sh`.

1. 예전 순서 + 늦은 길 유지 노드(오류가 나야 한다). 한 대:
   ```bash
   ros2 launch fleet_gz_sim one_pode.launch.py gui:=false rviz:=false nav_log_level:=info \
       bt_after_plan_keep:=false plan_keep_delay_s:=30 2>&1 | tee old_late.log
   # 90초 뒤 Ctrl-C
   bash $C --expect 1 old_late.log   # 기대: FAIL, Error loading XML 1 이상
   ```
2. 새 순서 + 늦은 길 유지 노드(오류가 없어야 한다):
   ```bash
   ros2 launch fleet_gz_sim one_pode.launch.py gui:=false rviz:=false nav_log_level:=info \
       plan_keep_delay_s:=30 2>&1 | tee new_late.log
   # 90초 뒤 Ctrl-C
   bash $C --expect 1 new_late.log   # 기대: PASS, 기록에 "compute_path_keep is up after 3x s"
   ```
3. 새 순서(기본)로 세 대 cold start 5번. 판마다 launch를 끝까지 내리고(남은 프로세스가 없는지 확인) 새로 띄운다:
   ```bash
   for i in 1 2 3 4 5; do
     timeout -s INT 300 ros2 launch fleet_gz_sim gz.launch.py gui:=false rviz:=none \
         nav_log_level:=info fleet:=false 2>&1 | tee cold_$i.log
   done
   bash $C --expect 3 --idle cold_*.log   # 기대: 다섯 판 모두 PASS(bringup 실패 0, all robots IDLE)
   ```
   `fleet:=false`는 관제를 띄우지 않고 로봇 셋이 IDLE이 될 때까지만 본다는 뜻이다. 바깥 시간 300초는 launch를 띄운 때부터 재고, `wait_ready`의 180초는 그 노드가 뜬 때부터 잰다. 바깥 시간을 넉넉히 잡았지만, 혹시 `wait_ready` 판정 전에 기록이 잘려도 `--idle`이 `all robots IDLE` 줄을 요구하므로 그 판은 PASS가 되지 않는다. 세 대가 IDLE이 되지 못한 판은 `wait_ready`의 실패 줄이 남아 FAIL이다. 관제까지 볼 때는 빼도 된다. 세 대의 `compute_path_keep`은 `sim_stand_in`이 내므로 `plan_keep_delay_s`는 쓰지 않는다.
   1번과 2번은 `one_pode.launch.py`라 `wait_ready`가 없다. `plan_keep_delay_s:=30`으로 늦어진 시작도 90초 안에 끝나므로 시간 상한에 걸리지 않는다. WSL에서는 서버가 31.7초에 보였고, 주행 쪽은 그 뒤 약 3초 만에 active가 됐다(`wsl/new_late.log`).
4. 판정: 1번은 실패 표지가 나오고, 2번과 3번의 여섯 기록은 실패 표지 0, `navigation active`가 1대(2번)와 3대(3번)이면 통과다.

## 고침-검토 3회 뒤 남은 지적 (12-06 Codex 3회차, 고치지 않음)

> 12-07 main 병합에서 1 ~ 3을 시험 먼저 고쳤다(`a3be3146` · `568d4d6a`, `docs/merge_2026-12-07.md`). 4 · 5(`check_log.sh`)는 그대로다.

주 세션이 `start_order.py` · `check_log.sh`에서 다섯을 확인했다 [확정]. 고침-검토 3회 한도로 멈추고 사용자 결정으로 넘긴다. 모두 드문 길(서비스 호출 예외, 종료와 응답이 겹침, 도구 인자 잘못)이고, 정상 시작 · 늦은 plan_keep · 실패 응답 · RESET 실패 길은 시험이 덮는다.

1. STARTUP 응답의 `future.result()`가 예외를 내면 명시적 `success=false`와 같이 보고 RESET을 보낸다(`start_order.py:51`). 예외만으로는 manager 쪽 STARTUP이 진행 중인지 · 이미 성공했는지 모르므로, RESET · 다시 STARTUP이 그것과 겹칠 수 있다. 고칠 길: 응답 예외는 "모름"으로 보고 재시도 없이 ERROR로 멈춘다.
2. 종료와 응답 완료가 겹쳐 `future.done()`이 먼저 참이면 `stopped()`를 보지 않고 결과를 처리한다(`start_order.py:42`). STARTUP 실패와 종료가 겹치면 종료 중에 RESET을 보낼 수 있다. 고칠 길: 응답 처리 전과 새 요청 전에 종료를 본다.
3. `call_async()` 자체의 예외는 `try` 밖이라 실패 응답으로 처리되지 않고 작업이 예외로 끝난다(`start_order.py:40`).
4. `check_log.sh --expect`에 값이 없으면 `shift 2`가 실패해 같은 자리를 끝없이 돈다. 숫자 대신 옵션이 오면 로봇 수를 보지 않고 PASS할 수 있다(`check_log.sh:14`). 판정할 때는 README 명령 그대로 `--expect <수>`를 준다.
5. `-r`만 보므로 읽을 수 있는 폴더를 로그로 주면 `grep` · `sed`가 실패해도 기본 옵션에서 PASS가 나올 수 있다(`check_log.sh:33`). 판정할 때는 로그 파일 이름을 그대로 준다.

정할 것: 1 ~ 3을 고칠지(고침-검토 4회째). 새 순서는 결함 고침이라 기본으로 켜져 있으므로, 실물에 배포하기 전에 고치기를 권한다.

## Gazebo 결과 (12-07 03:05 ~ 03:35, 차례 사슬 G12)

**판정: 합격.** 위 "본 세션이 할 Gazebo 확인" 4번 판정(판 전 기준, 이 절 앞 마지막 커밋 `f94bc14a` 12-06 05:27)을 판정 스크립트(gz_queue `job_g12`, 12-06 고침-검토 3회)가 그대로 냈다. 출력 `run_1207/judge.txt`:

```
old_late: check_log FAIL, 'Error loading XML' 1 lines (재현 = FAIL이고 1줄 이상)
new_late: check_log PASS, 'Error loading XML' 0 lines (통과 = PASS이고 0줄)
cold PASS 5/5
== G12: 합격
```

### 판 조건

- 판 코드: `fix/bt-start-order-2026-12-06` = `f94bc14a`(코드 끝 `1f927368`), 빌드 WSL `~/gg_build/w6-btorder`(03:05:31 ~ 03:06:13, 12 패키지, dirty 없음), 도메인 86, 판 폴더 WSL `~/gz_runs/bt_start_order/`.
- 12-07 01:47에 시작한 하나의 차례 사슬(`docs/home-weekend-2026-12-06` 브랜치 `results/2026-12-07/gz_guard/chain_1207.sh`)의 두 번째 일. 판마다 메모리 안전장치가 판 앞 여유 메모리(WSL 15.3 GB · Windows 17 ~ 18 GB)를 확인하고 판 뒤 남은 프로세스를 정리했다. 감시자가 멈춘 판은 없다.
- 판 일곱(벽시계): old_late 03:06:14(90 s), new_late 03:07:46(90 s), cold_1 03:09:19, cold_2 03:14:25, cold_3 03:19:32, cold_4 03:24:39, cold_5 03:29:46(각 300 s). 모두 launch 끝 코드 124(정해 둔 시간 상한으로 끝냄, 판정 스크립트가 0 또는 124를 정상으로 봄).

### 결과 표

| 판 | 무엇 | check_log | `Error loading XML` | 근거 줄(`run_1207/key_lines.txt`) |
|---|---|---|---|---|
| old_late | 예전 순서 + 길 유지 노드 30 s 늦게 | FAIL(재현됨, 기대대로) | 1줄 | pode1 bt_navigator가 BT XML을 읽지 못함 |
| new_late | 새 순서 + 30 s 늦게 | PASS | 0줄 | `/pode1/compute_path_keep is up after 33.3 s, starting /pode1/lifecycle_manager_navigation` |
| cold_1 ~ 5 | 새 순서 기본, 세 대 cold start | PASS 5/5 | 0줄 | 판마다 세 대 `compute_path_keep is up after 1.3 ~ 4.1 s`, `wait_ready: all robots IDLE: ['pode1', 'pode2', 'pode3']` 5판 모두 |

### [확정] / [추측]

- [확정] 예전 순서에서 길 유지 노드가 늦게 뜨면 bt_navigator가 BT XML을 읽지 못하는 경합이 Gazebo에서도 재현됐다(old_late 1줄).
- [확정] 새 순서는 길 유지 노드가 33.3 s 늦게 떠도 그 뒤 주행 쪽을 켰고, `check_log.sh`가 보는 실패 표지(`Error loading XML` 등 여섯 가지)가 없었다(new_late). 그 밖의 오류가 없었는지는 이 검사로 확인하지 않았다. 기본 cold start 다섯 판은 세 대 모두 IDLE까지 갔다.
- [추측] 실물 Pi에서도 같은 순서로 경합이 없어질 것이다. 실물에서는 아직 보지 않았다.

### 못 한 것 · 정할 것

- 못 한 것: 실물 확인. main 병합은 하지 않았다(사용자가 정함).
- 정할 것(사용자): 이 고침(`fix/bt-start-order-2026-12-06`)을 main 병합 후보로 올릴지. 남은 지적 다섯(위 절)은 고치지 않은 채다.
