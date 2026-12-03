# 설계 메모: 취소 직후 새 FollowPath가 Nav2 대기 칸에 남는 명령 유실 (2026-12-03)

- 배경: [`report_2026-12-03_gz_run5_cause.md`](report_2026-12-03_gz_run5_cause.md) 2절. Gazebo 기준 판 run_5에서 청소 로봇이 비킬 목표(goal 81)를 받고도 14.6 s 동안 `cmd_vel`을 내지 않았다. 다음 goal이 올 때 controller가 `Forgot to handle a preemption`을 냈다.
- 사용자 결정(12-03): 고치는 일은 6주차에 한다. 이 메모는 후보와 시험 방법만 적는다. 코드와 기본값은 바꾸지 않았고, 아무것도 돌리지 않았다.
- 다음 Gazebo 진단 판은 `nav_log_level:=info`로 돈다(사용자 결정). 기본값(`warn`)은 그대로 둔다.

## 1. Nav2 판 확인: 고쳐진 판이 없다

| 확인한 것 | 결과 |
|---|---|
| 이 PC에 깔린 판 | `ros-jazzy-nav2-util` · `nav2-controller` 1.3.13. apt 후보는 1.3.14(2026-11-05 빌드) |
| 1.3.13 → 1.3.14 차이 | 커밋 둘(#6455 AMCL `laser_likelihood_max_dist` 검사, #6677 Jazzy backport). `nav2_util`에서 바뀐 파일은 `package.xml`뿐이고 `simple_action_server.hpp`는 그대로다 |
| jazzy 가지 맨 끝 | `nav2_util/include/nav2_util/simple_action_server.hpp`의 마지막 변경은 2025-02-05(`0aee1986`, Jazzy sync 5). 깔린 1.3.13 헤더와 내용이 같다(`diff` 차이 없음) |
| main 가지(다음 배포판) | 파일이 `nav2_ros_common/include/nav2_ros_common/simple_action_server.hpp`로 옮겨졌다(마지막 변경 2026-10-07 `e48c3296`). `handle_accepted`(234~248줄)와 `work()`(268~306줄)의 대기 칸 처리는 1.3.13과 같다 |
| GitHub 이슈 | "Forgot to handle a preemption"으로 찾은 이슈가 없다 |

결론: 2026-12-03 기준 jazzy 배포판에도 main에도 이 구간을 고친 판은 없다. Nav2를 올려서 풀리는 문제가 아니다.

## 2. 1.3.13 코드로 본 취소 + 새 goal의 두 가지 위험

근거는 `nav2_util/simple_action_server.hpp` 1.3.13과 `nav2_controller/src/controller_server.cpp` 1.3.13(태그 원본)이다.

- controller의 취소 처리(`computeControl` 512~519줄): 취소 요청을 보면 `terminate_all()`로 지금 goal과 대기 칸 goal을 **둘 다** 끝낸다. 이어서 `publishZeroVelocity()`로 로봇을 세우고 돌아간다.
- 새 goal 덮어쓰기(`updateGlobalPath` 724~728줄): 매 주기 `isGoalReached()`(536줄)보다 먼저 불린다. 대기 칸에 goal이 있으면 `accept_pending_goal()`로 받아 경로를 바꾼다.
- 작업 스레드(`work()` 239~279줄): 실행 콜백이 돌아오면 잠금을 잡고 대기 칸을 본다. 비었으면 루프를 빠져나와 잠금을 놓고 끝난다.

그래서 로봇이 goal A 취소와 goal B 전송을 거의 동시에 보내면, B가 언제 닿느냐에 따라 셋으로 갈린다.

| B가 닿는 때 | 결과 |
|---|---|
| (1) controller가 A 취소를 처리하기 전 | B는 대기 칸에 들어간다. 그런데 취소 처리의 `terminate_all()`이 B까지 끝낸다(결과 ABORTED, `error_code` 0). **위험 H1:** `pode_fsm`은 `error_code`가 0이면 로그를 남기지 않는다(`action_client.py` `_on_done`) |
| (2) `terminate_all()` 뒤, `work()`가 대기 칸을 보기 전 | B가 대기 칸에서 꺼내져 실행된다. 정상 |
| (3) `work()`가 대기 칸이 빈 것을 보고 잠금을 놓은 뒤, 스레드가 끝나기 전 | `is_running()`이 아직 참이라 B는 대기 칸에 들어간다. 그러나 대기 칸을 다시 볼 스레드가 없다. **위험 H2(run_5):** 다음 goal이 올 때까지 실행되지도 끝나지도 않는다 |

- 노출: 기준 6판에서 같은 로봇에게 `CancelCmd` 뒤 0.2 s 안에 `MoveCmd` · `MoveOrderCmd`가 간 쌍은 청소 로봇 65번, 운반 로봇 2번(pode2)이었다. H2는 그중 1번 보였다. H1은 로그가 없어 셀 수 없다.
- 이 취소는 관제가 보낸 것이다. 관제가 청소 로봇의 지금 goal을 거둘 때(`cleaning.py` `_clean_cancel` → `_cancel_goal`) `CancelCmd`를 보내고, 같은 tick에 새 `MoveCmd`를 보낸다.
- `pode_fsm` 자체는 FollowPath에서 FollowPath로 넘어갈 때 취소를 보내지 않는다(`core.py` 184~185줄: `CancelNav`는 NavigateToPose가 돌고 있을 때만). 관제의 취소를 받으면 `cancel` → `_end_active(stop=True)` → `CancelNav`로 FollowPath 취소를 보내고 끝을 기다리지 않는다.

## 3. 후보

### (가) 로봇 쪽 감시: 보낸 뒤 N s 안에 FollowPath 피드백이 없으면 다시 보내기

- 지금 `FollowPathRunner`(`follow_ros.py`)는 피드백을 받지 않는다. `GoalRunner._send_goal`은 `feedback_callback`을 받을 수 있으므로, seq마다 마지막 피드백 시각을 적게 한다.
- controller는 goal을 실행하는 동안 매 주기(20 Hz, `nav2_params.yaml` `controller_frequency`) 피드백을 낸다. 따라서 수락된 goal이 N s 동안 피드백도 결과도 없으면 실행되지 않는 것으로 본다.
- N은 1.0 s를 제안한다. 근거: 20 주기다. costmap을 기다리는 시간(`costmap_update_timeout` 0.30 s)보다 길고, 관제 `NO_START`(5 s)보다 짧다.
- 그때 같은 남은 경로를 새 seq로 다시 보낸다(`_send_rest`).
  - H2라면 지금 goal도 없고 스레드도 끝난 상태이므로, 새 goal이 대기 칸의 묵은 goal을 끝내고("Forgot to handle a preemption") 바로 실행된다. run_5의 goal 84가 그랬다.
  - 피드백이 1 s 없다는 것만으로 H2라고 단정할 수는 없다. 실행이나 피드백 전달이 늦은 경우에도 다시 보내게 된다. 그때는 지금 goal이 살아 있으므로 다시 보낸 goal은 보통의 덮어쓰기(대기 칸 → 다음 주기 `updateGlobalPath`)로 들어가 해가 작다. 다만 지금 goal이 바로 그 순간 스스로 끝나면 H2 구간에 다시 걸릴 수 있다. 다시 보낸 횟수와 그때 피드백이 늦었던 시간을 기록으로 남긴다.
- 다시 보내기는 goal마다 많아야 2번으로 한다. 그래도 피드백이 없으면 지금처럼 실패로 관제에 알린다.
- 플래그로 넣고 기본은 끈다(예: `follow_feedback_watch_s`, 0이면 끔).
- 한계:
  - H2만 되살린다. H1(새 goal이 취소에 함께 끝남)은 결과가 오므로 지금의 결과 처리로 간다.
  - 다시 보낸 goal도 같은 구간에 걸릴 수 있으므로 횟수 상한이 필요하다.
  - 취소를 기다린 뒤 보내는 것만으로는 H2를 막지 못한다. 취소 결과는 실행 콜백 안(`terminate_all`)에서 나가고, 작업 스레드는 그 뒤에 끝나기 때문이다.

### (나) 취소를 보내지 않고 새 goal로 바로 덮어쓰기

- 관제가 청소 로봇에게 새 `MoveCmd`를 같은 tick에 보낼 때는 그 앞의 `CancelCmd`를 보내지 않는다. 지금 goal 기록 정리(`_clean_cancel`의 놓기 · 번호 지우기)는 그대로 한다.
- 로봇 쪽은 이미 이 길을 쓴다. `pode_fsm` `move()`는 돌던 goal을 `Finish(CANCELED)`로 관제에 알리고, `CancelNav` 없이 새 `SendPath`를 보낸다(`core.py` 184~195줄).
- 1.3.13 코드로 본 이 길:
  - B는 A가 실행 중일 때 닿으므로 대기 칸에 들어간다(`handle_accepted` 205~215줄). controller가 다음 주기의 `updateGlobalPath`에서 받는다. `terminate_all()`이 불리지 않으므로 **H1은 없어진다.**
  - **H2는 줄지만 남는다.** A가 스스로 끝나는 순간에 B가 닿으면 같은 구간에 걸린다. A가 스스로 끝나는 경우는 목표 도착(`isGoalReached` → `succeeded_current`, 620~622줄. 원본에도 `TODO #861 Handle a pending preemption`이 있다)이나 예외(`terminate_current`)다. B가 `work()`의 마지막 대기 칸 확인 뒤, 스레드가 끝나기 전에 닿으면 그렇게 된다.
- 취소가 꼭 필요한 넘어감(NavigateToPose · BackUp에서 FollowPath로)은 지금처럼 `pode_fsm`이 처리한다(`handover`, `CancelBackUp`).
- 한계: 운반 로봇 쪽 2쌍은 다른 길(주문)에서 나온다. 그 자리도 같은 방식으로 볼지는 따로 정해야 한다.

### (다) 관제 `GOAL_STALLED` 12 s는 안전망으로 그대로 둔다

- 지금 관제는 goal을 보낸 뒤 5 s(`start_limit_s`) 동안 0.02 m도 안 움직이면 `NO_START`(경고만, `nostart.py`)를 낸다. 12 s(`stall_s`) 동안 움직임이 없으면 `GOAL_STALLED`로 그 goal을 거두고 다시 시도한다.
- (가) · (나)를 넣어도 이 값은 바꾸지 않는다. 로봇이 상태는 보내는데 움직이지 않고, 로봇 쪽 감시도 되살리지 못한 경우의 마지막 그물이다(감시가 꺼져 있거나 다시 보내기 상한을 넘은 경우).
- 통신이 끊긴 경우는 이 그물에 들지 않는다. 멈춤 감시는 관제가 로봇을 쓸 수 있다고 볼 때(`m.available`)만 돈다(`controller.py` 79~81줄). 통신 끊김은 따로 있는 통신 끊김 처리가 맡는다.

### 권하는 조합

(나)로 H1을 없애고 H2가 생기는 경우를 줄인다. 남은 H2는 (가)가 약 1 s 안에 되살린다. (다)는 그대로 둔다. 셋 다 6주차에 시험으로 확인한 뒤 정한다.

## 4. 시험 방법 (6주차, 지금은 돌리지 않음)

### 4.1 헤드리스 (fleet_core · pode_fsm 단위)

- 헤드리스 세계의 가짜 로봇은 Nav2를 돌리지 않는다. 그래서 Nav2 대기 칸 경쟁 자체는 재현되지 않는다. 여기서는 각 후보의 논리만 본다.
- (가) `pode_fsm` 시험(`pode/pode_fsm/test/fake_nav.py` 사용):
  - goal을 수락하고 피드백을 하나도 보내지 않는 가짜 FollowPath를 둔다. N s 뒤 같은 경로를 새 seq로 다시 보내는지 본다.
  - 피드백이 오면 다시 보내지 않는지 본다.
  - 상한(2번)을 넘으면 실패로 끝나는지 본다.
  - 플래그를 끄면 지금과 같은지 본다.
- (나) 관제 시험:
  - 청소 로봇이 줄 → 비키기, 비키기 → 집 가기로 넘어갈 때 같은 tick에 `CancelCmd` 없이 `MoveCmd`만 나가는지 본다.
  - 기준 6판 관제 기록을 바뀐 코드로 재생해 "취소 뒤 0.2 s 안 이동" 쌍을 다시 센다. 이때 재생 출력이 기록과 달라지는 것은 예상된 결과다.
- (다) 관제 시험: 수락하고 움직이지 않는 가짜 로봇에서 5 s에 `NO_START`, 12 s에 `GOAL_STALLED`와 다시 시도가 나오는지 본다(이미 있는 시험이 있으면 그것을 쓴다).

### 4.2 Nav2만 (Gazebo 없이) 재현 판

- 띄우는 것: `controller_server` 하나(로봇 파라미터 `pode_nav_config/params/nav2_params.yaml`), 정적 층만 있는 costmap, 그리고 `cmd_vel`을 적분해 odom과 TF(map → odom → base_footprint)를 내는 작은 운동학 노드.
  - 멈춘 odom으로는 안 된다. 목표 도착 순간을 만들 수 없고, 진행 검사(`progress_checker` `movement_time_allowance` 10 s)가 움직임 없는 goal을 10 s 뒤 실패시키기 때문이다.
  - 운동학 노드로 로봇이 경로를 따라 움직이므로, 진행 검사를 통과하고 목표에 닿을 수도 있다.
- `nav_log_level:=info`로 띄워 `Cancellation was successful` · `Passing new path to controller` 줄을 남긴다.
- 재현 스크립트(rclpy, `/<ns>/follow_path` 액션 클라이언트)는 한 번에 이렇게 한다.
  1. 짧은 경로 goal A를 보내고 첫 피드백을 기다린다.
  2. 경우별로 B를 보낸다.
     - 현재 방식: A 취소와 goal B를 사이 없이 보낸다. 사이를 1 · 5 · 20 ms로 둔 경우도 돌린다.
     - (나): 취소 없이 B만 보낸다.
     - H2 쪽 (나): A가 목표에 닿는 순간과 겹치도록, 운동학 노드로 남은 거리를 보며 A가 끝나기 직전(남은 거리가 goal 허용 오차에 닿을 때)에 B를 보낸다. 보내는 때를 몇 ms씩 옮기며 돌린다.
  3. B가 2 s 안에 피드백도 결과도 없으면 "멈춤"(H2), ABORTED로 끝나면 "같이 끝남"(H1)으로 센다.
- 경우마다 500번 돌린다. 멈춤 · 같이 끝남 수와 로그의 `Forgot to handle a preemption` 수를 적는다.
- (가)는 같은 판을 `pode_fsm`을 거쳐 돌린다. 관제처럼 `CancelCmd` + `MoveCmd`를 붙여 보내고, 멈춘 goal이 몇 s 만에 되살아나는지(첫 `cmd_vel`까지) 잰다. 한 판이 10 s(진행 검사)를 넘지 않게 짧게 끊는다.

### 4.3 Gazebo 판

- 지도 v7, 청소 로봇 pode3 하나, `nav_log_level:=info`, `~/ros2camp/.heavy_run.lock` 차례대로 돈다.
- 관제 대신 위 재현 스크립트가 `pode_fsm`에 이동 명령을 100번 바꿔 보낸다(바꾸기 사이에 로봇이 움직이도록 1~2 s). 보내는 방식은 후보에 맞춘다.
  - 지금 · (가): 관제가 지금 하듯 `CancelCmd` + `MoveCmd`를 붙여 보낸다.
  - (나) · (나)+(가): (나)를 넣은 관제가 하듯 `CancelCmd` 없이 `MoveCmd`만 보낸다. 같은 스크립트로 취소를 그대로 보내면 (나)의 효과를 볼 수 없다.
  - 스크립트 대신 (나)를 넣은 관제 코드로 직접 돌려도 된다.
- 센다: `Forgot to handle a preemption` 수, `SendPath` 뒤 1 s 안에 `cmd_vel`이 없던 수, 되살아나기까지 걸린 시간.
- 후보마다(지금 / (나) / (가) / (나)+(가)) 같은 수로 돈다. 그 뒤 기준 판(운반 2 + 청소 1, 6판)을 다시 돌려, run_5 같은 멈춤이 없고 나머지 기준이 지켜지는지 본다.
