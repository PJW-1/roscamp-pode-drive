# Gazebo 기준 판 run_5: 집 가기 · STUCK 원인 (2026-12-03)

- 대상: [`report_2026-12-03_gz_cleaner_baseline.md`](report_2026-12-03_gz_cleaner_baseline.md)의 run_5. 이 판은 한 바퀴 시간 379.6 s로 판마다 기준 335 s를 넘었고, 그 불합격은 그대로 둔다. 기준은 바꾸지 않았다.
- Gazebo는 다시 돌리지 않았다. 쓴 자료는 run_5의 bag(`~/gz_runs/gz_base_1203/run_5/bag`), 관제 기록, launch 로그, 같은 코드로 한 관제 재생이다.
- 코드와 기본값은 바꾸지 않았다. 브랜치 `exp/gz-run5-cause-2026-12-03`(바탕 `exp/gz-cleaner-baseline-2026-12-03` `43e2f59d`).
- 시각은 모두 관제 기록 시각 t(s)다. bag과 launch 로그의 벽시계는 t + 1796278858.40으로 옮겼다. 이 값은 launch 로그의 `NO_START`(t 201.5)와 `GOAL_STALLED`(t 208.412) 두 줄로 쟀고, 두 값의 차이는 5 ms다.

## 1. 결론

| 질문 | 결론 |
|---|---|
| 201.5 s `NO_START`: 왜 출발하지 못했나 | [확정] 청소 로봇은 비킬 목표(goal 81)를 받은 동안 `MOVING`이라고 보고했지만, 196.37 s부터 211.01 s까지 `cmd_vel`이 한 번도 나오지 않았다. 다음 goal이 들어온 211.0 s에 controller가 "대기 칸에 실행되지 않은 goal이 남아 있다"는 ERROR를 냈다. [추측, 근거 강함] 그 goal이 goal 81의 `FollowPath`였고, controller는 goal 81을 끝내 실행하지 않았다. [추측] goal 80 취소와 goal 81 전송이 거의 동시에 닿아, Nav2 액션 서버가 goal 81을 대기 칸에 넣은 채 아무도 실행하지 않는 경쟁 구간에 걸렸다. 목표 자리, 경로, 운반 로봇 위치가 원인일 가능성은 낮다(2.3절) |
| 220.1 s 집 가는 길: 무엇에 막혔나 | [확정] 몸이 막힌 것이 아니다. 관제가 집 가는 다리를 받아들이지 않았다. 210.5 s의 첫 거절 까닭은 "pode1의 길을 벗어나지 못함"이었다. 220.1 s에는 "pode2가 가까이 서 있음"이었고, 231.5 s부터는 "pode2의 base가 가까이 지남"이었다. 241.1 s에 받아들였다. STUCK은 210.5 s부터 센 시간이 220.1 s에 처음 검사되면서 나왔다(3절) |
| pode1이 그 순간 쓸 경로가 없던 까닭 | [확정] 관제가 조건 때문에 버린 것이 아니다. pode1은 서 있었다. 경로를 받은 nav_goal 조각이 끝나면서 로봇이 빈 경로를 보냈고(193.5 s), 그 뒤 물러나기(retreat)를 마치고 P-2에서 Q2를 기다렸다. 그래서 관제가 가진 pode1 경로가 없었다. 282.9 s의 pode2도 같은 tick에 새 주문을 막 받아 첫 조각이 follow_path였고, 그 주문의 경로는 아직 오지 않았다(4절) |

## 2. 201.5 s `NO_START`

### 2.1 일어난 일

- 196.3 s: 관제가 goal 80(줄 11)을 취소하고, 같은 tick에 goal 81(비킬 자리 `clean_yield`)을 보냈다. [확정, 관제 기록]
  - goal 81은 관제가 만든 경로를 따라가는 `MoveCmd`다. 출발 (1.706, 0.293)에서 (1.6125, 0.2125) → (1.2375, 0.2125) → (1.1375, 0.2875)을 거쳐 목표 (1.1375, 0.4625), yaw 90°까지 간다.
  - 로봇 쪽(`pode_fsm`)은 이 경로를 Nav2 `FollowPath`로 보낸다(`pode/pode_fsm/pode_fsm/follow_ros.py`). 그래서 Nav2 planner는 쓰이지 않는다. [확정, 코드]
- 196.37 s: 청소 로봇의 마지막 `cmd_vel`(0, 0)이 나왔다. 다음 `cmd_vel`은 211.01 s에 나왔다. 그 사이 14.6 s 동안 메시지가 하나도 없다. [확정, bag]
  - 같은 동안 `RobotState`는 196.53~208.53 s에 `MOVING`, `current_goal: clean_yield`였다. 로봇 쪽은 goal 81이 달리는 중이라고 보고했다. [확정, bag]
  - 참 자세는 198~211 s 내내 (1.694, 0.295), yaw −1.70에 그대로였다. [확정, bag]
  - 판 전체에서 `cmd_vel`이 1 s 넘게 끊긴 구간은 다섯 개다. 나머지 넷은 모두 `IDLE` 동안이고, `MOVING`인데 끊긴 것은 이 구간 하나다. [확정, `bag_facts_185_300.txt`]
- 201.5 s `NO_START`(5 s 동안 0.02 m 못 감), 208.4 s `GOAL_STALLED`(12 s 움직임 없음)가 나왔다. 관제는 goal 81을 취소하고 다시 시도로 넘겼다. [확정, 관제 기록]
- 210.5 s: 비킨 지 14 s가 지나도 pode1과 만난다는 까닭으로 집 가기(`CLEAN_HOME`)로 바꿨다. [확정, 관제 기록]
- 210.768 s: 관제가 집 가는 길에 다시 비키라며 goal 84를 보냈다. 목표는 (1.1375, 0.4875)이고, 경로의 거치는 점은 goal 81과 같다. [확정, 관제 기록]
- 211.006 s: launch 로그에 `[pode3.controller_server]: [follow_path] [ActionServer] Forgot to handle a preemption. Terminating the pending goal.` ERROR가 찍혔다. 바로 뒤 211.01 s부터 `cmd_vel`이 다시 나왔고, 로봇은 215 s에 (1.446, 0.218), 220.1 s에 (1.124, 0.451)까지 갔다. [확정, launch 로그 · bag]

### 2.2 Nav2 쪽에서 본 것

- 설치된 Nav2는 `ros-jazzy-nav2-util` · `nav2-controller` 1.3.13이다. [확정]
- `/opt/ros/jazzy/include/nav2_util/nav2_util/simple_action_server.hpp`의 `handle_accepted`(200~232줄)를 보면 이렇다. [확정, 코드]
  - 새 goal이 들어왔을 때 지금 goal이 살아 있거나 작업 스레드가 아직 돌고 있으면(`is_running()`), 새 goal을 대기 칸(`pending_handle_`)에 넣는다(205~215줄).
  - 지금 goal도 없고 스레드도 끝났는데 대기 칸에 goal이 남아 있으면 "Forgot to handle a preemption"을 찍고 그 goal을 끝낸다(217~221줄).
- 따라서 211.006 s의 ERROR는, goal 84가 들어온 순간 대기 칸에 실행되지 않은 goal이 남아 있었다는 뜻이다. [확정, 코드 + 로그]
- 그 goal이 goal 81의 `FollowPath`였다는 것은 [추측]이지만 근거가 강하다.
  - 196.3 s와 210.768 s 사이에 관제가 보낸 이동 goal은 81 하나뿐이다(208.4 s의 다시 시도는 취소만 했다).
  - `FollowPath`가 실행됐다면 `cmd_vel`이 나왔어야 하는데, 14.6 s 동안 하나도 없었다.
- 대기 칸에 남는 길도 [추측]이다. 같은 헤더의 `work()`(239~279줄)를 보면, 작업 스레드는 실행 콜백이 끝난 뒤 잠금을 잡고 대기 칸을 본다. 비어 있으면 루프를 빠져나와(274줄) 잠금을 놓고 스레드를 끝낸다. 잠금을 놓은 뒤 스레드가 끝나기 전에 새 goal이 들어오면 이렇게 된다.
  - `is_running()`이 아직 참이므로 새 goal은 대기 칸에 들어간다.
  - 대기 칸을 다시 볼 스레드는 없다.
  - 그래서 그 goal은 다음 goal이 올 때까지 실행되지도 끝나지도 않는다.
- 이 구간에 걸릴 조건은 로봇 쪽 코드에 있다. `pode_fsm`은 관제의 취소를 받으면 `FollowPath` 취소를 보내고(비동기, `core.py` `cancel` → `_end_active` → `CancelNav`, `action_client.py` `cancel_all`) 끝을 기다리지 않는다. 다음 이동 goal은 바로 `SendPath`로 보낸다(`core.py` 184~195줄, `_send_rest`). [확정, 코드]
  - 그래서 controller에는 goal 80 취소와 goal 81 전송이 거의 동시에 닿는다.
  - 둘 중 무엇이 먼저 닿았는지는 기록에 없다. Nav2 노드 로그 수준이 `warn`이라(`gz.launch.py` `nav_log_level`) "Cancellation was successful" 같은 INFO 줄이 남지 않았다.
  - 196.37 s의 `cmd_vel`(0, 0)은 취소가 처리되면서 로봇을 세운 값과 맞는다. [추측]

### 2.3 원인일 가능성이 낮은 것

- **목표 자리와 경로:** [확정] goal 84는 같은 출발 자세에서 거치는 점이 같은 경로로 211 s에 바로 출발해 목표 근처까지 갔다. 목표 y만 0.4625에서 0.4875로 2.5 cm 달랐다. [추측] 그래서 목표 자리와 경로는 원인이 아닐 것이다.
- **경로 계획 실패:** [확정] `FollowPath`라 planner를 쓰지 않는다. 196~211 s에 pode3 planner · controller의 WARN · ERROR 로그는 211.006 s의 그 한 줄 말고는 없다.
- **운반 로봇 위치:** [확정] 196.3~208.4 s에 pode1은 (0.396, 0.128)에 서 있었다. pode2는 (0.321, 0.877)에서 (0.294, 0.558)로 움직였다. 둘 다 청소 로봇 경로에서 0.7 m 넘게 떨어져 있었다.
- **costmap:** bag에 costmap을 남기지 않아 직접 확인하지 못했다. 200 s의 pode3 스캔에서 가장 가까운 점은 라이다 기준 74° 방향 0.13 m였고, 0.25 m 안의 점은 44개였다. 같은 자리에서 goal 84가 바로 출발했으므로 주변 장애물이 막았을 가능성은 낮다. [추측]

### 2.4 다른 판

- 6판 가운데 "Forgot to handle a preemption"은 run_5의 이 한 번뿐이다. `NO_START` · `GOAL_STALLED`도 다른 판에는 없다. [확정, launch 로그]
- run_5의 두 번째 `NO_START`(349.8 s, goal 115 `clean_line_13`)는 다른 경우다. [확정, bag(`bag_facts_340_360.txt`)]
  - 344.712 s부터 `cmd_vel`이 끊기지 않고 나왔다.
  - 로봇은 344.7~349.8 s에 제자리에서 돌았다(yaw 0.06 → −1.96 → −0.65).
  - 352 s에는 (1.117, 0.240)까지 갔다. 처음 5 s 동안 0.02 m를 못 간 것은 제자리 회전 때문이다.

## 3. 220.1 s `CLEAN_STUCK`

- [확정] 몸이 막힌 것이 아니다. 210.77~220.1 s에 청소 로봇은 goal 84(집 가는 길에 비키기)를 따라 (1.694, 0.295)에서 (1.124, 0.451)까지 움직였다(bag 참 자세).
- [확정] `CLEAN_STUCK`은 관제가 집 가는 다리를 `clean_stuck_s`(5 s) 넘게 보내지 못할 때 낸다(`cleaning.py` `_clean_note_stuck`, 1237~1248줄).
  - 재생해 보니 `stuck_since`는 210.5 s에 잡혔다.
  - goal 84를 달리는 동안(210.768~220.1 s)에는 집 가는 다리를 다시 만들어 보지 않았다(재생에서 이 사이 시도 0번).
  - goal 84가 끝난 220.1 s에 처음 다시 검사했고, 210.5 s부터 9.6 s가 지나 있어서 "for 10 s"로 적혔다.
- [확정] 관제가 집 가는 다리(목표 E-1 (0.12, 0.24), 그다음 P-1)를 거절한 까닭은 아래와 같다. 재생에서 `_clean_admit`을 감싸 결과만 적었고, 210.5~241.1 s 사이 185번 시도했다.

| 시각 s | 거절 까닭 | 횟수 | 그때 상황 |
|---|---|---|---|
| 210.5, 210.768 | `does not leave pode1's way` | 2 | pode1이 P-2 (0.396, 0.128)에 서서 청소 로봇이 쥔 Q2를 기다렸다. 집 가는 다리가 pode1의 띠(곧은 선, 1.312 m)를 벗어나지 못했다 |
| 220.104~231.4 | `pode2 stands near` | 86 | pode2가 (0.590, 0.519) 근처에서 Q2 쪽으로 가고 있었다 |
| 231.5~241.0 | `pode2's base passes near` | 96 | pode2가 받은 base가 집 가는 다리 가까이를 지났다 |
| 241.1 | 받아들임 | 1 | E-1로 보냈다(`CLEAN_SENT back to E-1`) |

- 220.1 s에 청소 로봇은 pode2에게 (1.137, 0.263)으로 비키려 했다. 222.9 s에 "pode2의 길이 바뀌어 그 점이 길 안에 든다"는 까닭으로 포기했다(H4의 (나) 검사). [확정, 관제 기록]
- 282.9 s의 두 번째 `CLEAN_HOME`(`cannot yield to pode2: no place out of its way`)에서는 집 가는 다리가 바로 받아들여졌다(재생에서 거절 0). [확정]

## 4. 운반 로봇이 그 순간 쓸 경로가 없던 까닭

관제가 운반 로봇 경로를 쓰는 조건은 `order_answers.py` `_nav_plan`(73~94줄)에 있다. 그 조건을 같은 순서로 읽기만 하는 함수(`cause_replay.py` `plan_why`)로 사건 순간의 상태를 봤다.

- **210.5 s · 220.1 s의 pode1:** [확정] 관제가 가진 pode1 경로가 없었다(`m.plan` 없음). goal도 없었다.
  - pode1은 주문 pode1-75의 조각 2(nav_goal, E-2까지)에서 경로를 보냈고, 그 조각이 끝나며 빈 경로를 보냈다(186.4 s 3점 → 193.5 s 0점, 관제 기록 `on_move_plan`).
  - 그 뒤 조각 3(물러나기, nav_goal 아님)을 196.3 s에 마치고 P-2에서 Q2를 기다리며 서 있었다(`RETREAT_DONE`, `ZONE_WAIT`).
  - 그래서 그 순간 pode1의 띠는 곧은 선이었다. 나이(60 s)나 경로 이탈(0.15 m) 조건으로 버린 것이 아니다.
  - 로봇은 경로를 정상적으로 보내고 있었다. 이 판 bag에 pode1 `move_plan`이 21개 있다.
- **282.9 s의 pode2:** [확정] 같은 tick(282.904)에서 pode2는 출고(R-007)를 마쳤다. 이어서 `OUT_DOCK+HALL to P-2`를 받고 새 주문 pode2-104를 받았다. 그 주문의 첫 조각은 follow_path(O_OUT까지)이고, 청소 로봇의 `CLEAN_HOME`은 같은 tick에서 그 뒤에 나왔다.
  - 지금 조각이 nav_goal이 아니고, 이 주문의 경로(조각 2)는 287.7 s에 처음 왔다.
  - 그래서 그 순간 pode2의 띠도 곧은 선이었다.

## 5. 재는 법과 파일

`results/2026-12-03/gz_run5_cause/`:
- `bag_window.py`: bag에서 시각 구간의 참 자세 · `cmd_vel` · `RobotState` · `move_plan` · 스캔을 관제 시각으로 옮겨 JSON으로 낸다. JSON은 커서 저장소에 넣지 않았다.
- `bag_facts.py`: 그 JSON에서 2~3절에 쓴 값을 뽑는다. 출력은 `bag_facts_185_300.txt`, `bag_facts_340_360.txt`다.
- `cause_replay.py`: 관제 기록을 같은 코드로 재생한다. `_clean_admit` 결과와 사건 순간의 운반 로봇 경로 조건을 적고, 재생 출력이 기록과 같을 때만 결과를 낸다. 출력은 `cause_replay.json`(재생 같음)이다.

```bash
source /opt/ros/jazzy/setup.bash && source ~/gg_build/gz-base-1203/install/local_setup.bash
python3 results/2026-12-03/gz_run5_cause/bag_window.py ~/gz_runs/gz_base_1203/run_5/bag 1796278858.40 185 300 /tmp/run5_win.json
python3 results/2026-12-03/gz_run5_cause/bag_facts.py /tmp/run5_win.json
PYTHONPATH=pc/fleet_core python3 results/2026-12-03/gz_run5_cause/cause_replay.py ~/gz_runs/gz_base_1203/run_5/fleet_record.jsonl
```

## 6. 정할 것

코드는 바꾸지 않았다. 아래는 고친다면 볼 자리다.

- 2절의 멈춤은 청소 로봇에서 났지만, 같은 `pode_fsm`을 쓰는 운반 로봇에도 같은 경쟁 구간이 있다(취소를 기다리지 않고 바로 새 `FollowPath`를 보냄). 실물에서도 날 수 있는지는 보지 않았다.
  - 로봇 쪽 대응 후보(검증 필요): 취소 결과를 받은 뒤에 새 goal을 보내는 것만으로는 이 구간을 막는다고 보장할 수 없다. 취소 결과는 실행 콜백 안에서 나가고, 작업 스레드는 그 뒤에 끝나기 때문이다. 새 `FollowPath`를 보낸 뒤 정해진 시간 안에 피드백이 없으면 다시 보내는 감시가 후보다.
  - 관제 쪽에서 덜 다치게 하는 길: 지금은 `GOAL_STALLED`(12 s)를 기다린 뒤 다시 시도하는데, 이 시간을 줄이기.
  - Nav2 쪽: 1.3.13 뒤 판에서 이 구간이 고쳐졌는지 확인하기.
- 다음 Gazebo 판에서 원인을 바로 가리려면 Nav2 로그 수준을 `info`로 올리는 방법이 있다(`nav_log_level:=info`). 기본값은 바꾸지 않았다.

사용자 결정(12-03): 명령 유실은 6주차에 고친다. 다음 Gazebo 진단 판은 `nav_log_level:=info`로 돈다(기본값은 그대로). 후보와 시험 방법은 [`design_followpath_cancel_race_2026-12-03.md`](design_followpath_cancel_race_2026-12-03.md)에 적었다.
