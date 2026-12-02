# pode_fsm 정체 감시: 목표 앞 제자리 회전을 정체로 세지 않게 (2026-12-02)

브랜치 `fix/pode-fsm-turn-stall-2026-12-02` (main `5191b286`에서). Gazebo는 쓰지 않았다. 로봇 배포 · 팀 레포 push · Drive 수정도 하지 않았다.

## 요약

- **원인:** nav_goal 정체 감시가 제자리 회전을 진행으로 세는 창이 "마지막 5 cm 이동 뒤 4 s"뿐이었다. 대기(LOCAL_YIELD wait)를 푸는 조건과 BLOCKED 시계는 회전을 아예 보지 않았다. 그래서 목표 앞에서 천천히 다가와 서자마자 크게 도는 경우(11-26 사건 1, E-1)에는 대기가 회전 중에 시작됐고, 2 s 뒤 BLOCKED가 됐다.
- **고침:** `nav_turn_one_way`(기본 켬)를 더했다. 마지막 이동 뒤 **한쪽으로 꾸준히 돈 회전**(순회전의 최대 크기가 늘어남, 반 바퀴까지)만 진행으로 친다. 이 진행 시각은 로봇단 교착 처리(정체 판정, 대기 풀기, 재주행 막힘 판정, 교착 처리 한 번의 상한)에 쓴다. 교착 처리 밖의 긴 BLOCKED 시계(10 s)는 예전처럼 이동만 본다. 그래야 관제 멈춤 감시(12 s)보다 먼저 보고한다. 좌우로 왔다 갔다 하는 회전은 진행이 아니다. 끄면(`false`) 예전과 똑같다.
- **시험:** 새 단위 시험 16개를 더했다(고침을 이끈 시험은 고치기 전에 먼저 실패시켰다). pode_fsm ROS 없는 시험 495개, ROS 시험 76개가 통과했다(건너뜀 6개는 main부터 있던 표시).
- **재생:** 실물 bag 15판을 다시 넣었다. pode_fsm이 주행한 nav_goal 다리에서 LY/BL은 기록 10/2, 고치기 전 재생 10/2, 고친 뒤 6/2다(TF 자세 입력). 사건 1(E-1) · TT-56 두 판의 LY와 11-23 E-1의 둘째 LY가 없어졌다. 사건 2(E-2)는 좌우 회전이라 LY · BL이 남는다(원칙대로). 다만 재생은 다리마다 기록과 꼭 맞지는 않는다(5절).
- **비용:** PC tick 5.3 → 5.6~6.0 µs(실행마다 흔들림 안). Pi 4에서도 한 코어의 0.02 % 아래로 본다(추측, 재지 않음).

## 1. 원인

### 1.1 예전 규칙 (main `5191b286`)

| 자리 | 하는 일 |
|---|---|
| `nav_goal.py:98-112` `watch` | 기준점에서 5 cm(`nav_progress_m`) 움직이면 기준점과 `anchor_at`을 갱신한다. `now - anchor_at ≥ 10 s`(`blocked_after_s`)면 BLOCKED 표시를 한다. 회전은 보지 않는다 |
| `nav_goal.py:128-135` `_count_turn` | \|Δyaw\|를 부호 없이 더해 0.2 rad(`nav_turn_progress_rad`)마다 `turned_at`을 갱신한다. 단 `now - anchor_at ≤ 4 s`(`nav_turn_window_s`) 안에서만 갱신한다 |
| `yield_nav.py:28-34` | `now - max(anchor_at, turned_at) ≥ 1 s`(`block_report_s`)면 RECOVERING/wait를 시작한다. 대기 2 s(`local_wait_s`), `stood_since = anchor_at` |
| `yield_nav.py:42` | 대기는 `anchor_at > stood_since`, 곧 **5 cm 이동으로만** 풀린다 |
| `yield_nav.py:45-50` | 대기가 끝났는데 앞 0.5 m 띠 안에 양보할 상대 로봇이 없으면 BLOCKED |
| `yield_nav.py:70` | 후진 뒤 재주행에서도 `anchor_at`만 본다 |

`_count_turn`이 사건을 막지 못한 까닭은 셋이다.

1. **창이 마지막 이동부터 잰다.** RPP의 감속 최저 속도(0.05 m/s)는 정체 문턱(1 s에 5 cm)과 같다. 목표 앞에서 이 속도로 다가오면 기준점 갱신이 드물어지고, 회전을 시작할 때는 이미 4 s 창의 상당 부분이 지나 있다.
2. **회전이 0.2 rad씩 쌓여야 한다.** 정지에서 가속하는 회전은 처음 0.2 rad까지 0.3~0.4 s가 걸린다. 그사이 1 s 문턱을 넘는다.
3. **대기 풀기와 BLOCKED 시계는 회전을 보지 않는다.** 회전 중에 대기가 시작되면, 회전을 끝까지 해도 2 s 뒤 BLOCKED다.

반대로 부호 없이 더하기 때문에, 창 안에서는 좌우로 흔들기만 해도 진행으로 쳤다.

### 1.2 11-26 사건 (근거: `results/2026-11-26/keeper_blocked/report.md`)

| 사건 | 장면 | 예전 규칙으로 일어난 일 |
|---|---|---|
| 1 (급행 판, pode2, O_OUT→E-1) | 19:16:16.4~18.0 v 0.05~0.063으로 접근, 18.0에 목표 0.049 m, −114° → 90°로 156° 회전 시작 | 마지막 이동 뒤 1 s가 회전 초입에서 지나 18.20 RECOVERING/wait. 회전(18.4~21.2, ω −1.0)은 대기를 풀지 못해 20.23 BLOCKED(state 토픽 시각). 21.25 SUCCEEDED |
| 2 (첫째 판, pode1, O_OUT→E-2) | 목표 4.3~6.1 cm(허용 0.05 m 경계)에서 목표 쪽 회전 → 경로 쪽(−60°)으로 되돌림 → 다시 목표 쪽. 그사이 RPP collision ahead로 여러 번 멈춤(pode1 트레이 기둥 추정, 이번 범위 아님) | 마지막 이동(약 20:10:10.0) 뒤 4 s 창이 끝나 회전을 세지 않음 → 14.73 RECOVERING/wait → 16.76 BLOCKED |
| 3 (첫째 판, pode1, O_OUT→Q2) | planner 경로 뒤집힘 동안 1.3 s 정지 | 1 s 뒤 RECOVERING, 이동으로 풀려 MOVING. 진짜 정지라 두 규칙이 같다 |

11-23(`1123_ds_off2` pode1)의 E-1 다리와 12-02 TT-56 판의 TT56_B 다리 LY도 같은 꼴이다. 목표 앞에서 짧게 섰다가 목표 방향으로 도는 동안 LY가 났다(재생 표 5.3).

### 1.3 FollowPath(경로 방식) 다리

경로 방식(`Move`)은 nav_goal 감시를 쓰지 않는다. nav_goal 감시는 `NavGoal`일 때만 돈다(`core.py:316-319`). 경로 방식의 정지 판정은 `obstacle_watch.py:21`에서 odom `|v| < 0.02 m/s`이고 `|ω| < 0.1 rad/s`일 때뿐이고, `obstacle_watch.py:42`에서 앞에 물체가 보여야 복구로 간다. 그래서 다음 동작은 경로 방식에서 정체로 세이지 않는다.

- 청소 로봇 가장자리 제자리 회전(2.5~2.7 s): ω가 0.1 rad/s를 넘는다
- MPPI RotationShim 제자리 회전: 같은 까닭
- 후진: |v|가 0.02 m/s를 넘는다

MPPI를 nav_goal 다리에 쓰면 RotationShim 회전은 nav_goal 감시를 받는다. 이번 규칙에서는 한쪽 회전이라 진행으로 친다(재생 5.2의 `1202_l1` · `1202_l1_once`).

## 2. 고친 것

| 파일 | 바뀐 것 |
|---|---|
| `params.py` | `nav_turn_one_way: bool = True`, `nav_turn_one_way_step_rad: float = 0.05` |
| `params_ros.py` | 두 값을 ROS 파라미터로 선언 |
| `nav_goal.py` | `NavGoal`에 `turn_net`(마지막 이동 뒤 부호 있는 순회전), `turn_far`(그 최대 크기), `turn_from`(한쪽 회전을 처음 진행으로 친 시각). `_count_one_way_turn`, `progress_at` = 켜면 `max(anchor_at, turned_at)`, 끄면 `anchor_at`. `watch`의 긴 BLOCKED 시계는 그대로 `anchor_at`(이동)만 본다 |
| `yield_nav.py` | 대기 시작의 `stood_since`(교착 처리 한 번의 10 s 상한도 여기서 잰다), 대기 풀기(42행), 재주행 막힘 판정(73행)에 `progress_at`을 쓴다. 회전만으로 대기가 풀리면 양보 시도 한 번을 돌려준다(45행) |
| `recovery.py` | `_refund_attempt`(27행) |
| `core.py` | 새 값을 `NavGoals`에 넘김 |

규칙:

- 5 cm 이동이 있을 때마다 순회전 기록을 0으로 되돌린다.
- 순회전의 크기가 지금까지의 최대보다 0.05 rad 이상 커질 때만 `turned_at`을 갱신한다. 그래서 되돌아 도는 회전은 최대를 늘리지 못해 진행이 아니다.
- 최대가 π에 닿으면 더 세지 않는다. 그래서 반 바퀴를 넘게 도는 것은 진행이 아니다.
- 4 s 창은 마지막 이동이 아니라 **한쪽 회전을 처음 진행으로 친 때부터** 잰다.
- `nav_turn_progress_rad ≤ 0`이면 두 방식 모두 회전을 세지 않는다(예전과 같음).

회전으로 풀린 대기의 시도 횟수 돌려주기는 Codex 검토 1에서 나왔다(9절). `local_yield`에서는 같은 자리 양보가 한 번뿐이다(`recovery.py:19`). 그래서 회전으로 대기가 풀린 뒤 다시 서면 대기 없이 `blocked_after_s`(10 s)까지 BLOCKED가 늦어졌다. 지금은 회전 뒤 1 s에 다시 대기하고, 2 s 뒤 BLOCKED다.

**관제는 바꾸지 않았다.** `pc/` 아래 파일, RobotState 필드, BLOCKED · RECOVERING 보고 형식이 그대로다. 관제는 LOCAL_YIELD를 사건 기록(`blocked.py:249`)으로만 쓰고, BLOCKED나 SELF_RECOVERING 동안 멈춤 감시를 쉰다(`watch.py:27`).

관제 멈춤 감시와의 순서도 지킨다. 관제는 목표가 열린 채 12 s(`stall_s`) 동안 5 cm를 못 가면 goal을 취소한다(GOAL_STALLED). 이 값은 로봇 `blocked_after_s`(10 s)보다 2 s 길어야 한다(`params.py:244-247` 검사). 그래서 교착 처리 밖의 긴 BLOCKED 시계는 회전으로 미루지 않는다. 처음 짠 판(`53063500`)은 이 시계도 회전으로 미뤄서, 양보를 더 못 하는 자리에서 3 s 섰다가 3 s 돌면 로봇 BLOCKED가 16 s로 밀렸다. 그러면 관제가 12 s에 goal을 먼저 취소했을 것이다. 이것은 `ae8f2463`에서 고쳤다. 교착 처리 안에서는 로봇이 RECOVERING을 보고하므로 관제 감시가 쉰다. 회전으로 대기가 풀려 MOVING으로 돌아오면 관제 시계는 그때부터 다시 잰다.

### 2.1 느슨해진 기준

| 기준 | 전 | 후 | 까닭 |
|---|---|---|---|
| 회전을 진행으로 치는 문턱 | 부호 없이 쌓은 회전 0.2 rad마다 | 순회전 최대가 0.05 rad 늘 때마다 | 좌우 흔들기를 빼는 대신, 한쪽 회전은 작은 각부터 센다. 서 있을 때의 방향 흔들림(±0.02 rad)은 세지 않는다(시험) |
| 회전 진행 창의 시작 | 마지막 5 cm 이동 | 한쪽 회전을 처음 진행으로 친 때 | 목표 앞에서 천천히 다가와 도는 경우 창이 회전 전에 거의 끝나 있었다(1.1) |
| 대기 풀기 | 5 cm 이동만 | 5 cm 이동 또는 한쪽 회전 | 회전 중 시작된 대기가 회전을 끝내도 BLOCKED가 됐다(사건 1) |
| 교착 처리 한 번의 10 s 상한(복구의 `stood_since`), 재주행 막힘 판정 | 마지막 이동부터 | 마지막 이동 또는 한쪽 회전부터 | 위와 같은 원칙. 이 동안 로봇은 RECOVERING을 보고하므로 관제 멈춤 감시는 쉰다. 교착 처리 밖의 긴 BLOCKED 시계는 바꾸지 않았다 |
| 첫 `RECOVERING`의 상한(계약 4절) | 마지막 이동 뒤 약 5 s 안 | 약 6 s 안(제어 주기 한 번 안팎) | 창이 첫 회전부터라 1 s 늘었다. 이동 뒤 0.8 s 섰다가 0.5 rad/s로 돌면 6.0 s(시험 `test_the_first_wait_comes_within_six_seconds_of_the_last_move`). 관제 `stall_s` 12 s보다는 여전히 앞선다 |
| 회전으로 풀린 대기의 양보 시도 | (없던 경우) | 횟수를 돌려줌 | 다시 서면 새 정지처럼 1 s 뒤 대기 · 2 s 뒤 BLOCKED. LY 보고는 늘 수 있다(5.2) |

늦어지는 크기의 상한: 5 cm 이동 한 번마다 한쪽 회전은 최대 π이고, 처음 센 때부터 4 s 안이다. 첫 회전은 서고 나서 1 s 안에 세여야 한다(그 전에 1 s가 지나면 대기). 그래서 회전이 섞인 정지의 첫 RECOVERING은 서 있기만 한 정지(이동 뒤 1 s)보다 최대 약 5 s 늦은, 이동 뒤 약 6 s다. 서 있기만 하면 두 규칙이 같다. 양보를 못 하는 자리의 BLOCKED(긴 시계)는 늦어지지 않는다.

조여진 기준: 좌우로 흔들기만 하는 회전은 더 이상 진행이 아니다. 예전에는 창 안에서 진행으로 쳤다.

## 3. 단위 시험

새 파일 `pode/pode_fsm/test/test_turn_stall.py`(16개):

| 시험 | 확인하는 것 |
|---|---|
| `test_e1_a_turn_that_starts_as_the_robot_stops_is_progress` | 사건 1 꼴(0.049 m 앞, 156° 회전): 내내 MOVING |
| `test_e1_the_old_rule_waits_through_the_turn_and_reports_blocked` | 같은 입력에 예전 규칙: 9.3 s RECOVERING, 11.3 s BLOCKED |
| `test_e2_turning_back_and_forth_at_the_goal_is_not_progress` | 사건 2 꼴: 되도는 회전은 진행 아님. 마지막 한쪽 회전 뒤 1 s 대기, 2 s 뒤 BLOCKED |
| `test_e2_is_caught_no_later_than_the_old_rule` | 사건 2 꼴을 예전보다 늦게 잡지 않음 |
| `test_standing_still_is_caught_at_the_same_times_by_both_rules` | 진짜 정지: 두 규칙의 시각별 상태가 같음(6.0 s 대기, 8.0 s BLOCKED) |
| `test_small_heading_noise_while_standing_is_not_progress` | ±0.02 rad 흔들림은 진행 아님 |
| `test_shaking_left_and_right_is_caught[0.15]`, `[0.5]` | 좌우 흔들기는 첫 반 흔들기 뒤 1 s에 대기, 3 s 안에 BLOCKED |
| `test_the_old_rule_counted_shaking_as_progress` | 예전 규칙은 흔들기를 진행으로 쳤음 |
| `test_a_short_stand_from_a_plan_flip_is_the_same_under_both_rules` | 사건 3 꼴(1.3 s 정지): 두 규칙이 같음 |
| `test_spinning_past_half_a_turn_is_not_progress` | 반 바퀴를 넘는 회전은 진행 아님 |
| `test_a_one_way_turn_during_the_wait_ends_it` | 대기 중 한쪽 회전은 대기를 끝냄 |
| `test_a_stop_after_a_turn_ended_the_wait_is_caught_like_a_new_stand` | 회전으로 풀린 대기 뒤 다시 서면 1 s 뒤 대기, 2 s 뒤 BLOCKED |
| `test_the_long_blocked_clock_ignores_turns_so_the_fleet_stall_watch_stays_later` | 양보를 못 하는 자리(`local_yield` 끔)에서 3 s 섰다가 3 s 돌아도 BLOCKED는 마지막 이동 뒤 10 s(예전과 같음, 관제 12 s 전) |
| `test_the_first_wait_comes_within_six_seconds_of_the_last_move` | 천천히 도는 한쪽 회전에서도 첫 대기는 이동 뒤 약 6 s 안 |
| `test_a_shake_that_grows_each_swing_is_caught_within_the_window` | 흔들 때마다 진폭이 커지는 흔들기는 진행으로 세인다(세지 않을 때의 6.1 s보다 늦은 8.6 s에 대기). 그래도 창 뒤 1 s 안이고, 이 입력에서는 예전 규칙(10.0 s)보다 이르다. 10절 참고 |

예전 규칙을 확인하던 `test_yield_nav.py` 시험 셋은 `nav_turn_one_way=False`로 고정했다. `test_nav_goal.py`의 `test_turning_in_place_is_not_progress`(교착 처리를 끄면 긴 BLOCKED 시계는 회전을 세지 않음)는 두 규칙 모두로 돌려, BLOCKED 시각(goal 뒤 5 s)과 시각별 상태가 같은지 본다.

결과(`~/gg_build/fsm-turn` 빌드, ROS 시험은 `ROS_DOMAIN_ID=77`, `LOCALHOST`, 파일 하나씩):

| 묶음 | 결과 |
|---|---|
| ROS 없는 시험 | 495 passed |
| ROS 시험 | 76 passed: action_node 7, battery 3, fsm 40, local_yield 2, nav_goal 6, no_motion 9, order 3, qos 4, side_node 2. `test_ros_matches_fake_pode` 6 skipped(main부터 있는 "lane map용, zone map으로 다시 쓰지 않음" 표시) |

## 4. 재생 방법

- 입력: `results/2026-12-02/turn_stall/extract_replay_inputs.py`가 실물 bag 15판을 json.gz로 뽑았다. 찾은 곳, 못 쓴 bag, 근사한 것은 `inputs/tf/INVENTORY.md`에 있다. 11-23은 pode1 bag 하나만 있고(pode2 bag 없음), 11-24 step2_stand는 AMCL이 없어 자세가 비어 빠졌다.
- 자세 두 가지:
  - **tf:** bag TF map→odom ∘ odom→base_footprint를 0.05 s마다 다시 합친 자세(20 Hz)
  - **fsm:** pode_fsm이 발행한 RobotState 자세(5 Hz, `fsm_pose_inputs.py`)
- `replay_turn_stall.py`: 다리마다 새 PodeFsm에 nav_goal을 보내고, 자세 표본마다 tick한다. 앞 물체와 상대 로봇은 없다고 둔다. 그래서 대기가 끝나면 늘 BLOCKED이고(후진 없음), Nav2는 돌지 않고 기록된 자세를 그대로 넣는다.
- 코드 셋:
  - **main:** origin/main `5191b286`의 pode_fsm
  - **off:** 이 브랜치 + `nav_turn_one_way=false`
  - **on:** 이 브랜치 기본값
- `nav2_direct` 다리는 pode_fsm이 주행을 맡지 않은 판이다(11-24 AMCL 기준값, 12-02 MPPI · RPP laps). 이 다리는 "감시가 있었다면"을 본 가정이고, 기록 열이 없다.
- **main과 off는 두 입력 모두에서 모든 다리의 사건이 같았다(tf 15,229 tick, fsm 2,315 tick).** 끄면 예전과 같다는 것을 실물 자료로도 확인했다.

## 5. 재생 결과

### 5.1 판별 합 (tf 입력)

| 판 | 로봇 | 방식 | 다리 | 기록 LY/BL | 전 LY/BL | 후 LY/BL |
|---|---|---|---|---|---|---|
| 1123_ds_off2 | pode1 | nav_goal | 7 | 4/0 | 4/1 | 3/1 |
| 1126_express | pode2 | nav_goal | 2 | 1/1 | 1/0 | 0/0 |
| 1126_run1 | pode1 | nav_goal | 3 | 2/1 | 2/1 | 2/1 |
| 1126_run1 | pode2 | nav_goal | 3 | 0/0 | 0/0 | 0/0 |
| 1126_run2 | pode1 | nav_goal | 3 | 0/0 | 0/0 | 0/0 |
| 1126_run2 | pode2 | nav_goal | 3 | 0/0 | 0/0 | 0/0 |
| 1202_cpu_nop12 | pode2 | nav_goal | 4 | 1/0 | 1/0 | 1/0 |
| 1202_cpu_p12_1 | pode2 | nav_goal | 4 | 1/0 | 1/0 | 0/0 |
| 1202_cpu_p12_2 | pode2 | nav_goal | 4 | 1/0 | 1/0 | 0/0 |
| **nav_goal 합** | | | | **10/2** | **10/2** | **6/2** |
| 1124_amcl_base | pode2 | nav2_direct | 5 | - | 4/0 | 3/0 |
| 1202_rpp | pode2 | nav2_direct | 6 | - | 9/6 | 6/2 |
| 1202_l1 (MPPI) | pode2 | nav2_direct | 6 | - | 9/6 | 13/3 |
| 1202_l1_once (MPPI) | pode2 | nav2_direct | 4 | - | 5/4 | 7/1 |

fsm 입력(5 Hz)의 nav_goal 합은 기록 10/2, 전 11/3, 후 5/2다.

### 5.2 다리별로 본 것 (tf 입력, 시각은 KST)

| 다리 | 기록 | 전 | 후 | 읽은 것 |
|---|---|---|---|---|
| 1126 급행 E-1 (사건 1) | 16:18.20 LY, 20.23 BL | 17.85 LY | 없음 | 고친 뒤 회전 내내 MOVING. 전 재생이 BL을 재현하지 못한 까닭은 5.4 |
| 1126 run1 pode1 E-2 (사건 2) | 10:14.73 LY, 16.76 BL | 10.60 LY, 12.60 BL | 14.10 LY, 16.10 BL | 좌우 회전이라 남는다. 고친 뒤 시각이 기록과 0.7 s 안으로 맞는다 |
| 1123 E-1 | 05:59.05 LY, 06:04.65 LY | 59.05, 04.55 LY | 59.45 LY | 둘째 LY(목표 앞 회전)가 없어짐 |
| 1123 Q2 (17:04:46~) | 04:54.42 LY | 53.05 LY, 55.05 BL | 같음 | 1.28 m 앞에서 ±50°로 10.5 s 흔들다가 05:00.8에 다시 감. 흔들기라 원칙대로 잡는다. fsm 입력에서는 전 LY만, 후 LY + 57.82 BL이다. 실물이었다면 이 장면에서 BLOCKED 보고가 하나 더 났을 것이다(추측) |
| TT-56 p12_1 · p12_2 TT56_B | LY 하나씩 | LY 하나씩 | 없음 | 다리 끝 목표 방향 회전 |
| TT-56 nop12 TT56_B | 20:36.78 LY | 36.55 LY | 37.35 LY | 회전 전에 1 s 동안 그냥 서 있었다(36.35~37.35). 진짜 정지라 남는다 |
| 1202_rpp (가정) | - | 9/6 | 6/2 | 랩 끝 목표 방향 회전의 BL이 없어짐 |
| 1202_l1 · l1_once (가정) | - | 9/6 · 5/4 | 13/3 · 7/1 | BL은 줄고 LY는 는다. 회전으로 풀린 대기가 양보 횟수를 돌려받아, 다시 서면 새 대기를 시작하기 때문이다. 대기 동안 Nav2 goal은 계속 돌고, 관제는 LY를 사건 기록으로만 쓴다 |

### 5.3 5 cm 문턱 흔들기 (tf 입력, nav_goal 다리 LY/BL)

| 판 | off 0.048 | off 0.050 | off 0.052 | on 0.048 | on 0.050 | on 0.052 |
|---|---|---|---|---|---|---|
| 1123_ds_off2 pode1 | 4/0 | 4/1 | 4/1 | 3/0 | 3/1 | 3/1 |
| 1126_express pode2 | 0/0 | 1/0 | **1/1** | 0/0 | 0/0 | 1/0 |
| 1126_run1 pode1 | 2/1 | 2/1 | 2/1 | 2/1 | 2/1 | 1/1 |
| 1126_run2 pode2 | 0/0 | 0/0 | 1/0 | 0/0 | 0/0 | 1/0 |
| 1202_cpu_nop12 pode2 | 2/0 | 1/0 | 2/0 | 1/0 | 1/0 | 2/0 |
| 1202_cpu_p12_1 pode2 | 0/0 | 1/0 | 1/0 | 0/0 | 0/0 | 0/0 |
| 1202_cpu_p12_2 pode2 | 1/0 | 1/0 | 1/0 | 1/0 | 0/0 | 0/0 |
| 합 | 9/1 | 10/2 | 12/3 | 7/1 | 6/2 | 8/2 |

(1126_run1 pode2, 1126_run2 pode1은 모든 칸이 0/0이라 뺐다.)

문턱을 2 mm 옮기면 사건 수가 바뀐다. 그래도 세 문턱 모두에서 고친 뒤가 고치기 전보다 적거나 같다.

문턱 5.2 cm에서는 급행 E-1의 기록(LY + BL)이 재현된다. 같은 입력에서 고친 규칙은 18.05에 LY를 냈다가 0.1 s 뒤(18.15) 회전으로 풀고, BL은 내지 않는다. 남는 짧은 LY는 회전 탓이 아니다. 0.05 m/s 접근(RPP 감속 최저 속도 = 정체 문턱) 끝에 회전이 막 시작되는 자리에서 1 s 문턱을 넘는 것이다.

### 5.4 재생의 한계

- **기록과 다리별로 다 맞지는 않는다.** 급행 E-1은 tf 입력에서 17.90에 기준점이 5.0 cm 움직여 대기가 풀렸지만(재생 자세 기준), 실물 pode_fsm은 같은 때 4.9 cm 근처로 보고 대기를 이어간 것으로 보인다(추측). 5.3처럼 문턱을 2 mm 옮기면 기록이 재현되므로, 0.05 m/s 접근이 5 cm 문턱에 걸린 경계 사례로 본다.
- **자세가 로봇이 본 값과 mm 단위로 다르다.** tf 입력은 bag TF를 다시 합친 값이다. 실물 노드는 tick마다 `lookup_transform(Time())`로 가장 새 TF를 쓰고, AMCL의 map→odom stamp는 `transform_tolerance`만큼 앞당겨 찍힌다. 두 방식이 고르는 TF가 다를 수 있다(추측). fsm 입력은 로봇이 본 자세지만 5 Hz라, 20 Hz tick 사이의 이동과 회전을 잃는다. fsm 입력에서 전 재생이 기록보다 많은 것(11/3)도 이 때문으로 본다(추측).
- **11-23은 그때의 pode_fsm이 아니라 지금 main 코드로 재생했다.**
- **앞 물체 · 상대 로봇 · Nav2 반응은 없다.** 실물에서 BLOCKED가 나면 관제 처리와 그 뒤 주행이 바뀌지만, 재생은 기록된 자세를 그대로 넣는다.
- **nav2_direct 다리는 가정이다.** pode_fsm이 그 판을 주행했다면 Nav2 goal 재전송 등으로 궤적이 달랐을 것이다.

## 6. Pi 4 비용

PC에서 같은 tf 입력(15,229 tick)을 하나씩 차례로 세 번 돌렸을 때 tick 하나의 평균 시간이다. `out/*.json`의 `tick_us`는 여러 재생을 함께 돌린 값이라 이 표에 쓰지 않았다.

| 코드 | 1회 | 2회 | 3회 |
|---|---|---|---|
| main | 5.41 µs | 5.29 µs | 5.35 µs |
| off | 5.61 µs | 5.73 µs | 5.14 µs |
| on | 6.03 µs | 5.55 µs | 5.62 µs |

on은 main보다 0.2~0.7 µs 더 걸린다. off의 흔들림(5.14~5.73 µs)과 크기가 비슷하다. 늘어난 일은 tick마다 덧셈 하나와 비교 몇 개다. Pi 4의 한 스레드 Python이 PC보다 3~5배 느리다고 보면 tick마다 1~4 µs 늘고, 20 Hz에서 한 코어의 0.01 % 아래다(추측, Pi 4에서 재지 않음). TT-56에서 잰 pode_fsm 주행 CPU(Pi 4 60 %)에 견주면 보이지 않는 크기다.

## 7. 팀 dev(`ebde9def`, PR #31)와 다른 점

| 파일 | 차이 |
|---|---|
| `pode_fsm/` 소스 전체 | 팀 dev는 pode-drive main `5191b286`의 pode_fsm과 같다. 이 브랜치가 바꾼 소스 6개(`params.py`, `params_ros.py`, `nav_goal.py`, `yield_nav.py`, `recovery.py`, `core.py`)는 팀 dev에 없다 |
| `test/test_turn_stall.py` | 새 파일, 팀 dev에 없음 |
| `test/test_yield_nav.py`, `test/test_nav_goal.py` | 예전 규칙 시험 셋을 `nav_turn_one_way=False`로 고정한 것과, 긴 BLOCKED 시계 시험을 두 규칙으로 돌리게 한 것이 팀 dev에 없음. 소스만 옮기고 `test_yield_nav.py`를 옮기지 않으면 그 셋이 실패한다 |
| `test/conftest.py` | 이번 변경과 상관없이 원래 다름. 팀 판은 `ROS_DISCOVERY_SERVER`가 있으면 ROS 시험을 건너뛴다(IR-81 · IR-82) |
| `test/test_admin.py` | 이번 변경과 상관없이 원래 다름. 팀 판이 `last_request_id`를 더 확인한다 |
| `test/test_ros_fsm.py` | 이번 변경과 상관없이 원래 다름. 팀 판에 `set_mode` ROS 시험(contract 이름)이 하나 더 있다 |

다음 동기화 때는 소스 6개와 시험 3개(`test_turn_stall.py`, `test_yield_nav.py`, `test_nav_goal.py`)를 가져가고, 나머지 시험 셋은 팀 판을 둔다.

## 8. 다음 수업 실물에서 볼 장면

키트 기본값이 켬이라, 이 브랜치를 배포하면 따로 설정할 것이 없다. 비교하려면 `nav_turn_one_way:=false`로 예전 규칙을 띄운다. 로봇마다 bag을 녹화한다.

1. **급행 판 O_OUT→E-1 끝 회전(사건 1 장면):** 목표 0.05 m 앞에서 150° 넘게 도는 다리. 볼 것: 회전 중 RECOVERING · BLOCKED가 없는지, SUCCEEDED까지 걸린 시간. 5.3대로 회전 직전에 0.1 s 정도의 짧은 LY는 남을 수 있다.
2. **O_OUT ↔ E-3 왕복(nav_goal):** 목표 방향 회전이 큰 다리를 여러 번 돈다. 볼 것: 다리당 LY · BL 수와 예전 규칙과의 비교, 좌우로 흔들 때(사건 2 꼴) BLOCKED가 예전보다 늦지 않게 나는지.

## 9. Codex 검토

| 차례 | 범위 | 지적 | 처리 |
|---|---|---|---|
| 1 | `53063500` (규칙) | [확정] 회전으로 풀린 대기가 양보 시도 한 번을 쓴 채로 남아, 다시 서면 BLOCKED가 10 s 근처까지 늦어진다 | 맞음을 확인했다. 실패하는 시험(`test_a_stop_after_a_turn_ended_the_wait_is_caught_like_a_new_stand`)을 먼저 쓰고 `7e7120d8`에서 고쳤다 |
| 1 | 같음 | [확정] 후진 뒤 재주행 중의 한쪽 회전이 복구 전체 시계(`yield_nav.py:39`, `stood_since`부터 `blocked_after_s`)를 미루지 않는다 | 결함이 아니라고 판단했다. 이 시계는 복구 한 번(대기 → 후진 → 재주행) 전체의 상한이다. 예전 코드에서도 재주행 중 5 cm 이동이 이 시계를 미루지 않는다. 막힌 자리를 지나야(`recovery_pass_m`) 끝난다. 회전도 이동과 같게 다뤘다 |
| 2 | `7e7120d8` (고침) | 결함 없음 | - |
| (직접) | `53063500` | 회전이 교착 처리 밖의 긴 BLOCKED 시계까지 미뤄, 관제 멈춤 감시(12 s)가 로봇 BLOCKED보다 먼저 goal을 취소할 수 있다(2절) | 보고서를 쓰며 관제 코드를 읽다가 찾았다. 실패하는 시험을 먼저 쓰고 `ae8f2463`에서 고쳤다 |
| 3 | `ae8f2463` (고침) | [확정] 계약의 "6초 안"은 tick 간격이 흔들리면 조금 넘을 수 있고, 시험도 6.1 s까지 허용한다 | 예전 "5초 안"에도 있던 한계지만 독자가 정확한 상한으로 읽을 수 있어, 계약 · 시험 설명 · 이 표를 "약 6초(제어 주기 한 번 안팎)"로 고쳤다. 양보를 못 하는 자리에서는 RECOVERING 없이 10 s BLOCKED라는 것도 계약에 적었다 |
| 4 | 브랜치 전체 + 이 보고서(`51d41f85`) | [확정] π나 첫 회전부터 4 s를 넘는 정상 회전(예: 0.5 rad/s로 계속)은 진행으로 세지 않아 LY · BL이 난다 | 설계상 상한으로 둔다. 진짜 정지 보고와 관제 순서를 지키려면 늦어짐에 끝이 있어야 한다. 실물 설정은 1.0 rad/s · 각가속도 3.2라 π도 약 3.5 s이고, 실물 E-1은 158°를 약 3 s에 돌았다. 10절에 한계로 적었다 |
| 4 | 같음 | [확정] 회전 방향이 목표 · 경로 쪽인지 보지 않는다. 진폭이 흔들 때마다 커지는 흔들기는 진행으로 센다 | 방향: pode_fsm은 nav_goal 중 Nav2 경로를 보지 않아 확인할 수 없다. 한쪽으로 꾸준히 도는 것을 controller가 정한 회전의 대리로 쓴다. 커지는 흔들기: "되돌아 돌면 한쪽 회전 끝" 규칙을 시험으로 먼저 만들어 봤지만, 실물 재생 nav_goal 합이 6/2 → 7/3으로 나빠졌다. 11-23 Q2 출발(+28° 돌고 10° 되돌았다가 +35° 돌아 출발)이 출발 직전 BLOCKED가 됐다. 그래서 되돌리고, 창 안에서 잡힌다는 상한 시험(`test_a_shake_that_grows_each_swing_is_caught_within_the_window`)만 남겼다. 10절에 적었다 |
| 4 | 같음 | [확정] 2.1절에 회전 문턱 완화(쌓은 0.2 rad → 순회전 최대 증가 0.05 rad)가 빠졌다 | 2.1절에 더했다 |
| 4 | 같음 | [확정] "회전 한 번(4 s 이하)만큼 늦어진다"는 상한이 틀렸다(첫 회전 전 서 있는 시간이 더해짐) | 2.1절 문장을 "서 있기만 한 정지보다 최대 약 5 s, 이동 뒤 약 6 s"로 고쳤다 |
| 5 | `fcd2efac` (시험 · 보고서, 병합 뒤 도착) | [확정] 커지는 흔들기 시험이 "진행으로 센다"를 확인하지 않고 첫 회전 시각(5.15 s)이 tick과 다르다. `test_turning_in_place_is_not_progress`가 7 s의 상태 하나만 본다. "커지는 흔들기는 예전보다 이르게 잡힌다"는 시험 입력 하나에서만 맞다 | 셋 다 고쳤다(후속 커밋): 세지 않을 때보다 늦게 대기하는지 확인하고 5.2 s로 고침, BLOCKED 시각과 두 규칙의 시각별 상태를 비교, 10절 문장을 그 입력에 한정 |

## 10. 남은 것

- **Gazebo 확인(다음 단계 제안, 이번에는 돌리지 않음):** v7 급행 판에서 O_OUT→E-1을 여러 번 돌려, 끝 회전 동안 RECOVERING이 없는지 본다. 같은 판을 `nav_turn_one_way:=false`로도 돌려 견준다.
- **회전 규칙의 한계(Codex 4차):** π를 넘거나 처음 센 때부터 4 s를 넘는 회전은 진행이 아니다. 평균 약 0.8 rad/s보다 느린 반 바퀴 회전은 끝 무렵에 LY가 날 수 있다. 실물 설정(1.0 rad/s)에서는 들어오지만, 실물 회전 속도가 이보다 느리게 재지면 `nav_turn_window_s`를 늘릴지 정해야 한다(늘리면 첫 RECOVERING 상한도 같이 늘어난다). 회전 방향이 목표 · 경로 쪽인지는 보지 않는다. 흔들 때마다 진폭이 커지는 흔들기는 창 안에서 진행으로 세인다. 시험 입력(이동 직후부터 흔듦)에서는 예전 규칙보다 일찍 잡혔지만(8.6 s 대 10.0 s), 흔들기 전에 잠시 서 있었다면 창이 첫 회전부터라 예전보다 늦을 수 있다.
- **0.05 m/s 접근의 짧은 LY:** RPP 감속 최저 속도가 정체 문턱(1 s에 5 cm)과 같아서, 목표 앞에서 문턱을 아슬아슬하게 넘는다(5.3, TT-56 nop12). 이번 범위가 아니다. 줄이려면 `regulated_linear_scaling_min_speed`를 조금 올리거나 `nav_progress_m`을 조금 낮추는 방법이 있다. 둘 다 따로 재봐야 한다.
- **사건 2의 뿌리:** 목표 허용 경계에서 RPP가 방향을 바꾸는 것과 pode1 트레이 기둥이 local costmap에 찍히는 것은 이번 범위가 아니다.

## 다시 돌리기

```bash
cd results/2026-12-02/turn_stall
# main 코드 사본
mkdir -p /tmp/main_src && git archive 5191b286 pode/pode_fsm | tar -x -C /tmp/main_src
for set in tf fsm; do
  IN=inputs/tf; [ $set = fsm ] && IN=inputs/fsm_pose
  PYTHONPATH=/tmp/main_src/pode/pode_fsm python3 replay_turn_stall.py $IN main > out/${set}_main.json
  PYTHONPATH=../../../pode/pode_fsm python3 replay_turn_stall.py $IN off nav_turn_one_way=false > out/${set}_off.json
  PYTHONPATH=../../../pode/pode_fsm python3 replay_turn_stall.py $IN on > out/${set}_on.json
done
for m in 0.048 0.052; do
  PYTHONPATH=../../../pode/pode_fsm python3 replay_turn_stall.py inputs/tf off_$m nav_turn_one_way=false nav_progress_m=$m > out/sens_off_$m.json
  PYTHONPATH=../../../pode/pode_fsm python3 replay_turn_stall.py inputs/tf on_$m nav_progress_m=$m > out/sens_on_$m.json
done
python3 tables.py > tables.md
```

입력을 bag에서 다시 뽑으려면 `extract_replay_inputs.py`(bag 경로는 파일 안), 그다음 `fsm_pose_inputs.py inputs/tf inputs/fsm_pose`를 돌린다(ROS 환경과 `fleet_interfaces` 필요).
