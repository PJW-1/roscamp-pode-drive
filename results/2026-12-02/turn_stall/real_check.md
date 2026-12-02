# pode_fsm 회전 정체 고침 실물 확인 (pode2, 2026-12-02 저녁)

main `b74b9911`(회전 정체 고침 `nav_turn_one_way`, 기본 켬)을 pode2에 올려 두 장면을 돌렸다. 사용자가 로봇 옆에서 지켜봤다.

## 한 줄 결과

- **주문 한 바퀴(실제 pode_fsm이 몬 판): LOCAL_YIELD 0, BLOCKED 0.** 11-26 급행 판과 오늘 고침 전 코드 판에서 RECOVERING 2 s → BLOCKED가 났던 O_OUT → E-1 끝 회전(이번 −148°, 2.9 s)을 그대로 지나 E-1에 도착했다.
- **RPP 왕복: 6/6 SUCCEEDED**, 구간 10.5~14.9 s(낮 RPP 11.0~13.5 s). 이 판은 pode_fsm이 주행을 맡지 않아 상태 전이가 없다. bag을 정체 감시에 다시 넣은 재생에서 고침 켬은 0/0, 끔은 6/5다(다리 시작을 첫 움직임 0.5 s 앞으로 옮긴 재생. goal을 받은 시각이 기록에 없어 출발 전 구간은 이 재생으로 다 보지 못한다).
- 목표 앞 회전 중 RECOVERING · BLOCKED는 없었다. 좌우 흔들기 때문에 새로 생긴 BLOCKED도 없었다(두 판 모두 회전 중 각속도 부호가 바뀌지 않았다).

## 배포

| 항목 | 내용 |
|---|---|
| 코드 | 원격 main `b74b9911`. main 작업 폴더를 빨리감기한 뒤 `tools/real_pode/deploy.sh pinky@192.168.0.201` |
| 빌드 | 로봇 `colcon build` 10 패키지 31.8 s |
| 확인 | `SOURCE_COMMIT` `b74b9911`(손으로 적음). 로봇 `pode_fsm` 소스 · 설치본의 파일별 md5가 main과 같다. `params.py`에 `nav_turn_one_way: bool = True` |
| PC 관제 | `~/ros2camp/rl_real_ws_1202`(커밋 `a8b1b65a`로 빌드. `pc` · `interfaces` · `sim/fake_robots` · `bringup`은 `b74b9911`과 차이 없음) |

직전까지 pode2에는 RL 시험 키트(`exp/rl-real-2026-12-02` `a8b1b65a`, 고침 없음)가 올라가 있었다. `pode_rl_controller`와 `ros-jazzy-onnxruntime-vendor`는 로봇에 남아 있지만 이번 판은 `RL_POLICY` 없이 띄웠다(RPP).

## 1. RPP 왕복 (`1202_ts_rpp`, 18:55~18:58)

낮 RPP 실측(`results/2026-12-02/mppi_pi4_real`, `1202_rpp`)과 같은 스크립트 · 바퀴 수다: `MPPI=0 run_l1.sh`, 출발 P-1, A = O_OUT (0.18, 0.62), B = E-3 (0.64, 0.24), 3바퀴, SPEED 0.12, 관제 없이 `navigate_to_pose`.

| 판 | 코드 | 구간 결과 | 구간 시간 (순서대로) | 주기 놓침 경고 |
|---|---|---|---|---|
| `1202_ts_rpp` | main `b74b9911` | 6/6 SUCCEEDED | 10.5, 12.3, 12.6, 14.9, 12.0, 14.4 s | 0번 |
| `1202_rpp` (낮) | main `c9a33ecd` | 6/6 SUCCEEDED | A↔B 11.0~13.5 s | 0번 |

이 판에서 pode_fsm은 떠 있지만 goal을 받지 않아 IDLE로 남는다. 실제 LOCAL_YIELD · BLOCKED는 0이고, 이는 고침과 관계없다.
"정체 감시가 이 주행을 봤다면"은 bag을 `replay_turn_stall.py`에 넣어 셌다(입력 [real_check/replay/inputs/](real_check/replay/inputs/), 기본값 = 고침 켬, 끔 = `nav_turn_one_way=false`).

| 재생 | 판 | 고침 켬 LY/BL | 고침 끔 LY/BL |
|---|---|---|---|
| 다리 시작 = CLI를 띄운 때 (낮 표와 같은 방식) | `1202_ts_rpp` | 6/6 | 7/6 |
| | `1202_rpp` (낮, `tables.md`) | 6/2 | 9/6 |
| 다리 시작 = 첫 cmd_vel 움직임 0.5 s 앞 | `1202_ts_rpp` | **0/0** | 6/5 |
| | `1202_rpp` (낮) | **0/0** | 9/5 |

- 첫 방식의 켬 쪽 사건은 모두 다리 시작 +1.0 s(LOCAL_YIELD)와 +3.0 s(BLOCKED)다. `laps.sh`의 다리 시작은 `ros2 action send_goal` CLI를 띄운 때다.
  첫 cmd_vel 움직임까지 낮에는 1.9~2.8 s, 이번에는 2.9~4.1 s였다(이 PC에서 다른 세션의 Gazebo가 돌아 load average 20을 넘었다. CLI가 늦게 뜬 까닭으로 보이지만 따로 재지 않았다, 추측).
- **goal을 받은 시각은 기록에 없다**(이 키트의 Nav2는 INFO 로그를 찍지 않는다). goal을 받은 뒤 처음 나오는 흔적인 첫 `/plan`은 여섯 다리 모두 첫 움직임 0.04~0.06 s 앞이다([real_check/replay/plan_timing.txt](real_check/replay/plan_timing.txt)).
  그래서 움직이기 전 2.9~4.1 s는 대부분 로봇이 goal을 받기 전의 시간으로 보인다. 다만 goal을 받고 첫 `/plan`이 나오기까지(경로 계산) 걸린 시간은 재지 못했다(확인 안 됨).
- 둘째 방식([real_check/analysis/moved_start.py](real_check/analysis/moved_start.py))은 다리 시작을 첫 움직임 0.5 s 앞(첫 `/plan`보다 0.44~0.46 s 앞)으로 옮긴다. 여기서 고침 켬은 두 판 모두 0/0이다.
  경로 계산이 0.5 s보다 오래 걸렸다면 그 앞의 서 있던 시간이 이 재생에서 빠진다. 그 경우 실제 pode_fsm이 출발 전에 LOCAL_YIELD를 냈을지는 이 재생으로 알 수 없다.
  실제 pode_fsm이 Nav2 goal 다리를 처음부터 끝까지 감시한 자료는 아래 2절의 주문 판이고, 거기서는 두 다리 모두 0/0이다.
  끔 쪽 사건은 출발 직후 제자리 회전(옮긴 다리 시작 1 s 뒤 LOCAL_YIELD, 그 2 s 뒤 BLOCKED)과 목표 앞 회전(도착 0.2~1.0 s 전 LOCAL_YIELD)이다.
- 좌우 흔들기: 여섯 다리의 끝 회전은 0~33°, 0~1.2 s였고 각속도 부호가 바뀐 표본이 없다. 고침 켬 재생에 BLOCKED가 없다.

## 2. 주문 한 바퀴 (`1202_ts_order`, 18:59~19:03)

11-26 급행 판과 같은 구성이다: 손으로 P-1(스캔과 지도 차이 중앙값 2.1 cm로 확인), `DOCK_STUB=1 start.sh pode2 0.12 0.10 1.5708`, PC 관제 `results/2026-11-26/scenario/real_one_order_pode2.yaml`(주문 R-001, central · 팔 가짜, 도킹은 PC 대역).
관제 기록 [real_check/runs/fleet_1202_ts_order.log](real_check/runs/fleet_1202_ts_order.log), [real_check/runs/fleet_1202_ts_order.jsonl](real_check/runs/fleet_1202_ts_order.jsonl).

LOCAL_YIELD · BLOCKED(관제 로그와 로봇 `/pode2/state` 둘 다 확인):

| 판 | 코드 | controller | LOCAL_YIELD | BLOCKED | 시각 |
|---|---|---|---|---|---|
| `1202_ts_order` (이번) | main `b74b9911` (고침 켬) | RPP | **0** | **0** | 없음 |
| `1202_rl_b` (오늘 18:34, RL 시험) | `a8b1b65a` (고침 없음) | Nav2 goal 구간만 RL | 2 | 1 | 18:34:55.9 RECOVERING 1.4 s(E-1 → Q2 시작), 18:36:01.9 RECOVERING → 18:36:04.0 BLOCKED(O_OUT → E-1 끝) |
| `1126_express` (11-26) | 그날 main | RPP | 1 | 1 | 19:16:18.3 LOCAL_YIELD → 19:16:20.3 BLOCKED(O_OUT → E-1 끝) |

급행 뒤 O_OUT → E-1 끝의 큰 회전(odom 속도에서 뽑음: 앞으로 가는 속도 0.03 m/s 이하인 끝 구간):

| 판 | 회전 구간 | 길이 | 돈 각 | 각속도 부호 바뀜 | 그동안 상태 |
|---|---|---|---|---|---|
| `1202_ts_order` | 19:01:59.1~19:02:02.0 | 2.9 s | −148° | 0 | MOVING 그대로, 19:02:02.0 E-1 도착 |
| `1126_express` | 19:16:18.1~19:16:21.2 | 3.1 s | −153° | 0 | 19:16:18.2 RECOVERING → 19:16:20.2 BLOCKED, 19:16:21.2 도착 |

같은 크기의 회전(약 150°, 3 s)이 이번에는 정체로 세지지 않았다. 한쪽으로 꾸준히 도는 회전을 진행으로 보는 규칙이 실물에서 뜻대로 움직였다.

타임라인(첫 지시 ORDER_SENT부터의 초):

| 일 | 이번 (고침 켬, RPP) | 시각 | 11-26 RPP | 오늘 RL 판 (고침 없음) |
|---|---|---|---|---|
| 첫 지시 | 0.0 | 19:00:50.1 | 0.0 | 0.0 |
| E-1 (follow_path) | 1.2 | 19:00:51.3 | 1.2 | 1.2 |
| Q2 (nav_goal) | 15.8 | 19:01:05.9 | 16.1 | 15.8 |
| W 도착 | 22.7 | 19:01:12.8 | 22.9 | 23.1 |
| WORK 도킹 | 25.8 | 19:01:15.9 | 26.0 | 26.2 |
| W → O_X 출발 | 30.9 | 19:01:21.0 | 32.1 | 31.3 |
| O_X | 44.7 (13.8 s) | 19:01:34.8 | 46.2 (14.1 s) | 44.4 (13.1 s) |
| O | 48.0 | 19:01:38.1 | 49.4 | 47.8 |
| OUTBOUND 도킹 | 51.1 | 19:01:41.2 | 52.5 | 50.9 |
| 출고 뒤 P-1 지시 | 59.2 | 19:01:49.3 | 60.6 | 59.0 |
| O_OUT | 64.1 | 19:01:54.2 | 66.0 | 63.8 |
| LOCAL_YIELD → BLOCKED | 없음 | | 72.0 → 74.0 | 68.2 → 70.2 |
| E-1 (nav_goal) | 71.9 | 19:02:02.0 | 74.9 | 70.8 |
| P-1 주차 | 75.0 | 19:02:05.1 | 78.5 | 73.9 |

- O_OUT → E-1 구간은 7.8 s(11-26 8.9 s)다. BLOCKED가 E-1 도착 1 s 전에 났다가 도착으로 풀리던 장면이라 시간 차이는 작다. 달라진 것은 관제가 BLOCKED_WAIT를 기록하지 않는다는 점이다.
- 도킹 오차: WORK (1.3, −3.2) cm, OUTBOUND (4.7, 0.0) cm. 도착은 모두 받아들여졌다.
- 첫 Nav2 goal(E-1 → Q2)에서 오늘 RL 판에 있던 RECOVERING은 이번에 없었다. 그 판은 controller(RL)와 코드(고침 없음)가 함께 달라 어느 쪽 때문인지는 가르지 못한다(확인 안 됨).
- 경고: `bt_navigator`의 `Failed to get result for follow_path in node halt!` 1번(19:01:05.7, Q2 도착 직후. 오늘 RL 판에도 같은 자리에 있었다), 주차 뒤 서 있을 때 `pinky_bringup`의 `Failed to read motor data` 1번(19:02:12.4). 주기 놓침 0번.

## 볼 것에 대한 답

| 볼 것 | 결과 |
|---|---|
| LOCAL_YIELD · BLOCKED 수와 시각 | 주문 판 0/0(11-26 1/1, 오늘 고침 전 2/1). 왕복 판은 실제 0/0(pode_fsm IDLE), 재생으로 켬 0/0 · 끔 6/5 |
| 목표 앞 회전 중 RECOVERING · BLOCKED | 없음. E-1 앞 −148° 회전 2.9 s 동안 MOVING |
| 좌우 흔들기로 새로 생긴 BLOCKED | 없음. 두 판의 끝 회전에서 각속도 부호 바뀜 0번이라 흔들기 규칙이 걸릴 장면 자체가 없었다. 흔들리는 주행에서의 동작은 이번 판으로 확인하지 못했다 |

## 같이 적어 둘 것

- 두 판 모두 내릴 때 `stop.sh`가 `joint_state_pub`이 20 s 안에 안 꺼졌다고 실패로 나왔다(낮과 같은 경고). 직후 남은 주행 프로세스가 없음을 확인했다. `down.sh`는 이 경고 때문에 종료 코드 1로 끝났다.
- 주문 판은 한 번 돌렸다. 사용자가 본 것 가운데 접촉 · 정지 요청은 없었다.
- 자료: bag `real_check/robot/pode2/<판>/*.mcap.zst`, 로그 `real_check/robot/pode2/`(왕복 판)와 `real_check/robot/pode2/logs/`(주문 판), 실행 기록 `real_check/runs/`, 재생 출력 `real_check/replay/`.
- 스크립트 `real_check/scripts/`: `run_l1.sh` · `laps.sh`는 낮의 것을 출력 폴더만 바꿔 가져왔고, `up.sh` · `order.sh` · `down.sh` · `where.py`는 RL 시험(`exp/rl-real-2026-12-02`)의 것에서 RL 부분을 뺐다.
