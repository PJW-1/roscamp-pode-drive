# RL 정책 실물 첫 시험 (pode2, 2026-12-02 저녁)

정책 `store_arena_demohistsym`을 pode2(Pi 4)에 올려 처음 실물로 돌렸다. 판 A는 오늘 낮 MPPI · RPP 실측과 같은 왕복, 판 B는 11-26 RPP 급행 판과 같은 주문 한 바퀴다.
사용자가 로봇 옆에서 지켜봤다. 판 C(주문 여러 건)는 사용자 말로 하지 않았다.

## 한 줄 결과

- **판 A (O_OUT ↔ E-3 3바퀴): 6구간 모두 SUCCEEDED** (P-1 → O_OUT 첫 구간 하나와 O_OUT ↔ E-3 다섯 구간, 낮의 판과 같은 구성). 구간 11.4~20.1 s. 한 구간(lap2 B)이 20.1 s로 길었다. RPP(11.0~13.5 s)보다 느리고 MPPI L1(13.5~17.6 s)과 비슷하다.
- **판 B (주문 1건): 출고하고 P-1에 주차했다.** 첫 지시부터 주차까지 73.9 s(11-26 RPP 78.5 s). Nav2 goal 두 구간만 RL이 몰았고 나머지는 RPP다.
  controller가 바뀌는 순간에 goal 거절 · ABORTED는 없었다. 다만 첫 Nav2 goal 구간이 시작되고 약 0.8 s 뒤(첫 지시 2 s 뒤) RECOVERING 1.4 s가 한 번 있었다(11-26에는 없던 것).
- **추론 부하는 작다.** 추론 평균 0.36~0.40 ms, 호출 평균 0.74~0.79 ms(20 Hz 주기 50 ms). goal을 새로 받은 직후에만 추론이 2~6 ms까지 올랐다. 보드 CPU는 RPP 판과 같은 수준이다.
- 접촉 · 정지 요청은 없었다. 벽 · 선반에 가까웠던 순간이 있었는지는 사용자에게서 따로 듣지 못했다(확인 안 됨).

## 설치 · 배포

| 항목 | 내용 |
|---|---|
| 시작 전 | 다른 세션의 시뮬은 도메인 61 · 64, LOCALHOST, 디스커버리 서버 없음. 실물 서버(192.168.0.252:11811, 도메인 6)에는 토픽이 없었다. PC 디스커버리 서버가 꺼져 있어 켰다 |
| pode2 | 57 °C, `throttled=0x0`, 디스크 36 %, `apt-daily*.timer` 꺼짐. `SOURCE_COMMIT`은 `b107da32`였지만 키트 파일은 main `5191b286`과 md5가 같았다(표식은 손으로 쓰는 파일이다) |
| 설치 | `sudo apt install ros-jazzy-onnxruntime-vendor` → 0.1.1-1noble.20261026.232151 |
| 배포 | `exp/rl-real-2026-12-02` `a8b1b65a`에서 `WITH_RL=1 tools/real_pode/deploy.sh pinky@192.168.0.201` (`pode_rl_controller` 빌드 1분 21초) → 로봇 `colcon build` 10 패키지 37.1 s → `SOURCE_COMMIT` `a8b1b65a`(손으로 적음) |
| md5 (로봇 = PC) | `arena_v7_fine.pgm` e3e950d3…, `arena_v7_fine.yaml` a617f1da…, `arena_v7_a.pgm` 714ec194…, `arena_v7_keepout.pgm` d5ae3a87…, `policy.onnx` bb264647… |
| 띄우기 | `RL_POLICY=store_arena_demohistsym ./start.sh pode2 0.12 0.10 1.5708` (`MPPI` 없음, 판 B는 `DOCK_STUB=1` 추가) → `/pode2/controller_selector`에 `FollowPathRL` 3번 발행(transient_local) |
| RL 로드 | `FollowPathRL`, `FollowPathRLAlone` 둘 다 로드: obs 116, dt 0.050 s, v −0.05~0.12 m/s, w 1.00 rad/s |
| PC 관제 (판 B) | 같은 커밋으로 빌드한 `~/ros2camp/rl_real_ws_1202`, `scripts/order.sh` |

실행 스크립트는 [scripts/](scripts/)에 있다: `up.sh`(기록 · 띄우기 · selector), `legs.sh`(구간), `order.sh`(PC 관제), `down.sh`(내림 · 가져오기), `where.py`(띄운 뒤 스캔으로 자리 확인).

## 판 A: O_OUT ↔ E-3 왕복 (`1202_rl_a`, 18:23~18:28)

방법은 낮의 `results/2026-12-02/mppi_pi4_real`과 같다: 출발 P-1 (0.12, 0.10) 북쪽, A = O_OUT (0.18, 0.62), B = E-3 (0.64, 0.24), 3바퀴, 워밍업 없음, 관제 없이 `navigate_to_pose`, 구간 사이 2 s, 시간 초과 120 s.
다른 점: 첫 구간(P-1 → A) 뒤 사용자가 본 것을 확인하느라 71.6 s를 기다렸다. 아래 움직임 수치는 그 틈을 뺐다.

| 판 | 코드 | controller | 구간 결과 | 구간 시간 (순서대로) | 주기 놓침 경고 |
|---|---|---|---|---|---|
| `1202_rl_a` | `a8b1b65a` | RL (`FollowPathRL`, RotationShim이 감쌈) | 6/6 SUCCEEDED | 11.4, 12.1, 14.1, 20.1, 12.1, 13.0 s | 7번 (16.6~21.8 Hz) |
| `1202_l1` (낮) | main `c9a33ecd` | MPPI L1 | 6/6 | A↔B 13.5~17.6 s | 14번 |
| `1202_rpp` (낮) | main `c9a33ecd` | RPP | 6/6 | A↔B 11.0~13.5 s | 0번 |

움직임 나누기(odom 0.5 s 칸, 낮과 같은 기준, [analysis/motion.py](analysis/motion.py) → [analysis/motion.txt](analysis/motion.txt)):

| 판 | 범위 | 앞으로 | 제자리 회전 | 느림 | 멈춤 | 앞으로 갈 때 명령 속도 평균 |
|---|---|---|---|---|---|---|
| `1202_rl_a` | 84.4 s | 31.5 s | 26.5 s | 4.5 s | 22.5 s | 0.117 m/s |
| `1202_l1` | 93.6 s | 35.0 s | 29.5 s | 7.0 s | 22.5 s | 0.105 m/s |
| `1202_rpp` | 75.1 s | 32.5 s | 22.0 s | 0.5 s | 20.5 s | 0.101 m/s |

- RL이 RPP보다 긴 약 9 s는 제자리 회전(+4.5 s), 느림(+4.0 s), 멈춤(+2.0 s)이다. 앞으로 가는 시간은 1.0 s 짧다.
- 제자리 회전은 RotationShim과 목표 앞 방향 맞춤이 낸다. RL 시간 로그는 정책이 앞으로 몰 때만 찍히는데, 구간마다 4~7.5 s뿐이었다([analysis/summary.txt](analysis/summary.txt)).
- lap2 B(O_OUT → E-3, 20.1 s)가 가장 길었다. 그 구간의 RL 창은 7.5 s(다른 구간 4~5 s)다. 무엇이 시간을 썼는지는 bag을 아직 구간별로 나눠 보지 않았다(다음에 볼 것).
- 주기 놓침 7번은 모두 구간 시작이나 끝(새 goal · 새 경로 직후)에 났다: 18:26:17.8 · 17.9, 18:26:33.5, 18:27:11.5, 18:27:23.7, 18:27:25.0, 18:27:31.6.
- 첫 구간 도착 자세(AMCL): (0.216, 0.645), 목표에서 4.4 cm, 방향 84°(목표 83°). 후진 명령은 없었다.
- 접촉: 사용자가 멈추라고 하지 않았다. 근접은 확인 안 됨.

## 판 B: 주문 한 바퀴 (`1202_rl_b`, 18:31~18:38)

11-26 급행 판과 같은 구성이다: 로봇 `DOCK_STUB=1`, 손으로 P-1에 놓음, PC 관제 `results/2026-11-26/scenario/real_one_order_pode2.yaml`(주문 R-001, central · 팔 가짜, 도킹은 PC 대역 `real_dock_wait`).
띄운 뒤 스캔을 지도와 견줘 P-1에 있음을 확인했다(차이 중앙값 1.6 cm, `where.py`). 관제 기록 [runs/fleet_1202_rl_b.log](runs/fleet_1202_rl_b.log), [runs/fleet_1202_rl_b.jsonl](runs/fleet_1202_rl_b.jsonl).

구간별 controller(로봇 launch 로그의 RL 시간 로그와 관제의 구간 종류로 확인):

| 구간 | 종류 | controller | 비고 |
|---|---|---|---|
| P-1 → E-1 | follow_path | RPP | |
| E-1 → Q2 | nav_goal | **RL** (18:34:56.9~18:35:09.2) | 시작 직후 RECOVERING 1.4 s (아래) |
| Q2 → Q1 → W | follow_path | RPP | |
| W → O_X → O (급행) | follow_path | RPP | |
| O → O_OUT | follow_path | RPP | |
| O_OUT → E-1 | nav_goal | **RL** (18:35:57.5~18:36:00.6) | 끝의 제자리 회전에서 RECOVERING → BLOCKED (11-26과 같은 자리) |
| E-1 → P-1 | retreat | 후진 −0.05 m/s (18:36:04.5~18:36:07.6) | |

타임라인(첫 지시 ORDER_SENT부터의 초):

| 일 | 12-02 RL | 시각 | 11-26 RPP | 시각 |
|---|---|---|---|---|
| 첫 지시 | 0.0 | 18:34:53.9 | 0.0 | 19:15:06.3 |
| E-1 (follow_path) | 1.2 | 18:34:55.1 | 1.2 | 19:15:07.5 |
| Q2 (nav_goal) | 15.8 | 18:35:09.7 | 16.1 | 19:15:22.4 |
| W 도착 | 23.1 | 18:35:17.0 | 22.9 | 19:15:29.2 |
| WORK 도킹 | 26.2 | 18:35:20.1 | 26.0 | 19:15:32.3 |
| W → O_X 출발 | 31.3 | 18:35:25.2 | 32.1 | 19:15:38.4 |
| O_X | 44.4 (13.1 s) | 18:35:38.3 | 46.2 (14.1 s) | 19:15:52.5 |
| O | 47.8 | 18:35:41.7 | 49.4 | 19:15:55.7 |
| OUTBOUND 도킹 | 50.9 | 18:35:44.8 | 52.5 | 19:15:58.8 |
| 출고 뒤 P-1 지시 | 59.0 | 18:35:52.9 | 60.6 | 19:16:06.9 |
| O_OUT | 63.8 | 18:35:57.7 | 66.0 | 19:16:12.3 |
| LOCAL_YIELD | 68.2 | 18:36:02.1 | 72.0 | 19:16:18.3 |
| BLOCKED (2 s 뒤) | 70.2 | 18:36:04.1 | 74.0 | 19:16:20.3 |
| E-1 (nav_goal) | 70.8 | 18:36:04.7 | 74.9 | 19:16:21.2 |
| P-1 주차 | 73.9 | 18:36:07.8 | 78.5 | 19:16:24.8 |

- 관제 판정: 도착은 모두 받아들여졌다. 도킹 오차 WORK (2.0, −3.7) cm · OUTBOUND (5.0, −0.7) cm (11-26: (2.8, −5.3), (5.0, 0.9)). 구역 대기(ZONE 대기)는 없었다(로봇 한 대).
- RL 구간 시간: E-1 → Q2 14.6 s(11-26 RPP 14.9 s), O_OUT → E-1 7.0 s(11-26 8.9 s).
- **새로 나온 것:** 18:34:55.9 `MOVING -> RECOVERING wait` → 18:34:57.4 MOVING(관제 쪽 `LOCAL_YIELD ends MOVING after 1 s`). E-1 도착(18:34:55.1)으로 첫 Nav2 goal 구간(E-1 → Q2)이 시작되고 약 0.8 s 뒤, 첫 지시(18:34:53.9)에서는 2.0 s 뒤다. 11-26 RPP 판에는 이 자리에 없었다.
  RL로 바뀌는 goal의 첫 제자리 회전이 pode_fsm 정체 감시에 걸린 것으로 보인다(추측, bag에서 그 순간의 yaw · cmd_vel을 아직 보지 않았다).
- **11-26과 같은 것:** 돌아오는 Nav2 goal(O_OUT → E-1) 끝에서 RECOVERING 2 s → BLOCKED, 0.6 s 뒤 E-1 도착. 목표 앞 제자리 회전을 정체로 세는 pode_fsm 문제로, main `b74b9911`의 회전 정체 고침(`nav_turn_one_way`) 대상이다. 이 시험의 코드(`a8b1b65a`)에는 그 고침이 없다.
- 경고: `bt_navigator`의 `Failed to get result for follow_path in node halt!` 1번(18:35:09.4, Q2 도착 직후 다음 지시로 넘어갈 때). 주기 놓침 0번. goal 거절 · ABORTED 없음.
- 움직임: 범위 73.7 s, 앞으로 45.5 s, 제자리 회전 5.5 s, 느림 4.0 s, 멈춤 19.0 s(도킹 대기 포함).

## CPU

기록 전체 평균이다(낮의 README와 같은 계산: 로봇 `cpu_log.py` 1 s 간격, 띄우는 동안과 기다린 시간 포함). 괄호는 주행 창만 본 값이다(CPU 기록에 벽시계가 없어 bag 시작 + 2 s로 맞춤, 오차 2 s쯤).

| 판 | 보드 | Nav2 컨테이너 | pode_fsm | 온도 | throttled |
|---|---|---|---|---|---|
| `1202_rl_a` | 67 % (73 %) | 1.05 코어 (1.14) | 0.41 코어 (0.48) | 56.4~73.5 °C | `0x0` |
| `1202_rl_b` | 69 % (72 %) | 1.09 코어 (1.15) | 0.38 코어 (0.45) | 62.3~75.4 °C | `0x0` |
| `1202_l1` (낮) | 70 % | 1.10 코어 | 0.48 코어 | 63.7~76.4 °C | `0x80000` |
| `1202_rpp` (낮) | 67 % | 1.07 코어 | 0.48 코어 | 63.7~75.4 °C | `0x80000` |

- RL 추론은 controller_server 스레드 안에서 돈다(ORT CPU 스레드 수는 로드 줄에 있다). 스레드별 CPU는 따로 뽑지 않았다.
  시간 로그로 보면 추론 평균 0.40 ms(판 A, 호출 598번) · 0.36 ms(판 B, 314번), 최대 6.1 ms. 20 Hz에서 추론이 쓰는 시간은 주기의 1 % 안팎이다.
- 호출 전체(관측 만들기 + 추론 + 뒤처리)는 평균 0.79 · 0.74 ms, 최대 6.8 ms(맨 첫 호출 하나는 10.2 ms). goal을 새로 받은 직후의 줄에서 추론 최대 2.1~6.1 ms, 호출 최대 3.1~10.2 ms가 나왔고 그 밖의 줄은 최대 2 ms 아래다.
- scan age(정책이 쓴 스캔의 나이) 최대 0.21 s.
- `1202_rl_a`의 기록 전체에는 사용자를 기다린 71.6 s가 들어 있어 낮의 두 판보다 정지 비율이 높다.
- 저녁 판의 `throttled`가 `0x0`인 것은 낮 이후 로봇을 다시 켰기 때문으로 보인다(추측).

## 이상한 순간과 bag 위치

bag은 `robot/pode2/<판>/`(scan, odom, cmd_vel, amcl_pose, particle_cloud, plan, plan_kept, tf, state), 로그는 `robot/pode2/logs/`에 있다(`zstd -d`로 푼다).

| 시각 | 판 | 일 |
|---|---|---|
| 18:26:43~18:27:03 | `1202_rl_a` | lap2 B가 20.1 s (다른 구간 11~14 s). RL 시간 로그는 18:26:50.5~18:26:58.0 |
| 18:26:33.5 | `1202_rl_a` | 주기 놓침 16.6 Hz (가장 낮음) |
| 18:34:55.9~18:34:57.4 | `1202_rl_b` | 첫 Nav2 goal 시작 뒤 RECOVERING 1.4 s (새로 나옴) |
| 18:35:09.4 | `1202_rl_b` | `Failed to get result for follow_path in node halt!` |
| 18:36:01.9~18:36:04.6 | `1202_rl_b` | O_OUT → E-1 끝 RECOVERING → BLOCKED (11-26과 같음) |

## 같이 적어 둘 것

- 판 A를 내릴 때 `stop.sh`가 `joint_state_pub`이 20 s 안에 안 꺼졌다고 실패로 나왔다(낮과 같은 경고). 직후 남은 프로세스 0을 확인했다. 판 B는 정상으로 내려갔다.
- 판 A와 B 사이에 PC 디스커버리 서버를 한 번 껐다 켰다(창에서 백그라운드로 옮김). 그때 로봇 묶음은 내려가 있었다.
- 판 B 동안 이 PC에서 다른 세션의 Gazebo(도메인 61)가 돌아 load average가 22~32였다(12코어). 관제 이벤트 시각에 영향이 있었을 수 있다(확인 안 됨). 로봇 쪽 수치와는 관계없다.
- 시험 뒤 pode2는 사용자 말로 main으로 되돌렸다: main `b74b9911`에서 `deploy.sh` → 로봇 `colcon build` 10 패키지 31.8 s → `SOURCE_COMMIT` `b74b9911`, `pode_fsm` 소스 · 설치본 md5가 main과 같다.
  `ros-jazzy-onnxruntime-vendor`와 로봇의 `pode_rl_controller`(소스 · 설치)는 지우지 않아 남아 있다.

## 다음에 볼 것

- `1202_rl_a` lap2 B: 20.1 s 가운데 회전 · 멈춤이 얼마인지, RotationShim이 경로마다 끼어든 것인지(낮 MPPI에서 본 것과 같은 원인인지).
- 판 B 첫 Nav2 goal의 RECOVERING: 그 순간의 yaw · cmd_vel. 회전 정체 고침이 들어간 main에 RL을 올리면 없어지는지.
- 판 A에서 RL이 RPP보다 제자리 회전이 4.5 s 긴 까닭: `FollowPathRLAlone`(RotationShim 없음)으로 같은 왕복을 돌려 비교.
- 벽 · 선반과의 거리: bag의 scan 최소 거리를 구간별로 뽑는다(이번에는 뽑지 않았다).
- 주문 여러 건(판 C)과 다른 로봇이 있는 장면은 하지 않았다.
