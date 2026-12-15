# 로봇 CPU 최적화 계획 (D45, 12-15)

- 기준선: `docs/perf/cpu_baseline_1214.md`(12-14 판들), `results/2026-12-15/perf_step1/README.md`(12-15 1단계 재기, pode3 서 있기)
- 셈: `tools/real_pode/cpu_log.py`(`--match`에 로봇 쪽 프로세스 전부) + `tools/perf/cpu_summary.py`
- 범위: **주행 동작이 바뀌지 않는 것만.** 주행이 바뀔 수 있는 것은 맨 아래 "나중에"로 뺀다(사용자 12-15 09:50).

## 1단계에서 알게 된 것 (12-15 서 있기, 한 코어 = 100 %)

보드 69.7 %.

| 프로세스 | CPU |
|---|---|
| Nav2 | 99.0 |
| 제조사 bringup | 33.5 |
| FSM | 31.1 |
| 라이다 | 22.4 |
| aisle_first | 20.5 |
| 카메라 송출 | 15.2 |
| bag 기록 | 8.6 |
| cmd_watchdog | 4.2 |
| robot_state_publisher | 2.7 |
| peer_obstacles | 2.4 |

- **파이썬 노드 CPU는 거의 "깨어나는 비용"이다.** rclpy 실행기 일(대기 목록 만들기 · 메시지 받기)이 FSM 94 %, aisle_first 99.6 %, cmd_watchdog 100 %다. 오는 메시지 수 × 구독 · 타이머 수에 비례한다.
- **/tf 55 Hz = odom 30(bringup) + AMCL 10 + 빈 메시지 15.** 빈 메시지는 bringup이 낸 관절 상태 이름(`left_wheel_joint`)이 모델(`l_wheel_joint`)과 안 맞아, robot_state_publisher가 내는 것이다. tf를 듣는 노드를 모두 깨운다.
- **관절 상태는 원래 두 군데서 냈고 아무도 안 썼다.** jsp는 12-15에 껐다(16.7 %). bringup 쪽(30 Hz)이 남았다. 몸 검사는 몸 다각형(footprint)으로 하고, odom은 bringup이 엔코더로 직접 내므로 바퀴 프레임과 무관하다.
- **FSM이 /tf · /odom을 쓰는 곳:** 로봇 자세, 코스트맵 좌표 변환, odom에서 속도(v, w)만. aisle_first는 초당 5번 로봇 위치만 쓴다.
- **Nav2**는 큰 덩어리 없이 노드마다 고르게 쓴다(따로 띄우면 노드당 약 9 % 바닥).

## 원칙

- 바꿀 때마다 키트 스위치로 넣고 **기본 꺼짐.** 확인이 끝나면 시연 프로필에서 켠다.
- 단위 시험 · 키트 시험을 통과하고, 바뀐 것마다 리뷰는 한 번.
- 판 수는 최소로. 실물 비교는 2단계를 묶어 한 번에 한다(3단계).
- 각 항목의 효과는 지금은 추정이다. 3단계에서 잰다.

## 2단계: 동작은 같고 일만 줄이기

| # | 무엇 | 어떻게 | 어디 | 스위치(안) | 효과(추정) |
|---|---|---|---|---|---|
| 2-1 | **빈 tf 없애기** | bringup의 관절 상태 토픽을 아무도 안 듣는 이름으로 돌린다. robot_state_publisher가 받지 않아 빈 tf가 사라진다. 제조사 코드는 안 건드린다 | `tools/real_pode/real_pode.launch.py`(제조사 bringup을 펼치는 곳) | `NO_JOINT_STATES=1` | tf 55 → 40 Hz. tf를 듣는 모든 노드가 초당 15번 덜 깸 + robot_state_publisher 2.7 % |
| 2-2 | **bringup이 관절 상태를 안 내기** | 2-1 뒤 bringup CPU를 다시 재고, 남은 몫이 의미 있으면 제조사 코드에서 관절 상태 내기를 뺀다. 고친 부분은 우리 저장소 패치로 배포한다 | 로봇에 깔린 제조사 bringup | 2-1과 같은 스위치 | bringup 33.5 중 몇 % |
| 2-3 | **자세 · 속도 중계 노드(C++)** | `map → base_footprint` 자세, `map → odom` 변환, odom 속도를 한 메시지(`nav_msgs/Odometry`, map 기준)로 초당 20번 낸다. 새 프로세스를 늘리지 않게 Nav2 컨테이너 안 컴포넌트로 띄운다 | 새 패키지(예: `pode_pose_relay`), `nav2.launch.py` | `POSE_RELAY=1` | 2-4 · 2-5의 바탕 |
| 2-4 | **aisle_first를 중계 메시지로** | 파이썬 TF 리스너를 빼고, 중계 메시지에서 위치를 받는다 | `pode/pode_aisle_first/pode_aisle_first/node.py` | `POSE_RELAY=1` | 20.5 → 몇 % |
| 2-5 | **FSM 입력 · 깨어남 줄이기** | 1) /tf · /odom 구독(보조 노드)을 빼고 중계 메시지 하나만 받는다(자세 · 코스트맵 좌표 변환 · 속도). 2) 실행기 스레드 8개 → 필요한 만큼(막히는 콜백이 있는지 먼저 확인). 3) 타이머 정리: 제어 20 · 상태 5 · 마커 2 Hz. 마커는 받는 쪽이 없으면 안 낸다. 4) 로컬 코스트맵 구독(1.7 Hz, 통째)은 쓰는 곳(비었는지 확인 등)을 보고, 필요할 때만 받을 수 있는지 본다 | `pode/pode_fsm/pode_fsm/node.py` | `POSE_RELAY=1`, `FSM_LEAN=1` | 31.1 중 상당 부분 |
| 2-6 | **작은 노드 정리** | cmd_watchdog(초당 20번 타이머 + cmd_vel)는 안전 장치라 작은 C++ 노드로 옮긴다. peer_obstacles · plan_keep은 구독 · 타이머를 줄이거나 한 프로세스로 합친다. battery_publisher는 제조사 것이라 그대로 둔다 | `tools/real_pode/cmd_watchdog.py`, `pode/pode_peer_obstacles`, `pode/pode_plan_keep` | `WATCHDOG_CPP=1` 등 | 약 5 ~ 7 |
| 2-7 | **Nav2 정리(재 보고)** | 수명 관리자 셋(navigation · localization · keepout)을 줄일 수 있는지, bond 심장박동을 끌 수 있는지(끄면 노드가 죽은 걸 늦게 앎 → 득실 확인). 컨테이너 방식(`_isolated`)은 MPPI 주기 때문에 그대로 둔다 | `pode/pode_nav_config/launch/nav2.launch.py`, `params/nav2_params.yaml` | `NAV_LEAN=1` | 작을 수 있음 |
| 2-8 | **로봇 bag 토픽 줄이기** | 판정에 안 쓰는 큰 토픽(예: `particle_cloud`)을 로봇 bag에서 뺀다. bag이 구독하면 AMCL이 입자 묶음을 매번 만들어 보낸다. 판정에 쓰는 토픽은 그대로 둔다 | 키트 bag 설정 | `BAG_LEAN=1` | bag 8.6 일부 + 주행 중 AMCL |
| 2-9 | **카메라 색 변환 빼기(제안만)** | libcamera가 인코더가 받는 형식(I420/NV12)으로 바로 내면 `videoconvert`가 필요 없다. 팀원 파트라 제안만 보낸다 | `pode/pode_vision/scripts/camera_tx.sh`(팀원) | — | 15.2 중 대부분 |

- 측정 도구 자체(`cpu_log.py`, 약 16 %)는 재는 판에서만 띄운다. 시연에는 없다.
- 키트 정리 결함: Nav2를 노드별로 띄운 스택을 내릴 때 map_server_fine · plan_keep이 남았다(12-15). 2-7을 하며 같이 고친다.

### 순서

1. 2-1 → 바로 재기(서 있기 150 s) → 2-2를 할지 정함
2. 2-3 → 2-4 · 2-5
3. 2-6, 2-8
4. 2-7(재 보고 효과가 있을 때만)
5. 2-9는 아무 때나 제안

## 3단계: 확인

- 스위치마다 단위 시험 · 키트 시험을 통과한다.
- 실물 비교(판 수 최소):
  - 서 있기: 같은 판에서 2단계 스위치 끔 150 s / 켬 150 s(1단계와 같은 조건 · 도구).
  - 주행: 스위치를 다 켠 시연 순서 한 판. 비교 대상은 12-14 기록(7단계 카메라 없음, 8단계 카메라 있음)이고, 조건 차이(jsp · aisle_first)를 적는다.
- 볼 것: 보드 평균 · p95, 프로세스별 CPU, 주행 제어 20 Hz 놓침(분당), 소프트 온도 제한 초, MPPI 한 번 계산 p50 · p95.
- 안전(성공 · 접촉 0 · 10 s 정지 0)은 그대로 통과/불통으로 본다.
- 목표 값은 비교 판 전에 정해 커밋한다(아직 정하지 않음).
- 통과하면 main 병합 → 시연 프로필에서 켠다.

## 나중에 (주행이 바뀔 수 있음, 지금은 안 함)

- ~~라이다 스캔 모드(지금 DenseBoost, 22.4 %)~~ **안 함(사용자 12-15 13:51).** 라이다 노드는 이미 C++(제조사 드라이버)라 옮겨서 줄일 게 없고, 줄이려면 점 수를 줄여야 하는데 얇은 다리 · 기둥을 놓칠 수 있어 주행이 바뀐다.
- 코스트맵 칸 크기 · 갱신 주기, AMCL 입자 수(D47 bag 재생 튜닝 결과와 같이), MPPI 묶음 크기.
- 제조사 bringup C++ 재작성.
- IMU 켜기(D47 EKF): BNO055 100 Hz라 켜면 CPU가 는다. 이 계획의 결과와 같이 본다.
