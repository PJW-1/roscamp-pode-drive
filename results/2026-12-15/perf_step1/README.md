# 12-15 최적화 1단계 재기: pode3 서 있기 (판정 없음)

조건과 순서는 판 전에 적은 `plan.md`다. 로봇 코드는 main `d1ae9fe7` 그대로(md5 확인), 저장소 코드 파일은 바꾸지 않았다.
단위: 보드는 4코어 평균 %, 프로세스는 한 코어 = 100 %.

## 1. 프로세스별 CPU (composition 켬, 150 s, 12:26:25 ~)

카메라 송출 · 로봇 bag 켬, 관제 · goal 없음, `NAV_CTL=a3g AISLE_FIRST=1 NO_JSP=1`. 온도 62.8 → 69.1 °C(최대 70.1), throttled 0x0.

| 프로세스 | 평균 | p95 | 최대 |
|---|---|---|---|
| Nav2 컨테이너 | 99.0 | 103.0 | 106.0 |
| 제조사 bringup | 33.5 | 35.0 | 36.0 |
| FSM(pode_fsm) | 31.1 | 33.0 | 34.0 |
| sllidar(라이다) | 22.4 | 24.0 | 25.0 |
| aisle_first | 20.5 | 22.0 | 23.0 |
| 카메라 송출(gst-launch) | 15.2 | 17.0 | 17.0 |
| bag 기록(ros2 bag record) | 8.6 | 10.0 | 10.0 |
| cmd_watchdog | 4.2 | 5.0 | 5.0 |
| robot_state_publisher | 2.7 | 4.0 | 4.0 |
| peer_obstacles | 2.4 | 3.0 | 4.0 |
| plan_keep | 0.6 | 2.0 | 3.0 |
| battery_publisher | 0.4 | 2.0 | 3.0 |
| ros2 launch 본체 | 0.2 | 1.0 | 2.0 |
| **기록한 프로세스 합** | **240.8** | | |
| **기록하지 않은 몫** | **38.1** | | |
| **보드 평균** | **69.7 %**(×4 = 278.9) | 74.0 | 87.0 |

- scan_filter는 떠 있지 않았다(프로필에 없음). joint_state_publisher도 없다.
- 기록하지 않은 몫은 같은 때 `top`(5 s 간격 둘째 화면, 두 번)으로 나눴다.
  - 기록기 `cpu_log.py` 자신 15.9 ~ 16.4(자기 pid는 빼고 세게 되어 있다)
  - 커널 스레드 14.0(kworker events_unbound, Wi-Fi brcmf, vchiq 등)
  - 재기용 ssh · top 1.4
  - 나머지 6 안팎은 특정 프로세스에 잡히지 않는 시간이다.
  - 빠진 로봇 프로세스는 없어 다시 재지 않았다. 커널 스레드는 명령줄이 비어 `--match`로 잡을 수 없다.
- `tools/perf/cpu_summary.py` 출력(`raw/cpu_summary_*.txt`)은 같은 이름의 프로세스를 더하지 않고 평균 낸다. `ros2`가 launch(0.2)와 bag(8.6) 둘이라 4.4로, 나머지가 42.5로 나온다. 위 표는 pid별(`scripts/pid_summary.py`)이다.

### 8단계 서 있기(12-14 20:26 ~ 20:28)와 나란히

| | 8단계 pode3 | 오늘 |
|---|---|---|
| 보드 평균 | 74.4 ~ 74.5 | 69.7 |
| Nav2 | 113.2 ~ 113.4 | 99.0 |
| FSM | 37.8 ~ 38.7 | 31.1 |
| 나머지(보드×4 − Nav2 − FSM) | 145.7 ~ 146.6 | 148.8 |

조건 차이(모두 12-14 launch 로그 · 프로필로 확인):
- 8단계에는 joint_state_publisher가 있었다(12-15 오전 측정 16.7 %). 오늘은 없다.
- 오늘은 aisle_first가 있다(20.5 %). 8단계 launch에는 없었다.
- 8단계는 관제 · 청소 로봇이 함께 있었고, 격리된 뒤의 서 있기다. 오늘은 한 대뿐이다. PC 쪽 구독(관제 · RViz)이 있었는지는 이 문서로 가르지 못한다.
- 온도: 8단계 이 구간 최대 81.8 °C, 오늘 70.1 °C(둘 다 소프트 제한 0 s).
- 기록기 `--match`: 8단계 2개, 오늘 16개. 기록기 자신의 몫(오늘 약 16)이 나머지에 들어간다.
- 그래서 Nav2 · FSM이 낮은 까닭을 한 가지로 가르지 못한다.

오늘 나머지 148.8의 구성: 제조사 bringup 33.5 + 라이다 22.4 + aisle_first 20.5 + 카메라 15.2 + bag 8.6 + cmd_watchdog 4.2 + robot_state_publisher 2.7 + peer_obstacles 2.4 + 작은 것 1.2 + 기록기 약 16 + 커널 스레드 약 14 + 그 밖.

## 2. 토픽 초당 횟수 (PC에서 10 s, 1의 창이 끝난 뒤)

| 토픽(/pode3/…) | Hz | 비고 |
|---|---|---|
| tf | 55.3 | bag으로 나누면 odom→base_footprint 30.0(bringup), map→odom 10.0(amcl), **빈 메시지 15.0(robot_state_publisher)** |
| tf_static | 0 | robot_state_publisher가 한 번 냄(transient local). 변환 13개(bag) |
| odom | 30.1 | |
| scan | 10.1 | |
| joint_states | 30.1 | **나온다.** 제조사 bringup이 낸다(발행자 1) |
| state | 5.0 | |
| local_costmap/costmap | 1.7 | costmap_updates 0 |
| global_costmap/costmap | 0.7 | costmap_updates 0 |
| plan · plan_kept · amcl_pose · particle_cloud | 0 | 서 있고 goal이 없어서 |

- 빈 tf 15 Hz: bringup의 joint_states 이름은 `left_wheel_joint` · `right_wheel_joint`인데 URDF는 `l_wheel_joint` · `r_wheel_joint`다. 그래서 robot_state_publisher가 변환 없는 tf를 내는 것으로 추정한다(joint_states를 끊어 보는 2-1 판에서 확인한다). 빈 tf도 tf를 듣는 모든 노드를 깨운다.
- jsp를 끄면 바퀴 · 캐스터 프레임 4개(l_wheel, r_wheel, caster_roate_link, caster_wheel)가 빠진다. 8단계 bag(jsp 켬)에는 각 12.2/s로 있었고 오늘 bag에는 없다. 나머지 프레임은 같다.

## 3. 파이썬 노드 함수별 (py-spy 0.4.4, 30 s씩)

`--nonblocking --gil -r 50`. 활성 비율은 표본 / (30 s × 50 Hz)이며 파이썬이 GIL을 쥔 시간이다(프로세스 CPU에는 GIL 밖의 C 코드 · DDS 스레드가 더 든다).

| 노드 | 프로세스 CPU | 활성 비율 | 자기 시간 상위 5개 함수 |
|---|---|---|---|
| pode_fsm | 31.1 | 21.7 % | `_wait_for_ready_callbacks` 29.1, `_take_subscription` 10.7, `wait_for_ready_callbacks` 5.5, `enter_context`(contextlib) 5.2, `add_to_wait_set` 4.6 |
| bringup | 33.5 | 25.5 % | `_wait_for_ready_callbacks` 26.7, `Publisher.publish` 15.7, `add_to_wait_set` 6.0, `Serial.read` 3.9, `can_execute` 3.1 |
| aisle_first | 20.5 | 16.8 % | `_wait_for_ready_callbacks` 38.9, `_take_subscription` 6.7, `add_to_wait_set` 6.3, `enter_context` 5.2, `wait_for_ready_callbacks` 4.8 |
| cmd_watchdog | 4.2 | 2.1 % | `_wait_for_ready_callbacks` 40.6, `enter_context` 12.5, `add_to_wait_set` 12.5, `_push_exit_callback` 9.4, `wait_for_ready_callbacks` 9.4 |
| peer_obstacles | 2.4 | 1.6 %(표본 24) | `_wait_for_ready_callbacks` 50.0, `Publisher.publish` 25.0, `create_cloud_xyz32` 8.3, `seconds_nanoseconds` 8.3, `create_cloud` 4.2 |
| plan_keep | 0.6 | 0.7 %(표본 11) | 표본이 적어 순서가 뜻이 없다 |
| battery_publisher | 0.4 | 0.1 %(표본 2) | 표본이 적어 순서가 뜻이 없다 |

모두 rclpy 안쪽 함수라, 표본을 우리 콜백과 실행기 일로 다시 나눴다(`scripts/pyspy_callbacks.py`, `raw/pyspy_callbacks.txt`).

| 노드 | 실행기(대기 목록 만들기 · 깨어남 · 메시지 받기) | 우리 콜백 |
|---|---|---|
| pode_fsm | 94.2 % | `_publish_state` 3.1, `_tick` 2.1, `_log_state` 0.6 |
| aisle_first | 99.6 % | `tick` 0.4 |
| bringup | 68.3 % | `update_and_publish` 30.4(모터 시리얼 읽기 · odom · tf 내기), `_publish_joint_states` 1.3 |
| cmd_watchdog | 100 % | |
| peer_obstacles | 54.2 % | `publish` 45.8 |

- 파이썬이 GIL을 쥔 시간의 대부분은 rclpy 실행기(대기 목록 만들기 · 깨어남 · 메시지 받기)였다. GIL 밖의 C 코드 · DDS 스레드는 이 표본에 없으므로 프로세스 CPU 전체를 나눈 값은 아니다. 깨어나는 횟수(tf 55 · odom 30 Hz 등)와 구독 · 타이머 개수가 늘수록 커진다고 추정한다(횟수를 바꿔 잰 적은 없다).

## 4. Nav2 노드별 CPU (composition 끔, 150 s, 12:32:33 ~)

로봇 배포 사본 `real_pode.launch.py`의 `FIXED["use_composition"]`만 잠시 false로 바꿨고, IDLE 뒤 바로 되돌렸다(md5 같음). 온도 75.9 → 77.9 °C, throttled 0x0. 보드 85.2 %.

| Nav2 노드 | 평균 | p95 |
|---|---|---|
| controller_server | 20.6 | 22.0 |
| lifecycle_manager_navigation | 15.5 | 17.0 |
| planner_server | 15.4 | 17.0 |
| bt_navigator | 14.4 | 16.0 |
| amcl | 13.6 | 15.0 |
| lifecycle_manager_localization | 13.2 | 14.0 |
| behavior_server | 12.9 | 14.0 |
| lifecycle_manager_keepout | 11.0 | 12.0 |
| keepout_mask_server | 9.8 | 11.0 |
| map_server | 9.5 | 10.0 |
| costmap_filter_info_server | 9.3 | 11.0 |
| map_server_fine | 9.2 | 10.0 |
| **합** | **154.4** | |

- 컨테이너 한 프로세스(99.0)보다 55 크다. 프로세스마다 DDS 참가자 · 실행기가 따로 생기는 몫으로 추정한다(따로 재지 않았다). 일이 거의 없는 map_server도 9 %대라, 이 바닥값을 빼고 노드 사이 크기 순서로만 읽는다.
- 같은 판의 다른 프로세스: bringup 31.9, FSM 31.6, aisle_first 20.2, 카메라 16.6, 라이다 14.8(1 · 5의 22와 다름, 까닭 모름), bag 8.3.

## 5. composition 켬으로 되돌린 뒤 (90 s, 12:38:40 ~)

보드 71.3 %, Nav2 102.5, FSM 30.5, bringup 33.5, 라이다 22.0, aisle_first 20.3, 카메라 15.8, 기록하지 않은 몫 41.9. 1과 같은 수준이다(온도 73.0 → 75.0 °C).

## 6. IMU (추가 요청)

- 시연 프로필로 띄운 상태의 토픽 92개 가운데 IMU 토픽도, `sensor_msgs/msg/Imu` 형식 토픽도 없다.
- 로봇에 깔린 핑키 `bringup_robot.launch.xml`에는 IMU 노드도, 켜는 인자도 없다.
- 핑키 패키지 `pinky_imu_bno055`는 깔려 있다(실행 파일 `main_node`, launch 파일 없음). 소스 기준:
  - `/dev/i2c-0` 0x28의 BNO055를 IMU 모드(가속도 + 자이로 융합, 지자기 없음)로 두고 `imu_raw`(SystemDefaultsQoS)를 낸다. 기본 100 Hz.
  - frame_id `imu_link`(URDF에 있음). 공분산은 세 칸 모두 대각 0.01 고정값이다(측정값 아님).
- 보드: pode3 `/dev/i2c-0` 0x28의 칩 ID 레지스터가 0xA0으로 읽혔다(BNO055). 카메라를 내린 뒤 한 번 읽기만 했다. 로봇 bringup launch에 IMU가 없으므로 노드는 띄우지 않았다.
- 예전 기록(`results/2026-11-24/measure_2026-11-24.md`): pode1은 노드를 따로 띄워 29.2 Hz, pode2는 노드가 초기화에서 멈췄다.

## 7. 판 중에 생긴 일

1. **py-spy 기본 방식이 스택을 내렸다(12:30:57).** ptrace로 멈추는 표본 뜨기가 제조사 bringup의 시리얼 `termios.tcdrain`(`dynamixel_driver.py:78`)을 EINTR로 끊었다. bringup이 예외로 끝나고, launch가 필수 프로세스 종료로 전체를 내렸다. 로봇은 서 있었고 움직임 명령은 없었다.
   - 그래서 기본 방식 결과 중 pode_fsm · bringup(`raw/pyspy_*.txt`)은 쓰지 않는다. 기본 방식은 기다리는 스레드도 활성으로 셌다(pode_fsm 활성 비율 216.8 %, 82 %가 `queue.get` · `wait_set.wait` 줄).
   - `--nonblocking --gil`로 다시 재었고 7개 노드 모두 끝날 때까지 state IDLE이었다.
2. **composition 끔 스택이 깨끗이 내려가지 않았다(12:35).** `stop.sh` 뒤 20 s가 지나도 `map_server_fine` · `plan_keep`이 남아 다음 start.sh가 "already running"으로 거절됐다. 두 pid를 손으로 내렸다(plan_keep은 TERM에 안 끝나 KILL). composition 켬 스택은 마지막에 `stop.sh`로 깨끗이 내려갔다.
3. 셈 스크립트 `cpu_summary.py`의 같은 이름 평균 문제(1절).

## 8. 끝난 뒤 상태

- pode3: 스택 · bag · 카메라 · 기록기 모두 내림, ROS 프로세스 0, `/tmp/perf1215`(py-spy 포함) 지움, 배포 파일 md5 같음(`d1ae9fe7`). PC 디스커버리 서버도 내림.
- 로봇의 bag(`~/nav2fleet_real/bags/1215_perf1`)과 launch 로그는 로봇에도 그대로 있다.

## 파일

- `raw/`: cpu csv 3개(stand · nocomp · comp2), `pid_summary_*` · `cpu_summary_*`, ps · top · pid 표, 토픽 목록 · 횟수 · 발행자, py-spy 원본(`pyspy2_*.txt` = 쓰는 것, `pyspy_*.txt` = 기본 방식, 쓰지 않음)과 요약, 실행 로그 `run.log`
- `robot/1215_perf1/1215_perf1_0.mcap.zst`: 판 전체 로봇 bag(풀면 82 MB, 한 조각. `zstd -d` 뒤 `metadata.yaml`과 같은 폴더에 두면 `ros2 bag`으로 읽는다)
- `robot/launch_*.log`: 12:25 켬, 12:31 끔, 12:37 켬
- `scripts/`: 판 도구. `pid_summary.py`, `pyspy_top.py`, `pyspy_callbacks.py`, `tf_frames.py`
