# pode_fsm 주행 중 CPU 줄이기 1단계 (P0 · P1 · P2 · bag 비용) — 2026-11-30

Jira TT-56. 계획: Drive `Pi4_CPU_여유_만들기_계획_2026-11-27.md` 10절.
목표: Pi 4에서 pode_fsm 주행 중 CPU ≤ 25 % (지금 55~57 %, 정지 38.7 %).

## 한 줄 결론

**조용한 PC 재측정(11-30 19:37~19:54, gz 없음, 1분 load 0.3~0.9)에서 p12(P1+P2)가 세 조건 모두 2 SE 넘게 줄였다: 주행 9.7 → 7.5 %(−23 %), 정지 7.9 → 6.4 %(−19 %).**
P1만은 주행 −9 %, P2만은 주행 −10 %다. 채택 조건 1(2 SE, 짝 바퀴 3개)과 2(`pode/pode_fsm/test` 전체 통과)는 채웠다.
재측정 중 보조 노드 스레드의 종료 예외(`RCLError: failed to initialize wait set`)가 p2 · p12에서 9판 중 1 · 2판 나와 고쳤다(아래 "조용한 PC 재측정" 절).
12-01 새벽에 남은 두 확인도 통과했다(아래 "12-01 새벽 남은 측정" 절).
- 자세 지연: main 61.4 ± 5.0 ms, p12 58.8 ± 4.6 ms(각 12판). 차이 −2.6 ms로 2 SE(13.6 ms) 안이다.
- 종료 경고: 각 12판을 돌렸다(main은 고치기 전 148a51cf, p12는 고친 코드). 경고가 나온 판은 main 1판(`RCLError`), p12 0판이다.

P2(런타임 QoS 불일치 · 타입 불일치 경고를 끈다, 아래 "느슨해진 기준")는 사용자가 그대로 받기로 정했다. 남은 것은 Pi 4 실측(실물 날)이다.
아래 "결과" 절의 표는 Gazebo 2개가 돌던 때의 예비값이다.

## 브랜치

| 브랜치 | 머리 | 내용 |
|---|---|---|
| `perf/pode-fsm-drive-cpu-2026-11-27` | 이 보고서 커밋 | P0 재현 틀 + 측정 도구 + P1 + P2 (main 209c2881에서 땀, merge로만 이음) |
| `perf/pode-fsm-drive-cpu-2026-11-27-p1` | 80dc79f9 | P0 + P1 (로컬) |
| `perf/pode-fsm-drive-cpu-2026-11-27-p2` | 30ef3560 | P0 + P2 + QoS 시험 보강 (로컬) |

## 바꾼 것

- **P1** `pode/pode_fsm/pode_fsm/node.py` `SideNode`(570행 근처): 보조 노드(이름공간 따름, rosout · 파라미터 서비스 없음)와 전용 `SingleThreadedExecutor` 스레드를 둔다.
  - 액션 클라이언트 셋(follow_path, backup, nav goal)을 보조 노드 `pode_fsm_actions`에 둔다. 이름은 `resolve_topic_name`으로 풀어 이름공간 · remap을 따른다.
  - 결과 · 취소 콜백은 보조 스레드에서 돌고, 전처럼 주 노드 `_lock`을 잡는다.
  - `destroy_node`는 보조 실행기를 먼저 멈추고 → 클라이언트를 없애고 → 노드를 없앤다.
  - `FrequentInputs`(11-25 TF · odom 입력 노드)도 같은 `SideNode`를 쓴다.
- **P2** `node.py` `create_publisher` · `create_subscription`의 기본 이벤트 콜백을 `use_default_callbacks=False`로 둔다. 주 노드의 QoS 이벤트 handler가 20개에서 0개가 된다.
- **P0** `docs/pode_fsm_cpu_2026-11-25/replay_inputs.py --condition legacy|stop|drive|drive_nofb`
  - 11-26 pode2 bag의 메시지 시각 · 개수는 그대로 두고 자세 값만 바꾼다.
  - 관제 흉내: heartbeat 2 Hz, `/fleet/robots` 5 Hz.
  - drive: move_to로 고리 경로(약 54 m)를 보내고, 가짜 follow_path가 0.15 m/s로 움직이며 피드백을 20 Hz로 낸다. drive_nofb는 피드백만 뺀다.
- 측정 도구 `docs/pode_fsm_cpu_2026-11-27/`: `rounds.sh`(갈래 동시 측정, 조건마다 load · gz 기록), `summarize.py`(평균 ± SE, 바퀴별 main − 후보 차이 2 SE 판정, 주행 조건이 깨진 판 제외), `bag_cost.sh`.

## 판정 규칙 (측정 전에 고정, 7878c06f)

- 갈래 main(209c2881) · p1 · p2 · p12를 서로 다른 도메인(81~84)에서 동시에 돌린다. 조건 stop · drive · drive_nofb마다 3바퀴.
- 한 판: 재현기 → 6 s 뒤 pode_fsm `/pode2` → 13 s 워밍업(`measure.sh`의 `sleep 13`. py-spy 판만 2 s를 더 기다려 15 s) → 60 s 동안 `/proc` utime+stime.
- 입력: 11-26 pode2 bag 820~910 s 구간(tf 66~67 msg/s, odom 30 Hz), costmap 2 Hz.
- 채택 조건:
  1. 주행 조건에서 같은 바퀴의 main − 후보 차이 3개의 평균이 그 SE의 2배보다 크다. 판을 빼서 짝이 3개 미만이면 `summarize.py`가 "판정 불가"로 적는다(11-30 저녁 고침, 시험 `tools/test/test_pode_fsm_cpu_summarize.py`).
  2. `pode/pode_fsm/test` 전체가 통과한다.
  3. 동작이 같다(상태 전이, 자세 지연, 액션 결과 처리). 시험과, 판 끝의 MOVING · goal 수로 본다.
- 주행 판은 끝 상태 MOVING, move_to 1개, follow_path 1개, 끝난 move_to 0개일 때만 센다.
- 조건마다 1분 load와 gz 여부를 적는다. gz가 돌거나 load가 3을 넘으면 "부하 중 예비값"이고 채택 판정에 쓰지 않는다.
- Pi 4 값은 실물 날에 확정한다.

## 결과 (부하 중 예비값, 채택 판정에 쓰지 않음)

조건: 다른 작업의 Gazebo 2개가 돌았고 1분 load 6.6~11.6(12코어). 11-30 18:03~18:16, 주행 9판 모두 조건을 지켰다(제외 0).
단위는 PC 한 코어 %, 괄호는 바퀴별 main − 후보 차이 평균 ± SE(%p).

| 조건 | main | p1 | p2 | p12 (P1+P2) |
|---|---|---|---|---|
| stop | 8.7 ± 0.2 | 8.3 ± 0.0 (0.3 ± 0.2, 2 SE 안 됨) | 7.7 ± 0.1 (0.9 ± 0.2) | 7.4 ± 0.1 (1.3 ± 0.2) |
| drive | 11.1 ± 0.4 | 9.5 ± 0.2 (1.6 ± 0.2) | 9.4 ± 0.2 (1.8 ± 0.2) | 8.7 ± 0.4 (2.4 ± 0.2) |
| drive_nofb | 9.4 ± 0.3 | 8.8 ± 0.4 (0.5 ± 0.2) | 8.5 ± 0.3 (0.9 ± 0.1) | 8.0 ± 0.2 (1.4 ± 0.1) |

- **P0 확인**: main은 정지 8.7 → 주행 11.1 %(+2.4 %p, +28 %)로, 실물(38.7 → 55~57 %, +45 %)과 같은 방향이다.
  - FollowPath 피드백을 뺀 조건과의 평균 차이(drive − drive_nofb)는 1.7 %p다. 바퀴별로는 0.9 · 1.9 · 2.5 %p로 흔들렸고 판마다 load도 달라, "증가분의 약 70 %가 피드백 비용"이라고 확정하지는 않는다(관측 차이).
  - 나머지 차이 0.7 %p(drive_nofb − stop)에는 제어 tick의 주행 계산, MoveTo 피드백 5 Hz, 액션 상태 토픽 등이 들어 있을 것으로 본다(추정).
- 주행에서 P1 −14 %, P2 −16 %, P1+P2 −22 %. P1은 거의 주행 때만 효과가 있다.
- PC의 −22 %를 Pi 4 숫자로 옮기면 안 된다. 목표 25 %에는 P1+P2만으로 못 미칠 것으로 본다(추정). P3(TF)와 P4가 필요할 것이다.

### 프로파일 (py-spy 0.4.4, 같은 부하 중, 45 s)

| 판 | 일한 표본 | 주 실행기 wait set | 콜백 | 입력 · 보조 스레드 | 기타 |
|---|---|---|---|---|---|
| main stop | 386 | 32.6 % | 4.9 % | 47.9 % | 14.5 % |
| main drive | 366 | 37.7 % | 13.1 % | 34.7 % | 14.5 % |
| p12 drive | 287 | 20.2 % | 19.9 % | 39.4 % (액션 콜백 1.4 % 따로) | 19.2 % |

- main drive에서 `EventHandler.add_to_wait_set`이 잎 함수의 8.5 %다. p12에서는 남은 EventHandler 표본이 모두 입력 보조 노드의 것이다(주 노드 0).
- 표본이 적고 부하 중이라 절대 수는 흔들린다(main stop 386 > main drive 366).

### bag 녹화 비용 (예비값, Gazebo 2개, load 5.8~8.6, 도메인 85)

같은 재생에서 묶음 셋을 동시에 녹화하고 녹화기 `/proc` 60 s × 3바퀴.

| 묶음 | 녹화기 CPU (PC) r1/r2/r3 | 약 73 s 메시지 | 크기 |
|---|---|---|---|
| 지금 그대로 (10 토픽) | 1.7 / 1.7 / 1.8 % | 8816~8823 | 9.4 MiB |
| particle_cloud 뺌 | 1.7 / 1.7 / 1.7 % | 8737~8759 | 6.8 MiB |
| scan 뺌 | 1.6 / 1.6 / 1.6 % | 8101~8122 | 5.3 MiB |

- 녹화기 CPU는 메시지 수(tf 66 msg/s + odom 30 Hz가 대부분)를 따라간다. particle_cloud를 빼면 크기만 28 % 준다.
- 가벼운 묶음으로는 Pi 4 녹화기 몫(9~12 %)을 크게 줄이지 못할 것으로 본다(추정). 녹화 구독 때문에 발행 쪽이 더 쓰는 몫은 이 값에 없다.

## 조용한 PC 재측정 (채택 판정용, 11-30 19:37~19:54)

조건: gz 0개, 1분 load 0.29~0.88(12코어), 도메인 81~84, 판 규칙은 위와 같다. 주행 판 18개 모두 조건을 지켰다(제외 0).
원본: `docs/pode_fsm_cpu_2026-11-27/quiet_2026-11-30/rounds.txt`(판별 `.out` · `.fsm.log` · `.replay.log` 포함). 단위와 괄호는 위 표와 같다.

| 조건 | main | p1 | p2 | p12 (P1+P2) |
|---|---|---|---|---|
| stop | 7.9 ± 0.1 | 7.6 ± 0.1 (0.3 ± 0.1) | 6.9 ± 0.1 (1.0 ± 0.0) | 6.4 ± 0.1 (1.5 ± 0.1) |
| drive | 9.7 ± 0.1 | 8.8 ± 0.1 (0.9 ± 0.2) | 8.7 ± 0.1 (1.0 ± 0.2) | 7.5 ± 0.1 (2.2 ± 0.1) |
| drive_nofb | 8.1 ± 0.1 | 8.1 ± 0.1 (−0.1 ± 0.1, 2 SE 안 됨) | 7.1 ± 0.1 (1.0 ± 0.1) | 6.9 ± 0.0 (1.1 ± 0.1) |

- 괄호 안 값은 p1 drive_nofb 하나만 빼고 모두 2 SE를 넘었다. p1의 감소는 drive(0.9 %p)와 stop(0.3 %p)에서 보였고, 피드백을 뺀 drive_nofb에서는 보이지 않았다.
- main의 정지 → 주행 증가는 +1.8 %p(+23 %), 그 가운데 피드백 몫(drive − drive_nofb)은 1.6 %p다(관측 차이).
- 부하 중 예비값보다 모든 값이 낮고(main 주행 11.1 → 9.7), 줄어든 비율은 비슷하다(p12 주행 −22 % → −23 %).

bag 녹화 비용(같은 시각, 도메인 85, `quiet_2026-11-30/bag_cost/bag_cost.txt`):

| 묶음 | 녹화기 CPU (PC) r1/r2/r3 | 크기 |
|---|---|---|
| 지금 그대로 (10 토픽) | 2.5 / 2.5 / 2.5 % | 9.4~9.5 MiB |
| particle_cloud 뺌 | 2.5 / 2.4 / 2.4 % | 6.8 MiB |
| scan 뺌 | 2.3 / 2.2 / 2.3 % | 5.4 MiB |

- 부하 중 값(1.7 %)보다 높게 나왔다. 까닭은 확인하지 않았다(부하 중에는 녹화기가 받는 메시지 처리가 밀렸을 수 있다 [추측]). 묶음 사이 차이가 작다는 결론은 같다.

종료 예외와 고침:
- 판 끝(`measure.sh`가 SIGINT를 보냄)에 보조 노드 스레드에서 `RCLError: failed to initialize wait set: the given context is not valid`가 났다. main 0/9, p1 0/9, p2 1/9(`r1_drive_nofb`), p12 2/9(`r1_drive_nofb`, `r2_drive`)판. 판의 CPU 값과 끝 상태는 정상이었다. 앞서 본 `cannot use Destroyable` 경고는 이번 36판에서 0회였다.
- 원인: SIGINT가 오면 rclpy가 context를 먼저 닫는다. 그 사이 보조 실행기가 다음 wait set을 만들면 `ExternalShutdownException`이 아니라 `RCLError`가 난다. `SideNode._spin`은 `ExternalShutdownException`만 받았다.
- main의 `FrequentInputs` 스레드에도 같은 코드가 있어(main `node.py` 562행) main에서도 날 수 있다. 이번에 main에서 0회였던 것은 보조 스레드가 하나뿐이라 드물어서로 본다 [추측].
- 고침: `SideNode._spin`이 `RCLError`를 받으면 context가 닫혔을 때만 조용히 끝내고, 열려 있으면 다시 던진다(주 실행기의 `main()`과 같은 방식).
  - 시험 `pode/pode_fsm/test/test_ros_side_node.py` 2개를 먼저 써서 실패를 확인했다(1 failed, 1 passed). 이 시험은 실행기 spin을 바꿔 그 예외를 바로 내게 하므로 두 분기만 보고, 실제 SIGINT 경합은 재현하지 않는다.
  - 고친 뒤 2 passed. `pode/pode_fsm/test` 전체는 543 passed, 6 skipped(도메인 86, `sim/fake_robots`와 `pc/fleet_core`를 PYTHONPATH에 넣음. 넣지 않으면 `test_ros_no_motion.py`의 모듈 수준 importorskip 때문에 하나도 모이지 않는다).
  - CPU 측정은 고치기 전 코드로 했다. 고친 곳은 종료 경로뿐이라 측정 값에는 영향이 없다.

## 12-01 새벽 남은 측정

남은 채택 조건 둘(자세 지연, 종료 경고)을 잰다. 아래 방법과 기준은 재기 전에 커밋하고, 결과를 본 뒤 바꾸지 않는다.

비교 갈래:
- main = origin/main 148a51cf.
- p12 = 이 가지에 main 148a51cf를 merge한 머리(P1 + P2 + 보조 스레드 `RCLError` 고침).
- 둘 다 이 PC의 WSL에서 `~/gg_build/cpu1201/<라벨>`에 `colcon build --packages-up-to pode_fsm`으로 빌드한다(의존 `~/ros2_deps_ws`, `~/pinky_deps_ws`).

판 하나(`docs/pode_fsm_cpu_2026-11-27/lat_rounds.sh`):
- 입력은 CPU 측정과 같은 drive 재현이다: 11-26 pode2 bag 820~910 s, 가짜 follow_path, 피드백 20 Hz.
- 재현기를 띄우고 6 s 뒤 pode_fsm `/pode2`를 띄운다. 13 s 워밍업 뒤 `pose_latency.py`가 30 s 동안 상태 토픽을 듣는다(같은 30 s의 pode_fsm CPU도 참고로 적는다).
- 판 끝에 끝 상태와 goal 수를 본다. 그다음 pode_fsm에 SIGINT를 보내고 10 s까지 끝나기를 기다린다. 그래도 살아 있으면 TERM을 보내고 그렇게 적는다. 재현기는 pode_fsm이 끝난 뒤에 끈다.
- 갈래마다 도메인을 따로 쓴다(main 81, p12 84). 판은 한 번에 하나만 돈다.
- 12바퀴를 돈다. 홀수 바퀴는 main → p12, 짝수 바퀴는 p12 → main 순서다. 갈래마다 12판이다.
- 판을 시작하기 전에 `gz sim`이 없고 1분 load가 3 미만인지 본다. 아니면 15 s씩 최대 5분 기다린다. 시작 때의 load와 gz 수를 판마다 적는다.
- 03:30을 넘기면 새 판을 시작하지 않는다.

자세 지연의 정의:
- pode_fsm이 자세를 내보내는 곳은 상태 토픽 `/pode2/state`(RobotState, 5 Hz) 하나다. `_publish_state`가 `_pose()`를 부르고, `_pose()`는 `lookup_transform(map, base_footprint, 최신)`으로 자세를 얻는다. 그 변환의 시각을 `RobotState.stamp`에, 자세를 `pose`에 넣는다.
- odom은 속도(`_speed`)에만 쓰고 자세에는 쓰지 않는다. 그래서 출발점은 odom이 아니라 자세를 담은 tf의 시각으로 잡는다.
- 재현기는 tf를 낼 때마다 header.stamp를 그때 시각으로 찍는다. 따라서 **지연 = 듣는 노드가 상태 메시지를 받은 시스템 시각 − `RobotState.stamp`**이다(같은 PC라 시계가 같다).
- 이 값에는 pode_fsm이 tf를 받아 버퍼에 넣기까지, 5 Hz 발행 시점까지 쌓인 나이, 발행과 전달이 모두 들어간다. tf 사이 간격 몫은 두 갈래가 같은 입력이라 같다.
- STATE가 MOVING인 메시지만 센다. 자세가 없는 발행은 stamp가 발행 시각이라 지연이 0에 가깝게 나오므로 뺀다.
- 판 값은 30 s 동안 받은 메시지 지연의 평균이다(중앙값 · p95 · 최대도 적는다).

기준(`docs/pode_fsm_cpu_2026-11-27/lat_summarize.py`가 판정한다):
- 판 시작 때 gz가 돌았거나 1분 load가 3 이상이면 그 판은 두 기준 모두에서 뺀다.
- **자세 지연**:
  - 끝 상태 MOVING, move_to 1 · follow_path 1 · 끝난 move_to 0이고 지연 표본이 있는 판만 센다.
  - 갈래마다 판 평균들의 평균을 낸다. p12 − main ≤ 2 × Welch SE(√(SE_main² + SE_p12²), 판 평균 기준)이면 통과다.
  - 센 판이 갈래마다 3판 미만이면 판정 불가다.
- **종료 경고**:
  - pode_fsm 로그(`.fsm.log`, 재현기 로그는 세지 않음)에 `RCLError`, `exception was never retrieved`, `Destroyable`, `Traceback` 가운데 하나라도 나온 판을 센다.
  - p12의 그런 판 수가 main 이하이고, p12에서 `RCLError`가 나온 판이 0이면 통과다.
  - 센 판이 갈래마다 10판 미만이면 판정 불가다.
- 결과 원본은 `docs/pode_fsm_cpu_2026-11-27/night_2026-12-01/`에 둔다.

### 결과 (12-01 00:38~01:00, 이 PC의 WSL)

- 기준 커밋 2610b595 뒤에 쟀다. 기준은 바꾸지 않았다.
- MPPI 2차 큐는 00:33:53에 끝났다(`queue end`). 24판 모두 시작 때 gz 0개, 1분 load 0.12~0.98이었다. 빠진 판은 없다.
- 주행 조건(MOVING, move_to 1 · follow_path 1 · 끝난 move_to 0)은 24판 모두 지켰다. 모든 판에서 SIGINT 뒤 10 s 안에 끝났고(TERM 0회), 종료 코드는 0이었다.
- 시험: 이 가지 머리에서 `pode/pode_fsm/test` 전체가 `543 passed, 6 skipped in 162.49s`였다(도메인 83, PYTHONPATH는 위와 같다).
- 원본: `night_2026-12-01/lat_rounds.txt`(판별 `.lat` · `.fsm.log` · `.replay.log`), `summary.txt`, `test_p12.txt`.

| 기준 | main | p12 | 판정 |
|---|---|---|---|
| 자세 지연(판 평균의 평균 ± SE, 12판) | 61.4 ± 5.0 ms | 58.8 ± 4.6 ms | p12 − main = −2.6 ms, 2 × Welch SE = 13.6 ms → **통과** |
| 종료 경고가 나온 판 | 1/12 (`r6_main`: `RCLError` + traceback) | 0/12 (`RCLError` 0) | **통과** |

- 판 평균이 34~83 ms로 크게 흔들렸다. 판 안의 중앙값은 판마다 약 20 · 45 · 70 · 85 ms 근처의 몇 무리로 갈렸다.
  - 5 Hz 상태 타이머와 재현 tf가 서로 어떤 위상에서 시작했는지에 따라 정해지는 것으로 본다 [추측]. 갈래와는 상관이 없어 보인다.
  - 그래서 이 비교는 10 ms보다 작은 차이는 가르지 못한다. "p12가 자세를 더 늦게 내지 않는다"는 이 해상도 안에서만 말할 수 있다.
- 한계(Codex 검토):
  - MOVING이어도 `_pose()`가 실패하거나 변환이 1 s보다 오래되면, pode_fsm은 자세 없이 발행 시각을 stamp에 넣는다.
  - `pose_latency.py`는 이런 메시지를 따로 가려내지 못한다. 판 요약에 최솟값을 적지 않아, 이번 판에 그런 표본이 들어갔는지는 기록으로 확인할 수 없다.
  - 들어갔다면 그 판의 평균은 낮아진다. 다만 관측한 최대 지연은 375 ms로 1 s 시한보다 훨씬 짧았다.
- main의 `r6_main` 예외는 `FrequentInputs` 보조 스레드(main `node.py` 564행 `_spin`)에서 났다. 11-30에 p2 · p12에서 보고 고친 것과 같은 `failed to initialize wait set: the given context is not valid`다. "main에서도 날 수 있다"던 추측을 이 판이 확인한다.
- 참고(기준 아님): 같은 30 s 창의 pode_fsm CPU 평균은 main 25.2 %, p12 14.8 %였다.
  - 11-30 학원 PC 값(9.7 → 7.5 %)과 PC, 창 길이, 듣는 노드 하나가 더 붙은 점이 다르다. 차이가 왜 더 큰지는 확인하지 않았다.
- 이로써 채택 조건 3(동작이 같다)의 남은 두 확인을 채웠다. 남은 것은 P2 사용자 결정(받기로 정함)과 Pi 4 실측(실물 날)이다.

## 시험

- 새 `pode/pode_fsm/test/test_ros_action_node.py`(6개): 클라이언트가 보조 노드에 있음, 이름공간 + `follow_path:=controller/follow_path` remap, 수락 전 취소, 실패(abort), 주행 중 취소(결과 · 취소가 보조 스레드에서 FSM에 닿음), 초기화 실패 때 보조 스레드 없음. main에서는 클라이언트 위치 · 스레드 이름 단언이 실패하고 동작 단언은 통과했다(동작이 같다는 근거).
- 새 `pode/pode_fsm/test/test_ros_qos.py`(4개): 주 노드 handler 0개(main 20개라 실패), 토픽마다 실물 상대 QoS로 `qos_check_compatible`, 실제 DDS 연결, 불일치 대조군.
- `pode/pode_fsm/test` 전체: 머리 541 passed · 6 skipped(에이전트 3판). 11-30 저녁에 부모 세션이 다시 돌린 결과는 아래 "확인" 절.
- p1 첫 판 한 번은 끝에 `cannot use Destroyable because destruction was requested` 경고가 났다(종료 때, 그 판 통과 수는 못 봄). 그 뒤 판에서는 0회, 원인 미확정.

## 느슨해진 기준

- **P2: 런타임 QoS 불일치 경고와 메시지 타입 불일치 경고가 함께 사라진다.** Jazzy rclpy는 `use_default_callbacks=True`일 때 두 경고 콜백을 모두 등록한다(`rclpy/event_handler.py`의 `_default_incompatible_qos_callback`, `_default_incompatible_type_callback`). 고정 PEERS 표와 한 가지 launch 구성으로 맞춘 시험(`test_ros_qos.py`)으로 대신하지만, 이 시험은 고정된 타입만 보므로 배포 중 다른 타입이나 다른 QoS의 상대가 나타나면 경고 없이 끊길 수 있다. 계획 8절 3번의 사용자 결정 사항이다.
- 프로파일 집계 `spy_sum`의 대기 목록 `WAITS`에 `Condition.wait`를 더했다(MoveTo 실행 콜백 대기를 일한 표본에서 뺌). 그 잎 프레임 전체에 적용되므로 제외 범위가 넓어졌다(f55975ad).
- 시험 skip이나 완화는 없다.

## Codex 검토 (에이전트 3회)

- 고친 것: 주행 조건이 깨진 판 제외, QoS 연결 시험이 FSM과의 연결만 보게 함 + 불일치 대조군, 짝 없는 바퀴 0 나눗셈, 측정 끝 값 우선, 대조군이 맞는 구독의 연결을 먼저 봄.
- 고치지 않은 것: P2 진단 범위 축소(정책, 사용자 결정), [추측] 액션 내부 endpoint 개별 remap(실물 launch에서 안 씀), 초기화 실패 때 보조 노드 객체 누수(스레드는 안 남고 프로세스가 끝남), bag_cost.sh가 같은 폴더를 덮어씀(새 OUT_DIR을 쓰면 됨).

## 다시 잴 것

1. ~~PC가 조용할 때 다시 잰다~~ → 11-30 19:37~19:54에 했다(위 "조용한 PC 재측정" 절). 같은 명령:
   ```bash
   BAG=<11-26 pode2 bag> OUT_DIR=<새 폴더> bash docs/pode_fsm_cpu_2026-11-27/rounds.sh 3 "stop drive drive_nofb" \
     main=<cpu_src/main/install_cpu>:81 p1=<...>:82 p2=<...>:83 p12=<...>:84
   python3 docs/pode_fsm_cpu_2026-11-27/summarize.py <새 폴더>/rounds.txt
   BAG=<같은 bag> OUT_DIR=<새 폴더>/bag_cost ROS_DOMAIN_ID=85 bash docs/pode_fsm_cpu_2026-11-27/bag_cost.sh 3
   ```
   갈래별 install은 워크트리 `cpu_src/<label>/install_cpu`에 있다(커밋 안 함).
1-1. 자세 지연: main과 p12에서 odom → 상태 발행 지연을 같은 재현으로 비교한다(채택 조건 3의 남은 부분).
2. Pi 4(실물 날): pode_fsm 정지 · 주행 CPU(main 대 p12), Control loop missed 개수, 녹화기 몫(pidstat). main 병합 → nav2fleet 동기화 → 배포가 먼저 필요하고, 모두 사용자가 말할 때만 한다.

## 확인 (부모 세션, 11-30 저녁)

- 예비값 표는 원본 `rounds.txt`를 `summarize.py`로 다시 돌려 같은 값을 얻었다. bag 표는 `bag_cost.txt`와 같다.
- 시험 다시 돌림(머리 e4d0393b, `nice -n 19`, 도메인 88, Gazebo 2개가 도는 중): `541 passed, 6 skipped in 161.32s`. 건너뛴 6개는 `test_ros_matches_fake_pode.py`(구역 지도로 아직 안 고침, main과 같음)다.
- 그 판 끝에도 `The following exception was never retrieved: cannot use Destroyable because destruction was requested`가 한 번 나왔다. P1이 들어간 갈래에서 지금까지 약 8판 중 2판이다. main에서 나오는지는 보지 않았다(가끔 나오는 경고라 한두 판으로는 가를 수 없음). 보조 실행기를 멈추는 순서와 관계있을 수 있다는 추측만 있다. **채택 전에 확인할 것**: main과 p12를 각각 10판 이상 돌려 나오는 비율을 비교한다. → 조용한 PC 재측정 36판(갈래마다 9판, 고치기 전 코드)에서 이 경고는 0회였고, 대신 보조 스레드 `RCLError`가 p2 · p12에서 나와 고쳤다("조용한 PC 재측정" 절). 10판 이상 비교는 고친 코드로 아직 해야 한다.

## 확인 (부모 세션, 12-01 병합 전)

- 요약 `night_2026-12-01/summary.txt`는 `lat_rounds.txt`의 판별 평균과 맞는다(main 61.42 ± 4.99 ms, p12 58.80 ± 4.61 ms, 차이 −2.62 ms, 2 SE 13.58 ms).
- Codex가 짚은 측정 허점(자세 조회가 실패하거나 tf가 1 s보다 오래되면 pode_fsm이 자세 없이 MOVING을 내고 stamp를 발행 시각으로 찍어, 지연이 0 가까이로 잡힘)이 이번 판정을 흔드는지 따로 쟀다.
  - 방법: `lat_rounds.sh`에서 `pose_latency.py`만 `presence_check/pose_latency_chk.py`로 바꿔 3바퀴(main · p12 번갈아, 도메인 87 · 88, 같은 bag과 같은 빌드, 01:04~01:09)를 돌렸다. 이 판들은 판정에 쓰지 않는다.
  - 결과(`presence_check/lat_rounds.txt`, 판마다 RAW 표본 포함): MOVING 메시지 900개(판마다 150개) 가운데 자세가 빠진 메시지는 0개였다. 5 ms 미만 표본은 r3_main의 3개뿐이고 모두 자세가 있었다.
  - 이 6판에서 p12의 평균이 낮게 나온 판(r2 37.7 ms, r3 35.5 ms)도 자세가 모두 있었다. 그래서 이 6판의 낮은 판은 자세 없는 표본 때문이 아니라 판마다 크게 흔들리는 지연 분포 때문이다.
  - 한계: 판정에 쓴 24판(00:38~01:00)은 자세 유무를 적지 않았다. 그 판들에 자세 없는 표본이 섞이지 않았다는 것은 이 확인으로 입증되지 않는다. 같은 bag · 빌드 · 조건에서 900개 중 0개였으므로 드물었을 것으로 보지만, 추정이다. 다시 잴 때는 `pose_latency_chk.py`로 판정 판에서 바로 센다.
- 병합한 트리(main 444928d6 + 이 가지)에서 `pode/pode_fsm/test`와 `tools/test/test_pode_fsm_cpu_summarize.py`: `547 passed, 6 skipped in 161.35s`(도메인 86, `nice -n 15`).
