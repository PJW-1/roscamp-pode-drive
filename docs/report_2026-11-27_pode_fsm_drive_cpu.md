# pode_fsm 주행 중 CPU 줄이기 1단계 (P0 · P1 · P2 · bag 비용) — 2026-11-30

Jira TT-56. 계획: Drive `Pi4_CPU_여유_만들기_계획_2026-11-27.md` 10절.
목표: Pi 4에서 pode_fsm 주행 중 CPU ≤ 25 % (지금 55~57 %, 정지 38.7 %).

## 한 줄 결론

PC 재현에서 P1(액션 클라이언트를 보조 노드로)과 P2(QoS 이벤트 콜백 끔)가 각각 주행 CPU를 2 SE 넘게 줄였고, 둘을 합친 p12가 가장 컸다(주행 −22 %).
다만 **Gazebo 2개가 돌던 부하 중 예비값**이라 채택 판정에는 쓰지 않는다.
p12 채택을 권하려면 아래가 모두 필요하다: 조용한 PC 재측정에서 2 SE 넘게 줄어듦(짝 바퀴 3개 이상), `pode/pode_fsm/test` 전체 통과(11-30 저녁 머리에서 통과, 바뀌면 다시), 동작이 같다는 확인(지금은 시험과 판 끝 상태 · goal 수뿐이고 자세 지연은 아직 재지 않음), 종료 경고 비율 비교(아래 "확인" 절), P2에 대한 사용자 결정.
P2는 런타임 QoS 불일치 · 타입 불일치 경고를 끄는 것이라 사용자 결정이 필요하다(아래 "느슨해진 기준").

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

1. PC가 조용할 때(gz 없음, 1분 load ≤ 3):
   ```bash
   BAG=<11-26 pode2 bag> OUT_DIR=<새 폴더> bash docs/pode_fsm_cpu_2026-11-27/rounds.sh 3 "stop drive drive_nofb" \
     main=<cpu_src/main/install_cpu>:81 p1=<...>:82 p2=<...>:83 p12=<...>:84
   python3 docs/pode_fsm_cpu_2026-11-27/summarize.py <새 폴더>/rounds.txt
   ```
   `bag_cost.sh`도 새 OUT_DIR로 다시 돌린다. 갈래별 install은 워크트리 `cpu_src/<label>/install_cpu`에 있다(커밋 안 함).
2. Pi 4(실물 날): pode_fsm 정지 · 주행 CPU(main 대 p12), Control loop missed 개수, 녹화기 몫(pidstat). main 병합 → nav2fleet 동기화 → 배포가 먼저 필요하고, 모두 사용자가 말할 때만 한다.

## 확인 (부모 세션, 11-30 저녁)

- 예비값 표는 원본 `rounds.txt`를 `summarize.py`로 다시 돌려 같은 값을 얻었다. bag 표는 `bag_cost.txt`와 같다.
- 시험 다시 돌림(머리 e4d0393b, `nice -n 19`, 도메인 88, Gazebo 2개가 도는 중): `541 passed, 6 skipped in 161.32s`. 건너뛴 6개는 `test_ros_matches_fake_pode.py`(구역 지도로 아직 안 고침, main과 같음)다.
- 그 판 끝에도 `The following exception was never retrieved: cannot use Destroyable because destruction was requested`가 한 번 나왔다. P1이 들어간 갈래에서 지금까지 약 8판 중 2판이다. main에서 나오는지는 보지 않았다(가끔 나오는 경고라 한두 판으로는 가를 수 없음). 보조 실행기를 멈추는 순서와 관계있을 수 있다는 추측만 있다. **채택 전에 확인할 것**: main과 p12를 각각 10판 이상 돌려 나오는 비율을 비교한다.
