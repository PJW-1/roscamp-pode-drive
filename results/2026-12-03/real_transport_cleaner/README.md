# 실물 판 B: 운반 2 + 청소 1 (2026-12-03 저녁)

- 브랜치 `exp/real-transport-cleaner-2026-12-03`(바탕 main `ae89155d`). main에 병합하지 않는다.
- 체크리스트: `docs/checklist_real_transport_cleaner_2026-12-03.md`(브랜치 `exp/gz-run5-cause-2026-12-03` `3e9ed4ae`판, 5.1절 포함).
- 판은 판 B 하나다. 운반 pode1 · pode3, 청소 pode2(FollowWall 끔, 판 1과 같은 줄 청소).

## 1. 배포 (12-03 18:2x~)

| 로봇 | 주소 | 배포 전 코드 | 배포 뒤 | 빌드 | md5 |
|---|---|---|---|---|---|
| pode1 | 192.168.0.200 (`pinky_27a6`) | `3fa33596` | `ae89155d` | 9 패키지 6분 25초 통과 | 같음 |
| pode2 | 192.168.0.201 (`pinky_07d7`) | `b74b9911` | `ae89155d` | 10 패키지(남아 있던 `pode_rl_controller` 포함) 6분 46초 통과 | 같음 |
| pode3 | 192.168.0.202 (`pinky_06c5`) | 옛 키트(`SOURCE_COMMIT` 없음, `pode_plan_keep` · `pode_timing_shim` 없음) | `ae89155d` | 9 패키지 7분 48초 통과 | 같음 |

- 배포: `tools/real_pode/deploy.sh pinky@<주소>`(main 체크아웃 `ae89155d`, 작업 트리 깨끗), 로봇에서 `colcon build --parallel-workers 2`.
- md5: `scripts/md5_check.sh ae89155d <세 주소>`가 9개 패키지 소스(파일 목록까지)와 커밋에 든 실행 묶음 파일을 비교한다. 빌드 뒤 세 대 모두 패키지 190개 파일(정렬 목록 md5 `a10b094ebb78`), 실행 묶음 44개 파일이 같다. 설치본 `pode_fsm/node.py`가 소스와 같고 `MovePlan` 메시지가 설치돼 있다. 판 뒤 심볼릭 링크까지 목록에 넣은 검사로 pode3을 다시 봤고 같았다(심볼릭 링크 0). pode1은 꺼져 있었고, pode2는 판 뒤 다른 세션이 다시 배포했다.
- 시계: 세 대 모두 NTP 동기(`timedatectl`), ssh로 잰 PC와의 차이는 ssh 지연을 포함해 +2.0~+2.1 s.
- pode3 자동 업데이트: `apt-daily.timer` · `apt-daily-upgrade.timer`를 껐다(pode1 · pode2와 같은 상태). 배포 전 pode3 배터리 7.57 V, 디스크 여유 9.0 GB, 필요한 Nav2 플러그인 모두 깔려 있음.
- 넣지 않은 것: 병합 전 브랜치(MPPI 지연 보상, 명령 유실 고침, FollowWall 후보, 양보 고침 후보 2).

## 2. 판 설정

| 항목 | 값 |
|---|---|
| 로봇 | 판 b3: 청소 pode2(P-1), 운반 pode1(P-2) · pode3(P-3), 모두 북쪽(yaw 1.5708). 청소 로봇의 집은 코드상 P-1이다(`coverage.HOME`). 로봇의 Nav2는 처음 자리(pode1 P-1, pode2 P-2)로 띄운 뒤 자리를 바꾸고 `initialpose`로 다시 맞췄다(3절) |
| 로봇 실행 | `DOCK_STUB=1 PEER_ROBOTS=pode1,pode2,pode3 ./start.sh <ns> <x> <y> 1.5708`, 고정 경로 충돌 검사 기본 꺼짐, keeper 켬, `move_plan_report` 켬(기본) |
| 관제 | `scripts/fleet.sh`: 가짜 central · 팔, `scenario:=real_three_orders`(주문 4건, 20 s부터 20 s 간격), `cleaners:=pode2`, `dock_wait_robots:="pode1 pode2 pode3"`(b2부터. b1은 `"pode1 pode3"`), `record:=runs/fleet_<TAG>.jsonl` |
| 관제 파라미터 | 기본 파일에서 `clean_max_laps: 1`만 바꿈(한 바퀴 뒤 집에 섬, 판 1과 같음). `clean_edge_every 0`, `clean_band_from_plan true`(기본). 체크리스트는 "코드 기본값은 바꾸지 않는다"이고, 코드 기본값(0, 계속 돎)은 그대로 두고 판 파라미터 파일로만 바꿨다. 판 b3에서는 주문 4건(마지막 18:57:13)과 pode1 주차(18:57:48)가 모두 청소 첫 바퀴 안(끝 18:57:58)에 끝나서, 이 제한이 운반과 겹친 구간을 줄이지 않았다 |
| 로봇 기록 | bag(`bag_record.sh`: scan, odom, cmd_vel, amcl_pose, particle_cloud, plan, plan_kept, tf, tf_static, state), `cpu_log.py`(component_container · pode_fsm, 보드 온도) |
| 통신 | 도메인 6, PC 디스커버리 서버 192.168.0.252:11811 |

## 3. 판 기록

| 판 | 시각 | 결과 |
|---|---|---|
| b1 | 18:41~18:46 | 중단. `ROBOT_NOT_REPORTING`(pode1 · pode2). pode2: DOCK_STUB=1인데 PC 도킹 대역이 pode1 · pode3만 받아 관제가 보고를 버림. pode1: 위치 추정이 서지 않아 LOCALIZING에 머묾(map 프레임 없음, TF 외삽 오류 반복). 이동 명령 없음 |
| b2 | 18:51~18:52 | 중단. 청소 로봇 pode2가 P-2에 있어 `CLEAN_NOT_HOME`. pode3만 첫 주문(pode3-1)으로 P-3 → E-3을 움직였고, 관제를 내리자 pode3이 `HEARTBEAT_LOST`로 섰다(18:52:02, 정해진 동작) |
| **b3** | 18:54:13 관제 시작, 18:54:24 청소 출발 ~ 18:57:58 청소 끝(3분 34초) | 판 B 결과(3.1절) |

판 사이에 한 일:

- `fleet.sh`의 `dock_wait_robots`를 세 대로 바꿨다(b2부터).
- pode1을 두 번 다시 띄웠다. ① `stop.sh` 뒤 `joint_state_publisher`(pid 9106)가 남아 정확한 PID로 껐다. ② 다시 띄운 Nav2 컨테이너가 `Magick: abort due to signal 11`로 죽었다(`robot_logs/pode1/launch_184720.log`). ③ 세 번째(`launch_185021.log`)는 Nav2 active, TF 오류 0.
- 시작 자리를 바꿨다(사용자 현장): 청소 pode2를 P-1로, pode1을 P-2로, pode3은 P-3 그대로. Nav2를 다시 띄우지 않고 `/podeN/initialpose`로 새 자리를 줬다(공분산 x · y 0.0025, yaw 0.0068). 18:54:04 세 대 IDLE, pode2 (0.115, 0.102), pode1 (0.378, 0.104), pode3 (0.638, 0.108).

### 3.1 판 b3 결과

| 적을 것 | 값 |
|---|---|
| 교착 | 없음. BLOCKED · DEADLOCK 계열 사건 0, WARN 이상 사건 0 |
| 접촉(사용자 눈) | 없음(사용자 확인) |
| 주문 완료 | 4/4 SHIPPED: R-001 pode3 18:55:34, R-002 pode1 18:55:56, R-003 pode3 18:56:52, R-004 pode1 18:57:13 |
| 청소 한 바퀴 | 214.1 s, 14/14줄, 미룸 1(줄 10), 건너뜀 0, 빈칸 0, 덮은 비율 0.980, P-1에서 끝(`CLEAN_LAPS_END`) |
| `on_move_plan` 줄 수 | 35(pode1 22, pode3 13). 0보다 크므로 H4가 실물에서 돌았다 |
| `CLEAN_HOME` · `CLEAN_STUCK`과 띠 길이 | 0 · 0. 띠 길이를 잴 사건이 없다(`band_lengths.py`: 재생 같음) |
| 운반 막힘 시작 | 0. `NO_START` · `GOAL_STALLED` · `GOAL_RETRY` 0 |
| 재생 | `tools/replay.py`: 입력 7143, 명령 283, same as recorded |
| `Forgot to handle a preemption` | 세 대 launch 로그 모두 0 |

그 밖의 사건 수: `CLEAN_YIELD` 13, `CLEAN_LINE_WAIT` 2, `CLEAN_LINE_DEFERRED` 1, `LOCAL_YIELD` 3번(wait 뒤 0 s 만에 끝), `DOCK_QUEUED` 5, `ZONE_WAIT` 3, `STANDBY_LEFT` 1. 로봇 쪽 goal 끝 이유: pode1 성공 5 · SUPERSEDED 7 · CANCELED 1 · `HEARTBEAT_LOST` 5, pode3 성공 6 · SUPERSEDED 7, pode2 성공 19 · CANCELED 10.

도킹 오차(관제 `DOCKED`): WORK pode3 (1.4, −3.2) · pode1 (0.9, −4.7) · pode3 (0.9, −4.2) · pode1 (2.6, −2.5) cm, OUTBOUND pode3 (3.6, 1.9) · pode1 (5.2, 0.4) · pode3 (4.1, 0.9) · pode1 (1.3, −0.9) cm, yaw 모두 0.0°.

move_plan을 켠 Pi 4 CPU(판 구간 18:54:24~18:57:58, 1 s 표본 214개. 세 대 모두 NTP 동기라 로봇 시계로 같은 구간을 잘랐다. 1절의 +2 s는 ssh 지연이 든 값이다):

| 로봇 | 보드 전체(네 코어 평균) 평균 / p95 / 최대 | component_container(한 코어 기준) 평균 / p95 / 최대 | pode_fsm 평균 / p95 / 최대 | 보드 온도 최대 | throttled |
|---|---|---|---|---|---|
| pode1 | 75.9 / 87.3 / 90.3 % | 117.6 / 135.0 / 141.9 % | 49.0 / 71.0 / 74.0 % | 78.8 °C | `0x80000`(부팅 뒤 soft temperature limit에 걸린 적 있음, 지금 걸림 비트는 없음) |
| pode2(청소) | 74.7 / 78.2 / 80.7 % | 119.2 / 126.0 / 128.0 % | 43.7 / 48.0 / 57.0 % | 78.4 °C | `0x0` |
| pode3 | 71.9 / 84.0 / 87.8 % | 108.5 / 127.9 / 133.0 % | 46.1 / 70.0 / 73.0 % | 78.8 °C | `0x0` |

### 3.2 어색한 장면(체크리스트 5절)

| 시각 | 로봇 | 장면 | 기록 |
|---|---|---|---|
| 18:57:13~18:57:48 | pode1 | 마지막 출고 뒤 P-3 주차 명령 70~74 다섯 개가 로봇 쪽 `HEARTBEAT_LOST`로 끝났다(관제 수신 18:57:15.3 · 19.1 · 22.9 · 27.8 · 34.4). 명령마다 1.6~4.6 s 뒤 끝나고 관제가 2 s 뒤 다시 보냈다. 여섯 번째(75)로 18:57:48 P-3에 섰다. 주차에 약 35 s 걸렸다 | pode_fsm `heartbeat_timeout_s` 1.5 s(관제 하트비트가 1.5 s 넘게 안 닿으면 멈춤). 같은 때 pode2는 움직이면서 `HEARTBEAT_LOST`가 없었다. 관제 tick은 100~149 ms 초과 경고가 5 s 간격으로 났다. 원인은 확인하지 못했다: pode1 쪽 수신(Wi-Fi · DDS)이나 pode1 CPU를 의심한다(추측). 로봇 bag에는 하트비트 토픽이 없다 |
| 18:57:48 | pode1 | P-3에 섰지만 방향이 124°(목표 90°)다 | goal 75 retreat(`FollowPathReverse`) 끝 자세 yaw 2.17 rad |
| 18:55:57~18:55:58 | pode2 | 비킬 자리 (1.137, 0.463)를 "pode3 길이 바뀌어 그 점이 길 안에 듦"으로 버린 뒤(CancelCmd goal 41), 1.2 s 만에 "pode3 길을 막고 있음"으로 같은 자리를 다시 골랐다(MoveCmd goal 43) | pode3-42의 `move_plan`이 18:55:55.9 · 57.0 · 58.2에 바뀌었고 판정이 길을 따라 바뀌었다 |
| 18:56:40 | pode1 | RPP `detected collision ahead` 4번(0.15 s) | O_IN 대기 직후. 관제 사건 없음 |
| 판 뒤 | 세 대 | 위치 추정이 틀어졌다 | 사용자가 로봇을 들어 옮겼다(사용자 말). 판 결과와 무관 |

### 3.3 기록 위치

- 관제: `runs/fleet_1203_tc_b{1,2,3}.jsonl`, `runs/fleet_params_*.yaml`, `runs/fleet_console_*.log`, `runs/run_*.log`, `runs/bands_1203_tc_b3.json`.
- 로봇: `robot_logs/<로봇>/`(launch 로그, `cpu_1203_tc_b1.csv.gz`, bag 로그, bag `metadata.yaml`).
- bag: git 밖 `~/ros2camp/podedrive_ws/real_transport_cleaner_2026-12-03/robot/<로봇>/1203_tc_b1/`(97 · 120 · 113 MB, 로봇 원본과 md5 같음). 이름은 `1203_tc_b1`이지만 18:39부터 판 b3 끝까지 이어 녹화했다.
- `band_lengths.py`: 브랜치 `exp/gz-cleaner-baseline-2026-12-03`의 `results/2026-12-03/gz_cleaner_baseline/band_lengths.py` 사본.

### 3.4 판 뒤 정리

- 로봇마다 `stop.sh` → bag 멈춤. pode1 · pode2에 `joint_state_publisher`가 남아 정확한 PID로 껐다.
- `cpu_log.py`는 `kill -INT`로 멈추지 않아서(비대화형 셸에서 띄운 백그라운드 프로세스가 SIGINT 무시를 물려받음) PID와 명령줄을 확인한 뒤 TERM으로 멈췄다.
- pode3(팀 로봇): main 배포본과 apt 타이머 끔은 지시대로 그대로 둔다. 판 bag · 로그는 로봇에도 남아 있다.
- 판 뒤 Codex 검토에서 나온 실행 스크립트 결함을 고쳤다: 정지 · 시작 실패를 성공으로 보고함, 시작 중 비상 정지 뒤에도 출발함, cpu_log가 SIGINT로 안 멈춤, cpu.pid가 남의 PID면 신호를 보냄, status의 bag 판정이 남의 명령줄에 걸림, 같은 TAG의 관제 기록을 덮을 수 있음, md5 목록에서 심볼릭 링크가 빠짐. 재검토 뒤 두 번째로 고쳤다: 시작은 로봇의 시작 잠금을 쥐고 하고 정지는 정지 표시를 남긴 뒤 그 잠금을 기다려서, stop이 잠금을 잡기 전에 잠금을 쥐고 있던 시작은 stop이 성공해 돌아오면 모두 내려가 있다(잠금을 그보다 늦게 잡은 start는 새 시작으로 본다. 아래 세 번째 검토 1번처럼 stop 전에 보낸 start라도 그렇다). 정지 표시를 못 만들면 실패로 알리고, cpu_log는 이 폴더에서 도는 `python3 cpu_log.py --out logs/cpu_…`에만 TERM을 보내며, md5 검사는 항목 종류와 링크 대상도 비교한다. `scripts/test_robots.sh`(가짜 ssh, 13개)로 확인했다. 판은 고치기 전 스크립트로 돌았다.
- 세 번째 검토(Codex, 12-03 19:57)는 6개를 더 지적했다. 모두 코드에서 맞음을 확인했고, 같은 변경의 세 번째 검토라 고치지 않고 사용자 결정을 기다린다. 다음 실물 판에 이 스크립트를 다시 쓰기 전에 정한다.
  1. 시작이 시작 잠금을 잡기 전(ssh 연결 중이거나 잠금을 기다리는 중)에 stop이 먼저 잠금을 잡고 끝나면, 그 start는 stop 뒤에 정지 표시를 지우고 출발한다. 비상 정지 뒤 늦게 닿은 시작까지 막으려면 정지 표시를 따로 지울 때까지 start가 출발하지 않는 방침이 필요하다.
  2. 잠금 대기 120 s가 넘으면 stop은 "내리기 실패"로 끝나지만, 그때 아직 도는 시작은 표시를 보고 스스로 내려갈 때까지 잠시 떠 있을 수 있다. 그러므로 stop이 성공해 돌아와도 1번의 늦은 출발은 막지 못하고, stop이 실패하면 진행 중인 시작이 잠시 남을 수 있다. 어느 경우든 stop 뒤에는 `robots.sh status`로 세 대가 모두 내려갔는지 확인한다.
  3. `cpu_log.py` 실행이나 `logs/cpu.pid` 기록이 실패해도 start는 성공으로 끝난다. pid 기록만 실패하면 stop이 그 로거를 찾지 못한다.
  4. md5 검사의 실행 묶음 쪽은 `md5sum`이 링크를 따라가므로, 일반 파일이 같은 내용의 링크로 바뀐 것을 잡지 못한다(패키지 쪽은 잡는다).
  5. 시험 5는 세 대가 실제로 `start.sh`에 들어갔는지 확인하지 않아, 시작이 일찍 실패해도 통과할 수 있다.
  6. cpu_log 확인은 같은 폴더에서 따로 띄운 `python3 cpu_log.py --out logs/cpu_…`와 PID 재사용을 가리지 못한다.

### 3.5 로봇 시작 순서 (2026-12-06 사용자 규칙)

- 사용자 규칙: "로봇은 한 대씩 켜고, 앞 로봇이 IDLE이 된 뒤 다음 로봇을 켠다." `scripts/robots.sh start TAG`가 이제 기본으로 이 순서를 따른다: 시작 자리 순서대로 pode2(P-1) → pode1(P-2) → pode3(P-3). [확정: `scripts/test_robots.sh` 13번]
- 앞 로봇을 켠 뒤 PC에서 `ros2 topic echo /<로봇>/state --qos-reliability best_effort --once --timeout 10`으로 `state:` 줄을 읽어 `IDLE`이면 다음 로봇을 켠다(2 s마다 다시 읽음, 환경 변수 `IDLE_POLL`). PC에서 이 토픽이 보여야 하므로 `ROS_DOMAIN_ID` 등 PC의 ROS 환경이 로봇과 같아야 한다. [추측: 실물에서 이 명령으로 읽히는지는 아직 로봇에서 안 해 봤다]
- 한 대가 `IDLE_TIMEOUT`(기본 90 s) 안에 IDLE이 안 되면 거기서 멈춘다: 남은 로봇은 켜지 않고, 이유를 출력하고, 0이 아닌 값으로 끝난다. 이미 켠 로봇은 그대로 둔다(스크립트가 내리지 않는다). 내릴지 기다릴지는 운영자가 정하고, 내리려면 `robots.sh stop`을 쓴다. [확정: 시험 14번]
- 순서 중에 `stop`이 다녀가면(켠 로봇에 정지 표시가 남아 있으면) 다음 로봇을 켜기 전에 알아채고 남은 로봇을 켜지 않는다. [확정: 시험 15번]
- 한 대씩 켤 때 PC에 `ros2` 명령이 없으면(`SUPER=1 source tools/real_pode/pc_env.sh`를 안 한 터미널) 아무 로봇도 켜지 않고 끝 코드 2로 바로 끝난다. 이 검사가 없으면 첫 로봇만 켠 채 `IDLE_TIMEOUT`만큼 기다린 뒤 멈춘다. state를 한 번도 읽지 못하고 시간이 다 되면 pc_env.sh와 `ROS_DOMAIN_ID`를 보라는 줄을 더 찍는다. [확정: 시험 16b, 주 세션이 더함]
- 순서 중 앞 로봇의 정지 표시를 ssh로 확인하지 못하면(표시가 있는지 모름) 다음 로봇을 켜지 않는다. 처음 판은 ssh 실패를 "표시 없음"으로 읽어 다음 로봇을 켰다(12-06 Codex 검토 지적, 시험 15b로 재현 뒤 고침). 앞 로봇의 `logs` 폴더를 읽거나 들어갈 수 없을 때(권한 문제로 표시 확인 자체가 거짓이 될 때)도 같다(2회차 지적, 시험 15c). 원격이 `CLEAR`를 찍을 때만 다음 로봇을 켠다. [확정: 시험 15b · 15c]
- 남은 빈틈 [확정: 설계]: 앞 로봇 표시를 확인한 뒤 다음 로봇의 시작이 그 로봇에 닿기 전(ssh 한 번 사이)에 `stop`이 다음 로봇에 먼저 닿으면, 지금 시작 잠금 규칙("stop보다 늦게 닿은 start는 새 시작")대로 그 로봇은 켜진다. 동시 시작 때와 같은 규칙이다. 그때는 `robots.sh stop`을 한 번 더 친다.
- 실제 `ros2`로 상태 읽기 확인(12-06, WSL Jazzy, 도메인 79, `ros2 topic pub -r 5 /pode9/state fleet_interfaces/msg/RobotState "{state: IDLE}" --qos-reliability best_effort`): `get_state`와 실행서 `pode_state`가 `IDLE`을 뽑았다(다섯 번 중 네 번, 처음 한 번은 새 도메인에서 데몬이 뜨는 동안 빈 값). 퍼블리셔가 없으면 `ros2 topic echo`는 `--timeout 10`을 기다리지 않고 `Could not determine the type for the passed topic`으로 약 1 s 만에 끝난다(끝 코드 1). 두 함수 모두 빈 값이면 다시 읽으므로 기다림이 조금 늘 뿐이다. [확정]
- 고치지 않은 지적(12-06 Codex 3회차, 고침-검토 3회를 채워 멈춤): ① 원격이 `CLEAR`를 찍은 뒤 ssh가 0이 아닌 값으로 끝나도 진행한다. `CLEAR`는 원격이 정지 표시가 없음을 실제로 읽은 뒤에만 찍으므로 그 뒤의 연결 오류가 판단을 틀리게 하지 않는다고 보아 두었다. ② 시험 15c는 `chmod` 성공과 원격 답 `UNKNOWN`을 직접 확인하지 않는다. root로 돌리면 권한이 막히지 않아 15c가 실패한다(거짓 통과는 아님). 시험은 일반 사용자로 돈다.
- `PARALLEL=1 scripts/robots.sh start TAG`는 예전처럼 세 대를 동시에, 상태 확인 없이 켠다. `stop`은 그대로 세 대를 동시에 내린다(비상 정지). [확정: 시험 16번]
- 시험 `scripts/test_robots.sh`는 가짜 ssh · 가짜 `ros2`를 쓴다(예전 12개 통과 + 새 4개). WSL에서 돌린다: `wsl -e bash <경로>/scripts/test_robots.sh`. 단, git worktree 폴더에서는 `md5_check 같음`이 WSL에서 worktree의 `.git` 경로를 못 읽어 실패한다(이 변경과 무관, 주 클론에서는 통과할 것으로 본다). [추측]
