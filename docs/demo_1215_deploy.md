# 12-15 실물 판: 로봇 배포 묶음 · md5 확인 · 순서

12-15 07:49 개인 main에 합친 `integ/demo-1215`(`d645808c`)를 12-15 실물 판에 올리는 순서다. 12-14 밤에는 로봇에 아무것도 배포하지 않았다(로봇 세 대 전원 꺼짐).

## 1. 지금 로봇에 깔린 것

- **12-15 11:39부터 세 대(pode1 .200 · pode2 .201 · pode3 .202) 모두 main `d1ae9fe7`**(넘김 문턱 0.4 · NO_JSP 포함). 배포 · 빌드(11 · 13 · 11개 패키지, 실패 0) 뒤 `md5_check d1ae9fe7` 세 대 같음, `SOURCE_COMMIT` = `d1ae9fe7`.
- 그 전에는 세 대 모두 `8e95427a`(12-14 아침 `md5_check 8e95427a` 세 대 같음: 패키지 222개 항목, 목록 md5 `1cb1f1fa9c3e`, 실행 묶음 55개).

## 2. 로봇 쪽 바뀐 것(8e95427a → main)

`deploy.sh`가 보내는 패키지와 실행 묶음(`tools/real_pode`) 가운데 바뀐 것만 적는다.

| 경로 | 바뀐 것 | 로봇에서 할 일 |
|---|---|---|
| `pode/pode_aisle_first/**` | **새 패키지**(통로 먼저 노드 `node.py` · 규칙 `rules.py`). `AISLE_FIRST=1`인 운반 로봇의 `nav2.launch.py`가 띄운다 | 빌드 필요 |
| `pode/pode_nav_config/launch/nav2.launch.py`, `launch/pode_nav_params.py`, `package.xml` | `aisle_first` 인자(기본 false)와 `goal_controller`를 함께 받음, exec_depend `pode_aisle_first` | 빌드 필요 |
| `pode/pode_dock/**` | 팀 #67 ArUco 도킹 노드 코드와 `config/dock.yaml`(실물 값). 로봇은 이 노드를 띄우지 않는다(`DOCK_MODE=node`이면 PC가 띄움). 빈 패키지였던 것이 바뀌어 md5 목록이 바뀐다 | 빌드(파이썬, 로봇에 opencv 없어도 빌드는 됨) |
| `tools/real_pode/start.sh` | `AISLE_FIRST` 0 · 1(그 밖 거절), `CLEANER=1` · `NO_MOTION=1`과 함께면 거절, `AISLE_FIRST=1`인데 `pode_aisle_first`가 빌드돼 있지 않으면 launch 전에 1로 멈춤 | 없음 |
| `pode/pode_nav_config/params/nav_ctl_blocks.yaml` | A3g · A3h1 · TB 블록 `angular_disengage_threshold` 0.2 → 0.4(12-15 실물 회전 넘김 시험 칸 A, 사용자 결정). 로봇은 `start.sh`가 띄울 때 이 파일을 읽는다 | 없음(배포 사본이 바뀜) |
| `tools/real_pode/real_pode.launch.py` | `aisle_first` 인자를 `nav2.launch.py`로 넘김. `joint_state_publisher` 인자(기본 true): false면 핑키 bringup을 jsp만 빼고 펼친다(로봇에 깔린 핑키 launch와 값 대조, 세 대 md5 같음) | 없음 |
| `tools/real_pode/deploy.sh` | 보내는 패키지에 `pode/pode_aisle_first` 더함 | 없음 |
| `tools/real_pode/transport_cleaner/**` | 키트 스위치(`CLEAN_DOCK` · `CLEAN_ROUTE_LEGS` · `CLEAN_WAIT_NEAR_M` · `CLEAN_SKIP_PARKED` · `ETA_PROFILE` · `AISLE_FIRST`), `demo_1214.conf` 12-15 값, `md5_check.sh`가 `pode_aisle_first`도 봄 | 없음(PC에서 씀, 로봇 `~/nav2fleet_real`에도 복사됨) |

로봇 쪽 C++ 패키지(`pode_timing_shim` · `pode_delay_comp` · `pode_turn_band` 등)와 `pode_fsm` · `fleet_interfaces`는 바뀌지 않았다.

## 3. 배포 순서(사용자가 명령, 한 대씩)

0. 로봇 전원, `ping 192.168.0.20x`. 판 전 온도 · 배터리는 기록만 한다.
1. PC 저장소를 main(이 문서가 든 커밋)으로 둔다. `git status`가 깨끗해야 한다(`deploy.sh`는 커밋된 HEAD를 보낸다).
2. 로봇마다 보낸다.
   ```bash
   tools/real_pode/deploy.sh pinky@192.168.0.200   # .201, .202도
   ```
3. 로봇마다 빌드한다(바뀐 패키지는 셋이지만 키트 안내대로 전부).
   ```bash
   ssh pinky@192.168.0.20x 'cd ~/nav2fleet_ws && source /opt/ros/jazzy/setup.bash && colcon build --parallel-workers 2 --packages-skip pode_turn_band'
   ```
4. 빌드됐는지 본다. 운반 로봇은 `pode_aisle_first`가 있어야 `AISLE_FIRST=1`이 뜬다.
   ```bash
   ssh pinky@192.168.0.20x 'ls ~/nav2fleet_ws/install/pode_aisle_first/share/pode_aisle_first/package.xml'
   ```
5. md5를 본다. 세 대 모두 "같음"이어야 한다(아래 4절의 값).
   ```bash
   tools/real_pode/transport_cleaner/md5_check.sh <main 커밋> pinky@192.168.0.200 pinky@192.168.0.201 pinky@192.168.0.202
   ```
6. PC 작업 공간: 키트의 `NAV2FLEET_WS_SETUP`을 main을 빌드한 설치본으로 둔다(`pode_dock` · `pode_vision` · `iponic_bringup` · `fleet_core` 포함). 12-14 밤에 빌드한 `~/ros2camp/build_demo1215/install/setup.bash`가 main과 같은 트리다(5절).
7. 카메라 수신(`DOCK_MODE=node`): 로봇마다 송출은 PC에서 `ssh -tt pinky@<주소> 'bash -s -- 192.168.0.252 <포트>' < pode/pode_vision/scripts/camera_tx.sh`(로봇에 설치하지 않음, 포트 .200 4000 · .201 4001 · .202 4002), 수신은 `ros2 launch pode_vision vision.launch.py robot:=podeN`. `IPONIC_REPO`가 이 저장소를 가리켜야 한다(`config/robots.yaml`의 `udp_port` · `calibration`).
8. 판 프로필: `demo_1214.conf`(아래 6절).

## 4. md5 확인 값(main 기준)

| 항목 | 값 |
|---|---|
| 커밋 | `d1ae9fe7`(12-15 11:3x main 병합, fast-forward). 이 표를 채운 뒤 커밋은 `docs/`만 바꿔 값이 같다 |
| 패키지 항목 수 · 목록 md5 | 253개 · `af0b0805e550`(12개 패키지: 9개 + `pode_delay_comp` · `pode_turn_band` · `pode_aisle_first`) |
| 실행 묶음 파일 수 | 55개 |

- 아침 값(`d645808c`: 253개 · `306621601c65` · 55개)은 넘김 문턱 0.4 · NO_JSP가 들어가기 전이다. 지금 로봇과 견주면 "다름"이 나온다.

## 5. PC 빌드 · 시험(12-14 밤)

트리 `276700262`(+ 아래 시험 기대값 고침), 도메인 78 · 로컬만, `flock ~/ros2camp/.heavy_run.lock` 아래. 스크립트 `~/ros2camp/build_demo1215/verify.sh`, 로그 `~/ros2camp/build_demo1215/logs/`.

| 무엇 | 결과 |
|---|---|
| `colcon build`(저장소 전체, `~/ros2camp/build_demo1215/install`) | 28개 패키지 모두 끝남(`pode_dock` · `pode_vision` · `pode_aisle_first` 포함), rc 0 |
| `pc/fleet_core/test` + `sim/fake_robots` 청소 시험 셋 | 12 실패, 2572 통과, 5 xfail. 실패 12건은 모두 팀 dev에서 이미 실패하던 것(`test_layout_v7` 4 · `test_zone_release` 7 · `test_fleet_map` 1, 팀 O 지도 바꿈에 따른 시험 장치 기하 전제). 새 실패 0. 전에 실패하던 `test_params_validate` 1건은 이제 통과 |
| `pode/pode_dock/test` | 165 통과 |
| `pode/pode_vision/test` | 29 통과 |
| `pode/pode_aisle_first/test` | 35 통과 |
| `pode/pode_nav_config/test` | 210 통과 |
| `tools/test/test_real_pode.py` · `_rl` · `_nav_choice` | 453 통과 |
| `pc/fleet_manager/test/test_launch_args.py` | 12 통과 |
| `sim/fleet_gz_sim/test/test_one_pode_wiring.py` | 46 통과 |
| 키트 `test_fleet.sh` · `test_robots.sh` · `test_fleet_dock.sh` | 실패 0 · 실패 0 · PASS(`test_robots.sh`는 `AISLE_FIRST=1` 프로필에 맞춰 기대값을 고친 뒤. 고치기 전 실패 1은 프로필 값 고정 시험) |

## 6. 12-15 프로필(`tools/real_pode/transport_cleaner/demo_1214.conf`)

| 스위치 | 값 | 까닭 |
|---|---|---|
| `NAV_CTL` | `a3g` | 12-14 실물 판 controller |
| `BAG_COSTMAP` | `0` | 사용자 지시 |
| `DOCK_MODE` · `DOCK_FRONT` · `ALLOW_DOCK_NODE` | `node` · `true` · `1` | PC 도킹 노드(팀 #67), O는 ID 3 정면 |
| `CLEAN_DOCK` | `true` | 청소 로봇 P-1 마커 도킹(12-14 8단계 2/2) |
| `CLEAN_ROUTE_LEGS` | `true` | 청소 집 다리를 지도 노드 길로 |
| `CLEAN_SKIP_PARKED`(②) | `true` | 주차한 운반 로봇이 막는 줄은 넘김 |
| `CLEAN_WAIT_NEAR_M`(①) | `0`(끔) | 헤드리스 두 번 미달(운반 지연, 덮은 비율 0.958→0.929) |
| `ETA_PROFILE` | `rpp` | mppi 값은 실물에서 재지 못함(clean leg 19 < 30) |
| `NO_JSP` | `1`(세 대 모두) | joint_state_publisher가 바퀴 · 캐스터 프레임 4개만 내고 한 코어의 16.7 %를 쓴다. 내리면 그 프레임만 빠진다(12-15 pode3 확인) |
| `AISLE_FIRST` | `1`(운반 로봇만) | A3g Gazebo f_cart · h_block 끔 · 켬 5판씩 통과(우회 비용 +9.68 s ≤ 15 s, 통로 비용 −0.24 s, 접촉 0, `results/2026-12-14/aisle_first_demo`) |

## 7. 판 전에 볼 것(12-14 8단계 판에서 처음 본 것)

- O 출발 서쪽 넘침: 새 O(ID 3 정면)에서 출발 중 보고 자세 최소 x 0.093(벽 틈 1.3 cm), 넘침 5~11 cm(`results/2026-12-14/real_s8_integrated` README).
  - 이 고정 길(O → O_OUT)은 A3g가 아니라 RPP(`FollowPath`)가 몬다. 12-15 넘김 문턱 0.4는 이 다리를 바꾸지 않는다.
- 출발 꺾기: A3g 넘김 문턱 0.4로 12-15 실물 한 판(pode3 E-3 → Q2)에서 넘침 0.0°(대조 29.4°), 되넘김 0이었다. 한 판뿐이다.
- 청소 로봇 회피: 장애물이 진열대 금지 구역 바로 아래면 돌아가기 띠가 금지 구역에 닿아 거절되고 줄을 건너뛴다. 빈 바닥이면 돌아간다.
- 판 전 확인에서 단독으로 띄운 dock_server는 프로세스 그룹째 내린다(12-14 판에서 서버가 둘이 됨).
