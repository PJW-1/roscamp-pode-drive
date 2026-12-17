# 새 pode3(핑키 07c1, 192.168.0.11) 1단계 점검 (12-17)

2026-12-17 14:23 ~ 14:45에 ssh로 읽기만 했다. 로봇에 설치 · 삭제 · 배포한 것은 없고 움직이지도 않았다(14:42 측정 때 메모리 파일 시스템 `/dev/shm`에 임시 파일 넷을 썼다가 바로 지웠다).

## 0. 먼저 알 것

1. **다른 사람이 쓰고 있다.** 192.168.0.15에서 접속해 14:28부터 주행 묶음을 **이름 `pode1`**로 돌리고 있다(도메인 6, 디스커버리 서버 192.168.0.15:11811, `AVOID=drive`). 우리 관제 서버는 192.168.0.252라 지금은 서로 안 보이지만, 같은 서버로 모이면 진짜 pode1과 이름이 겹친다.
2. **`~/nav2fleet_ws` · `~/nav2fleet_real`을 지우면 안 된다.** 오늘 올린 팀원의 회피 작업본이다. 팀 커밋 `ff7b1a85b`(12-14)와 307개 중 276개 파일이 같고, 16개는 내용이 다르고, 15개는 그 커밋에 없다(`lidar_avoidance.py` · `drive_selector.py` 등). 이 로봇에만 있는 사본일 수 있다.
3. **소프트 온도 제한이 걸리고 있다.** 14:42에 81.8 ~ 82.8 °C, 클럭이 1.80 GHz와 1.68 GHz 사이를 오간다(2절).
4. **pode1 · pode2가 꺼져 있어 pode1과 직접 견주지 못했다.** 대신 이 PC의 제조사 사본(`pinky_pro` 014a09f, `iponic.repos`에 고정한 커밋)과 견줬다. pode1이 켜지면 `raw/md5_pinky_pro.txt`로 다시 견준다.

## 1. 표

| 항목 | 새 pode3 | 견준 결과 |
|---|---|---|
| 기본 | Ubuntu 24.04.4 arm64, Pi 4B 1.5, RAM 3.8 GB, hostname `raspi` | 호스트 키가 다른 핑키와 같다. 구별은 MAC(`d8:3a:dd:26:07:c2`)으로 한다 |
| 디스크 | 29 GB 중 13 GB 남음 | 충분 |
| CPU governor | `ondemand`, 최대 1.8 GHz | pode1 값은 못 봄 |
| 시계 | PC보다 63 ms 빠름(±7 ms), NTP 맞춤 켜짐 | - |
| Wi-Fi | AIE_509_2.4G, −53 dBm, 72 Mbit/s, 절전 꺼짐 | 신호는 좋지만 ping이 평균 184 ~ 439 ms, 최대 1.2 s로 크게 흔들렸다(로봇이 바쁜 때) |
| ROS Jazzy | 있음 | - |
| Nav2 | 키트가 띄우는 것 **모두 있음**, 1.3.12(amcl · map_server · controller · planner · behaviors · bt_navigator · costmap_2d · navfn · mppi · rotation_shim · regulated_pure_pursuit · collision_monitor · smac) | 옛 pode3도 1.3.12였다. PC는 1.3.13 |
| robot_localization | 있음 3.8.3 | - |
| pinky_bringup · pinky_description · sllidar_ros2 · pinky_imu_bno055 | 모두 있고 빌드됨 | - |
| 키트가 쓰는 우리 패키지 | 팀원 작업본에는 `pode_aisle_first` · `pode_pose_relay` · `pode_cmd_watchdog` · `pode_rpp_center`가 없고, `pode_turn_band`는 소스만 있음 | 2단계 배포로 들어간다 |
| 바퀴 | 반지름 0.027, 간격 0.0961 | **키트와 같음**(제조사 사본과는 파일 끝 줄바꿈만 다름) |
| 라이다 | `/dev/ttyS0` 있음. 지금 `sllidar_node`가 열어 쓰고 있고 scan이 나온다 | `bringup_robot.launch.xml`이 `/dev/ttyS0`을 넘긴다. 키트와 같음 |
| `sllidar_c1_launch.py` 기본값 | 포트 `/dev/ttyAMA0`, `rplidar_link`, `Standard` | **키트 값(`/dev/ttyS0`, `DenseBoost`)과 다르다.** 키트가 값을 넘겨 덮으므로 문제는 없다. 이 launch를 바로 치면 포트가 틀린다 |
| 바퀴 모터 포트 | `bringup.py`가 `/dev/ttyAMA5` | 제조사 main은 ttyAMA4. 이 로봇은 `rpi4` 가지(49b72f7)라 ttyAMA5가 맞고 장치도 있다 |
| urdf(`pinky_description`) | 31개 파일(IMU 패키지 포함) | 제조사 사본과 **모두 같음** |
| IMU | `/dev/i2c-0` 주소 0x28, 칩 ID 0xa0(BNO055) 읽힘 | 노드는 제조사 원본 |
| IMU 통신 속도 | `i2c_vc_baudrate` 설정 없음(100 kHz) | **pode1 · pode2와 다름.** 둘은 10 kHz(12-16 기록) |
| 없는 것 | `onnxruntime_vendor`(RL용) · `camera_ros` · `v4l2_camera` · `topic_tools` · `rmw_cyclonedds_cpp` | 지금 키트의 기본 주행에는 쓰지 않는다 |
| 옛 것 | `~/nav2fleet_ws`(225 MB) · `~/nav2fleet_real`(7.5 MB), 오늘 11:14 ~ 13:05에 올림 | 우리 것이 아니다(0절 2) |

## 2. CPU · 온도 (14:42, 팀원 묶음이 도는 중, 20 s)

| 본 것 | 값 |
|---|---|
| 보드 CPU | 89 %(네 코어 88 ~ 90 %), load average 11.8 |
| 온도 | 81.8 ~ 82.8 °C(14:37에는 79.9 °C) |
| 스로틀 표시 | 14:37 `0x0` → 14:42 `0x80008`. 소프트 온도 제한이 지금 걸림 · 걸린 적 있음. 저전압 표시는 없음 |
| 실제 클럭 | 10번 중 4번 1.80, 4번 1.78, 2번 1.68 GHz |

| 프로세스(한 코어 = 100 %) | 지금 | 12-15 옛 pode3 서 있음 |
|---|---|---|
| Nav2 묶음 | 110 | 93 |
| `lidar_avoidance`(팀원 회피) | 83 | 없음 |
| `pode_fsm` | 39 | 34 |
| `bringup` | 29 | 33 |
| `drive_selector`(팀원 회피) | 19 | 없음 |
| `joint_state_publisher` | 17 | 없음(`NO_JSP=1`) |
| `sllidar_node` | 15 | 22 |
| `lidar_filtered_pub.py`(팀원) | 10 | 없음 |
| 보드 전체(4코어 평균) | 89 % | 69.7 % |

- 우리 묶음보다 많은 몫은 주로 팀원 회피 노드 셋(약 112 %, 한 코어 남짓)과 `joint_state_publisher`(17 %)다. 로봇 고장으로 볼 값은 없다.
- 클럭이 내려간 동안에는 같은 일을 해도 CPU %가 높게 나온다.

## 3. IMU 패치

`pinky_imu_bno055.patch`는 **그대로 들어간다.** 원본 `src/main_node.cpp`의 md5(`26340535…`)가 제조사 사본과 같고, 그 사본에 `patch --dry-run -p1`이 어긋남 없이 통과했다. pode1의 노드는 11-03에 이미 누군가 고친 것이라 원본끼리 견주는 대상이 아니다. 12-16 pode2처럼 되려면 패치와 함께 `/boot/firmware/config.txt`에 `dtparam=i2c_vc_baudrate=10000`을 넣고 전원을 껐다 켜야 한다. 제조사 원본 노드는 센서를 재시작시키다 멈춘 적이 있으니(12-16 pode2) **패치 전에는 띄우지 않는다.**

## 4. 2단계에 필요한 일

| 일 | 내용 |
|---|---|
| 먼저 | 192.168.0.15에서 쓰는 사람에게 언제 비는지, 폴더를 어떻게 할지 묻는다 |
| 설치할 패키지 | 없음(기본 주행). RL을 쓰면 `onnxruntime_vendor` |
| 지울 폴더 | 없음. 12-16 pode1처럼 **따로 된 작업 공간**에 배포한다(아래 5줄을 다 해야 한다) |
| IMU | 패치 적용 가능 + 통신 속도 설정 + 재시작 |
| 열 | **로봇 `start.sh`를 켤 때** `NO_JSP=1`을 주고(배포 때 주면 효과가 없다), 우리 묶음만 켠 채 온도와 스로틀을 다시 잰다 |
| pode1과 견주기 | pode1이 켜지면 `raw/md5_pinky_pro.txt`로 md5를 맞춰 본다 |

**따로 된 작업 공간에 배포하는 법.** `tools/real_pode/deploy.sh`를 그냥 돌리면 팀원의 `~/nav2fleet_ws` · `~/nav2fleet_real`을 덮어쓰고, 패키지 폴더 안의 새 파일도 지운다(`rsync --delete`).

1. 로봇에 `~/ifp_1217/{nav2fleet_real,nav2fleet_ws/src}`를 만든다.
2. 그 안에 `pinky_pro`와 `.local`을 원래 폴더로 잇는다(`ln -s`). `env.sh`는 `$HOME/pinky_pro`를 읽고, 파이썬은 `$HOME/.local`에서 `pinkylib` · `dynamixel_sdk`를 찾는다.
3. PC에서 ssh 래퍼(`results/2026-12-16/real_1216/scripts/bin/ssh`)를 새로 만든다. 지금 것은 192.168.0.200만 `HOME`을 바꾸므로 192.168.0.11은 그대로 통과한다. 주소와 폴더 이름을 바꿔야 한다.
4. 배포 전에 래퍼를 거친 `ssh pinky@192.168.0.11 'echo $HOME'`이 새 폴더를 찍는지 보고, 배포 뒤 팀원 폴더의 md5가 `raw/md5_nav2fleet_teammate.txt`와 같은지 본다(그 사이 팀원이 고친 것은 다를 수 있으니 배포 바로 전에 다시 뜬다).
5. 빌드 · `start.sh` · `stop.sh` · bag도 모두 같은 래퍼로 돌린다. 원래 `HOME`으로 켜면 팀원 빌드가 켜진다.

## 5. PC 설정

- `~/.config/iponic/transport_cleaner.conf`가 이 PC에 없어서(지금까지는 판마다 명령에 `HOSTS`를 적어 썼다) 사용자 확인 뒤 새로 만들었다: pode1 192.168.0.200, pode2 192.168.0.201(청소 로봇), pode3 192.168.0.11. `conf.sh`가 세 주소를 그대로 읽고, 환경에 준 `HOSTS`가 여전히 앞선다.
- 옛 주소(192.168.0.202)가 남은 파일: `~/real_1214/step0 · 3 · 3r · 5 · 6 · 7 · 8`의 스크립트와 `~/real_1215/deploy/deploy_1215.sh`. 지난 판의 기록이라 바꾸지 않았다. 저장소에서는 `docs/demo_1215_deploy.md` 45줄이다.
- `~/.ssh/known_hosts`에 새 로봇의 호스트 키가 더해졌다. 비밀번호 없는 접속이 된다(키는 사용자가 등록).

원자료: `raw/packages.txt` · `raw/md5_pinky_pro.txt` · `raw/md5_nav2fleet_teammate.txt` · `raw/load_1442.txt`
