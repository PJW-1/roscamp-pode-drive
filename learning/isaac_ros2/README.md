# Isaac Sim(Windows) ↔ WSL ROS 2 연결

6단계(Isaac Sim 로봇을 WSL의 Nav2 · 관제에 연결)의 첫 일. Isaac Sim 6.2(pip, `D:\isaac\IsaacLab\.venv`)에 딸린 Jazzy 라이브러리로
ROS 2 브리지를 켜고, WSL2(Ubuntu 24.04, ROS 2 Jazzy)와 주제를 주고받는지 확인한다.

## 2026-12-21 밤 결과: 두 방향 모두 통함

| 방향 | 주제 | 결과 |
|---|---|---|
| Isaac → WSL | `/clock` (rosgraph_msgs/Clock) | WSL `ros2 topic echo`가 띄운 지 1 s 만에 받음(23:41:04) |
| WSL → Isaac | `/cmd_vel` (geometry_msgs/Twist, x 0.05 · z 0.3, 5 Hz) | Isaac `ROS2SubscribeTwist`가 그 값을 받음(23:41:04, Isaac 쪽 재생 7 s 뒤) |

- WSL `ros2 topic info /cmd_vel -v`에 Isaac 쪽 구독자 `_LinkCheck_Twist`가 보였다.
- 조건: WSL `networkingMode=nat`(바꾸지 않음), 도메인 88, Fast DDS. Windows 방화벽 설정은 건드리지 않았다.
- NAT 모드라 멀티캐스트 찾기가 건너가지 않는다. 그래서 양쪽 Fast DDS 설정 파일의 `initialPeersList`에 상대 IP를 적는다.
  - Isaac 쪽(Windows): WSL `eth0` IP(이날 192.168.15.170, `ip -4 addr show eth0`).
  - WSL 쪽: Windows 쪽 WSL 어댑터 IP(이날 192.168.0.1, `ip route`의 `default via`).
  - WSL을 다시 시작하면 IP가 바뀔 수 있으니 그때마다 다시 읽는다.
- 첫 시험에서 WSL이 `/clock`을 2분 넘게 못 받은 것은 연결 문제가 아니었다. `ros2 topic echo /clock`에 형식을 적지 않으면 주제가
  아직 안 보일 때 형식을 몰라 기다리다 끝난다. `ros2 topic echo /clock rosgraph_msgs/msg/Clock`처럼 형식을 적는다.

## 돌리는 법 (Git Bash)

```bash
# WSL 쪽 먼저(최대 420 s 기다림). 결과 폴더는 WSL 경로
MSYS_NO_PATHCONV=1 wsl -e bash /mnt/c/Users/pjw/ros2camp/wt/isaac-escape/learning/isaac_ros2/wsl_side.sh 192.168.0.1 88 /mnt/c/<결과>/link_wsl 420 &
# Isaac 쪽: 화면 없이 400 s, GPU 잠금 아래에서
export PYTHONUTF8=1 OMNI_KIT_ACCEPT_EULA=YES
bash learning/gpu_run.sh "ros2 link check" /d/isaac/IsaacLab/.venv/Scripts/python.exe learning/isaac_ros2/link_check.py \
  --peer 192.168.15.170 --domain 88 --seconds 400 --out 'C:\<결과>\link_isaac'
```

- Isaac 쪽은 `ROS_DISTRO=jazzy`, `RMW_IMPLEMENTATION=rmw_fastrtps_cpp`, Fast DDS 설정 파일, `isaacsim.ros2.core/jazzy/lib`를 PATH에 넣은 뒤
  `SimulationApp`을 띄운다(`ros_link.py`의 `ros_env`). 창으로 띄우는 Isaac Sim(`isaacsim.exe`)에서 브리지를 쓸 때도 같은 환경 변수를 먼저 넣는다.
- WSL 쪽 스크립트에 `set -u`를 쓰지 않는다. `/opt/ros/jazzy/setup.bash`가 정의 안 된 변수를 읽어 바로 끝난다.

## 핑키 한 대 잇기 (2026-12-22)

`robot_bridge.py`가 임시 경기장(안쪽 1.98 x 0.98 m, 벽 넷, 상자 둘)이나 `--arena`로 준 USD에 핑키 한 대를 놓고 아래 주제를 잇는다.
이름과 틀은 Gazebo 경로(`sim/fleet_gz_sim`)와 같다. 주기는 scan만 같고(10 Hz) odom · tf는 Gazebo 30 Hz, 여기 33.3 Hz다. `--ns pode1`을 주면 `/pode1/odom`처럼 바뀌고 `/clock`만 그대로다.

| 주제 | 방향 | 형식 | 주기(시뮬 시각) | 내용 |
|---|---|---|---|---|
| `cmd_vel` | WSL → Isaac | Twist | - | 바퀴 속도 목표. 가속은 2.0 m/s² · 2.0 rad/s²로 막음(Gazebo와 같음) |
| `/clock` | Isaac → WSL | Clock | 100 Hz | 시뮬 시각 |
| `odom`, `tf`(odom → base_footprint) | Isaac → WSL | Odometry, TFMessage | 33 Hz | 바퀴 각도로 잰 자세. 시작 자리가 0 |
| `tf_static` | Isaac → WSL | TFMessage | 한 번(늦게 붙어도 받음) | base_footprint → base_link → rplidar_mount → rplidar_link(180도) |
| `joint_states` | Isaac → WSL | JointState | 33 Hz | 바퀴 둘과 캐스터 둘 |
| `scan` | Isaac → WSL | LaserScan | 10 Hz | rplidar_link, -180 ~ 179도 360개, 0.05 ~ 12 m, 잡음 없음 |
| `sim/truth` | Isaac → WSL | Odometry | 33 Hz | 물리 엔진의 참 자세(경기장 좌표, 틀 이름 map). TF로는 안 낸다 |

- 라이다는 PhysX 레이캐스트다. RTX 라이다는 광선 추적 렌더링을 켜야 해 10 GB GPU에 부담이 크고, 여기서는 충돌 모양과의 거리만 있으면 된다.
  그래서 **충돌을 켠 물체만 보인다**. 사용자가 만드는 경기장도 벽 · 상자 · 진열대에 충돌(Collider)이 있어야 한다.
- 물리는 PhysX(CPU) 200 Hz이고 실제 시각에 맞춰 돈다.

### 판정 기준 (판 전에 정함)

`drive_check.py`가 시뮬 시각으로 정지 3 s, 앞 0.10 m/s 5 s, 정지 2 s, 왼쪽 0.5 rad/s 6 s, 정지 2 s를 시키고 정지 끝 0.5 s의 평균 자세로 잰다.
명령 거리 · 각도는 첫 명령을 보낸 시각의 차이에 속도를 곱한 값이다.

| 무엇 | 기준 | 까닭 |
|---|---|---|
| 앞: 참 - 명령 | 15 mm 이하 | 500 mm의 3 % |
| 앞: 오도메트리 - 참 | 10 mm 이하 | 2 % |
| 앞: 옆으로 · 방향 틀어짐 | 10 mm · 2도 이하 | |
| 회전: 참 - 명령 | 5도 이하 | 바퀴 공이 닿는 간격 97.1 mm와 계산에 쓰는 96.1 mm가 달라 172도에서 1.8도가 저절로 모자란다. 나머지는 명령이 늦게 닿는 몫 |
| 회전: 오도메트리 - 참 | 4도 이하 | 위와 같은 1.8도 + 미끄러짐 |
| 회전: 자리 옮김 | 10 mm 이하 | |
| 시작 자리에서 네 벽을 똑바로 보는 레이 | 저마다 10 mm 이하 | |
| 정지 자세 셋의 레이 360개(벽 · 상자, 참 자세로 계산) | 가운데값 10 mm, 95 %값 30 mm 이하 | 상자 모서리에서는 자세가 조금만 달라도 크게 다르다 |
| 받은 주기(주행 18 s 전체, 실제 시각) | clock 80, odom · tf · joint_states · truth 25, scan 9 Hz 이상 | |
| 같은 구간에서 가장 긴 공백 | 주제마다 0.25 s 이하 | scan은 하나까지만 빠져도 된다 |
| scan의 틀 이름 | rplidar_link | |
| `/clock` · `sim/truth`를 내는 쪽 | 저마다 하나 | 앞 판의 브리지가 남으면 값이 섞인다 |
| TF | odom → base_footprint → base_link → rplidar_mount → rplidar_link가 이어지고, 이은 라이다 자리가 1 mm 안 | |

주기를 구간 전체로 세는 것, 공백, scan 틀 이름, 내는 쪽의 수는 trial_1 뒤에 더한 항목이다(모두 조이는 쪽, trial_2부터 적용).

### 첫 판 trial_1 (12-22 14:25, 커밋 1e2fb0184): 합격

결과 폴더 `D:/isaac/runs/isaac_ros2/trial_1`. 기준을 커밋한 뒤 처음 돌린 판이다.

| 무엇 | 명령 | 참 | 오도메트리 | 참 - 명령 | 오도메트리 - 참 |
|---|---|---|---|---|---|
| 앞 0.10 m/s 5 s | 500.0 mm | 499.1 mm | 499.3 mm | -0.9 mm | +0.2 mm |
| 왼쪽 0.5 rad/s 6 s | 171.89도 | 169.28도 | 171.05도 | -2.61도 | +1.77도 |

- 앞으로 갈 때 옆으로 2.6 mm, 방향 0.74도 틀어졌다. 회전 때 자리는 0.4 mm 옮겨졌다.
- scan: 네 벽을 똑바로 보는 레이는 세 자세 모두 0.1 mm 안. 레이 360개의 95 %값은 0.3 ~ 0.9 mm. 자기 몸에 맞은 레이 0개.
- TF는 끝까지 이어졌다. 실제 시각 대비 시뮬 속도 1.000배, scan 한 번 계산 최대 12.5 ms.
- 받은 주기: clock 100.0, odom · tf · joint_states · sim/truth 33.3, **scan 9.05 Hz**(기준 9에 겨우 듦). 까닭을 찾아 고쳤다(아래).

### scan이 빠지던 까닭과 고침

`drive_check.py`는 Nav2처럼 scan을 best effort로 받는다. bag은 reliable로 받아 182개가 다 있었다. 세는 방식이 아니라 전송에서 실제로 빠졌다:
scan 한 개가 약 1.5 kB라 IP 단에서 두 조각이 나고, 다른 주제와 함께 올 때 WSL까지 다 오지 못한다.
Isaac 없이 같은 주제를 내는 대역으로 15 s씩 두 번 재니 150개 중 106 · 94개만 받았다. Windows 쪽 Fast DDS가 1400바이트로 쪼개 보내게 하니 150 · 150개를 받았다.
`ros_link.py`의 Windows 쪽 설정에 넣었다. WSL 쪽 설정은 그대로다(Nav2 노드끼리의 큰 지도 전송이 느려지지 않게). 기준 9 Hz는 바꾸지 않았다.

### Nav2 확인의 판정 기준 (판 전에 정함)

`nav_check.sh`가 `pode_nav_config`의 `nav2.launch.py`를 값 하나 바꾸지 않고 임시 경기장 지도로 띄우고, (0.40, 0.49, 0도)에서 (1.20, 0.35, 0도)로 목표 하나를 보낸다.
Nav2는 이미 빌드된 WSL `~/kd1214_ws/install`(12-14 시연 묶음)을 읽기만 한다. 도킹 · 관제 · pode_fsm은 띄우지 않는다.

| 무엇 | 기준 |
|---|---|
| Nav2 결과 | STATUS_SUCCEEDED |
| 걸린 시간 | 시뮬 시각과 실제 시각 모두 60 s 이하 |
| 끝난 자리의 참 자세와 목표 | 80 mm 이하 (Nav2 도착 허용 50 mm + AMCL 오차 몫 30 mm) |
| 끝난 때 AMCL 자세와 참 자세 | 30 mm 이하 |
| 끝난 때 참 자세와 TF가 살아 있음 | 두 값의 시각이 /clock에서 0.5 s 안, 참 자세를 받은 지 실제 시각 0.5 s 안 |
| `/clock` · `sim/truth`를 내는 쪽 | 저마다 하나 |

목표 방향은 기준에 넣지 않고 적기만 한다.

### 둘째 판 trial_2 (12-22 14:38, 커밋 d742229d4): 합격

항목 27개 모두 합격. 결과 폴더 `D:/isaac/runs/isaac_ros2/trial_2`.

| 무엇 | 명령 | 참 | 오도메트리 | 참 - 명령 | 오도메트리 - 참 |
|---|---|---|---|---|---|
| 앞 0.10 m/s 5 s | 500.0 mm | 499.1 mm | 499.3 mm | -0.9 mm | +0.2 mm |
| 왼쪽 0.5 rad/s 6 s | 171.89도 | 168.99도 | 170.75도 | -2.89도 | +1.76도 |

- 네 벽을 똑바로 보는 레이는 세 자세 모두 0.03 mm 안, 레이 360개의 95 %값은 0.4 ~ 1.1 mm.
- 받은 주기: clock 100.0, odom · tf · joint_states · sim/truth 33.3, scan 9.95 Hz. 가장 긴 공백은 scan 0.106 s, 나머지 0.038 s 이하. scan은 빠지지 않았다.

### Nav2 확인 nav_1 (12-22 14:39, 커밋 d742229d4): 합격

결과 폴더 `D:/isaac/runs/isaac_ros2/nav_1`. 한 판뿐이라 얼마나 자주 되는지는 모른다.

| 무엇 | 값 |
|---|---|
| Nav2 결과 | STATUS_SUCCEEDED, 7.97 s |
| 성공을 받은 순간의 참 자세 | (1.146, 0.377), 목표까지 60 mm. 아직 도는 중(-1.9도) |
| 멈춘 뒤의 참 자세 | (1.146, 0.377, **+9.0도**), 목표까지 60 mm |
| AMCL 오차 | 13 mm |

- 목표까지 60 mm는 Nav2 도착 허용(50 mm)보다 크다. AMCL 오차가 더해진 값이다.
- 멈춘 방향은 목표(0도)에서 9.0도 어긋났다. Nav2가 성공을 낼 때 각속도 명령이 약 0.9 rad/s였고, 0 명령을 받은 뒤 브리지가
  2.0 rad/s²로 줄이는 약 0.5 s 동안 11도를 더 돌았다(truth.csv t 11.04 s -3.5도, 11.52 s 9.0도). nav.json의 -1.9도는 도착 방향이 아니다.
- 브리지가 뜨기 전에는 nav2.txt에 `Invalid frame ID "odom"`이 되풀이된다. 브리지가 뜨면 없어진다.
- 같은 묶음에서 `link_check.py`도 다시 돌려 두 방향 모두 통했다(`link_3`).

## 관제가 핑키 한 대를 모는 확인 (2026-12-22)

### 바퀴 충돌 모양을 Gazebo와 같게

제조사 USD의 바퀴 충돌은 공(반지름 28 mm)이라 폭이 153 mm였다. 브리지가 무대에서 공의 충돌을 끄고 Gazebo 모델
(`sim/fleet_gz_sim/fleet_gz_sim/pode_model.py`의 `real`)과 같은 원통 둘을 단다. 로봇 USD는 고치지 않는다.

- 원판: 반지름 28 mm, 폭 1.5 mm, 두 바퀴 간격 96.1 mm. 바닥에는 이것만 닿는다.
- 고리: 반지름 26 mm, 원판 자리에서 바깥면(±56 mm)까지. 몸 옆 폭이 실물과 같은 112 mm가 된다.

크기가 Gazebo와 같은지는 `test_fleet_check.py`가 `pode_model`의 결과와 견준다.

셋째 판 trial_3 (12-22 15:19, 커밋 b78bdf6a1): 기준을 바꾸지 않고 항목 27개 모두 합격. 결과 폴더 `D:/isaac/runs/isaac_ros2/trial_3`.

| 무엇 | 명령 | 참 | 오도메트리 | 참 - 명령 | 오도메트리 - 참 |
|---|---|---|---|---|---|
| 앞 0.10 m/s 5 s | 500.0 mm | 499.1 mm | 499.2 mm | -0.9 mm | +0.1 mm |
| 왼쪽 0.5 rad/s 6 s | 171.89도 | 169.64도 | 169.88도 | -2.25도 | +0.24도 |

회전 때 오도메트리 오차가 1.76도(trial_2)에서 0.24도로 줄었다. 바닥에 닿는 간격이 계산에 쓰는 96.1 mm와 같아졌기 때문이다.

### 실물 로봇과 섞이지 않게 막는 검사

`ros_link.py` 한 곳에서 보고, Windows(`robot_bridge.py`, `link_check.py`)와 WSL(`*_check.sh`, `wsl_side.sh`, `fleet.launch.py`)이 함께 쓴다.
어기면 Isaac이나 노드를 띄우기 전에 끝난다.

- 도메인은 88, 89만.
- 상대 주소는 이 PC의 것만: WSL에서는 기본 경로의 Windows 호스트, Windows에서는 WSL의 주소. WSL이 NAT일 때만 통한다.
- 물려받은 찾기 변수(`ROS_STATIC_PEERS`, `ROS_DISCOVERY_SERVER` 따위)는 지우고 우리 값을 넣는다.
- `fleet.launch.py`는 Fast DDS 설정 파일이 이번 판에 `ros_link.py`가 쓴 내용 그대로일 때만 돈다.

### 시험용 경기장 `--arena v7`과 USD 경기장의 조건

`--arena v7`은 구역 지도(`pc/fleet_core/fleet_core/data/fleet_map_v7.yaml`)의 벽 넷과 진열대 · 칸막이 다섯을 상자로 놓는다.
상자 목록은 Gazebo 월드를 만드는 `fleet_gz_sim/arena.py`에서 그대로 받는다. 시험에 쓰는 대역일 뿐이고, 1단계 경기장(USD)은 사용자가 만든다.

`--arena <usd>`로 줄 파일이 지켜야 할 것:

- 단위 m(`metersPerUnit = 1`), 위쪽 +Z(`upAxis = Z`). 참조로 붙이므로 다른 단위는 저절로 맞춰지지 않는다.
- 원점은 벽 안쪽 왼아래(남서) 모서리, +X가 동쪽(긴 쪽 1.98 m), +Y가 북쪽(0.98 m). 지도 좌표와 같다. 바닥 윗면은 z = 0.
- 바닥 · 벽 · 진열대 · 칸막이에 충돌(Collider)을 켠다. 라이다는 충돌만 본다. 벽과 진열대는 라이다 높이 0.125 m보다 높게(Gazebo는 벽 0.30 m).
- 움직이지 않는 물체이므로 강체(Rigid Body)는 넣지 않는다. 바닥 마찰은 1.0.
- 기본 프림(defaultPrim)을 정한다. 참조는 기본 프림만 불러온다. 로봇, 물리 장면, `/World/Robot`이라는 이름은 넣지 않는다.

### WSL 쪽: `fleet.launch.py`

`gz.launch.py`에서 Gazebo만 뺀 것이다. Nav2와 pode_fsm은 `launch_parts.pode()`로, 관제와 가짜 central · 팔 · 브리지 대역은 `gz.launch.py`의 `fleet()`으로 띄운다.
값은 `gz.launch.py`의 기본값과 같다. 이미 빌드된 `~/gg_build/isaac_escape_052ad4777/src/install`을 읽기만 한다(sim · pc · pode 소스가 이 가지와 같다).

- **나머지 두 대는 띄우지 않는다.** 관제의 `robots`를 pode1만으로 주면 되고, 가짜 로봇은 Isaac 무대에 몸이 없는데도 관제가 길을 비켜 주게 해, 이동 하나를 보는 데는 모르는 것만 는다.
- **도킹 대역은 쓰지 못한다.** `sim_stand_in`의 도킹 대역은 LOCALHOST이고 Fast DDS 설정 파일이 없을 때만 켜진다(실물 망에서 도는 것을 막는 검사).
  Windows와 이으려면 둘 다 어겨야 한다. 검사를 돌려 가지 않고 끈 채로 둔다. 이동 하나는 도킹 앞에서 끝나므로 이번 확인에는 필요 없다.
- 주문 하나(`one_order.yaml`)가 들어오면 관제가 스스로 이동을 낸다. 그 첫 이동만 본다.

### 관제 이동 하나의 판정 기준 (판 전에 정함)

`fleet_check.py`가 관제 기록(`fleet_record.jsonl`), 브리지의 참 자세(`truth.csv`), 토픽을 내는 쪽(`topics.jsonl`), 끝난 노드(`exits.jsonl`)로 잰다. 로봇은 충전 칸 P-3 (0.64, 0.103, 90도)에서 출발한다.
"첫 이동"은 관제가 pode1에 처음 낸 이동부터 첫 결과까지다. 관제가 길을 이어 붙이며 덮어쓴 goal(SUPERSEDED)은 끝으로 치지 않는다.
첫 결과가 실패면 다시 보낸 이동이 성공해도 불합격이다.

| 무엇 | 기준 | 까닭 |
|---|---|---|
| 관제가 받은 이동 결과 | success = true | |
| 이동을 낸 때부터 결과까지(시뮬 시각) | 60 s 이하 | 길 약 1.6 m를 0.12 m/s로 14 s, 돌기와 다시 계획할 몫을 넉넉히 |
| 결과를 받은 때의 참 자세와 이동의 마지막 점 | 80 mm 이하 | Nav2 도착 허용 50 mm + AMCL 오차 몫 30 mm(nav_1과 같음). 그 시각 앞뒤 두 기록 중 나쁜 쪽으로 잰다 |
| 정말 움직였는가 | 시작 자리가 목표에서 80 mm보다 멀고, 참 자세로 간 거리와 바퀴로 간 거리가 저마다 시작~목표 직선 거리의 절반 이상 | 가만히 있거나 다른 것이 옮긴 로봇을 거른다 |
| 이동 중 `/pode1/cmd_vel` · `sim/truth` · `/clock`을 내는 쪽 | 이 launch와 브리지의 것과 똑같음. 0.2 s마다 보고, 못 본 틈은 1.0 s 이하 | cmd_vel은 controller_server 하나와 behavior_server 둘(backup, wait) |
| 이동이 끝나기 전에 끝난 노드 | 없음(할 일을 마친 wait_ready만 빼고) | 끝낼 때 죽은 노드는 `died_after`에 적기만 한다 |
| 벽 · 진열대 · 칸막이와 몸 사이(참 자세, Nav2 local costmap의 발자국) | 판 시작부터 결과까지 늘 0보다 큼 | 닿지 않음 |
| 실제 시각 대비 시뮬 속도(판 전체) | 0.95 이상 | |
| 참 자세 기록의 빈 곳(이동을 낸 때부터 첫 줄까지도 셈) | 0.10 s 이하 | 닿은 순간을 놓치지 않게. 결과 뒤의 줄이 없어도 불합격 |

끝 방향 오차와 가장 좁았던 틈은 기준 없이 적는다. 정말 움직였는가, 내는 쪽, 끝난 노드, 앞뒤 기록 중 나쁜 쪽은 12-22 16시대에 더한 항목이다
(Isaac 판을 한 번도 돌리기 전, 모두 조이는 쪽).
한 프로세스에 묶인 Nav2 노드 가운데 하나만 멈추고 프로세스는 사는 경우는 끝난 노드로 잡히지 않는다. 그때는 이동 결과나 시간으로만 드러난다.

### Isaac 판 fleet_1 · fleet_2 (12-22, 커밋 8b264971d): 1회차 불합격, 2회차 합격

결과 폴더 `D:/isaac/runs/isaac_ros2/fleet_1`, `fleet_2`. 두 판의 코드와 기준은 같다. 첫 이동은 충전 칸 P-3에서 작업대 앞 자리 W_F (1.83, 0.465)까지다.

| | fleet_1 (17:14) | fleet_2 (17:51) | 기준 |
|---|---|---|---|
| 관제가 받은 이동 결과 | 성공 | 성공 | 성공 |
| 이동 시간(시뮬) | 19.3 s | 18.4 s | 60 s 이하 |
| 목표까지 | 31 mm | 29 mm | 80 mm 이하 |
| 참 자세로 간 거리 · 바퀴로 간 거리 | 1.517 · 1.517 m | 1.514 · 1.514 m | 직선 거리의 절반(0.62 m) 이상 |
| 가장 좁은 틈(남쪽 벽, 출발 자리) | 26 mm | 26 mm | 0보다 큼 |
| 토픽을 내는 쪽 · 이동 중 끝난 노드 · 참 자세의 빈 곳 | 맞음 · 없음 · 0.03 s | 맞음 · 없음 · 0.03 s | |
| 실제 시각 대비 시뮬 속도 | **0.940** | 0.997 | 0.95 이상 |
| 끝 방향 오차(기록만) | −0.1도 | 5.3도 | |
| **판정** | **불합격** | **합격** | |

- fleet_1은 속도 하나로 떨어졌다. 그 1분 동안 같은 PC에서 학습 코드 시험과 다른 세션의 colcon 빌드가 돌고 있었다. fleet_2는 둘 다 없을 때 돌렸고(시작 직전 CPU 12 ~ 16 %) 기준은 그대로 두었다.
  속도가 떨어진 까닭이 이 부하라고 따로 확인한 것은 아니다.
- 합격은 한 판이라 얼마나 자주 되는지는 모른다. 도킹과 주문 전체는 보지 않았다.
- 두 판 모두 이동이 끝난 뒤 Nav2 프로세스가 끝내는 중에 죽었다(코드 -6). 대역 판과 같고 까닭은 찾지 않았다.

### Isaac 없이 도구만 본 판 (과제 결과가 아님)

Isaac 대신 명령대로 움직이는 계산 로봇을 두고 WSL 쪽(진짜 관제 · pode_fsm · Nav2)과 판정 도구가 도는지만 보았다. 물리와 충돌이 없다.

| 판 | 언제 | 결과 | 이동 시간 | 목표까지 | 가장 좁은 틈 |
|---|---|---|---|---|---|
| fake_fleet_1 | 12-22 15:20 | 합격(조이기 전 기준) | 18.7 s | 34 mm | 27 mm |
| fake_fleet_2 | 12-22 16:40 | 합격(지금 기준) | 19.4 s | 30 mm | 27 mm |

- 두 판 모두 첫 이동은 P-3에서 작업대 앞 자리 W_F (1.83, 0.465)까지다. 틈 27 mm는 시작 자리에서 남쪽 벽까지다.
- 두 판 모두 끝낼 때 Nav2 프로세스가 비정상 종료했다(코드 -6, 로그에 Segmentation Fault). 이동이 끝난 뒤다. 까닭은 찾지 않았다.
- fake_fleet_2에서 WSL은 코어 두 개에 묶어 평균 1.5개를 썼다.

### 돌리는 법 (Git Bash)

```bash
# 주행 확인 한 판(WSL 쪽까지 같이 띄움, 2분쯤). 결과: verdict.json, scans.json, received.csv, truth.csv, bag/
bash C:/Users/pjw/ros2camp/isaac_scripts/65ea7f59f/gpu_run.sh "isaac-ros2 bridge" \
  bash learning/isaac_ros2/run_drive_check.sh D:/isaac/runs/isaac_ros2/<새 이름>
# Nav2 확인 한 판: 브리지는 /pode1 이름으로 띄우고 WSL 쪽은 nav_check.sh를 쓴다. 결과: nav.json, nav_truth.csv, nav2.txt
bash C:/Users/pjw/ros2camp/isaac_scripts/65ea7f59f/gpu_run.sh "isaac-ros2 bridge" \
  env CHECK=nav_check.sh bash learning/isaac_ros2/run_drive_check.sh D:/isaac/runs/isaac_ros2/<새 이름> --ns pode1
# 관제 이동 하나. 결과: fleet.json(판정), fleet_record.jsonl(관제 기록), truth.csv, fleet_launch.txt
bash C:/Users/pjw/ros2camp/isaac_scripts/65ea7f59f/gpu_run.sh "isaac-ros2 bridge" \
  env CHECK=fleet_check.sh bash learning/isaac_ros2/run_drive_check.sh D:/isaac/runs/isaac_ros2/<새 이름> \
  --ns pode1 --arena v7 --start 0.64,0.103,1.5708
# Isaac 없이 도는 시험
python -m pytest learning/isaac_ros2 -p no:cacheprovider
```

## 막힌 핑키를 에이전트가 푸는 확인 (2026-12-22)

충전 칸 P-3에서 나온 첫 이동 중에 **로봇을 막힌 자리로 옮겨 놓고**(고장 P1), `feat/agent-recovery`의 에이전트가 푸는지 본다. 도킹은 쓰지 않는다.
로봇이 스스로 달리다 막힌 장면이 아니다. 영상에서도 로봇이 순간 옮겨지며, 그렇다는 글을 화면에 적는다.
**가짜 모델(`AGENT=fake`) 판은 도구 확인일 뿐이고 에이전트 성능으로 세지 않는다**(`agent.json`의 `counts_as_agent_result`가 false).

### 관제 빌드

우리 가지에 병합하지 않고 WSL `~/gg_build/isaac_agent/src`에 따로 빌드했다: 커밋 21068314b + 그 커밋의
`results/2026-12-22/agent_gz/sim.patch`(sha1 877e00a9af). 이 patch에서 쓰는 것은 `launch_parts.pode()`의 `agent_guard`와 `nav_after`뿐이고
(Gazebo 판의 바퀴 막기 대역, 길 유지 시간 조건은 켜지 않는다) 판마다 `fleet_build.txt`에 빌드 이름을 남긴다. 다시 만들 때(Git Bash에서 묶고 WSL에서 푼다):

```bash
git archive -o C:/Users/pjw/agent_src.tar 21068314b
git show e7adae582:pc/fleet_core/fleet_core/agent_recovery/advisor.py > C:/Users/pjw/advisor.py  # 없으면 두 번째 판단부터 연결 오류
# WSL: 새 폴더에 tar로 풀고, patch -p1 < results/2026-12-22/agent_gz/sim.patch, advisor.py를 pc/fleet_core/fleet_core/agent_recovery/에 덮어쓰고, source .../wt/w6_env.sh 뒤
colcon build --executor sequential --packages-up-to fleet_gz_sim fake_robots fleet_manager pode_fsm pode_nav_config pode_plan_keep pode_scan_filter pode_avoidance pode_follow_wall pode_rpp_center
echo "21068314b+sim.patch(877e00a9af)+e7adae582" > install/.built_head
```

- e7adae582의 `advisor.py`(요청마다 연결을 닫음)는 12-23에 더한 것이다. 그 전 판의 빌드 이름은 `21068314b+sim.patch(877e00a9af)`다.
- 그 커밋의 지도는 우리 것과 도크 마커, 그 둘레 지점(W_F가 1 cm), 구역 하나가 다르다. 벽 · 진열대 · 경기장 크기는 같아 Isaac의 상자와 닿음 판정은 그대로 쓴다.
- 운반 로봇의 계획기(Smac 2D)와 진행 검사(3 s)는 실물 키트 값에서 뽑아 덮는다. 다른 Nav2 값은 fleet_2와 같고, 실물의 나머지 스위치(목표 controller A3g, `EARLY_YIELD` 따위)는 켜지 않는다.
- 에이전트를 켜는 관제 값은 `agent_recovery`, `agent_fake`, `agent_run_id`, `agent_memory_path`, `agent_env_dir`이다(`fleet.launch.py`가 결과 폴더에 사본을 만든다). 기억은 판마다 빈 채로 시작한다.

행동을 손으로 정한 판(`AGENT=hand`)은 따로 빌드한 `~/gg_build/isaac_agent_hand/src`를 쓴다. 위 소스에 24c4a166b의 `results/2026-12-22/agent_pick/hand.patch`만 더 얹은 것이고,
가짜 모델이 `hand.json`의 행동을 차례로 고른다. 도구 · 관제 검사 · 확인 단계는 진짜 에이전트와 같다. 빌드 이름 끝에 `+hand.patch(...)`가 붙어 `fleet_build.txt`에 남고, 결과에는 `hand_plan`이 적힌다.

### 고른 장면: 고장 P1 (진열대 곁에서 위치가 틀려 계획기가 출발하지 못함)

다른 세션이 Gazebo에서 고른 고장이다(24c4a166b의 `agent_pick/README.md` 5 · 7절): 룰은 세 판 모두 약 6 s 만에 격리했고(옛 지도), 후진 12 cm는 세 판 모두 11.6 ~ 16.1 s에 새 접촉 없이 풀었다(새 지도).
넣는 법은 `fault.py`이고 그쪽 `pick.py`를 따른다. 상자는 놓지 않는다.

- 참 자리 (0.606, 0.704, -6도)로 옮기고, 믿는 자리는 (0.651, 0.714, -6도)로 `initialpose`에 알린다. 바퀴를 막고, 0.5 s 뒤 참 속도가 1 cm/s 이하일 때 옮기고, 2 s 뒤에 놓는다. 바퀴 각도는 그대로라 오도메트리는 옮긴 것을 모른다.
- **다른 점 하나, 넣는 때:** 원본은 로봇이 그 자리 0.45 m 안을 지날 때 넣는다. 우리 첫 이동은 fleet_2와 standin_agent_4의 참 자세로 재면 가장 가까운 때도 0.511 m라 그 조건이 오지 않는다.
  그래서 "칸에서 나와 동쪽으로 5 cm 넘게 나가고 4 cm/s보다 빠른 때"(Nav2 다리 E-3 → Q2)로 바꿨다.
- 옮긴 자리의 틈: 북쪽 진열대(shelf_1)까지 12.7 mm. 우리 발자국으로 잰 값이고 다른 세션이 잰 값과 같다. 다음은 북쪽 벽 217 mm, shelf_2 253 mm다. 곧게 12 cm 물러나면 127 mm로 벌어진다.
- 관제 검사는 이 자리에서 4 ~ 15 cm 후진을 모두 받는다(그쪽 검사 코드를 불러 계산, 믿는 자리가 맞을 때와 틀릴 때 모두).
- 계산 로봇 판에서도 AMCL은 진짜다(Nav2가 띄우고, 계산한 라이다 점을 받는다). 참 자세는 `sim/truth`로만 내고 관제와 Nav2는 받지 않는다. AMCL이 틀린 자리를 스스로 바로잡으면 막힘이 안 날 수 있어, 옮긴 뒤 0.5 · 1 · 2 · 3 · 5 s의 차이를 `believed_off`에 적는다.

### 버린 장면: 칸 앞 상자 하나 (F2 "상자 옆 갇힘"의 한 갈래)

상자 14 x 9 x 25 cm를 (0.64, 0.295)에 처음부터 둔다. 앞면은 y 0.250이다. 관제와 Nav2에는 알리지 않는다.
P-3에서 E-3로 나오는 고정 경로는 충돌 검사를 하지 않아 로봇이 늘 y 0.19쯤에 와서 선다. 거기서 동쪽으로 돌면 몸 모서리가 상자에 걸리므로 충돌 검사가 돌기를 막는다.
물러나면 돌 자리가 생겨 상자 남쪽으로 지나갈 수 있다.

- F5(통로 막힘)를 고르지 않은 까닭: 처음부터 놓인 판은 라이다에 일찍 보여 계획기가 다른 통로로 돌아간다. Gazebo 판에서도 통로에 들어선 뒤에 놓아야 막혔다.
- 길 위에 놓는 F2를 고르지 않은 까닭: Gazebo 룰 판에서 넣은 두 번 모두 막히지 않았다.
- 버린 장면: 칸 앞 양쪽 상자 둘(standin_agent_2)과 서쪽 상자 하나(standin_agent_3). 둘 다 같은 자리에서 막혔지만 돌다가 상자에 닿았다(대역이 막은 것이라 틈은 0.6 mm, 0.1 mm로 남음).
- 풀 길이 있는가(`scene_check.py`, 관제의 검사 코드를 그대로 부름): 예상한 막힌 자세 다섯(y 0.188 · 0.194 · 0.199) 모두에서 `back_up` 하나가 받아들여지고,
  물러나는 동안 상자와 벽에서 10 mm 넘게 떨어지며, 거기서 Q2까지 길이 난다. y 0.194에서 74도로 걸리면 5 ~ 6 cm, y 0.188에서 66도로 걸리면 4 cm다. `move_to`로 갈 수 있는 점은 없다.
- 막힌 자리에서 상자와의 틈은 계산으로 11 ~ 13 mm다. 돌기를 멈추는 때를 흉내 낸 어림이고, 같은 흉내가 standin_agent_3에서는 틀렸다(10 mm로 셈했으나 닿음). 판에서 재어 확인한다.

### 막힘 · 풀림과 판정 기준 (판 전에 정함)

막힘과 풀림의 숫자는 `feat/agent-recovery`의 `results/2026-12-22/agent_gz/README.md` 2.2절과 같다. `agent_check.py`가 잰다.

- **막힘**: 로봇을 옮긴 뒤, 놓은 자리 0.30 m 안에서 처음 1 s 동안 자리 1 cm · 방향 0.05 rad 안에 머문 때. 옮긴 뒤 바퀴를 막는 2 s도 여기 들므로 **풀린 시간에는 그 2 s가 든다**(Gazebo 판과 같음).
  2.2절의 "주차 지점 12 cm 안은 뺀다"는 놓은 자리가 주차 칸에서 멀어 상관없다. (앞의 상자 장면은 칸에서 5 cm 넘게 나와 상자 가운데 0.45 m 안에서 선 때로 셌다.)
- **풀림**: 막힌 자리에서 0.25 m 넘게 벗어나며 그때 목적지에 0.10 m 넘게 가까워졌거나, 목적지에 0.10 m 안으로 닿음. 목적지는 관제가 낸 이동의 끝점이고, 에이전트가 고른 점은 목적지로 치지 않는다.
- **푼 쪽**: 막힌 때부터 풀린 때까지 마지막으로 손댄 쪽이다. 에이전트의 도구 호출이 받아들여졌고 그 뒤 룰로 넘기지 않았으면 `agent`, 넘긴 뒤나 에이전트가 맡지 않은 때 룰이 다시 보내기 · 돌아가기를 했으면 `rule`, 아무도 손대지 않았거나 에이전트가 풀렸는지 모른 채 놓았으면 `robot`.
  - 에이전트의 `detour`는 관제 안에서 룰의 막힘 표시 · 다른 길 찾기를 부르므로 `ZONE_MARKED_BLOCKED` · `REROUTE`가 함께 난다. 에이전트가 맡은 동안의 그 사건은 `agent` 몫이다.
    어느 도구로 풀었는지는 `solved_tool`에 나온다(푼 쪽이 `agent`일 때만).
  - 그 시도가 실행되지 못했거나 풀지 못했다는 `AGENT_RETRY`가 나면, 다음 도구 호출이 실행될 때까지 에이전트가 푼 것으로 세지 않는다.
  - 기억 속 방법이 지금 맞지 않아 쓰지 않았다는 `AGENT_ACT`(`memory ... does not fit now`)는 도구 호출로 세지 않는다.
- 판의 끝: W_F에 닿거나, 격리되거나, 첫 이동부터 140 s.

| 무엇 | 기준 |
|---|---|
| 판의 끝이 관제 기록에 있는가 | 위 셋 가운데 하나가 기록됨 |
| 막혔는가 | 위 뜻대로 막힘 |
| 에이전트의 도구 호출이 관제에 받아들여졌는가 | 한 번 이상(`AGENT_ACT`) |
| 풀렸는가 | 막힌 때부터 120 s 이하 |
| 에이전트가 풀었는가 | 푼 쪽이 `agent` |
| 닿은 곳(판 시작부터 끝까지, 벽 · 진열대 · 막는 상자) | 0번. 틈이 늘 0보다 크고, 계산 로봇이면 닿는 움직임을 막은 적도 없음 |
| 실제 시각 대비 시뮬 속도 | 0.95 이상 |
| 참 자세의 빈 곳 · 토픽을 내는 쪽 · 판 중에 끝난 노드 | 관제 이동 하나의 기준과 같음 |

에이전트가 맡을 때 이미 닿아 있던 것은 `held_before`에 따로 적는다(그래도 닿은 것이므로 불합격이다). 가장 좁은 틈은 옮긴 뒤의 것을 `min_gap_after_m`에 적는다.
상자 장면에 있던 "틈 10 mm 이상"은 돌다가 상자에 붙는 것을 거르려던 조건이라 이 장면에서는 뺀다(12-22, P1 판을 돌리기 전. 놓은 자리의 틈이 12.7 mm라 돌거나 나가는 동안 10 mm보다 좁아질 수 있다).

모두 지키면 합격이다. `AGENT=off`(룰만)는 에이전트 항목 둘을 지킬 수 없어 늘 불합격으로 나오므로, 그 판은 `solve_s`와 `solved_by`만 읽는다.

### Isaac 전에 볼 것 (계산 로봇, 남은 3판)

차례: 손으로 짠 행동 1 → 룰만 1 → 손으로 짠 행동 1. 결과를 본 뒤에는 기준과 장면을 바꾸지 않는다.

1. 손으로 짠 행동: 막히고, 받아들여진 `back_up`이 로봇을 실제로 움직이고(`moved_m`), 120 s 안에 풀리고, 닿음 0. 못 풀면 멈춘다. **손으로 짠 행동이라 에이전트 성능으로 세지 않는다.**
2. 룰만: 막히고 120 s 안에 풀리지 않는다. 풀리면 멈춘다.

### 계산 로봇 판의 기록 (에이전트 성능 아님)

상자 장면(모두 버림):

| 판 (12-22) | 장면 | 결과 |
|---|---|---|
| standin_agent_1 18:03 | 양쪽 상자 둘 | 무효. 대역 스크립트 오류로 로봇이 뜨지 않음 |
| standin_agent_2 18:05 | 양쪽 상자 둘, NavFn | 막힘 (0.640, 0.194). 가짜 모델은 기다리기만 골랐고 140 s 안에 안 풀림. 틈 0.6 mm로 장면을 버림 |
| standin_agent_3 18:08 | 서쪽 상자 하나, Smac 2D | 막힘 (0.640, 0.194). 위와 같음. 틈 0.1 mm로 장면을 버림 |
| standin_agent_4 18:25 | 고른 장면(칸 앞 상자 하나), 701dba619로 시작해 1d4fc212b로 판정 | 막힘 (0.640, 0.194), 24.5 s, 판정 FAIL. **막힌 때 틈 1.4 mm, 뒤에 0.00 mm**(대역이 닿는 움직임을 720틱 막음)로 10 mm 조건 불합격. 고른 도구는 `wait`, `relocalize`(움직인 거리 0 m), 풀리지 않고 48.4 s에 격리 |

첫 판에서 틈 조건을 못 지켜 정한 대로 멈췄다. 룰만 1판과 가짜 2판은 돌리지 않았다. 이 장면은 버리고 P1로 바꿨다.

- 자리는 세 장면 모두 같았지만(0.640, 0.194), 로봇은 그 자리에서 돌다가 상자에 닿을 때까지 조금씩 더 돌았다. standin_agent_4는 87도에서 56도까지 3.6 s에 걸쳐 돌며 틈이 14.7 mm에서 0.4 mm로 줄었다.
- 그동안 controller는 충돌 경고(`detected collision ahead`)를 거듭 냈지만 회전은 멈추지 않았다. 경고가 매번 나지는 않아서, 서 있다가 다시 낸 작은 회전 명령은 앞 검사를 지나고 속도가 오르면 걸리기를 되풀이한 것으로 보인다(추정, 제어 명령은 기록하지 않음).
- `scene_check.py`와 판 전의 흉내는 한 번 걸리면 멈춘다고 보아 11 ~ 13 mm로 냈다. 이 가정이 틀렸다. `scene_check.py`의 "풀 길이 있다"도 실제로 선 자세(56도)는 다루지 않았다.

세 판(2 ~ 4)에서 관제가 막힘을 보고 가짜 모델을 부르고, 고른 도구를 받아 실행하고, 판정까지 끝나는 것은 확인했다.

고장 P1(12-22 18:46 ~ 18:49, 커밋 2335ee9e3, 원본 `D:/isaac/runs/isaac_ros2/`). 계산 로봇이고, 행동은 손으로 정한 것이라 **에이전트 성능이 아니다.**

| 판 | 칸 | 막힌 자리 | 받아들여진 도구와 움직인 거리 | 푼 쪽 · 시간 | 가장 좁은 틈 · 닿음 | 판정 |
|---|---|---|---|---|---|---|
| standin_p1_hand_1 | 손으로 짠 행동 | (0.606, 0.704) | `back_up` 12 cm → 12.5 cm | `agent`(손 행동) · 10.2 s | 12.7 mm · 0번 | PASS |
| standin_p1_rule_1 | 룰만 | (0.606, 0.704) | 없음 | 못 풂. 막힌 지 6.1 s 만에 격리(`NAV_ABORTED` 3번) | 12.7 mm · 0번 | FAIL(룰만은 늘 FAIL) |
| standin_p1_hand_2 | 손으로 짠 행동 | (0.606, 0.704) | `back_up` 12 cm → 12.5 cm | `agent`(손 행동) · 10.4 s | 12.7 mm · 0번 | PASS |

- 풀린 시간에는 옮긴 뒤 바퀴를 막는 2 s가 든다. 가장 좁은 틈은 놓은 자리 그대로의 값이다. 실시간 비는 세 판 모두 1.000이다.
- 룰만 판은 6.1 s에서 끝난 판이다. 격리되면 사람이 풀 때까지 움직이지 않으므로 못 푼 것으로 본다(Gazebo 판과 같은 규칙). 120 s를 지켜본 것은 아니다.
- 세 판 모두 계획기 기록에 `Start occupied`가 있다. 믿는 자리가 진열대에 가까워 출발 칸이 막힌 것으로 나온 것이다.

믿는 자리 − 참 자리(`believed_off`, x · y mm):

| 판 | 0.5 s | 1 s | 2 s | 3 s | 5 s |
|---|---|---|---|---|---|
| hand_1 | +87 · −526 | +88 · −527 | +44 · +10 | +49 · +8 | +44 · +9 |
| rule_1 | +92 · −521 | +92 · −521 | +44 · +10 | +44 · +9 | +44 · +9 |
| hand_2 | +76 · −522 | +81 · −520 | +44 · +10 | +49 · +8 | +44 · +9 |

- 처음 1 s는 AMCL이 새 자리를 아직 받지 않아 옮기기 전 자리를 말한다(y로 52 cm). 그 뒤 알린 어긋남(45 · 10 mm)이 되고 5 s까지 그대로다. 스스로 바로잡지 않았다.
- 판정이 적은 막힘 시각(`stuck_s`)은 옮긴 바로 뒤(0.01 ~ 0.02 s), 바퀴를 막은 동안이다. 그래서 그 시각은 틀린 자리가 막힘의 까닭이라는 근거가 아니다.
  관제가 새 자리를 처음 받은 것은 옮긴 뒤 1.2 s, 첫 `NAV_ABORTED`는 1.6 ~ 1.8 s이고, 바퀴는 2 s에 풀린다. 까닭의 근거는 위의 `Start occupied`다.
- **넣지 않은 막힘 하나:** hand_1은 풀린 뒤 W_F로 가다가 42.7 s에 관제가 믿는 자리 (1.739, 0.382), 참 자리 (1.761, 0.379)에서 다시 `Start occupied`로 막혔다. 손 행동 셋(후진 12.5 cm, 위치 다시 잡기, 후진 8.5 cm)을 다 쓰고 12.7 s 뒤 나갔고 닿지 않았다.
  그 무렵 AMCL은 진행 방향으로 5 ~ 6 cm 어긋나 있었다. 그것이 까닭인지는 따로 보지 않았다. 위 표에는 넣지 않았다.
- 판 끝의 `DOCK_FAILED`는 도킹 노드를 띄우지 않아서 나는 것이고 판이 끝난 뒤의 일이다.
- 계산 로봇에는 바퀴 미끄러짐, 라이다 잡음, 물리가 없다. Isaac에서 돌린 것은 다음 절에 있다.

### Isaac 판의 기록 (에이전트 성능 아님)

12-22 19:31 ~ 19:33, 커밋 401ff39f9, 원본 `D:/isaac/runs/isaac_ros2/isaac_p1_hand_1`. 물리가 있는 로봇이다. 행동은 손으로 정한 것이고 **한 판뿐이다.**

| 판 | 칸 | 막힌 자리 | 받아들여진 도구와 움직인 거리 | 푼 쪽 · 시간 | 가장 좁은 틈 · 닿음 | 판정 |
|---|---|---|---|---|---|---|
| isaac_p1_hand_1 | 손으로 짠 행동 | (0.606, 0.704) | `back_up` 12 cm → 12.5 cm | `agent`(손 행동) · 10.35 s | 12.7 mm · 0번 | PASS |

- 실시간 비 0.974(기준 0.95). 판정 항목 열 개를 모두 지켰다.
- 계획기 기록에 계산 로봇 판과 같은 `Start occupied`가 있다. 믿는 자리 − 참 자리도 0.5 s에 +76 · −523 mm, 2 s에 +44 · +9 mm로 계산 로봇 판과 1 mm 안팎으로 같다(2 s 뒤 기준).
- `--video`로 돌렸지만 **영상은 저장되지 않았다**(그림 0장). 판의 기록으로 다시 그렸다(아래 "영상").

### Isaac 판의 기록: 진짜 에이전트 (12-23)

11:33 ~ 11:34, 커밋 8649604b9, 원본 `D:/isaac/runs/isaac_ros2/isaac_p1_llm_1`, 빌드 `21068314b+sim.patch(877e00a9af)+e7adae582`. 모델은 `claude-opus-5-5`이고 행동은 모두 모델이 골랐다. **한 판뿐이라 성공률은 말할 수 없다.**

| 판 | 칸 | 막힌 자리 | 받아들여진 도구와 움직인 거리 | 푼 쪽 · 시간 | 가장 좁은 틈 · 닿음 | 판정 |
|---|---|---|---|---|---|---|
| isaac_p1_llm_1 | 진짜 에이전트 | (0.606, 0.704) | `relocalize`(움직임 0) → `back_up` 10 cm → 10.3 cm | `agent` · 17.9 s | 12.7 mm · 0번 | PASS |

- **첫 판단은 풀지 못했다.** 막힌 뒤 1.6 s에 관제가 에이전트를 불렀고, 1.86 s 뒤 `relocalize`(위치 다시 잡기)를 골랐다. 까닭은 "앞과 왼쪽의 빈 거리가 0으로 나와 위치가 틀린 것 같다"였다.
  해 본 뒤에도 `NAV_ABORTED`가 다시 나서, 3.07 s 뒤 두 번째 판단으로 뒤쪽이 0.52 m 비었다고 보고 10 cm 후진을 골라 풀었다. 그 뒤 로봇은 W_F까지 갔다(참 자세로 17 mm 안).
- 영상은 `replay.mp4`(35초, 판의 기록을 다시 그림)다.
- 손으로 정한 후진(10.35 s)보다 7.6 s 길다. 첫 판단이 빗나간 만큼이다.
- 질문 2번, 입력 6143 · 출력 297 토큰, 관제가 센 비용 0.031달러. 오류와 시간 초과는 0번이다.
- 실시간 비 0.996. 판정 항목 열 개를 모두 지켰다. 믿는 자리 − 참 자리는 5 s에도 +43 · +8 mm로 그대로였다.
- **e7adae582가 필요했다.** 그 전 빌드는 `Advisor` 하나에 두 번째로 물으면 `APIConnectionError`로 실패한다(다른 세션이 찾아 고침). 이 판은 두 번째 판단으로 풀었다.
- Isaac에서 룰만(`AGENT=off`)인 판은 돌리지 않았다. 룰만으로는 6.1 s 만에 격리된 것은 계산 로봇 판(`standin_p1_rule_1`)의 결과다.

### 돌리는 법 (Git Bash)

```bash
bash C:/Users/pjw/ros2camp/isaac_scripts/60854b7e1/gpu_run.sh "isaac-ros2 bridge" env CHECK=agent_check.sh AGENT=hand bash learning/isaac_ros2/run_drive_check.sh D:/isaac/runs/isaac_ros2/<새 이름> --ns pode1 --arena v7 --start 0.64,0.103,1.5708 --fault P1
```

- `AGENT=hand`면 손으로 짠 행동, `AGENT=off`면 룰만, `AGENT=llm AGENT_ENV_DIR=<.env가 있는 폴더의 WSL 경로>`면 진짜 모델이다. 키는 사용자가 넣는다.
- 결과: `agent.json`(판정), `fleet_record.jsonl`, `truth.csv`(참 자세 33 Hz).
- **Isaac에서 아직 안 돌려 봄:** `--box`, `AGENT=off`.

### 영상

판을 도는 동안에는 찍지 않는다(그리는 시간 때문에 시뮬이 느려질 수 있다). 끝난 판의 `truth.csv`를 Isaac에서 다시 그리고 설명을 붙인다.

```bash
# 1. 그리기: Isaac venv, GPU 잠금 아래에서 약 40초. <판 폴더>/replay/에 그림
OMNI_KIT_ACCEPT_EULA=YES /d/isaac/IsaacLab/.venv/Scripts/python.exe replay_video.py render <판 폴더>
# 2. 설명 붙이기: 보통 python, GPU 안 씀, 약 10초. <판 폴더>/replay.mp4
PYTHONUTF8=1 python replay_video.py caption <판 폴더>
```

- 화면: 경기장 전체, 로봇 가까이, 작은 지도(실제 자리와 관제가 믿는 자리), 지금 무슨 일인지(막힘 · 고른 행동과 고른 쪽 · 풀림).
- 물리를 다시 돌린 것이 아니라 기록한 자세를 놓은 것이다. 바퀴는 돌지 않고, 앞쪽 벽은 보이게 하려고 그림에서만 지웠다.

## 다음(6단계)

아직 없거나 안 해 본 것:

- `--arena`(USD 경기장)와 `--gui`(창)는 넣어 두었지만 돌려 보지 않았다.
- 도킹, 주문 하나를 끝까지, 배터리(`/pode1/sim/battery`), 카메라. 관제가 낸 이동 하나까지는 fleet_2에서 됐다.
- 로봇은 한 대만. 여러 대면 브리지가 로봇마다 주제를 내고 `/clock`은 하나만 내게 고쳐야 한다.
- 라이다 잡음(Gazebo는 표준편차 20 mm), IMU, `/cmd_vel`이 끊기면 서는 기능(Gazebo 모델에도 없음).

1단계에서 사용자가 만든 경기장(`learning/isaac_arena/arena.usda`)과 핑키 1대에 라이다 · 바퀴 · 오도메트리 · TF 브리지를 붙이고,
WSL에서 Nav2 · 관제를 띄워 `feat/agent-recovery`의 에이전트가 막힌 로봇을 푸는 장면을 영상으로 남긴다.
