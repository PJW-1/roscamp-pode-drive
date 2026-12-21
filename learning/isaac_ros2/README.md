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
  `SimulationApp`을 띄운다(`link_check.py`의 `ros_env`). 창으로 띄우는 Isaac Sim(`isaacsim.exe`)에서 브리지를 쓸 때도 같은 환경 변수를 먼저 넣는다.
- WSL 쪽 스크립트에 `set -u`를 쓰지 않는다. `/opt/ros/jazzy/setup.bash`가 정의 안 된 변수를 읽어 바로 끝난다.

## 다음(6단계)

1단계에서 사용자가 만든 경기장(`learning/isaac_arena/arena.usda`)과 핑키 1대에 라이다 · 바퀴 · 오도메트리 · TF 브리지를 붙이고,
WSL에서 Nav2 · 관제를 띄워 `feat/agent-recovery`의 에이전트가 막힌 로봇을 푸는 장면을 영상으로 남긴다.
