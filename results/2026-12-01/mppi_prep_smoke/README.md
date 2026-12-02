# MPPI=1 실물 경로 PC 스모크 (2026-12-01)

실물 Nav2 launch(`pode/pode_nav_config/launch/nav2.launch.py`)를 `real_pode.launch.py`가 만드는 인자 그대로 PC(WSL)에서 띄워, `mppi_timed:=true` 경로가 살아 있는 controller_server · bt_navigator에서 동작하는지 봤다. 로봇 · Gazebo 없이 고정 TF와 0 속도 odom을 넣었다. 코드는 `c97aab22`(이 폴더를 넣은 커밋까지 코드 변경 없음).

## 방법

- 빌드: `build.sh`(`~/gg_build/mppi_prep`, pode_nav_config · pode_timing_shim · fleet_interfaces · pode_avoidance · pode_plan_keep · pode_peer_obstacles · pode_scan_filter). WSL의 `ros-jazzy-nav2-mppi-controller`는 1.3.13.
- 실행: `run.sh mppi`와 `run.sh ctrl`. `make_params.py --speed 0.12`로 실물과 같은 params를 만들고, `ROS_DOMAIN_ID=44`, `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, `log_level:=warn`, `use_composition:=true`, `plan_keep:=true`로 띄웠다.
- 실물 묶음과 다른 점 둘:
  - 시작 자세를 HALL 통로 (0.5, 0.57, yaw 0), goal을 1 m 앞 (1.5, 0.57)로 했다. TF가 고정이라 경로가 비스듬히 시작하면 RotationShim(`angular_dist_threshold` 0.25 rad)이 계속 제자리에서 돌아 MPPI가 불리지 않는다.
  - 빈 `peer_robots:=`는 넘기지 않았다(`start.sh`도 비면 넘기지 않는다).

## 결과

| 확인 | 결과 | 근거 |
|---|---|---|
| lifecycle 노드 9개 active, plugin 로딩 오류 없음 | 통과 | `mppi/run.txt`, `mppi/launch.log` |
| `controller_plugins` 끝에 `FollowPathMPPI`, RotationShim → TimingShim → MPPI, L1 값(500, 56, 0.05, vx_max 0.12), `summary_level` warn | 통과 | `mppi/controller_server_params.yaml` |
| bt_navigator 트리가 `/tmp/nav2_tree_mppi_*.xml`이고 `default_controller="FollowPathMPPI"` | 통과 | `mppi/bt_tree.xml` 30번 줄 |
| Nav2 goal 동안 `/pode1/FollowPathMPPI/compute_ms` 약 20 Hz | 통과(19.68~20.0 Hz) | `mppi/hz.txt` |
| 창 요약 줄과 `timing_total` 줄이 warn 수준에서 남음 | 통과 | `mppi/launch.log` |
| `timing_report.py`(느슨한 기준 1000 ms) | 통과, 종료 코드 0 | `mppi/timing_report.txt` |
| 대조(`mppi_timed:=false`): 목록에 MPPI 없음, 트리는 패키지 파일, `FollowPathMPPI.*` 없음 | 통과 | `ctrl/run.txt` |

- 이 PC(16코어)의 compute_ms(bag, 정확값): n 804, p50 0.99 ms, p95 2.26 ms, 최대 9.21 ms, 50 ms 초과 0. Pi 4 값이 아니다. 로봇이 움직이지 않아(고정 TF) goal은 "Failed to make progress"와 복구를 되풀이했다.
- 끝낼 때 SIGINT 뒤 Nav2 컨테이너가 SIGSEGV로 죽는다. `mppi_timed` 없는 대조 판(`ctrl/launch.log`)에서도 같으므로 TimingShim 탓이 아니다. `timing_total` 줄은 그 전에 남는다.
- 첫 창 요약 줄은 `n=1 ... window_s=82.8`처럼 나올 수 있다. 창이 activate부터 첫 호출까지라서다. 판정은 bag으로 하므로 영향이 없다.
- bag(약 3 MB)은 저장소에 넣지 않았다.

## 보지 못한 것

- `real_pode.launch.py` 자체(`pinky_bringup`과 로봇 드라이버가 필요하다). 같은 인자로 `nav2.launch.py`를 띄웠다.
- pode_fsm, cmd_watchdog, 실제 주행, Pi 4 계산 시간.
