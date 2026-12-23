# Gazebo 검출 대역 `person_detections.py` (시뮬 전용)

Gazebo에는 카메라가 없습니다. 이 노드는 사람 모형의 **참 자리**에 늦음 · 놓침 · 잡음을 섞어, 로봇 한 대의 `vision/detections`를 실물 검출 노드(`pode_vision` `detector`)와 같은 꼴로 냅니다. 그 뒤의 추적 노드(`pode_vision` `track_node`)와 `pode_fsm` 비전 연결은 실물과 같은 코드로 돕니다. 로봇마다 하나씩 띄웁니다. 실물에서는 쓰지 않습니다(실물 검출 노드와 같은 토픽을 냄).

```bash
source /opt/ros/jazzy/setup.bash
python3 tools/vision_stand_in/person_detections.py --ros-args -r __ns:=/pode1 -p use_sim_time:=true
```

Gazebo 판에서는 추적 노드도 시뮬 시계로 띄웁니다(나이 · 버림을 시뮬 시각으로 셈):

```bash
ros2 run pode_vision track_node --ros-args -r __ns:=/pode1 -r /tf:=tf -r /tf_static:=tf_static -p use_sim_time:=true
```

## 받는 토픽 (파라미터로 바꿈)

| 파라미터 | 기본값 | 형 | 내용 |
|---|---|---|---|
| `pose_topic` | `sim/truth` (→ `/pode1/sim/truth`) | `nav_msgs/Odometry` | 로봇 참 자세(map 틀과 같은 Gazebo 세계 틀). `pose_timeout_s`(0.5 s) 넘게 안 오면 아무것도 내지 않음(받는 쪽은 비전 끊김으로 봄) |
| `persons_topic` | `/sim/person_markers` | `visualization_msgs/MarkerArray` (TRANSIENT_LOCAL, reliable) | 사람 모형. `CYLINDER`면 사람(반지름 = `scale.x / 2`), `CUBE`면 물체. `header.frame_id`는 `map`. 같은 `ns` · `id`로 다시 보내면 자리를 바꿈(움직이는 사람은 주기마다 다시 보냄), `DELETE` · `DELETEALL`로 지움 |
| `boxes_topic` | `""`(끔) | `visualization_msgs/MarkerArray` | 켜면 상자(`CUBE`)도 `object`로 냄. 예: `/sim/obstacle_markers` |

움직이는 사람 모형을 띄우는 쪽은 그 모형의 지금 자리를 `persons_topic`에 `CYLINDER` 표시로 주기마다(10 Hz 이상 권장) 다시 내면 됩니다. 앞 작업 `origin/exp/person-model-gz-2026-12-10`의 `tools/vision_stand_in/person_stand_in.py`는 서 있는 사람 하나를 세우고 같은 토픽에 1 Hz로 냅니다.

## 내는 토픽

| 토픽 | 형 | 내용 |
|---|---|---|
| `vision/detections` (→ `/pode1/vision/detections`) | `vision_msgs/Detection3DArray`, reliable 5 | `rate_hz`(10) 주기로 판단을 만들고 `delay_s` 뒤에 냄. 틀 `base_footprint`(x 앞, y 왼쪽), 자리는 로봇 쪽 가장 가까운 표면 점, `class_id` `person` · `object`, 점수 1.0. 묶음 `header.stamp`(영상 시각)와 검출마다 `header.stamp`(스캔 시각)는 둘 다 판단에 쓴 로봇 참 자세의 시각(그 `Odometry`의 `header.stamp`, 비었으면 받은 때). 같은 자세로는 한 번만 만듦 |

## 파라미터

| 이름 | 기본값 | 뜻 |
|---|---|---|
| `delay_s` | 0.2 | 판단을 만든 때부터 내는 때까지 |
| `dropout` | 0.15 | 검출 하나하나를 놓칠 확률 |
| `noise_std_m` | 0.02 | 자리 x · y에 더하는 정규 잡음 |
| `fov_deg` | 62.0 | 시야각(실물 `camera_hfov_deg`) |
| `range_m` | 1.0 | 가장 가까운 표면 점까지 이 안만(실물 `detect_range_m`) |
| `seed` | 0 | 놓침 · 잡음 난수 씨앗 |
| `rate_hz` | 10.0 | 판단 주기 |
| `pose_timeout_s` | 0.5 | 참 자세가 이보다 오래되면 내지 않음 |

## 한계

- 가림을 보지 않습니다. 진열대 · 다른 사람 뒤에 있어도 시야 · 거리 안이면 냅니다.
- 실물 검출 노드는 시야 안의 라이다 덩어리마다 하나씩(벽 · 진열대는 `unknown`) 내지만, 대역은 받은 표시만 냅니다. 영상 · 스캔 끊김(`camera_lost` · `scan_lost`)도 내지 않습니다.
- 다른 로봇(`robot`)은 내지 않습니다.

## 시험

```bash
source /opt/ros/jazzy/setup.bash
ROS_DOMAIN_ID=44 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST python3 -m pytest tools/vision_stand_in -q
```
