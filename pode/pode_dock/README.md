# pode_dock — ArUco 마커 정밀 도킹 노드

Pode가 Nav2로 도크 지점 근처까지 온 뒤, 카메라로 ArUco 마커(ID 1 · 2 · 3, 50 mm)를 보고 mm 단위로 붙는 노드입니다.
관제는 `/<podeN>/dock`(`fleet_interfaces/action/Dock`) 액션 하나로 부릅니다.

- 기준 문서: `도킹_문제정의_2026-12-09.md`(4절 작업 지시, R-nn 규칙, S0 ~ S8 단계), `도킹_진짜_문제정의_2026-12-09.md`
- 진행 기록: 이 폴더의 `작업현황.md`
- 동작은 기존 도킹 코드 `podeamr/aruco_parking_integrated.py`(dev 55862ea)를 단계 · 값 · 부호 그대로 옮겼습니다.
  - 액션으로 바꾸며 달라진 점은 코드의 "달라짐:" 주석에 있습니다.
  - 예: 기다리던 곳은 실패 결과로 바꿈, 끝나면 0 속도 3번.

---

## 1. 패키지 구조

| 파일 | 역할 |
|---|---|
| `pode_dock/dock_server.py` | ROS 노드. Dock 액션 서버이며 영상 · `camera_info` · odom을 구독하고 `cmd_vel`을 발행합니다. 20 Hz 제어 반복, feedback · 결과, 취소, 0 속도 정지, 진단 기록(선택)을 맡습니다. |
| `pode_dock/fsm.py` | 도킹 상태 기계(ROS 없음). 입력은 시각 · odom · 마커 측정 · 취소이고, 출력은 속도 명령 · 단계 · 결과입니다. ID 1 · 2 · 3 동작, `dry_run` 측정, 안전 장치(시간 제한, 끊김, NO_MOTION)가 여기 있습니다. |
| `pode_dock/geometry.py` | 각도 정리, 자세 계산, 오차(R8) 같은 순수 계산 |
| `pode_dock/aruco.py` | 영상 → 마커 자세(앞 거리 · 옆 · bearing · heading). 영상이 180° 돌아 달린 카메라의 부호 상수(S3 실물 확정)가 있습니다. |
| `pode_dock/params.py` | 파라미터 표(`DockParams`)와 값 검사, `dock_markers` 해석 |
| `pode_dock/contract.py` | `fleet_interfaces`의 `contract.yaml`에서 액션 이름(`/<pode>/dock`)을 읽습니다. |
| `pode_dock/aruco_probe.py` | 측정 전용 도구(실행 파일 `aruco_probe`). 움직이지 않고 마커 값을 로그로 찍습니다(S3 확인용). |
| `config/dock.yaml` | 파라미터 기본값. 안전 값(속도 상한, 시간 제한, 끊김 판정)은 느슨하게 바꾸지 않습니다. |
| `launch/dock.launch.py` | 로봇 이름 공간 하나에 `dock_server`를 띄웁니다. 인자는 `robot`(필수) · `params_file` · `dry_run` · `debug_image`입니다. |
| `test/test_*.py` | 단위 · 노드 시험(pytest). 4절 참고 |
| `test/conftest.py`, `test/sim_pode.py` | 시험용 가짜 영상 · 닫힌 고리 가짜 로봇(설치 안 함) |
| `test/cam_timing_probe.py` | 실물 영상 간격 · 지연 측정 도구(pytest가 모으지 않음, 설치 안 함). S4 실물 시험에 썼습니다. |

의존: `fleet_interfaces`(Dock 액션 · contract), `pode_vision`(카메라 받는 노드 `camera_rx`가 영상 · `camera_info`를 냄), OpenCV(aruco), `cv_bridge`.

---

## 2. 실행 방법과 필수 설정

### 2.1 빌드

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to pode_dock pode_vision
source install/setup.bash
```

`~/.local/bin`에 다른 python3가 있으면 `fleet_interfaces` 빌드가 실패할 수 있습니다. 그 경로를 PATH에서 빼고 빌드합니다.

### 2.2 실행

```bash
# 영상: 로봇 카메라 → UDP → camera_rx (pode_vision, 로봇 이름 공간)
ros2 run pode_vision camera_rx --ros-args -r __ns:=/pode3 -p robot:=pode3 -p udp_port:=4001

# 도킹 노드
ros2 launch pode_dock dock.launch.py robot:=pode3                  # 실제 도킹
ros2 launch pode_dock dock.launch.py robot:=pode3 dry_run:=true    # 움직이지 않고 재기만
ros2 launch pode_dock dock.launch.py robot:=pode3 debug_image:=true  # dock/debug_image 발행
```

- `robot`에는 기본값이 없습니다. 다른 로봇을 잘못 움직이지 않게 하려는 것입니다.
- `dry_run` · `debug_image`는 줄 때만 yaml 값을 덮어씁니다.
- 다른 값(예: `dock_markers`)은 `config/dock.yaml`을 고치지 말고 덮어쓰기 파일을 하나 더 줍니다.

  ```yaml
  # my_dock.yaml
  /**:
    ros__parameters:
      dock_markers: ["WORK:1"]
  ```
  ```bash
  ros2 run pode_dock dock_server --ros-args -r __node:=dock_server -r __ns:=/pode3 \
      --params-file $(ros2 pkg prefix pode_dock)/share/pode_dock/config/dock.yaml \
      --params-file my_dock.yaml
  ```

### 2.3 노드가 쓰는 토픽 (이름 공간 `/<podeN>` 안)

| 방향 | 이름 | 형 | QoS |
|---|---|---|---|
| 구독 | `camera/image_raw` | `sensor_msgs/Image` | sensor data |
| 구독 | `camera/camera_info` | `sensor_msgs/CameraInfo` | |
| 구독 | `odom` | `nav_msgs/Odometry` | sensor data |
| 발행 | `cmd_vel` | `geometry_msgs/Twist` | reliable · volatile · depth 1. 목표 중에만 냅니다 |
| 발행 | `dock/debug_image` | `sensor_msgs/Image` | `debug_image:=true`일 때만 |
| 액션 서버 | `/<podeN>/dock` | `fleet_interfaces/action/Dock` | contract 이름 |

### 2.4 필수 설정 · 조건

- **Dock 서버는 로봇마다 하나만** 있어야 합니다(5.2 참고).
  - 확인 명령: `ros2 action info /pode3/dock` → `Action servers: 1`, 노드는 `/pode3/dock_server`
- **카메라:** 640×480 15 fps(H.264, `camera_rx`), 로봇 정면 수평 장착이어야 합니다.
  - 카메라가 아래로 기울면 가까운 거리(약 0.12 m)에서 마커가 화면 위로 빠져 실패합니다(S6 기록).
  - 영상이 180° 돌아 달린 것은 `aruco.py` 부호 상수에 반영되어 있습니다.
- **캘리브레이션:** `pode_vision/calib/<robot>.npz`
- **영상 끊김 기준:** 0.3 s(`image_timeout_s`), odom 0.5 s(`odom_timeout_s`). 느슨하게 바꾸지 않습니다.
- **망:** 노트북(PC)에서 돌릴 때 영상은 끊김 없이 와야 합니다.
  - 새 ROS 참여자가 들어올 때(예: `ros2` CLI 실행, 노드를 목표마다 새로 띄우기) 탐색 패킷이 몰립니다. 그동안 `camera_rx` 발행이 약 0.3 s 멈춰 `CAMERA_LOST`가 날 수 있습니다(처리기록 35절).
  - 도킹 중에는 CLI를 새로 띄우지 말고, 관제처럼 **계속 떠 있는 Action Client**로 부릅니다.
- **진단 기록(선택, 기본 꺼짐):** 환경 변수 `PODE_DOCK_DIAG_FILE=<경로 앞부분>`을 주면 목표가 끝날 때마다 다음 파일에 덧붙입니다.
  - 영상별 시각(DDS 보냄 · 받음, 콜백 진입, ArUco 처리, 갱신)
  - 제어 주기별 영상 나이
  - 파일: `<앞부분>_frames.csv` · `_ticks.csv` · `_goals.csv`
  - 메모리에만 모았다가 쓰며, 제어 결과는 바꾸지 않습니다.

---

## 3. Dock 액션 인터페이스

`fleet_interfaces/action/Dock`(인터페이스는 바꾸지 않았습니다):

```
string dock_id          # goal: 붙을 도크 (관제는 역 이름 WORK · OUTBOUND를 보냄)
---
bool success            # result
float32 error_x_cm      # 끝 자세 오차 추정(R8). 통과 기준이 아니라 참고값
float32 error_y_cm
float32 error_yaw_deg
---
string phase            # feedback: 지금 단계 이름
```

- **마커 고르기:** `dock_markers`(예: `["WORK:1", "OUTBOUND:3"]`)에 있는 `dock_id`면 그 마커를 씁니다.
  - 비어 있거나 목록에 없으면 ID 1 · 2 · 3 중 **가장 정면의 마커**를 씁니다(R3). 기본값은 비어 있습니다.
- **동시 목표:** 한 번에 하나만 받습니다. 실행 중에 온 목표는 거절합니다(R1).
- **취소:** 받아들입니다(R10). 0 속도를 3번 내고 `canceled` 결과(`success=false`)를 돌려줍니다.
- **결과:** 성공이면 `success=true`와 오차 추정, 실패면 `success=false`입니다.
  - 실패 이유는 결과에 칸이 없어 로그(`DOCK_FAIL … reason=…`)에만 남습니다.
- **`dry_run`일 때:** 움직이지 않고 `MEASURE`만 합니다.
  - 목표 0.4 s 뒤부터 영상 8장을 모아 중앙값으로 결과를 냅니다. 2 s가 지나면 5장 이상일 때만 결과를 내고, 아니면 `MARKER_NOT_FOUND`입니다.
  - 이때 `success`는 "측정 성공"이고, 오차는 마커별 목표 거리 기준입니다.
  - 0이 아닌 명령이 나오면 예외로 멈춥니다.

손으로 부르기(시험용, 도킹 중 CLI를 새로 띄우는 것은 2.4의 이유로 피합니다):

```bash
ros2 action send_goal /pode3/dock fleet_interfaces/action/Dock "{dock_id: WORK}" --feedback
```

---

## 4. ID 1 · 2 · 3 도킹 동작

공통: 목표를 받으면 영상 · odom이 1 s 안에 와야 합니다(R2). 마커가 안 보이면 제자리에서 돌며 찾습니다(`SEARCH`, 처음 10 s 한쪽 · 최대 30 s). 끝나면 `SETTLE`(멈춤 확인) 뒤 0 속도 3번을 내고 그 뒤로는 아무것도 내지 않습니다.

| 마커 | 이름 | 끝 거리 | 단계 |
|---|---|---|---|
| ID 1 | 측면 도킹 | 0.10 m(다가가기 끝) | `SEARCH` → `APPROACH`(마커를 보며 다가감) → `ALIGN_WALL` → `MOVE_WALL`(벽 6 cm까지) → `TURN_SIDE`(90°) → `MOVE_SIDE` → `SETTLE`. 회전 상한 0.15 rad/s |
| ID 2 | 후면 주차 | 0.15 m | `SEARCH` → `WAIT_MARKER` → `APPROACH` → (옆 어긋남이 있으면 `ROTATE_90` → `MOVE_LATERAL` → `RETURN_ROTATE`) → `FINAL_HEADING_ALIGN` → `ADJUST_FORWARD` → `ROTATE_180` → `REVERSE_PARKING`(8 cm 후진) → `SETTLE`. 마커를 등지고 끝납니다 |
| ID 3 | 전면 주차 | 0.18 m | ID 2와 같이 옆을 맞춘 뒤 `FINAL_HEADING_ALIGN` → `ADJUST_FORWARD`에서 끝납니다(180° 회전 · 후진 없음) |

- 속도 상한: 직진 0.03 m/s, 회전 0.15(ID 1) · 0.25(ID 2 · 3) rad/s. 올리지 않습니다.
- 옮긴 그대로 남은 특징: ID 2는 옆 이동에 1 cm를 늘 더해 마커 정면에서 약 8 ~ 9 mm 비켜 끝납니다(원래 코드 904행).
- `side_approach: visual`이 지금 방식입니다. `stop_measure`(R5b, S6b)는 만들지 않았고, 주면 시작할 때 거절합니다.

---

## 5. 안전 기능과 실패 처리

### 5.1 실패 사유 (로그 `DOCK_FAIL reason=`, 결과는 `success=false`)

| 사유 | 언제 |
|---|---|
| `CAMERA_LOST` | 영상이 0.3 s 넘게 끊김, 또는 시작 1 s 안에 영상 없음 |
| `ODOM_LOST` | odom이 0.5 s 넘게 끊김, 또는 시작 1 s 안에 odom 없음 |
| `MARKER_NOT_FOUND` | 찾기 시간 안에 마커를 못 봄, 다시 찾기 실패, `dry_run` 측정 장수 부족 |
| `TOO_CLOSE` | 시작 때 이미 목표보다 가까움, ID 1 벽 거리 부족 |
| `HEADING_ERROR` | 방향 오차가 허용 밖 |
| `TIMEOUT` | 단계별 시간 제한 또는 전체 `goal_timeout_s` 120 s |
| `NOT_STOPPED` | 끝에서 멈춤 확인(`SETTLE`) 실패 |
| `NO_MOTION` | 움직이라는 명령이 1 s 이어졌는데 odom 이동이 기대의 0.3배보다 작음(망 한쪽 단절 · 바퀴 막힘) |
| `CANCELED` | 취소 받음(결과는 `canceled`) |

### 5.2 정지와 안전

- 실패 · 취소 · 예외 · 종료 신호 때 0 속도를 3번 냅니다. 그 뒤 `cmd_vel`은 조용합니다(S4 ~ S7에서 매번 확인).
- `cmd_vel` QoS는 reliable · volatile · depth 1입니다. 망이 끊겼다 이어질 때 옛 명령이 몰려가지 않게 합니다. 다만 이것만으로 옛 명령이 다 없어진다고 보지 않습니다.
- 로봇 쪽 `cmd_watchdog`(팀 bringup, 0.4 s)은 `cmd_vel`이 끊기면 0을 냅니다. 이 패키지는 그 노드를 바꾸지 않습니다.
  - S5 실측: 발행 중단, 송신 종료, 망 단절 때 0까지 0.41 ~ 0.44 s
- **안전 한계:** 이 노드는 장애물을 보지 않습니다(라이다 · 범퍼 없음). 도크 주변을 비우고 사람이 전원을 끌 수 있는 상태에서만 씁니다.

---

## 6. 검증 결과 (S0 ~ S7)

자세한 기록: `작업현황.md`, 처리기록(`PODE_처리기록.md` 2 ~ 36절). 실물은 pode3 한 대입니다.

| 단계 | 내용 | 결과 |
|---|---|---|
| S0 | 비전 S1(`camera_rx`) | 실물 수신 확인(영상 · `camera_info`) |
| S1 | 노드 뼈대 · launch · 파라미터 | 서버 1개 `/pode1/dock_server`, `cmd_vel` 10 s 조용 |
| S2 | 상태 기계 · 계산 · 단위 시험 | 시뮬에서 ID 1 · 2 · 3 성공, 오차 추정이 참값과 3 mm 안 |
| S3 | 영상 → 마커 자세 | 실물에서 원래 코드와 같은 값 · 부호, 부호 상수 확정 |
| S4 | 액션 연결 · `dry_run` | 목표 5/5, 300 s 영상 유실 0 %, 300 ms 초과 0. 취소 · 동시 목표 거절 확인 |
| S5 | ID 2 후면 주차 · ID 3 전면 주차(실물) | ID 2: 4번 중 3번 성공(설정 정리 뒤 2/2). ID 3: 성공 1번(0.178 m 정지, 180° · 후진 없음). 앞 두 번은 `FINAL_HEADING_ALIGN` `TIMEOUT`, 원인 미정. watchdog · 망 단절 · NO_MOTION 시험 통과(바퀴 띄움) |
| S6 | ID 1 측면 도킹(실물) | 카메라를 수평으로 다시 단 뒤 같은 출발 자리에서 **5/5 성공**(31.9 ~ 32.7 s, APPROACH 평균 9.94 s, 시간 초과 0). 그 전 시도의 `CAMERA_LOST` · `MARKER_NOT_FOUND` 실패 기록은 원인(탐색 몰림 · 카메라 기울기)과 함께 남겨 둠. **끝 자리 테이프 비교(실측)는 미측정** |
| S7 | 관제 연결 | **`dry_run` 기반 인터페이스 통합 검증**(실제 주행 · 실제 팔 없음). 가짜 관제 묶음 + 실제 `dock_server`: 서버 1개 확인, 정상 경로 주문 1건 `DOCKED(WORK)` → 담기 → `DOCKED(OUTBOUND)` → 출고. 실패 경로(마커 가림): `MARKER_NOT_FOUND` 3번 → 관제 재시도 2번 → `GOAL_FAILED` · 로봇 격리, 팔 작업으로 넘어가지 않음 |
| S6b | `stop_measure` | 하지 않음(S6이 안정적이라 필요 조건에 안 맞음) |

---

## 7. 실제 관제 연동 방법

`도킹_문제정의` 3.3의 방법입니다. 관제(PC) → `/podeN/dock` ← `dock_server`(PC).

1. 로봇은 `DOCK_STUB=1`로 띄웁니다(`tools/real_pode/start.sh`). 로봇 쪽 `pode_fsm` Dock 서버가 `/<ns>/dock_fsm`으로 비켜 납니다.
2. 관제 launch(`pc.launch.py`)에서 이 로봇을 `dock_wait_robots`에 **넣지 않습니다**. 넣으면 PC 대역 `real_dock_wait`가 `/podeN/dock`을 차지합니다.
3. PC에서 `camera_rx`와 `dock_server`를 그 로봇 이름 공간으로 띄웁니다. 이때 `dock_markers`를 도크 배치에 맞게 줍니다.
4. 관제를 띄우기 전과 첫 목표 전에 `ros2 action info /podeN/dock`을 확인합니다.
   - `Action servers: 1`이고 노드가 `/podeN/dock_server`여야 합니다. 아니면 시작하지 않습니다.
   - `dock_server`에는 같은 이름 서버를 찾는 감시가 없습니다. 이 확인이 유일한 중복 방지입니다.
5. 관제는 Dock 서버가 보여야 그 로봇 보고를 받습니다(`fleet_manager` `_reachable`).

관제 쪽 동작(지금 코드, S7에서 확인):

| 경우 | 관제 |
|---|---|
| 성공 | `DOCKED` 이벤트(오차 글로 남김) → 다음 단계(WORK면 팔 담기, OUTBOUND면 출고) |
| 실패(`success=false`) | `GOAL_RETRY` 2 s 뒤 다시 도킹(`move_retry_limit` 2) → 넘으면 `GOAL_FAILED` · 로봇 격리(도크 구역 쥔 채) |
| 거절 | 실패 한 번으로 셈 |
| 결과 잃음 | 30 s 동안 상태 · 자세로 판정(도크 지점 0.15 m · 15° 안이면 성공) |
| 15 s 제자리 | 목표 취소 → `STALLED` → 다시 시도(아래 I-1) |

---

## 8. 팀 통합 때 확인할 사항 (I-1 ~ I-6, 이 패키지에서 구현하지 않음)

| # | 항목 | 내용 |
|---|---|---|
| I-1 | 관제 멈춤 감시와 도킹 시간 충돌 | 관제 `dock_stall_s` 15 s · `stall_move_m` 5 cm. S6 실측 odom에 적용하면 5회 모두 약 29 s(`MOVE_SIDE`)에 끊깁니다(도킹 중 5 cm 미만 구간 최장 18.1 s). 관제 쪽에서 feedback으로 살아 있음을 보거나 값을 도킹 시간 제한과 맞춰야 합니다 |
| I-2 | `OUTBOUND` 마커 매핑 | 관제는 출고 도크에서도 `/podeN/dock`을 부릅니다. `dock_markers`에 없으면 가장 정면 마커로 도킹합니다. 출고 도크 마커 ID와 배치를 정해 launch에서 줘야 합니다 |
| I-3 | 결과 오차를 관제가 안 봄 | `success=true`면 오차 크기와 상관없이 다음 단계로 갑니다. 허용 오차 판정은 `dock_server`에만 있습니다 |
| I-4 | 실패 이유가 관제에 안 감 | Dock 결과에 이유 칸이 없습니다(바꾸려면 인터페이스 변경 절차) |
| I-5 | 도킹 실패 때 물러나지 않음 | v7 지도 W에 RETREAT 간선이 없어 제자리에서 다시 시도합니다 |
| I-6 | 도크 지점 · 마커 · 지도 W/O 좌표 미정 | `도킹_진짜_문제정의` 3.1. 마커는 W에서 목표 거리 + 5 cm보다 멀어야 하고(가까우면 `TOO_CLOSE`), ID 2는 마커를 등지고 끝납니다 |

---

## 9. 남은 문제와 안전 한계

- S6 끝 자리 재현성: 테이프 실측은 하지 않았습니다(미측정). 오차 추정(R8)은 참고값일 뿐 통과 기준이 아닙니다.
- ID 3: 실물 성공은 1번뿐입니다. 앞 두 번의 `FINAL_HEADING_ALIGN` `TIMEOUT` 원인은 정해지지 않았습니다.
- ID 2: `FINAL_HEADING_ALIGN` 시간이 heading 흔들림으로 0.8 ~ 14.8 s까지 흔들립니다. 필터는 바꾸지 않았습니다.
- 망
  - 새 ROS 참여자가 들어올 때 영상이 약 0.3 s 멈추는 현상은 구조가 미확정입니다. 운영에서는 계속 떠 있는 클라이언트를 씁니다.
  - Fast DDS 설정 변경은 보류했습니다. 시험에는 프로세스별 16 MB SHM 프로필을 썼습니다.
  - Tailscale 원격 구간의 키프레임 패킷 빠짐(약 40 s마다, 0.8 s 깨진 화면)은 기록만 했고 고치지 않았습니다.
- 실물 시험은 pode3 한 대, 집 바닥(원격 구성)에서만 했습니다. 실제 관제 · 실제 팔과 함께 주행한 적은 없습니다(S7은 `dry_run`).
- 안전
  - 장애물 감지가 없습니다.
  - `cmd_watchdog`이 없는 실행 묶음에서는 PC 쪽이 끊기면 로봇이 마지막 명령을 이어갈 수 있습니다. bringup을 정지할 때의 한계는 처리기록 29절에 있습니다.
  - 실물 시험은 바퀴가 바닥에 있고, 충전기를 뺐고, 사람이 바로 전원을 끌 수 있을 때만 합니다.

---

## 10. 시험

```bash
cd <repo>
python3 -m pytest pode/pode_dock/test -q      # 단위 · 노드 시험
python3 -m pytest pode/pode_vision/test -q
ruff check pode/pode_dock pode/pode_vision
```

- 노드 시험(`test_dock_server.py`)은 ROS 도메인을 따로 잡아 돕니다.
- 실물 측정 도구 사용 예: `python3 test/cam_timing_probe.py --robot pode3 --duration 60 [--csv out.csv]`

### S1 확인 다시 하기 (문서 S1 · S8 기준)

1. 도킹 대역(`real_dock_wait`)이 떠 있지 않은 상태에서 다음을 실행합니다.
   ```bash
   ros2 launch pode_dock dock.launch.py robot:=pode1
   ```
2. 다른 터미널에서 서버를 확인합니다. `Action servers: 1`이고 노드는 `/pode1/dock_server`여야 합니다.
   ```bash
   ros2 action info /pode1/dock
   ```
3. 10 s 동안 아무것도 안 나와야 합니다.
   ```bash
   ros2 topic echo /pode1/cmd_vel
   ```
