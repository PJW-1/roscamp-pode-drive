# 비전 대역 판단 결과(vision/detections) 2026-12-07

브랜치 `feat/vision-stand-in-detections-2026-12-07`(origin/main 97d5d189에서). Gazebo는 띄우지 않았다. 판은 주 세션이 이 기준을 커밋한 뒤 돈다.

## 바뀐 것

- `pode/pode_avoidance/pode_avoidance/vision_stand_in.py`: 파라미터 `publish_detections`(기본 false). 켜면 점구름과 같은 타이머(10 Hz)마다 `vision/detections`(`vision_msgs/Detection3DArray`, reliable, depth 5)를 회피 R10 형식으로 낸다. 끄면 발행자 · 구독이 늘지 않고 점구름도 그대로다(시험으로 확인).
  - 상자(`CUBE` 표시) → `object`, 원기둥(`CYLINDER` 표시) → `person`, `peer_robots`의 `/<로봇>/sim/truth` → `robot`.
  - 원뿔(`fov_deg` 70, `range_m` 1.0) 안의 것마다 하나. 위치는 원뿔 안에 든 부분의 가장 가까운 표면 점(`base_footprint`, x 앞 +, y 왼쪽 +, z 0), `score` 1.0, `bbox.size` 0, `frame_id` `base_footprint`. 시야가 비면 빈 메시지.
  - `header.stamp` = 판단에 쓴 `/<로봇>/sim/truth`의 시각. 실물의 "판단에 쓴 영상의 시각"에 해당하는 것이 대역에서는 세계를 본 시각(자세)이고, 점구름과 같은 시각이라 맞춰 볼 수 있다. 자세가 오기 전 · 끊긴 동안에는 내지 않는다(받는 쪽은 "모름").
  - 새 파라미터: `persons_topic`(기본 `/sim/person_markers`), `peer_robots`(쉼표 목록, 기본 빈 값).
- `pode/pode_avoidance/pode_avoidance/vision_cone.py`: ROS 없는 판정 함수 `nearest_point`, `nearest_seen`, `detections`, `Disc`, `disc_from_marker`, `pode_box`(Pode 몸 = 발자국을 감싸는 0.116 × 0.112 m).
- `pode/pode_avoidance/package.xml`: `vision_msgs` exec_depend. `README.md`에 판단 결과 절.
- `sim/fleet_gz_sim/launch/one_pode.launch.py`: 인자 `fsm_vision_detections`(기본 false). true면 pode_fsm 무리 안에서만 `vision_detections` 파라미터를 켠다. `launch_parts.pode()`에 `fsm_params`(pode_fsm 무리 안 `SetParameter`)를 더했다. pode_fsm.launch.py에 그 launch 인자가 없어도 켜지게 이 방법을 골랐다(청소 로봇 `controller_id`와 같은 방식).
- Gazebo 판 준비물(이 폴더): `criteria.md`, `run_gz.sh`, `judge.py`, `test_judge.py`, `person_stand_in.py`.

## 사람 대역을 어떻게 받기로 했나

- [확정] nav_bench의 사람 대역은 Gazebo 정적 모델 `bench_<이름>`일 뿐 ROS 쪽 표시가 없다. `bench_node.py`는 `/world/<world>/create`로 모델을 만들고(`spawn`, 114~124줄) `/world/<world>/set_pose_vector`로 자세를 옮기며(`push_poses`, 126~138줄), 자세는 판 JSON(`rec["movers"]`, 158줄)에만 남는다. `movers.py` `sdf()`(86~99줄)는 모양만 만든다. 그래서 비전 대역은 사람 대역을 알 길이 없다.
- 고른 방법: 사람은 `/sim/person_markers`의 `CYLINDER` 표시(map 틀)로 받는다. 상자 표시(`/sim/obstacle_markers`)와 토픽을 나눈 까닭은 `sim_obstacles`가 매번 `DELETEALL`로 시작하는 묶음을 내서(`obstacles.py` `marker_specs`), 같은 토픽에 두면 사람 표시가 지워지기 때문이다. 두 토픽의 표시는 따로 지운다(시험).
- 이번 판의 사람 대역은 `person_stand_in.py`가 낸다: `scenarios.yaml`의 `person`(반지름 0.04, 높이 0.25)을 `movers.sdf()` 그대로 Gazebo에 세우고, 같은 모양 · 자리를 1 Hz로 표시한다. 판은 pode_fsm이 막힘을 내야 해서 `fsm:=false`로 Nav2를 바로 모는 bench_node를 쓸 수 없다. bench_node가 이 토픽으로 움직이는 사람을 내게 하는 일은 이번 판에 필요 없어 하지 않았다(남은 것).
- [확정] 다른 Pode는 `/<로봇>/sim/truth`(Odometry, Gazebo 실제 자세)로 얻는다. 시뮬 브리지가 로봇마다 낸다(비전 대역 · `sim_obstacles` · bench_node가 이미 쓴다).

## 막힘을 만드는 법(코드에서 찾은 것)

- [확정] pode_fsm BLOCKED: 고정 경로(`Move`)는 서 있음(`block_report_s` 1 s) + 앞 물체 → 자가 복구 2번 → BLOCKED(`obstacle_watch.py` `_watch_obstacle`). Nav2 goal은 10 s 동안 0.05 m 못 가면 BLOCKED(`nav_goal.py` `watch`, `blocked_after_s`). `obstacle_kind`는 BLOCKED이고 costmap에서 앞 물체를 찾았을 때만 채운다(`node.py` `_publish_state`).
- 가장 짧은 방법: d2 배치, 고정 경로 충돌 검사 켬, 급행 가운데 상자(`d2_express_box`, 시뮬 15 s에 놓음), `drive_check --plan stage2`의 넷째 이동(N_W → X_W → X_E → N_E)이 그 자리를 지난다.
  ```
  ros2 launch fleet_gz_sim one_pode.launch.py layout:=d2 start:=P-1 gui:=false rviz:=false \
    fixed_line_collision_check:=true fsm_vision_detections:=true obstacles:=d2_express_box
  drive_check --robot pode1 --layout d2 --plan stage2 --laps 1 --timeout 180 --wait-box 120
  ```
  사람 칸은 `obstacles:=` 없이 `person_stand_in.py`가 같은 자리(0.99, 0.89)에 원기둥을 세우고 `--wait-box`를 뺀다.
- [추측] 같은 자리의 0.12 m 상자로 2026-11-12에 3/3 BLOCKED(처음 선 뒤 9.0~9.4 s, `docs/worklog_nav2base_2026-11-12.md` 2-2 표). 0.08 m 상자와 원기둥은 이번 판이 처음이다.
- 받는 쪽 토픽은 `/pode1/state`다(contract `robot_state` = `/{pode}/state`). 지시서의 `/<로봇>/robot_state`는 없는 이름이라 바꿨다.

## Gazebo 판 준비물

- `run_gz.sh <object|person|off|stop>`: 잠금(`flock /home/ane/ros2camp/academy_1207_pm/gz.lock`) 안에서 `simenv.sh 61` → `precheck.sh 61`(판 로그에 남김, rc ≠ 0이면 멈춤) → `free -m`(3000 MB 미만이면 멈춤) · `nvidia-smi` · 렌더링 변수 기록 → 받는 쪽이 없는 install이면 멈춤(`pode_fsm`에 `vision_detections`가 없으면) → launch → IDLE 기다림 → 녹화(`/pode1/state`, `/pode1/vision/detections`, `/pode1/sim/truth`, `/sim/obstacle_markers`, `/sim/person_markers`) → 비전 대역 · (사람 칸) 사람 대역 · drive_check → BLOCKED 30번 연속 기다림 → (stop 칸) 대역 `kill -KILL`, 시각을 `kill_t.txt`에 → 6 s 더 → 내 PID와 launch 프로세스 무리만 정리 → `judge.py judge`.
  - 원자료: `/home/ane/gz_runs/eve1207/b2/<칸>/`(`run.log`, `launch.out`, `bag/`, `drive.json`, `verdict.json` 등). 같은 칸을 다시 돌리면 앞 폴더는 `<칸>.<시각>`으로 옮긴다.
  - `WS_INSTALL`: 이 갈래와 pode_fsm 수신 갈래가 함께 든 install(기본 `/home/ane/ros2camp/eve1207/ws_b2/install`, 이 갈래만 든 것이라 그대로는 5로 멈춘다).
- `judge.py`: 녹화 → 판정. 판정 함수는 dict만 받아 녹화 없이 시험한다. `wait` 하위 명령은 run_gz.sh가 IDLE · BLOCKED를 기다릴 때 쓴다.
- `criteria.md`: 네 칸의 숫자 기준과 근거.

## 시험(도메인 64, `precheck.sh 64` rc 0 확인 뒤)

| 명령 | 실제 출력 끝 줄 |
|---|---|
| `python3 -m pytest -q test/test_vision_cone.py` (pode/pode_avoidance) | `28 passed in 0.03s` (새 시험 10개는 구현 전 수집 오류로 실패) |
| `python3 -m pytest -q test/test_vision_stand_in_node.py` | `13 passed in 2.56s` (구현 전 새 시험 4개 실패: `4 failed, 8 passed`. 검수 뒤 더한 1개도 고치기 전 실패 확인) |
| `python3 -m pytest -q test/test_one_pode_wiring.py` (sim/fleet_gz_sim) | `39 passed in 5.23s` (구현을 되돌린 상태에서 새 시험 3개 실패 확인) |
| `python3 -m pytest -q test/test_launch_wiring.py` | `106 passed in 33.14s` |
| `python3 -m pytest -q test_judge.py` (이 폴더, install source) | `23 passed in 0.14s` (검수 뒤 더한 5개는 고치기 전 실패 확인) |
| 가짜 녹화(mcap)로 `judge.py judge --case object` | `VERDICT object PASS rtf=1.0 blocked_with_point=35 ratio_object=1.0 wrong_kind=0 contact_gap_m=0.12 detection_hz=10.0 detection_max_gap_s=0.1` |

- 빌드: `colcon build ... --packages-up-to pode_avoidance fleet_gz_sim --symlink-install`(ws_b2) `12 packages finished`.
- `judge.py`는 시험을 구현 뒤에 썼다. 대신 상수를 느슨하게 바꾼 판정 도구 넷(비율 0.9, 여유 0.3 s, 접촉 0, 종료 뒤 개수 1)에 시험을 돌려 모두 실패하는 것을 봤다.
- ruff가 이 PC에 없어 `pyflakes`만 돌렸다(경고 없음).

## Codex 검수(97d5d189..0443c915) 반영

- 고침: 같은 `(ns, id)` 표시가 상자 ↔ 원기둥으로 바뀌면 앞 모양이 남아 한 물체가 `object` · `person` 둘로 나가던 것. detection 평균 빈도만 보던 것에 이웃 간격 ≤ 0.3 s를 더함(기준을 조임). 접촉을 표시가 놓인 뒤 자세만으로 봄(놓이기 전 그 자리를 지난 자세로 거짓 불합격하지 않게, 옮겨진 앞 자리도 남김). 4번 한도: 상태 타이머가 steady clock이라 0.2 s를 RTF로 나누지 않음(RTF < 1에서 0.837 → 0.826 s로 조여짐, RTF 1은 0.8 s 그대로). run_gz.sh 정리가 끝난 PID에 두 번 신호를 보낼 수 있던 것(살아 있는 자식만, 한 번 정리하면 목록을 비움).
- 둘째 검수(0443c915..90a3d2a4) 반영: detection 간격을 BLOCKED 구간 양 끝까지 셈(조임), run_gz.sh의 모든 신호를 살아 있는 내 자식(`jobs -p`)에만 보냄. 고치지 않음: 옮겨지거나 지워진 표시의 앞 자리를 끝까지 접촉 대상으로 보는 것(이 판에서는 상자 · 원기둥이 녹화 동안 그대로라 영향 없음).
- 셋째 검수(90a3d2a4..4ac86f3b) 반영: 간격 검사가 BLOCKED 앞 끊김을 빼던 것(둘째 고침에서 범위가 줄었던 것)을 첫 detection부터로 되돌림. 고치지 않음: launch 프로세스 무리 전체에 신호를 보내는 것(무리는 run_gz.sh가 setsid로 만든 launch와 그 자손뿐이라 의도한 동작). 검수 세 번째라 여기서 멈춤.
- 고치지 않음: 가장 가까운 점이 원뿔 밖일 때 0.02 m 간격 면 점에서 고르는 것(원뿔 · 1.0 m 경계에 아주 조금 걸친 물체를 놓칠 수 있음, 판 자리는 정면이라 영향 없음). BLOCKED가 0.08 m 상자 · 원기둥으로도 나는지는 판이 보여 줌(run_gz.sh가 6으로 멈춤).

## Gazebo 판 결과 (2026-12-07 저녁, 판 스크립트 11ba8d02, install = 수신 갈래 ad4c3349 + 이 갈래)

판 환경: 도메인 61, localhost 한정, 헤드리스, `flock gz.lock` 안, 칸마다 잠금 뒤 precheck rc 0(실물 토픽 없음). 원자료 `/home/ane/gz_runs/eve1207/b2/<칸>/`(run.log, bag, verdict.json). 기준은 판 전 커밋(8254e881에서 4번 한도를 0.8 s로 조임) 그대로 판정했다.

| 칸 | 판정 | 종류 | 막은 점 있는 BLOCKED | 접촉 틈 | detection | 떨어진 항목 |
|---|---|---|---|---|---|---|
| 1 object | **FAIL** | object 1.0, 다른 종류 0 | 60 | 0.092 m | 9.93 Hz, 최대 간격 0.41 s | detection_max_gap_s (≤ 0.3) |
| 2 person | **FAIL** | person 1.0, 다른 종류 0 | 71 | 0.089 m | 9.84 Hz, 최대 간격 0.566 s | detection_max_gap_s |
| 3 off | **PASS** | unknown 1.0 | 61 | 0.087 m | 0개 | 없음 |
| 4 stop | **FAIL** | 종료 전 object 1.0, 다른 종류 0 | 종료 전 30, 뒤 31 | 0.093 m | 10.0 Hz, 최대 간격 0.398 s | detection_max_gap_s |

- 4번 종료 뒤: 대역 `kill -KILL`부터 첫 unknown까지 **0.642 s**(한도 0.8 s), 첫 unknown 뒤 unknown 아닌 보고 0개, 종료 뒤 detection 0개. 이 항목들은 통과했다.
- RTF는 네 칸 모두 0.989 ~ 0.997이다.
- 떨어진 항목은 세 칸 모두 detection 이웃 간격 하나다. 같은 실패가 두 번(1 · 2번) 나서 이 검사는 다시 돌리지 않았다. 3 · 4번은 다른 성질(끔, 대역 종료)을 보는 칸이라 이미 잡힌 차례대로 돌렸다.
- 간격이 난 자리(`gaps.py`(이 폴더)로 녹화에서 셈, 4번은 `kill_t.txt`를 넘겨 대역 종료까지). "그 구간 안 최대 간격"은 구간과 겹치는 간격 모두(양 끝을 가로지르는 간격 포함)의 최대다:

| 칸 | 0.2 s 넘는 간격 (간격, 첫 detection 뒤 시각) | 막은 점 있는 BLOCKED 구간 | 그 구간 안 최대 간격 |
|---|---|---|---|
| 1 object | (0.41, 1.1 s), (0.216, 4.2 s), (0.283, 6.3 s) | 38.6 ~ 50.4 s | 0.110 s |
| 2 person | (0.34, 6.9 s), (0.566, 35.7 s) | 40.7 ~ 54.7 s | 0.197 s |
| 4 stop | (0.398, 0.1 s), (0.215, 5.6 s) | 38.8 ~ 44.7 s(대역 종료까지) | 0.105 s |

- [확정] 세 칸 모두 위 BLOCKED 구간과 겹치는 간격은 0.2 s보다 짧았고, 받는 쪽은 그 구간에서 종류를 100 % 맞게 붙였다(4번은 대역 종료 전 BLOCKED 30개). 떨어진 간격은 대역이 막 뜬 뒤(1 · 4번) 또는 BLOCKED 5 s 전 주행 중(2번)에 났다.
- [확정] 2번의 0.566 s는 받는 쪽 끊김 한도 0.5 s보다 길다. [추측] 그 순간 BLOCKED였다면 넘친 약 0.07 s 사이에 상태 보고(0.2 s 주기)가 나갔을 때만 종류가 잠깐 unknown으로 보였을 것이다.
- [추측] 원인 후보: 대역은 `/<로봇>/sim/truth` 자세가 오기 전이나 끊긴 동안에는 detection을 내지 않는다(이 갈래의 설계). R10은 실물 회피 노드가 control_hz마다 빠짐없이 내기를 요구하므로, 대역도 자세가 없을 때 빈 메시지라도 내게 바꿀지 정해야 한다. 판 기준(첫 detection부터 간격 ≤ 0.3 s)은 바꾸지 않았다.

## 남은 것

- 대역이 자세를 받지 못하는 동안에도 빈 detection을 낼지(위 [추측] 원인).
- `gz.launch.py vision_stand_in:=true`로 띄운 대역에는 `publish_detections`를 켤 launch 인자가 없다(`pode_nav_config/nav2.launch.py`를 거쳐야 해서 범위 밖). 이번 판은 대역을 따로 띄운다.
- bench_node의 움직이는 대역을 마커로 내는 일은 B3 갈래(`feat/people-stop-vision-gate-2026-12-07` 4261dd5f, `--markers`)에서 했다.
