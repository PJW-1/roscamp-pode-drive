# pode_fsm: 비전 판단 결과(vision/detections) 받기 (2026-12-07)

브랜치 `feat/vision-detections-rx-2026-12-07` (origin/main 97d5d189에서). 근거: 회피 R10, 비전 8절.

## 바뀐 것

- 새 모듈 `pode/pode_fsm/pode_fsm/vision_kind.py`: ROS를 모르는 판단 규칙.
- `pode/pode_fsm/pode_fsm/node.py`: 파라미터 넷, 켰을 때만 구독(vision_msgs는 그때 import), 받은 것을 `self._lock` 안에 `(단조 시각, 판단 결과들)`로 보관, BLOCKED 보고에서 `blocked_kind` 호출.
- `pode/pode_fsm/README.md`: 구조 표 한 줄, "막힘 종류" 절(켜려면 `ros-jazzy-vision-msgs` 필요).
- 시험: `test/test_vision_kind.py`(20개), `test/test_ros_vision_detections.py`(4개).
- package.xml은 바꾸지 않았다(vision_msgs 의존 없음).

## 파라미터

| 이름 | 기본 | 뜻 |
|---|---|---|
| `vision_detections` | `false` | 켜면 `vision/detections` 구독(reliable, depth 5, 상대 이름) |
| `vision_stale_s` | 0.5 | 마지막 메시지를 받은 지 이보다 오래면 모름 |
| `vision_score_min` | 0.5 | 이 점수 미만(NaN 포함)은 쓰지 않음 |
| `vision_match_m` | 0.15 | 막은 지점(map)에서 이 거리 안만 맞춤 |

## 판단 규칙 (`vision_kind.py`)

- `from_msg(msg) -> ((class_id, score, x, y), ...)`: 각 detection의 `results[0]`과 `bbox.center.position`. 결과가 없는 detection은 뺀다.
- `is_unknown(rx, now, stale_s) -> bool`: `rx`가 None, `now - rx[0] > stale_s`, 또는 `camera_lost` · `scan_lost`가 있으면 참. `now`와 `rx[0]`은 같은 단조 시계(`time.monotonic()`). `header.stamp`는 보지 않는다.
- `kind_at(point, pose, items, params) -> str`: `pose`(map x, y, yaw)로 base_footprint 위치를 map에 옮겨 `point`에서 `match_m` 안 가장 가까운 `person`/`object`/`robot`(score ≥ score_min). 없으면 `unknown`.
- `blocked_kind(point, pose, rx, params_or_None, now) -> str`: params가 None(끔), pose 없음, 모름이면 `unknown`, 아니면 `kind_at`.
- 노드: `_obstacle_ahead`가 지점을 못 주면(`seen` 없음) 지금처럼 `obstacle_kind`를 비워 둔다.

## 시험 (도메인 63, localhost, precheck rc 0)

| 명령 | 실제 출력 끝 줄 |
|---|---|
| `python3 -m pytest -q <ROS 없는 시험 25파일>` | `677 passed in 13.49s` |
| `python3 -m pytest -q test/test_ros_vision_detections.py` | `4 passed in 6.28s` |
| `test_ros_action_node.py` | `7 passed in 4.44s` |
| `test_ros_battery.py` | `3 passed in 3.28s` |
| `test_ros_emit_logs.py` | `2 passed in 0.81s` |
| `test_ros_follow_watch.py` | `3 passed in 10.60s` |
| `test_ros_fsm.py` | `40 passed in 58.12s` |
| `test_ros_loc_trust.py` | `5 passed in 14.52s` |
| `test_ros_local_yield.py` | `2 passed in 14.44s` |
| `test_ros_move_plan.py` | `2 passed in 7.35s` |
| `test_ros_nav_goal.py` | `6 passed in 11.20s` |
| `test_ros_order.py` | `3 passed in 7.80s` |
| `test_ros_qos.py` | `4 passed in 4.35s` |
| `test_ros_side_node.py` | `2 passed in 1.95s` |
| `test_ros_matches_fake_pode.py`, `test_ros_no_motion.py` | `1 skipped` (`No module named 'fake_robots'`: 이 빌드는 `--packages-up-to pode_fsm`이라 fake_robots가 없다. 이 변경과 무관) |

- [확정] 시험 먼저: 구현 전 `test_vision_kind.py`는 import 실패, ROS 시험은 켠 상태 시험 1개 실패(나머지 3개는 지금 동작을 보는 것이라 통과).
- [확정] 끈 상태에서 새 파이썬 프로세스로 노드를 만든 뒤 `vision_msgs`가 `sys.modules`에 없다.
- [확정] 기존 시험의 기준은 바꾸지 않았다.
- Codex 검토: NaN 점수가 통과하는 결함 → 시험 먼저 고침(재검토 결함 없음). "results[0]만 읽음" 지적은 R10이 `results[0]`을 정하고 lost 표시는 따로 detection 하나로 오므로 고치지 않았다.

## 남은 것

- [추측] 구독을 주 노드에 두었다. 10 Hz 메시지가 주 실행기를 깨우므로 Pi4 CPU가 조금 늘 수 있다. 켠 상태로 로봇에서 재지 않았다.
- 실물 · Gazebo에서 내는 쪽(회피 노드 R10)과 맞춰 본 적 없다. 로봇에 `ros-jazzy-vision-msgs`가 깔렸는지 확인하지 않았다.
- launch 파일에 인자를 더하지 않았다(파라미터로만 켠다).
- 사람이면 기다리는 처리(R10 "주행 쪽이 한다")는 이 작업 범위 밖이다.
