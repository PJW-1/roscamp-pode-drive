# 사람 모형 행동 단위 · 헤드리스 기록 (2026-12-10)

- 브랜치 `feat/person-model-behavior-2026-12-10`. 설계는 `docs/design_person_model_2026-12-10.md`, Gazebo 기준은 `docs/person_model_gz_criteria_2026-12-10.md`(판은 돌리지 않음).
- 단계 순서(`docs/시험_단계_안내.md`): 순수 단위 → 헤드리스(pode_fsm 노드 + 가짜 Nav2 + 대역 비전) → Gazebo. 이 기록은 헤드리스까지다.

## 1. 헤드리스 경우 (`pode/pode_fsm/test/test_ros_person_watch.py`)

pode_fsm 노드를 실제로 띄우고, 가짜 Nav2(`test/fake_nav.py`, FollowPath · NavigateToPose · compute_path_to_pose, 0.2 m/s)와 대역 비전(10 Hz, base_footprint 틀, 시야 ±35°, 1 m)을 붙인다. 사람 모형은 길 위 (0.35, 2.35)에 서고, 가짜 라이다(코스트맵)도 그 자리를 본다(라이다만으로 서는 거리 0.25 m). 파라미터: `person_watch:=true`, `person_wait_s` 2.0, 허용 구역 `T:0,1,1,3`. 각 경우를 고정 경로 다리와 nav_goal 다리로 한 번씩 돈다(10개).

| 사용자 경우 | 시험 | 확인하는 것 |
|---|---|---|
| 사람 모형이 섰다가 N초 안에 비킴 | `..._leaves_within_the_wait_...` | 비전으로 서고(`BLOCKED`/`person`), 최소 거리 ≥ 0.50 m(라이다 0.25 m보다 앞). 1 s 뒤 비키면 우회 계획 없이 같은 길로 도착 |
| 계속 있음 | `..._stays_is_passed_by_a_detour_after_the_wait` | 선 때부터 `wait_s` −0.3 ~ +1.0 s 사이에 우회 계획을 한 번 묻고, 우회해 도착. 최소 거리 ≥ 0.15 m. 우회 길 FollowPath의 controller가 `FollowPathGoal`(2a5c29f3 뒤) |
| 카트 | `..._a_cart_is_passed_by_a_detour_without_the_person_wait` | `wait_s` 5 s로 두어도 3 s 안에 우회 계획을 묻고 도착(`BLOCKED`/`object`). 우회 길 controller `FollowPathGoal` |
| 비전 끊김 (56a80d6c부터, 사용자 12-10 저녁 결정) | `..._without_vision_a_lidar_obstacle_on_the_path_is_taken_for_a_person`, `..._vision_cut_while_waiting_keeps_standing_then_detours_like_for_a_person` | 비전이 처음부터 없으면: 고정 경로는 라이다 장애물을 사람으로 보고 `BLOCKED`/`person`, 최소 거리 ≥ 0.50 m, `wait_s` −0.3 ~ +1.0 s 사이에 우회 계획, 우회 길 `FollowPathGoal`로 도착. nav_goal은 FakeNav가 Nav2 길(`plan`)을 내지 않아 라이다로 보지 않으므로 지금처럼 FakeNav 라이다 틈 0.25 ± 0.03 m에서 서고 우회 계획 0(설계 3절의 한계). 기다리는 중 끊기면 사람 판단을 라이다로 이어 가 `wait_s` 뒤 우회하고 도착, 최소 거리 ≥ 0.15 m. 그 전(d292bbb5까지)에는 라이다 흐름으로 넘기는 것을 확인했다 |

## 2. 판 기록

환경: `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, 디스커버리 서버 변수 해제, pode_fsm은 이 worktree 소스(`PYTHONPATH`), 나머지 패키지는 main 빌드 설치본. 무거운 작업 잠금(`~/ros2camp/.heavy_run.lock`) 안에서 돌았다.

| 차례 | 시각 | 코드 | 도메인 | 결과 |
|---|---|---|---|---|
| 1 | 16:11:36 ~ 16:13:08 | 5902acdd | 141 | `test_ros_person_watch.py` 10 passed (90.7 s) |
| 2 | 16:22:29 ~ 16:27:23 | c1015cc1(Codex 1차 지적 고침) | 142 | pode_fsm ROS 시험 15파일을 하나씩: 14파일 모두 통과(`test_ros_matches_fake_pode`는 파일 전체에 skip 표시가 있어 6 skipped, 이 브랜치에서 바꾸지 않음), `test_ros_person_watch.py` 8 passed · 2 failed |
| 3 | 17:49:45 ~ 17:51:17 | d292bbb5(사용자 결정 반영 · Codex 지적 고침 뒤) | 143 | `test_ros_person_watch.py` 10 passed (91.1 s). 우회 · 카트 시험은 `through_controller_id=FollowPathThrough`로 돌고 우회 길이 `FollowPathGoal`로 갔다 |
| 4 | 잠금 대기 | de835264 이후(비전 끊김 → 사람처럼) | | Gazebo 판과 같은 잠금 안에서 먼저 돈다 |

2차 15파일 결과(파일, 통과 수, 걸린 시간): action_node 7 · 4 s, battery 3 · 3 s, emit_logs 2 · 1 s, follow_watch 3 · 10 s, fsm 41 · 54 s, loc_trust 5 · 13 s, local_yield 2 · 13 s, matches_fake_pode 6 skipped, move_plan 2 · 6 s, nav_goal 6 · 10 s, no_motion 10 · 77 s, order 3 · 6 s, person_watch 8/10 · 84 s, qos 4 · 2 s, side_node 2 · 1 s.

### 2차 실패 두 개와 고침(254f584a)

1. `stays ... [fixed_path]`: 우회를 시작한 지 44 ms 만에 `PERSON_DETOUR_REJECT why=seen`이 나고 우회 계획을 두 번 물었다(`len(plans) == 2`). 1차 지적 고침으로 우회 중에도 비전을 보게 됐는데, `PersonInputs`가 감지를 **최신 TF**로 map에 옮겨서, 로봇이 우회 쪽으로 21° 도는 순간 0.64 m 앞 사람 점이 우회 길 위(0.58, 2.31)로 찍혔다. 감지 시각(`header.stamp`)의 TF로 옮기도록 고쳤다(TF가 아직 없으면 tick마다 다시 보고, `stale_s` 넘으면 버림). 단위 시험 `test_person_ros.py` 5개를 더했다. 시험의 대역 비전은 가짜 Nav2가 TF로 낸 자세와 그 시각을 쓰도록 바꿨다(실물 카메라의 촬영 시각과 같은 뜻).
2. `leaves ... [nav_goal]`: `BLOCKED`가 보인 그 순간 가짜 Nav2 속도가 아직 0.2였다(취소 요청이 가짜 Nav2 쪽 다음 단계에서 처리됨). 판단 결함이 아니라 시험의 시점 문제로 보고, "취소가 가짜 Nav2에 닿을 때까지 0.5 s 안에 속도 0"을 기다린 뒤 최소 거리 ≥ 0.50 m를 본다. **느슨해진 시험 기준**: 멈춤 확인 시점이 "`BLOCKED`를 본 그 순간"에서 "그 뒤 0.5 s 안"으로 늘었다. 최소 거리 기준(0.50 m)은 그대로이고, 멈춘 뒤에 재므로 더 늦게 잰다.

## 3. 순수 단위 · 배선 시험 (잠금 없이)

| 시험 | 코드 | 결과 |
|---|---|---|
| pode_fsm 순수 시험 전체(`test_ros_*` 제외) | 254f584a | 712 passed (10.0 s). 사람 모형 판단 `test_person_watch.py` 49개, 감지 변환 `test_person_ros.py` 5개 포함 |
| 같음 | 2a5c29f3(사용자 결정 반영) | 716 passed (11.4 s). 우회 controller, 감지 경쟁, 비전 못 쓴 횟수 시험 넷 더함 |
| 같음 | Codex 지적 둘 고친 뒤 | 718 passed (11.7 s). 밀린 횟수 로그, through가 있어도 우회 controller가 이기는지(FollowPathRunner) 시험 더함. 헤드리스 우회 · 카트 시험은 `through_controller_id`를 `FollowPathThrough`로 두고 우회가 `FollowPathGoal`로 가는지 본다 |
| 같음 | de835264(비전 끊김 → 사람처럼, Codex 지적 둘 고침) | 730 passed (13.2 s). 비전 끊김 순수 시험(처음부터 없음 · 낡음 · 끊김 표지 · 기다림 · 계획 · 우회 중 끊김, 카트 → 사람, 꺼짐, nav_goal은 Nav2 길만, 긴 물체) 더하고 옛 `vision_lost` 넘김 시험을 새 동작으로 바꿈 |
| sim 배선 `sim/fleet_gz_sim/test -k "person or vision"` | 254f584a | 8 passed |
| sim 배선 `test_launch_wiring.py` · `test_one_pode_wiring.py` 전체 | 2a5c29f3 | 149 passed (대역 비전 `peer_robots` 배선 포함) |

명령(pode_fsm 순수):

```bash
cd pode/pode_fsm
source /opt/ros/jazzy/setup.bash && source <main 빌드 install>/setup.bash
export PYTHONPATH=$PWD:$PYTHONPATH
python3 -m pytest -q -p no:cacheprovider $(ls test/test_*.py | grep -v test_ros_)
```

헤드리스는 같은 환경에 `ROS_DOMAIN_ID`(140번대)와 `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`를 더하고, `flock ~/ros2camp/.heavy_run.lock` 안에서 `test/test_ros_*.py`를 하나씩 돈다.

## 4. 헤드리스가 보지 못하는 것

- RPP · MPPI가 취소 뒤 실제로 서는지, MPPI가 서기 전에 비켜 가는지(가짜 Nav2는 곧게 따라감).
- 실제 전역 코스트맵 · planner가 물체를 돌아가는 길을 주는지(가짜 Nav2는 오른쪽 0.25 m로 비켜 가는 길을 만듦).
- 몸 접촉, 라이다 근거리 구간. 이 셋은 Gazebo 기준 G1 · G2 · G4 · G5로 본다.
