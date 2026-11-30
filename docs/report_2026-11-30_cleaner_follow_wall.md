# 청소 로봇 FollowWall 연결과 가장자리 한 바퀴 (2026-11-30)

브랜치 `feat/cleaner-follow-wall-2026-11-30`(main `0b68db39`에서). Gazebo와 실물은 돌리지 않았다(Gazebo 확인은 3단계, 아래 7절).

## 결론

- **1단계(Nav2 연결):** 청소 로봇에만 FollowWall controller를 붙였다. 운반 로봇의 Nav2와 pode_fsm은 바뀌지 않는다.
- **2단계(관제 가장자리 경로):** 관제가 한 바퀴의 줄을 다 돈 뒤, 집에 가기 전에 바깥 벽 가장자리를 한 바퀴 돌게 했다.
- `clean_edge_every=0`(끔)이면 헤드리스 판마다 main과 같다. 켜도 운반 지표는 main과 판마다 같다.
- 계획 기준 HALL 바닥 덮은 비율은 v7 0.58 → 0.63, d2 0.74 → 0.82로 오른다. 대신 첫 바퀴 시간이 v7 +31 s, d2 +56 s(청소 로봇 혼자, 실제 판 기준) 늘어난다.

## 1. 바뀐 것

| 커밋 | 내용 |
|---|---|
| `a03fb85b` | feat(coverage): 가장자리 한 바퀴 경로와 다각형 쓸기 검사 |
| `b1e9b811` | feat(cleaning): 줄 뒤 가장자리 한 바퀴와 가장자리 후진 |
| `19605ddc` | feat(cleaner): 청소 로봇에만 FollowWall controller 연결 |
| `1ae3d421` | fix(cleaning): 가장자리 후진 쓸기 검사, BLOCKED 보고, 피난 뒤 남은 가장자리 |
| `bb46a3ba` | build(sim): `fleet_gz_sim`이 `pode_follow_wall`에 기대게(exec_depend) |

핵심 위치:
- `pc/fleet_core/fleet_core/coverage.py`
  - `edge_clear`: 둥글린 경로를 HALL 위에서 footprint를 ±0.02 m 넓혀 쓸어 검사한다.
  - `edge_lines`, `edge_legs`, `_order_edges`: 가장자리 선과 다리를 만들고 순서를 정한다.
  - `plan_followed`, `edge_coverage`: 계획 기준 덮은 비율을 낸다.
- `pc/fleet_core/fleet_core/traffic/zone/cleaning.py`
  - 새 단계 `EDGE`(가장자리 다리)와 `EDGE_BACK`(가장자리 후진).
  - `on_edge`, `_edge_due`, `_clean_edge`, `_edge_leg`, `_edge_defer`, `_clean_edge_off`.
  - 피난 뒤 남은 가장자리 처리는 `_clean_leg_done`의 집 분기, EDGE_BACK의 BLOCKED 처리는 blocked 분기에 있다.
- 파라미터: `clean_edge_every`(`common/params.py`, `data/fleet_params.yaml`, 기본 1, 0이면 끔).
- Nav2
  - `pode/pode_nav_config/launch/pode_nav_params.py`의 `with_follow_wall()`.
  - `nav2.launch.py`의 인자 `follow_wall`(기본 false).
  - `params/cleaner_follow_wall.yaml`.
- 시뮬레이션
  - `sim/fleet_gz_sim/launch/gz.launch.py`의 인자 `cleaner_follow_wall`(기본 true). 켜도 `cleaners`에 든 로봇만 바뀐다.
  - 실제 연결은 `launch_parts.py`에 있다.
- 실물
  - `tools/real_pode/real_pode.launch.py`의 인자 `follow_wall`.
  - `tools/real_pode/start.sh`의 `CLEANER=1`.
- `tools/cleaner_defer_sweep.py`
  - 조건 `no_edge`, `d2_no_edge`를 더했다.
  - 표에 열 세 개를 더했다: 가장자리 다리 수, HALL 바닥 덮은 비율(받은 위치 기준), 가장자리 벽 최소 거리.

## 2. 정한 값

계획대로 한 것:
- pode_fsm 코드는 그대로다. 청소 로봇의 pode_fsm launch만 GroupAction으로 감싸서 두 값을 준다.
  - `SetParameter(controller_id=FollowWall)`
  - `through_controller_id=""`
- 세그먼트는 controller id를 싣지 않는다. 그래서 controller는 다리 종류에 따라 정해진다.
  - 청소 다리는 옛 MoveCmd(final_goal 참)라서, 앞으로 가는 다리는 모두 FollowWall로 간다.
  - 후진은 FollowPathReverse, 우회 nav_goal은 FollowPathGoal로 간다.
- FollowWall은 잰 벽 거리와 지도에서 기대한 거리의 차이만 보정한다. 그래서 벽에서 먼 줄 다리에서는 RPP와 같게 움직인다.
- `FollowWall.rpp`는 FollowPath와 같은 값이다(시험으로 확인했다).
- `desired_linear_vel`과 `use_collision_detection`은 launch 때 FollowPath에서 복사한다. `make_params.py`는 바꾸지 않았고, FIXED_LINE_CHECK와 시뮬레이션 속도 상한도 그대로 따라온다.
- 가장자리 선은 몸과 벽 사이 틈 g = 0.03 m로 잡았다(선은 벽에서 0.086 m).
- 쓸기 검사는 ±0.02 m 넓혀서 한다.
- 가장자리에서 멈추면 지나온 선으로 후진한다. 후진 경로가 쓸기 검사를 통과하지 못하거나 후진이 BLOCKED로 끝나면 `CLEAN_STUCK`을 낸다.

계획에 정해지지 않아 보수적으로 고른 기본값(모두 파라미터, 바꿀 수 있다):
- 바깥 벽만 돈다(`edge_shelves` false).
- 가장자리는 줄 뒤, 집에 가기 전에 돈다.
- `clean_edge_every` 1.
- `edge_max_m` 0.60, `edge_dip_m` 0.08(약 33°), `min_edge_m` 0.20.

## 3. 시험 (에이전트가 돌린 실제 출력)

| 대상 | 결과 |
|---|---|
| pc/fleet_core 전체 | 1904 passed, 7 xfailed (153.6 s) |
| pode/pode_nav_config | 143 passed |
| pode/pode_fsm | 531 passed, 6 skipped |
| sim/fleet_gz_sim(Gazebo 없음) | 653 passed |
| tools/test | 349 passed, 2 failed → 고친 뒤 `test_real_pode.py` 166 passed |
| sim/fake_robots(ROS 아닌 것) | 1251 passed, 1 skipped, 30 xfailed |
| test_ros_*.py(도메인 92, 한 파일씩) | 11개 모두 exit 0 |
| colcon build(`build_fw`/`install_fw`) | 18 packages finished, exit 0 |

- tools/test에서 실패한 2개는 `test_launch_dock_aside_moves_real_fsm_server` 둘이다. probe launch에 `follow_wall` 선언이 빠져 있었고, 고친 뒤 `test_real_pode.py`만 다시 돌렸다.
- test_ros_*.py 통과 수: arm 18, central 25, check_interfaces 3, dock_wait 13, fake_admin 3, monitor 9, pode 62, pode_order 18, pode_realism 7, workcell 31, workcell_rules 21.

## 4. 계획 값과 헤드리스 판

계획 값(HALL 바닥 기준):

| 배치 | 줄만 | 줄 + 가장자리 | 가장자리 다리 | 버린 다리 | 바퀴 예상 시간 |
|---|---|---|---|---|---|
| v7 | 0.5815 | 0.6329 | 4 | 0 | 84.2 → 109.5 s |
| d2 | 0.7397 | 0.8216 | 6 | 0 | 116.8 → 162.9 s |

헤드리스 판(seed 1~5, 운반 2 + 청소 1. "혼자"는 청소 로봇만 돈 판):

| 조건 | 가장자리 다리 | HALL 바닥(받은 위치) | 첫 바퀴 | 가장자리 벽 최소 |
|---|---|---|---|---|
| v7 혼자 | 4/4 | 0.627 | 140.9 s (main 110.2) | 0.086 m |
| v7 기본 | 3/4 | 0.573 (끄면 0.515) | 489 s (끄면 360) | |
| d2 혼자 | 6/6 | 0.823 | 199.0 s (main 143.0) | |
| d2 기본 | 3/6 | 0.717 (끄면 0.659) | 815 s (끄면 499) | |

- 위반, 교착, 못 끝낸 주문은 없다.
- 끄면 main과 같다. main `0b68db39`를 git archive로 꺼내 같은 도구로 돌렸다. 판마다 다음 값이 모두 같았고, 미룸 열쇠 이름 앞에 "line "이 붙은 것만 다르다.
  - 주문 끝, 판 끝, 최소 거리
  - 운반 BLOCKED·양보 수
  - 바퀴, 미룸, 덮은 비율
- 켜도 운반 지표는 main과 판마다 같다(예: v7 주문 끝 195.1 s, 지연 평균/최대 1.3/5.2 s).
- 운반 로봇과 가장자리 다리가 실제로 만나는 경우는 단위 시험으로만 확인했다(`test_zone_clean_edge.py` 16개). 헤드리스 판에서는 가장자리를 운반이 끝난 뒤에 돌기 때문이다.
- 운반 로봇이 주차해 있으면 주차 자리 옆 가장자리 다리가 R2로 미뤄지다가 포기된다(v7은 edge 0, d2는 edge 1·2·4). 그래서 "기본" 판의 가장자리 다리 수가 3/4, 3/6이다.
- fix 커밋 뒤에 sweep을 다시 돌렸고, 40판 모두 숫자가 같았다.

## 5. Codex 검토

- **1차**(`0b68db39..HEAD`): [확정] 4건.
  - 세 건을 고쳤다(시험을 먼저 썼다).
    - 후진 경로에 쓸기 검사가 없었다.
    - 후진이 BLOCKED면 `CLEAN_STUCK`을 내지 않았다.
    - 피난 뒤 남은 가장자리가 사라졌다.
  - `on_edge`의 0.01 m 틈(그 사이에서 `way()`의 첫 구간이 검사되지 않는다)은 고치지 않았다.
    - 줄 다리에도 똑같이 있는 기존 동작이다(`way()`는 지금 자리 → 가장 가까운 빈칸 구간을 보낼 경로에 넣지만 검사 경로에서는 뺀다).
    - 에이전트는 동작을 깨지 않는다고 보고 고치지 않았다. 그러나 이 판단은 확인되지 않았다. `on_edge`의 0.01 m는 몸이 원 검사 여유를 얼마나 침범했는지일 뿐이고, 검사에서 빠지는 구간(지금 자리 → 가장 가까운 빈칸 중심)의 길이나 안전을 1 cm로 묶지 않는다. 남은 것(8절)에 적었다.
- **2차**(고친 것 검토): 세 수정은 맞다는 답이었다. 새로 `fleet_gz_sim`에 `pode_follow_wall` 의존이 빠졌다는 지적 [확정]이 나와 `bb46a3ba`에서 고쳤다.
- **3차**(`bb46a3ba`): 결함 없음.

## 6. 확인 (부모 세션, 11-30 저녁)

- 브랜치 커밋 5개와 Codex 세 번의 답을 `~/codex-review.md`에서 확인했다.
- 시험을 다시 돌렸다(결과는 9절).
- `on_edge`와 `way()` 코드를 읽어, 검사하지 않는 첫 구간이 줄 다리에도 있는 기존 동작임을 확인했다(안전 여부는 확인하지 않음).
- Codex 보고서 검토 [확정] 3건을 고쳤다: Gazebo 명령에서 `monitor:=false`를 빼고 판마다 결과 폴더를 따로 둠(`events.csv`는 모니터가 씀), 위 첫 구간의 안전 판단을 "확인 안 됨"으로 고침, 다른 PC 빌드 안내에 `pinky_description` 준비를 넣음.

## 7. Gazebo 확인 (3단계, 사용자가 돌림)

이 PC에서 돌릴 때는 에이전트가 빌드한 overlay(`install_fw`, symlink 빌드)를 쓴다. 도메인은 TT-52(71, 72)와 겹치지 않는 57을 쓴다.

```bash
# 터미널 1: 환경
source /opt/ros/jazzy/setup.bash
source ~/pinky_pro/install/local_setup.bash
source ~/ros2_ws/install/local_setup.bash
source ~/ros2camp/podedrive_ws/src/roscamp-pode-drive/.claude/worktrees/agent-a21e3c07a1cba6f88/install_fw/local_setup.bash
export ROS_DOMAIN_ID=57 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_STATIC_PEERS RMW_IMPLEMENTATION ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT FASTRTPS_DEFAULT_PROFILES_FILE \
      FASTDDS_DEFAULT_PROFILES_FILE FASTDDS_ENVIRONMENT_FILE FASTDDS_BUILTIN_TRANSPORTS
# FollowWall 켠 판(운반 pode1·pode2 + 청소 pode3). 시나리오 모니터(기본 켬)가 결과 폴더에 events.csv를 쓰고, 판이 끝나면 launch도 끝난다
cd /tmp && ros2 launch fleet_gz_sim gz.launch.py layout:=v7 scenario:=gz_v7 sim_dock_stub:=true cleaners:=pode3 rviz:=fleet \
    result_dir:=/tmp/gz_fw_on
# 비교 판: 결과 폴더를 따로 두고 FollowWall만 끈다
cd /tmp && ros2 launch fleet_gz_sim gz.launch.py layout:=v7 scenario:=gz_v7 sim_dock_stub:=true cleaners:=pode3 rviz:=fleet \
    result_dir:=/tmp/gz_fw_off cleaner_follow_wall:=false
```

`monitor:=false`로 띄우면 `events.csv`가 생기지 않는다(파일은 시나리오 모니터가 끝날 때 쓴다).

다른 PC에서 돌릴 때: `sim/fleet_gz_sim/README.md`의 설치 순서를 따른다. apt 패키지를 깔고, 제조사 `pinky_description`을 따로 빌드해 source한 셸에서 이 브랜치(`git fetch origin feat/cleaner-follow-wall-2026-11-30`)를 `colcon build --symlink-install --packages-up-to fleet_gz_sim`으로 빌드한다(`pode_follow_wall`도 같이 빌드된다). 위 환경 줄의 `~/pinky_pro`, `~/ros2_ws`, `install_fw` 경로는 이 PC 기준이므로 그 PC의 경로로 바꾼다.

볼 것:
1. pode3에만 FollowWall controller가 있는지: `ros2 param get /pode3/controller_server controller_plugins`, 그리고 `/pode1/controller_server`에서는 없어야 한다.
2. 가장자리 다리에서 `ros2 topic echo /pode3/FollowWall/state`의 `wall_seen`, `error`, `applied_shift`를 본다. 몸과 벽의 실제 틈이 3 ± 1 cm인지 본다. 토픽 이름이 다르면 `ros2 topic list | grep -i follow`로 찾는다.
3. 가장자리가 꺾이는 구간(dip)에서 제자리 돌기나 흔들림이 없는지.
4. 줄 다리가 RPP와 같게 가는지(벽에서 먼 줄은 보정이 0이어야 한다).
5. `CLEAN_EDGE_BACK`이 FollowPathReverse로 재연결 점까지 가는지.
6. 결과 폴더 `events.csv`의 마지막 `ORDER_SHIPPED`가 끈 판과 같은 범위인지(운반 지표).
7. 주차 자리 옆 가장자리 다리가 Gazebo에서도 미뤄지다 포기되는지.
8. `CLEAN_STUCK`, 벽 접촉, O_IN 근처 멈춤이 있는지.

## 8. 남은 것

- **실물 배포:**
  - `deploy.sh`는 `pode_follow_wall`을 복사하지 않고, `pode_nav_config/package.xml`에도 의존을 넣지 않았다(Pi마다 C++ 빌드가 늘어나기 때문이다).
  - 그래서 실물에서 `CLEANER=1`을 쓰기 전에 이 패키지를 깔아야 한다. 없으면 launch가 패키지를 찾지 못해 멈춘다.
- **lidar 치우침:** 11-26 bag 확인(`feat/follow-wall-lidar-check-2026-11-30`, `docs/report_2026-11-30_follow_wall_lidar_check.md`)에서 플러그인 e 중앙값이 +6~+21 mm로 한쪽에 치우쳐 있었다. 실물에 붙이기 전에 줄자 확인과 처리 방법(지도 벽선 수정 또는 e 오프셋)을 정해야 한다.
- **검사하지 않는 첫 구간:** `way()`는 지금 자리가 빈칸 밖이면 지금 자리 → 가장 가까운 빈칸 중심 구간을 보내는 경로에는 넣고 검사 경로에서는 뺀다. 줄 다리에도 있는 기존 동작이고, 가장자리에서는 `on_edge`가 거짓인 자리(원 검사 여유 침범 0.01 m 이하)에서 이 길로 간다. 이 구간이 안전한지는 확인하지 않았다. 고치려면 `way()`가 이 구간도 검사하게 바꾼다(줄 다리 동작도 함께 바뀐다). Gazebo에서 가장자리 뒤 다시 잇는 자리를 함께 본다.
- **제안:**
  - 주차 자리 옆 가장자리 다리의 순서나 자르기를 바꾼다.
  - 진열대 가장자리와 구역 경계 띠는 이번 범위 밖이다.
  - 바퀴가 자주 돌면 `clean_edge_every` 2를 제안한다(바퀴 시간 v7 +31 s, d2 +56 s).

## 9. 다시 돌린 시험 (부모 세션)

```
pc/fleet_core: test_zone_clean_edge.py, test_coverage_edge.py, test_zone_cleaning.py, test_zone_clean_wait.py
pode/pode_nav_config 전체
sim/fleet_gz_sim/test/test_launch_wiring.py
tools/test/test_real_pode.py
```

결과(`install_fw`를 source한 환경):

| 대상 | 결과 |
|---|---|
| fleet_core 청소 시험 4파일 | 99 passed |
| pode/pode_nav_config | 143 passed |
| sim/fleet_gz_sim/test/test_launch_wiring.py | 92 passed |
| tools/test/test_real_pode.py | 164 passed, 2 skipped |

- overlay를 source하지 않으면 `pode_nav_config`에서 71개가 실패하고 `test_launch_wiring.py`는 건너뛴다. 이 시험들은 설치된 패키지를 찾기 때문이다.
- `test_real_pode.py`는 에이전트 실행에서 166 passed였다. 이번에 건너뛴 2개(`test_real_pode.py:429`)는 `ROS_DOMAIN_ID`와 `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`를 설정하지 않아서 건너뛴 ROS 시험이다. 에이전트는 도메인을 설정하고 돌렸다.
