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
- 파라미터: `clean_edge_every`(`common/params.py`, `data/fleet_params.yaml`, 0이면 끔). 11-30에는 기본 1, 12-01부터 기본 0(아래 "12-01 1단계" 절).
- Nav2
  - `pode/pode_nav_config/launch/pode_nav_params.py`의 `with_follow_wall()`.
  - `nav2.launch.py`의 인자 `follow_wall`(기본 false).
  - `params/cleaner_follow_wall.yaml`.
- 시뮬레이션
  - `sim/fleet_gz_sim/launch/gz.launch.py`의 인자 `cleaner_follow_wall`(11-30에는 기본 true, 12-01부터 기본 false). 켜도 `cleaners`에 든 로봇만 바뀐다.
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

12-01부터 두 기본값이 끔이다. 위 명령을 다시 쓰려면 켠 판에 `cleaner_follow_wall:=true`를, 두 판 모두 `clean_edge_every: 1`인 설정 파일(`fleet_params_file:=...`)을 더한다.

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

## 10. Gazebo 확인 결과 (11-30 밤, 집 PC)

집 PC(WSL2 Ubuntu, Jazzy)에서 이 브랜치 `26436707`을 새로 받아 빌드했다(`~/gg_build/cleaner_fw_1130`, 18 packages, `pode_follow_wall` 포함). 7절의 명령을 다음만 바꿔 두 판을 차례로 돌렸다.
- 도메인 57, LOCALHOST. 무인이라 `gui:=false rviz:=none`.
- `fleet_record:=true`를 더했다.
- 결과 폴더는 `/home/pjw/gz_runs/cleaner_fw_1130/{on,off}`, 판마다 25분 상한.
- 켠 판에만 `ros2 param get`과 bag(`on/bag`, 512 MB, costmap·scan·tf 제외)을 남겼다.

실행 스크립트와 판정 스크립트, 작은 표는 `results/2026-11-30/cleaner_fw_gz/`에 있다(`run_all.sh`, `analyze.py`, `on_legs.csv`, `leg_durations.csv`, `ships.csv`, `clean_events.csv`, `on_param_get.txt`). bag과 launch 로그는 WSL에만 있다.

### 판의 끝 상태

| 판 | 걸린 시간 | 끝 | 출고 | 마지막 ORDER_SHIPPED(관제 기록) |
|---|---|---|---|---|
| on(FollowWall 켬) | 1514 s | 25분 상한(timeout 124) | 4/8 | 251.6 s |
| off(`cleaner_follow_wall:=false`) | 1516 s | 25분 상한(timeout 124) | 8/8 | 281.3 s |

- **두 판 모두 시나리오 모니터가 끝나지 않아 `events.csv`가 없다.**
  - 모니터는 주문이 모두 끝나고 **모든 로봇이 주차해야** 끝난다(`outcome._complete`).
  - 청소 로봇은 바퀴를 계속 돌아서 주차하지 않는다. 그래서 판은 시나리오 `timeout_s` 1800 s까지 간다. 25분(1500 s) 상한이 그보다 먼저 왔다.
  - 그래서 판정은 `fleet_record.jsonl`(관제 입출력, 시각은 Gazebo 초), launch 로그, bag으로 했다.
  - 7절의 "판이 끝나면 launch도 끝난다"는 청소 로봇이 있는 판에서는 맞지 않는다. 상한을 1800 s보다 길게 두거나, 판 끝 조건에서 청소 로봇을 빼야 한다.
- **on 판에서는 운반 로봇 pode2가 t = 24.8 s부터 판 끝(1491 s)까지 LOCALIZING에 머물렀다.**
  - 관제는 `WAIT_LOCALIZING`을 냈고, pode2에는 주문이 가지 않았다.
  - bag에는 `/pode2/amcl_pose`가 0개다.
  - pode2에는 FollowWall이 없다(1번). 원인은 확인하지 않았다.
  - 그래서 on 판의 운반 지표는 off 판과 비교할 수 없다.
- **on 판은 t ≈ 283 s부터 상한까지 멈춰 있었다.**
  - pode3는 pode1에게 양보하려고 가장자리에서 후진했다. 11 s 뒤 `CLEAN_HOME`, 5 s 뒤 `CLEAN_STUCK cannot go home to P-1`(두 번째)을 내고 (1.50, 0.12)에 섰다.
  - pode1은 P-3에서 Q2를 기다리다 끝났다(`ZONE_WAIT has waited 60 s for Q2`).
  - pode2가 LOCALIZING인 상태와 겹쳐 생긴 멈춤이라, FollowWall이 원인인지는 이 판으로 가를 수 없다.
- gz sim 메모리: off 판 23:16 경과 때 `gz sim` RSS가 14.4 GB였다(WSL 15.9 GB 중 남은 것 96 MB). 판이 끝나자 15.3 GB가 비었다. 시간에 따른 RSS는 적지 않았고, on 판의 RSS는 재지 않았다. 다음 판은 gz sim RSS를 주기적으로 적어야 한다. 25분 넘게 돌리면 메모리가 모자랄 수 있다.
- 끝난 뒤 남은 gz, ros2 launch, bag 프로세스는 없었다(`ps`로 확인).

### 볼 것 1~8 판정

1. **pode3에만 FollowWall controller가 있다: 통과.**
   - `/pode3/controller_server controller_plugins` = `[FollowPath, FollowPathThrough, FollowPathReverse, FollowPathGoal, FollowPathMPPI, FollowWall]`.
   - pode1과 pode2는 FollowWall이 빠진 다섯 개다(`on_param_get.txt`).
   - 상태 토픽은 `/pode3/FollowWall/state`다.
2. **벽 틈 3 ± 1 cm: 범위 안이지만 목표보다 벽 쪽으로 붙는다.**
   - 기준은 Gazebo 참 자세(`/pode3/sim/truth`)와 몸 발자국으로 잰 실제 틈이다. 월드 벽 안쪽 면은 `site.bounds()`와 같다(0, 1.98 / 0, 0.98). truth와 AMCL의 차이는 중앙값 15 mm다.
   - 벽과 나란히(15° 안), 몸 중심이 벽에서 0.12 m 안인 표본만 셌다:

     | 가장자리 다리 | 표본 | 최소 | 중앙값 | 최대 | 2~4 cm 비율 |
     |---|---|---|---|---|---|
     | edge 0 | 51 | 25.5 mm | 26.1 mm | 32.5 mm | 100% |
     | edge 1 | 52 | 21.6 mm | 22.8 mm | 34.0 mm | 100% |
     | edge 2 | 61 | 23.0 mm | 24.2 mm | 31.7 mm | 100% |

   - `wall_seen`은 가장자리 다리의 84~99%에서 참이었다.
   - `error`(잰 거리 − 지도 기대 거리) 중앙값은 +16.0, +12.7, +9.5 mm였다. 라이다가 벽을 지도보다 멀게 봤다는 뜻이다.
   - `applied_shift`는 중앙값 +15.1, +11.6, +8.1 mm(최대 18 mm)로 벽 쪽에 걸렸다. 실제 틈 중앙값은 목표 30 mm보다 4~7 mm 작았다. 보정이 그 원인으로 보이지만, 끈 판의 틈을 재지 않아 확정하지 않았다.
   - 이 표는 위 조건에 맞는 표본만 센 것이다. edge 2는 양보로 중간에 끊긴 다리다.
   - 시뮬레이션에서도 e가 한쪽(+)으로 치우친다. 실물 bag의 +6~+21 mm 치우침(8절)과 같은 방향이다. 끈 판에는 bag이 없어 보정 없이 실제 틈이 얼마인지는 재지 않았다.
3. **dip 구간 제자리 돌기·흔들림: 한 번 있었다(edge 0).**
   - edge 0 끝의 재연결 점으로 빠지는 자리 (0.727, 0.112), yaw 약 137°에서 생겼다. v = 0인 채로 w가 −0.27~+0.14 rad/s로 바뀌며 약 10 s 섰다(`is_rotating_to_heading` 참 10.9 s).
   - 그동안 FollowWall은 `applied_shift` 17 mm를 계속 걸고 있었다.
   - Nav2 `Failed to make progress`로 follow_path가 중단됐고(pode_fsm `aborted: 105`), 자가 복구 뒤 다시 보내 끝냈다.
   - 그래서 edge 0은 18.5 s 걸렸다(off 판 lap 1의 edge 0은 5.7 s).
   - edge 1(9.6 s, off 7.7~9.0 s)은 제자리 돌기 1.75 s, w 부호 바뀜 2번이었다. edge 2는 제자리 돌기 0 s였다.
   - 원인(dip에서 경로를 옮긴 것과 회전 맞추기가 겹친 것인지)은 확인하지 않았다.
4. **줄 다리: 보정이 0이 아니다. RPP와 같은 길로 가는지는 판정하지 않았다.**
   - lap 1 줄 다리 시간은 대부분 on과 off가 0.5 s 안에서 같다(예: line 1 7.0/7.2 s, line 8 4.5/4.4 s, line 13 8.3/8.2 s).
   - 예외가 있다. line 9는 on 16.5 s, off lap 1 5.1 s다(off lap 2~4는 16.4~16.9 s).
   - 다시 보낸 다리는 마지막으로 보낸 때부터만 쟀다(`analyze.py`). 그래서 이 시간으로 주행이 RPP와 같다고 판정하지는 않는다.
   - 몸 중심이 바깥 벽에서 약 0.2 m(최소 0.195 m) 이상 떨어진 줄에서도 `applied_shift`가 0이 아니었다:

     | 줄 | 0이 아닌 비율 | 최대 |
     |---|---|---|
     | line 2 | 39% | 20 mm |
     | line 4 | 67% | 20 mm |
     | line 7 | 88% | 10 mm |
     | line 8 | 66% | 14 mm |

   - 창(60~120°, 0.3 m) 안의 진열대 면도 "벽"으로 보는 것으로 보인다(지도 점유 칸 기준). "벽에서 먼 줄은 보정 0"은 맞지 않는다.
5. **가장자리 후진: 일부만 확인했다.**
   - `CLEAN_EDGE_BACK` 사건은 두 판 모두 없었다.
   - on 판에서 양보로 가장자리에서 물러나는 같은 EDGE_BACK 다리(`CLEAN_YIELD backs off the edge to (1.488, 0.138)`)가 한 번 있었다. 그동안:
     - FollowWall 상태 메시지는 0개였다(FollowWall을 쓰지 않았다는 쪽을 가리킨다).
     - cmd_vel의 97.7%가 후진이었고 최저 −0.05 m/s였다.
     - 실제 틈은 최소 13.4 mm였다.
     - 끝 자세 (1.497, 0.122)는 목표점에서 1.8 cm였다.
   - FollowPathReverse가 맞는지는 controller id를 녹화하지 않아 직접 확인하지 못했다. 후진 속도와 FollowWall 메시지가 없다는 것으로 미루어 본 것이다.
6. **운반 지표(마지막 ORDER_SHIPPED): on 판은 비교할 수 없다.**
   - off 판은 8/8, 마지막 출고 281.3 s다.
   - on 판은 pode2가 LOCALIZING이라 pode1 혼자 4건(59.7, 121.3, 182.7, 251.6 s)을 냈고, 그 뒤 멈춤에 걸렸다.
   - pode1이 낸 출고 시각만 보면 off 판의 pode1(59.7, 120.0, 179.9, 261.2 s)과 비슷하다.
7. **주차 자리 옆 가장자리 다리가 미뤄지다 포기된다: off 판에서 재현됐다.**
   - lap 2와 3에서 edge 0이 `P-3 is held by pode2`로 세 번 미뤄진 뒤 `CLEAN_LINE_SKIPPED`가 됐다(`CLEAN_EDGE_DONE 3/4 edge legs, skipped [0]`). lap 4는 두 번 미뤄진 뒤 상한에 걸려, 포기까지는 보지 못했다.
   - lap 1은 운반이 끝나기 전이라 4/4였다.
   - on 판은 lap 1의 edge 2에서 멈춤에 걸려 이 장면까지 가지 않았다.
8. **CLEAN_STUCK·벽 접촉·O_IN 근처 멈춤:**
   - **CLEAN_STUCK:** on 판 2번(203.4 s, 283.1 s, 둘 다 `cannot go home to P-1`), off 판 0번.
   - **벽 접촉:** on 판 pode3와 바깥 벽 사이에서는 보지 못했다. 기록된 truth 표본(약 27 Hz)으로 잰 몸–바깥 벽 최소 틈은 13.4 mm(가장자리 후진 중)였다. 진열대, 다른 로봇, off 판은 재지 않았다.
   - **로봇 간 최소 거리(fleet_check):** on 0.141 m, off 0.156 m.
   - **O_IN 0.15 m 안에서 10 s 넘게 선 것:** on 판 pode3이 67.2 s부터 13.6 s(관제가 받은 상태는 MOVING), off 판은 검출 없음.
     - 관제가 받은 상태 표본 사이에서 5 mm 안으로만 움직였으면 선 것으로 셌다. 그래서 아주 천천히 움직인 구간도 섞일 수 있다.

### 남은 것(이번 판에서 새로 나온 것)

- 청소 로봇이 있는 판은 모니터가 1800 s까지 끝나지 않는다. 판정용 판은 상한을 늘리거나 판 끝 조건을 바꿔야 한다.
- edge 0의 dip에서 10 s 멈춘 것과 진열대 옆 줄 다리의 보정은 고칠 거리인지 보아야 한다. 이번에는 코드를 고치지 않았다.
- 시뮬레이션 e가 +10~16 mm로 치우쳐 실제 틈이 목표보다 작다. 지도(1 cm `map_fine`)의 벽 칸 경계와 라이다 잡음 중 어디서 오는지 확인해야 한다.
- on 판의 pode2 LOCALIZING과 그 뒤의 멈춤은 원인을 보지 않았다. on 판을 다시 돌려 재현되는지 봐야 한다(이번에는 메모리 때문에 다시 돌리지 않았다).

## 12-01 1단계: 기본값 끔

브랜치 `feat/cleaner-follow-wall-off-2026-12-01`(이 브랜치 `1c91b63e`에 origin/main `148a51cf`를 merge). main에 넣을 브랜치다.

### 바꾼 것

- `pc/fleet_core/fleet_core/data/fleet_params.yaml`의 `clean_edge_every`를 1에서 0으로, `FleetParams` 코드 기본값도 0으로 바꿨다.
- `clean_edge_every`를 `OPTIONAL`에 넣었다. 이 키가 없는 옛 설정 파일은 0(끔)으로 읽는다. 음수는 그대로 거절한다.
- `sim/fleet_gz_sim/launch/gz.launch.py`의 `cleaner_follow_wall` 기본값을 "false"로 바꾸고 설명을 고쳤다. 실물 launch(`real_pode.launch.py`, `nav2.launch.py`의 `follow_wall`)는 이미 false라 그대로 두었다. `start.sh`는 `CLEANER=1`일 때만 켠다.
- `pode_follow_wall/params/cleaner_follow_wall.yaml`의 켜는 방법 주석을 고쳤다(값은 그대로).

계약: 기본값 그대로면 시뮬레이션과 실물 모두 관제가 가장자리 다리를 보내지 않고, pode3에 FollowWall이 실리지 않아, 주행이 main과 같다. 켜려면 설정 파일에 `clean_edge_every: 1`, 시뮬레이션은 `cleaner_follow_wall:=true`, 실물은 `CLEANER=1 start.sh`다.

### 시험

- 기본값이 켜져 있다고 가정한 시험을 고쳤다.
  - `test_zone_clean_edge.py`: 가장자리 시험은 `clean_edge_every=1`을 넣은 세계로 돈다.
  - `test_world_cleaner.py`: 혼자 판은 켜서 돌고, 운반 셋 판은 기본 끔에서 가장자리 다리가 없음을 본다.
  - `test_launch_wiring.py`: 켠 판은 `cleaner_follow_wall:=true`를 준다.
  - `test_params_validate.py`: OPTIONAL 집합.
- 새 시험: 키 없는 설정 파일 → 0, 기본 yaml과 코드 기본값 → 0, 음수 거절, 2 허용, 시뮬레이션 기본 launch(`cleaners:=pode3`만)에서 어느 로봇에도 FollowWall이 없음, 기본 끔이면 줄 뒤 바로 집으로.

결과(12-01 01:00~02:07, WSL). 브랜치는 `~/gg_build/cleaner_off_1201`(`9ac2d5f3`), 견줄 main은 `~/gg_build/main_444928d6`(가져올 때 origin/main이 이미 `4ecdf59f`로 나아가 있어 그것을 시험)에 각각 `colcon build --base-paths src`로 빌드하고 source했다. 도메인 58, LOCALHOST. 시험은 패키지마다 `python3 -m pytest -q -p no:cacheprovider <폴더>`, fake_robots의 `test_ros_*.py`는 한 파일씩 돌렸다.

| 대상 | 브랜치 `9ac2d5f3` | main `4ecdf59f` |
|---|---|---|
| colcon build | 18 packages finished, exit 0 (63 s) | 18 packages finished, exit 0 (62 s) |
| pc/fleet_core 전체 | 1909 passed, 7 xfailed | 1863 passed, 7 xfailed |
| sim/fake_robots(`test_ros_*` 밖) | 1251 passed, 1 skipped, 30 xfailed | 1249 passed, 1 skipped, 30 xfailed |
| sim/fake_robots `test_ros_*.py` 11파일 | 모두 passed(arm 18, central 25, check_interfaces 3, dock_wait 13, fake_admin 3, monitor 9, pode 62, pode_order 18, pode_realism 7, workcell 31, workcell_rules 21) | 같은 수, 모두 passed |
| sim/fleet_gz_sim(`test_launch_wiring.py` 포함) | 654 passed | 651 passed |
| pode/pode_nav_config | 143 passed | 135 passed |
| tools/test | 368 passed, 2 skipped | 376 passed, 2 skipped |

- 실패는 두 쪽 모두 없다. 수가 다른 것은 브랜치에 더한 시험(가장자리·FollowWall·기본 끔)과, main에 이 브랜치 뒤에 들어온 시험(MPPI, CPU 줄이기 등) 때문이다.
- tools의 2 skipped는 두 쪽 같다.

### 남는 차이(main과 다르지만 기본값에서 주행을 바꾸지 않는 것)

- `CleanPlan`은 늘 `make_plan()`으로 가장자리 경로를 계산한다(끔이어도 계산은 한다).
- 관제 상태 조회에 `edges`, `edges_done`이 더해진다.
- `fleet_gz_sim/package.xml`에 `pode_follow_wall` exec_depend가 있다.
- 줄 데이터(`coverage_v7.yaml`, `coverage_d2.yaml`)는 main과 같고 edges만 더해졌다.
- `tools/cleaner_defer_sweep.py`의 `no_edge`, `d2_no_edge` 조건은 이제 `default`와 같다(가장자리를 켠 조건이 없다).

## 확인 (부모 세션, 12-01 병합)

- 기본값을 끈 곳을 diff로 직접 봤다: `params.py`의 `clean_edge_every: int = 0`과 `OPTIONAL`, `fleet_params.yaml`의 `clean_edge_every: 0`, `gz.launch.py`의 `cleaner_follow_wall` 기본 "false". 실물 `real_pode.launch.py`의 `follow_wall` 기본값도 "false"이고, `start.sh`는 `CLEANER=1`일 때만 켠다.
- main(`4ecdf59f`)에 `--no-ff`로 병합할 때 충돌이 하나 났다. `sim/fleet_gz_sim/fleet_gz_sim/launch_parts.py`의 `pode()` 인자 자리에서, MPPI 병합이 더한 `auto_mppi`와 이 브랜치의 `follow_wall`이 겹쳤다. 둘 다 두었다(`auto_mppi: bool = True, follow_wall: bool = False`). 본문은 두 인자를 따로 쓰므로 자동 병합 그대로다.
- 병합 트리 `fac12b88`를 WSL에서 새로 받아 위와 같은 방법(`colcon build --base-paths src`, 도메인 87, LOCALHOST, `nice -n 15`)으로 빌드하고 시험했다(12-01 02:10~02:48).

| 대상 | 병합 트리 `fac12b88` |
|---|---|
| colcon build | 18 packages finished, exit 0 (63 s) |
| pc/fleet_core 전체 | 1909 passed, 7 xfailed |
| sim/fake_robots(`test_ros_*` 밖) | 1251 passed, 1 skipped, 30 xfailed |
| sim/fake_robots `test_ros_*.py` 11파일 | 모두 passed(arm 18, central 25, check_interfaces 3, dock_wait 13, fake_admin 3, monitor 9, pode 62, pode_order 18, pode_realism 7, workcell 31, workcell_rules 21) |
| sim/fleet_gz_sim | 656 passed |
| pode/pode_nav_config | 143 passed |
| tools/test | 386 passed, 1 warning |

- 실패는 없다. 건너뛴 것은 fake_robots의 1개뿐이고 브랜치 · main과 같다. tools에서는 `test_real_pode.py`의 ROS 시험 2개도 돌았다. 이 시험은 도메인 50~59에서 건너뛰므로(`test_real_pode.py:429`), 위 브랜치 · main 시험(도메인 58)의 2 skipped가 이것이다.
- `pode_follow_wall` gtest는 이번에 돌리지 않았다. 이 병합은 그 패키지의 C++ 코드를 바꾸지 않는다(`params/cleaner_follow_wall.yaml` 주석만).
- 청소 2단계(`feat/cleaner-follow-wall-fix-2026-12-01`)는 사용자 결정대로 브랜치에만 둔다.
- 병합 뒤 Codex 검토(범위 `4ecdf59f..23a6cb16`)에서 두 가지가 나왔다. 둘 다 켰을 때만 해당하고, 기본값(끔)에서는 그 경로를 타지 않는다.
  - 결함: 가장자리 다리가 끝 재연결 점보다 벽 쪽에서 성공으로 끝나면(Nav2 도착 허용치 0.05 m, `EDGE_OFF_M` 0.01 m) `_clean_leg_done`이 `edge_trail`을 지워(`cleaning.py:1332-1334`) 다음 tick의 후진이 빠진다. 그래서 main에서는 켜지 않는다. 고친 판은 2단계 브랜치 `feat/cleaner-follow-wall-fix-2026-12-01`의 `5e6a378f` · `0cc6de96`이다(그 브랜치 보고서 11.4절).
  - 시험 빈틈: 시뮬에서 `auto_mppi`와 `follow_wall`을 함께 켰을 때의 최종 `controller_plugins`를 고정한 시험이 없었다. 동작 결함은 아니다(11-30 켬 판의 `on_param_get.txt`에 FollowPathMPPI와 FollowWall이 함께 있다). 2단계 브랜치에 시험을 더했다.

## 11. 12-01 2단계: 고친 것과 Gazebo 판정 (브랜치 `feat/cleaner-follow-wall-fix-2026-12-01`, main에 넣지 않음)

실물 줄자 확인 전이라 이 브랜치는 main에 넣지 않는다(사용자 결정). 기본값은 1단계와 같이 끔이다.

### 11.1 고친 것

- **판 끝 조건(opt-in):** `gz.launch.py`에 `end_after_clean_laps`(기본 0)를 더했다. 0보다 크면 시나리오 모니터가 청소 로봇(`cleaners`)의 주차 대신 그 로봇의 `CLEAN_LAP_DONE` 수를 기다린다. 주문이 모두 끝나고 운반 로봇이 주차해야 하는 것은 그대로다. 0이면 지금과 같다(`judge.py`, `laps.py`, `outcome.py`, `scenario_monitor_node.py`).
- **줄 구간 보정:** FollowWall이 믿는 벽을 둘로 좁혔다(`wall_geometry.cpp`의 `measureSide`, `isOuterWall`).
  - `outer_wall_only: true`: 지도에서 그 벽 뒤(로봇 반대쪽)로 지도 끝까지 다른 점유 칸이 없는 벽만 믿는다. 진열대 면은 뒤에 통로와 바깥 벽이 있어 빠진다.
  - `max_expected_dist: 0.15`: 지도 기대 거리가 0.15 m보다 먼 벽은 믿지 않는다. 가장자리 다리의 기대 거리는 약 0.10 m(11-30 bag 중앙값 0.096~0.107 m)이고, 바깥 벽에서 0.2 m 넘게 떨어진 줄은 0.15 m 밖이다.
  - 고른 까닭: 11-30 bag에서 줄 다리가 본 벽의 기대 거리(0.08~0.24 m)와 가장자리 다리의 기대 거리(0.07~0.14 m)가 겹쳐서, 거리만으로는 진열대 면을 가를 수 없었다. "가장자리 다리에서만 FollowWall"은 관제가 다리마다 controller를 고르게 해야 해서 MoveTo 액션(계약)을 바꿔야 한다. 지도만 보는 두 조건은 플러그인 안에서 끝나고 파라미터로 끌 수 있다.
- **dip 제자리 돌기:** 원인을 11-30 켠 판 bag으로 찾았다.
  - edge 0 끝에서 AMCL 자세와 원래 경로 끝의 거리는 0.053 m였다. controller_server의 goal checker(xy 0.05 m)는 도착으로 보지 않았다.
  - 그런데 FollowWall이 경로 끝까지 옮긴(17 mm) 경로에서, 품은 RPP가 본 끝은 몸 앞 0.040 m였다. RPP는 끝이 `goal_dist_tol`(0.05 m) 안이라 제자리에서 끝 방향 맞추기만 했다(v = 0, `is_rotating_to_heading` 참).
  - 그래서 앞으로 가지 않고 끝 방향 근처에서 w 부호만 바꾸다 10 s 뒤 `Failed to make progress`가 났다.
  - 고친 것: `shiftPath`가 경로 끝 앞 `shift_taper_length`(0.2 m) 동안 옮김을 줄여 끝점은 옮기지 않는다. RPP와 goal checker가 같은 끝을 본다.
- **deploy.sh:** `pode/pode_follow_wall`도 복사한다(실행하지 않았다).

### 11.2 판정 기준 (판을 돌리기 전에 적음, 결과를 본 뒤 바꾸지 않음)

판: v7, `scenario:=gz_v7`, `cleaners:=pode3`, headless, `end_after_clean_laps:=1`. 설정 파일은 기본 파일에서 `clean_edge_every: 1`만 바꾼 사본이다. 켬은 `cleaner_follow_wall:=true`, 끔은 `cleaner_follow_wall:=false`(가장자리 바퀴는 같고 FollowWall만 다름). 짝 3개를 켬, 끔, 끔, 켬, 켬, 끔 순서로 돈다. 모든 판에 bag을 남긴다.

| # | 기준 | 잴 것 |
|---|---|---|
| 1 | CLEAN_STUCK 합계: 켬 ≤ 끔 | 세 판 합계, `fleet_record.jsonl`의 사건 |
| 2 | 가장자리 다리 몸–벽 틈 2~4 cm 비율 ≥ 90 % (켬 판) | 참 자세(`/pode3/sim/truth`)와 몸 발자국, 벽과 15° 안으로 나란하고 몸 중심이 벽에서 0.12 m 안인 표본 |
| 3 | 바깥 벽에서 0.2 m 넘게 떨어진 줄에서 `applied_shift ≠ 0` 표본 ≤ 5 % (켬 판) | 줄 다리 동안의 `/pode3/FollowWall/state`, 몸 중심(참 자세)–바깥 벽 > 0.2 m |
| 4 | 가장자리 다리마다 제자리 돌기 ≤ 3 s (켬 판) | `/pode3/cmd_vel`에서 \|v\| < 0.01 m/s이고 \|w\| > 0.01 rad/s인 시간 |
| 5 | 바깥 벽·진열대와 접촉 없음 (모든 판) | 참 자세 몸 발자국과 바깥 벽, `sim_shelves` 사각형의 최소 틈 > 0 mm |
| 6 | 짝마다 출고 수: 켬 ≥ 끔 − 1 | `ORDER_SHIPPED` 수 |

- 4번의 w 문턱은 제안(analyze.py의 0.3 rad/s)보다 낮췄다. 11-30 dip의 제자리 돌기는 w가 −0.27~+0.14 rad/s라 0.3 문턱으로는 잡히지 않는다. 문턱을 낮추면 더 많이 세므로 기준은 엄격해진다.
- 판마다 끝 방식(모니터 끝, 시간 상한, 메모리 멈춤), LOCALIZING이 30 s 넘게 간 로봇, gz sim RSS 최대를 적는다.
- 판 상한은 15분이다. 메모리(MemAvailable)가 1500 MB 밑이면 그 판을 멈추고 적는다. 06:30 뒤에는 새 판을 시작하지 않는다.

### 11.3 Gazebo 결과 (12-01 02:14~02:52, 집 PC WSL, 도메인 57)

- 판을 돌린 코드: 브랜치 `e14aa846`(빌드 `~/gg_build/cleaner_fix_1201`). 뒤의 `b4c04b70`(deploy 시험의 가짜 저장소)과 `5e6a378f`(11.4의 가장자리 다리 마치기)는 판 뒤에 넣었고, 판을 다시 돌리지 않았다.
- 판 폴더: WSL `/home/pjw/gz_runs/cleaner_fix_1201/{1_on,2_off,3_off,4_on,5_on,6_off}`(bag 포함, 저장소에는 넣지 않음). 판마다 `analyze.py`가 낸 한 줄은 `results/2026-12-01/cleaner_fix_gz/analysis.jsonl`.
- 여섯 판 모두 모니터가 끝냈다(`scenario PASS`, 출고 8/8, 319~328 s). 시간 상한·메모리 멈춤 없음. MemAvailable 최저 10134 MB, gz sim RSS 최대 3659 MB, LOCALIZING 30 s 넘은 로봇 없음.
- 모든 판의 `launch exit 1`은 주행 결과가 아니다. 모니터가 끝낸 뒤 launch가 끄는 동안 nav2 container와 gz server가 SIGINT·SIGTERM에 5 s·10 s 안에 안 꺼져 SIGKILL을 받고, 마지막에 `Caught exception in launch: Cannot shutdown a ROS adapter that is not running`으로 끝난다(`6_off/launch.log`).

| 판 | CLEAN_STUCK | 출고 | 가장자리 틈 2~4 cm 비율 (p0/p50/p100 mm) | 먼 줄 shift ≠ 0 | 가장자리 다리 제자리 돌기 최대 | 최소 틈 바깥 벽 / 진열대 |
|---|---|---|---|---|---|---|
| 1_on | 0 | 8 | 100 % (22.9/25.6/39.0) | 5.48 % (1971 표본) | 1.75 s | 21.0 / 45.6 mm |
| 2_off | 0 | 8 | 40.2 % (34.2/41.1/60.4) | — | 1.65 s | 19.6 / 35.5 mm |
| 3_off | 0 | 8 | 41.5 % (13.5/37.8/57.8) | — | 1.50 s | 13.5 / 35.7 mm |
| 4_on | 0 | 8 | 99.1 % (21.5/26.3/41.9) | 3.85 % (1894 표본) | 2.20 s | 15.7 / 25.4 mm |
| 5_on | 0 | 8 | 85.6 % (11.7/26.4/41.0) | 5.15 % (1921 표본) | 1.75 s | 11.7 / 25.9 mm |
| 6_off | 0 | 8 | 69.2 % (22.3/35.9/58.4) | — | 1.50 s | 16.0 / 43.1 mm |

11.2 기준 판정:

| # | 기준 | 결과 | 판정 |
|---|---|---|---|
| 1 | CLEAN_STUCK 켬 ≤ 끔 | 켬 0, 끔 0 | 통과 |
| 2 | 가장자리 틈 2~4 cm ≥ 90 % (켬 판 모두) | 100 %, 99.1 %, 85.6 % | **미달** (5_on) |
| 3 | 먼 줄 shift ≠ 0 ≤ 5 % (켬 판 모두) | 5.48 %, 3.85 %, 5.15 % | **미달** (1_on, 5_on) |
| 4 | 가장자리 다리 제자리 돌기 ≤ 3 s | 켬 최대 2.20 s | 통과 |
| 5 | 접촉 없음 (모든 판) | 바깥 벽 최소 11.7 mm, 진열대 최소 25.4 mm | 통과 |
| 6 | 짝마다 출고 켬 ≥ 끔 − 1 | 8 대 8 세 짝 | 통과 |

- 2·3번이 미달이라 이 브랜치의 FollowWall은 11.2 기준을 다 채우지 못했다. 기준은 결과를 본 뒤 바꾸지 않았다.
- 2번: 켬은 끔(40~69 %)보다 2~4 cm 비율이 높다. 5_on은 아래쪽 꼬리(p0 11.7 mm)가 끌어내렸다. 어느 다리, 어느 구간인지는 아직 나누어 보지 않았다.
- 3번: 바깥 벽만 보기와 `max_expected_dist` 0.15로 11-30보다 줄었지만, 먼 줄 표본의 4~5 %에서 여전히 shift가 0이 아니다. 어떤 벽을 잡았는지는 아직 보지 않았다.
- 4번: 11-30의 dip 제자리 돌기는 사라졌다. 남은 1.5~2.2 s 돌기는 끔 판에도 같은 크기로 있어(edge 1에서 가장 김) FollowWall 탓이 아니다.
- 6_off의 edge 1은 두 번 보냈다(`CLEAN_SENT edge 1`이 두 번, 두 번째는 쥔 지점이 `GAP_S`, `Q2`로 줄어듦). 그래서 분석에 다리가 둘로 나뉘어 나온다. 다시 보낸 까닭은 보지 않았다.

### 11.4 판 뒤에 더한 것 (`5e6a378f`, Gazebo로 확인하지 않음)

- 벽 쪽에서 끝난 가장자리 다리(`pc/fleet_core/fleet_core/traffic/zone/cleaning.py`). 전에는 EDGE 다리가 도착 허용치(0.15 m) 안에서 성공하면, 가장자리 선 위(`on_edge`)에 서 있어도 다리를 끝낸 것으로 세고 `edge_trail`을 지웠다. 그러면 다음 tick에 물러나기를 하지 않고, 다음 다리가 선 위에서 돌거나 다시 이어 붙었다(계획 6-1 위반).
- 고친 것: 그 경우 다리를 아직 세지 않고(`job.edge_end`), 다음 tick에 지금 자리에서 남은 계획 경로(둥글린 dip, 끝 재연결 점 `trail[-1]`)를 따라 짧은 앞 다리(target `clean_edge_end`)를 보낸다. 그 다리가 끝나야 다리를 끝낸 것으로 센다.
- 이렇게 고른 까닭:
  - 다리 방향 그대로 앞으로 가므로 선 위에서 돌지 않는다.
  - 가장자리 전체를 되짚는 후진보다 짧다(남은 거리는 0.15 m 안).
  - 재연결 점까지 곧게 가는 지름길(2점)은 쓸기 검사(`edge_clear`)에 걸린다. v7 다리 0, 1, 3은 모퉁이 2~6 cm 안에서 걸렸다. 그래서 계획 경로의 남은 꼭짓점을 그대로 쓴다.
- 쓸기 검사나 쥐기에 걸리면(모퉁이 약 1 cm 안) 전처럼 지나온 선을 거꾸로 물러나고, 물러나기가 끝나면 다리를 끝낸 것으로 센다.
- 마치는 다리가 실패하거나, 비키느라 거둬지거나, BLOCKED로 거둬지거나, 성공했지만 아직 선 위에 서 있으면, 다리를 다시 돌지 않고 한 번만 센 뒤 물러난다. 마치는 다리를 보내기 전에 이미 선 밖이면 그대로 끝낸 것으로 센다. 바퀴를 새로 시작하면 `edge_end`를 지운다. (뒤 넷은 Codex 검토 1차에서 나온 것을 고친 것.)
- 시험(`pc/fleet_core/test/test_zone_clean_edge.py` 끝의 일곱): 앞으로 마치기, 모퉁이에서 물러나기, 비킬 때 한 번만 세기, 마치는 다리 실패, 마치는 다리도 선 위에서 끝남, 마치는 다리가 BLOCKED, 보내기 전에 선 밖. 실패 시험을 먼저 쓰고 고쳤다.
- Codex가 함께 지적했지만 고치지 않은 것: 마치는 다리 중 heartbeat가 끊긴 뒤나 대신 보낸 물러나기가 실패한 뒤, 다음 시도는 다시 앞으로 마치기부터 한다. 앞으로 마치기가 먼저이고 물러나기는 대신 쓰는 길이라 의도한 순서다. `EDGE_BACK`이 재연결 점 0.15 m 안이지만 선 위에서 성공하면 지나온 선을 지우는 것은 이번에 바꾸지 않은 원래 동작이다.
- 시뮬 파일에 FollowWall을 얹어도 `FollowPathMPPI`와 `FollowWall`이 둘 다 `controller_plugins`에 남는지 보는 시험(`sim/fleet_gz_sim/test/test_sim_nav_params.py` 끝). 이 시험은 코드를 바꾸지 않고 처음부터 통과했다(빈 곳을 메운 시험).

### 11.5 816ae729로 다시 돌린 Gazebo 판 (12-01 08:42~09:21, 집 PC WSL, 도메인 57)

- 판을 돌린 코드: `816ae729`(11.4의 `5e6a378f`, `0cc6de96` 포함). 빌드 `~/gg_build/cleaner_fix_1201b`. 판 방법·순서·상한·bag 토픽·판정 기준(11.2)은 11.3과 같다. 바꾼 것은 빌드·판 폴더·done 파일 이름, 06:30 조건 삭제(낮에 돌림), `~/.fleet_manager_tests.lock` 잡기뿐이다(`results/2026-12-01/cleaner_fix_gz2/run_all.sh`).
- 판 폴더: WSL `/home/pjw/gz_runs/cleaner_fix_1201b/{1_on,2_off,3_off,4_on,5_on,6_off}`(bag 포함, 저장소에 넣지 않음). 판정 숫자는 11.3과 같은 `cleaner_fix_gz/analyze.py`로 낸 `cleaner_fix_gz2/analysis.jsonl`이다.
- 여섯 판 모두 모니터가 끝냈다(`scenario PASS`, 출고 8/8, 350~361 s). 시간 상한·메모리 멈춤 없음. MemAvailable 최저 9764 MB, gz sim RSS 최대 3740 MB, LOCALIZING 30 s 넘은 로봇 없음. `launch exit 1`은 11.3과 같은 종료 방식이다.

| 판 | CLEAN_STUCK | 출고 | 가장자리 틈 2~4 cm 비율 (p0/p50/p100 mm) | 먼 줄 shift ≠ 0 | 가장자리 다리 제자리 돌기 최대 | 최소 틈 바깥 벽 / 진열대 |
|---|---|---|---|---|---|---|
| 1_on | 0 | 8 | 99.5 % (22.6/26.9/40.2) | 6.11 % (1932 표본) | 2.50 s | 1.7 / 39.0 mm |
| 2_off | 0 | 8 | 62.6 % (24.0/38.4/58.2) | — | 3.00 s | **−2.1** / 34.0 mm |
| 3_off | 0 | 8 | 46.9 % (20.7/41.5/59.6) | — | 2.90 s | **−2.3** / 36.6 mm |
| 4_on | 0 | 8 | 100 % (22.6/25.2/37.8) | 5.22 % (1916 표본) | 2.50 s | **−4.1** / 43.1 mm |
| 5_on | 0 | 8 | 100 % (22.2/27.6/39.0) | 4.44 % (1935 표본) | 2.55 s | **−2.1** / 35.0 mm |
| 6_off | 0 | 8 | 53.4 % (19.6/38.9/59.8) | — | 3.05 s | **−2.2** / 36.8 mm |

11.2 기준 판정:

| # | 기준 | 결과 | 판정 |
|---|---|---|---|
| 1 | CLEAN_STUCK 켬 ≤ 끔 | 켬 0, 끔 0 | 통과 |
| 2 | 가장자리 틈 2~4 cm ≥ 90 % (켬 판 모두) | 99.5 %, 100 %, 100 % | 통과 |
| 3 | 먼 줄 shift ≠ 0 ≤ 5 % (켬 판 모두) | 6.11 %, 5.22 %, 4.44 % | **미달** (1_on, 4_on) |
| 4 | 가장자리 다리 제자리 돌기 ≤ 3 s (켬 판) | 켬 최대 2.55 s | 통과 |
| 5 | 접촉 없음 (모든 판) | 바깥 벽 최소 −4.1 mm (6판 중 5판이 0 밑), 진열대 최소 34.0 mm | **미달** |
| 6 | 짝마다 출고 켬 ≥ 끔 − 1 | 8 대 8 세 짝 | 통과 |

- 4번: 끔 판(3.00, 3.05 s)은 3 s를 넘지만 기준은 켬 판만 본다. 가장 긴 돌기는 12-01과 달리 edge 3에서 나왔다(켬 2.50~2.55 s, 12-01 켬은 0.65~1.2 s). 까닭은 보지 않았다.

#### 11.5.1 가장자리 마치는 다리(`5e6a378f`) 셈

`fleet_record.jsonl`의 pode3 사건과 MoveCmd·RetreatCmd에서 셌다(`cause.py`의 `edge_end`, 결과 `cause_1201b.jsonl`):

| 판 | `clean_edge_end` 보냄 | `CLEAN_EDGE_BACK`(물러나기) | 두 번 센 다리 | 가장자리 다리 끝 |
|---|---|---|---|---|
| 1_on | 1 (edge 1) | 1 (edge 2) | 없음 | 4/4 |
| 2_off | 1 (edge 1) | 1 (edge 2) | 없음 | 4/4 |
| 3_off | 1 (edge 1) | 1 (edge 2) | 없음 | 4/4 |
| 4_on | 1 (edge 1) | 1 (edge 2) | 없음 | 4/4 |
| 5_on | 0 | 1 (edge 2) | 없음 | 4/4 |
| 6_off | 0 | 1 (edge 2) | 없음 | 4/4 |

- 12-01 판(`e14aa846`)에서는 둘 다 0이었다(`cause_1201.jsonl`).
- edge 1의 `clean_edge_end` 넷은 모두 (1.435~1.439, 0.101~0.103)에서 재연결 점 (1.4875, 0.1375)까지 가는 2점 경로였고, 0.2 s 뒤 `CLEAN_EDGE_LEG_DONE`으로 끝났다. 실제로 그 자리까지 움직였는지는 보지 않았다.
- edge 2는 여섯 판 모두 끝 재연결 점 (1.8625, 0.2875)에서 4~5 cm 모자란 동쪽 벽 선 위 (1.890~1.899, 0.237~0.257)에서 성공으로 끝났다. 앞으로 마치기는 `the way to the join point does not pass the sweep`으로 거절됐다. 대신 물러나기(RetreatCmd, 0.57~0.59 m, 0.05 m/s)가 동쪽 벽을 거꾸로 내려와 남동 모퉁이 (1.894, 0.086)를 돌고, 남쪽 벽을 따라 (1.4875, 0.1375)까지 갔다. 물러나기가 끝난 뒤 edge 2를 한 번 셌다.
- 앞으로 마치기가 거절된 까닭(`edge2_finish_check.py`, 결과 `edge2_finish_check.txt`): 멈춘 자리에서 남은 계획 경로는 재연결 점 하나뿐이다. 그래서 마치는 다리가 2점 지름길이 된다. `coverage.edge_clear`는 첫 자세가 이미 그 선분 방향(123~137°)으로 돌아 있다고 보고, 양옆으로 2 cm 넓힌 발자국을 검사한다. 그 발자국이 동쪽 벽을 2.9~13.4 mm 넘는다. 여섯 판 모두 같다.

#### 11.5.2 기준 5 미달: 물러나기 중 남쪽 벽 접촉 (`5e6a378f`에서 새로 생김)

- 참 자세에서 바깥 벽과의 몸 틈이 5 mm 밑인 표본은 여섯 판 모두 edge 2 뒤 `clean_edge_back` 다리 안에만 있다(`cause.py`의 `wall_contacts_lt5mm`).
  - 자리: 남동 모퉁이 바로 서쪽 (1.794~1.863, 0.056~0.082).
  - 자세와 길이: yaw 8~56°, 판마다 2.6~3.6 s.
  - 최소 틈: 1_on 1.7, 2_off −2.1, 3_off −2.3, 4_on −4.1, 5_on −2.1, 6_off −2.2 mm.
- 켬 판과 끔 판 모두에서 생기므로 FollowWall 탓이 아니다. 12-01 판에는 5 mm 밑 표본이 하나도 없었다. 그때는 edge 2가 선 위에서 끝나도 그대로 끝낸 것으로 셌고 물러나지 않았다.
- [수로 확인] 몸 중심이 가장자리 선(벽에서 0.086 m)보다 4~30 mm 벽 쪽(y 0.056~0.082)에 있을 때 닿았다.
- [추측] 거꾸로 가는 controller가 90° 모퉁이 꼭짓점을 돌면서 남쪽 벽 쪽으로 나간다. 물러나기 경로는 가장자리 다리를 거꾸로 따라가며 모퉁이를 둥글리지 않는다.
- v7 edge 2에서는 `5e6a378f`의 대신 쓰는 길(물러나기)이 여섯 판 모두 쓰였다. 쓰일 때마다 벽에 닿거나(5판) 1.7 mm까지 다가갔다(1판). 코드는 고치지 않았다.

#### 11.5.3 기준 2 원인 나누기 (12-01 판과 이번 판의 bag)

`cause.py`의 `c2`는 analyze.py와 같은 표본(벽과 15° 안, 몸 중심–벽 < 0.12 m)을 다리와 구간으로 나눴다. 구간은 그 다리 MoveCmd 경로에서 선 위 꼭짓점(벽에서 0.086 m)만 이은 선을 따라 정했다.

- dip: 첫·끝 꼭짓점에서 0.08 m(`edge_dip_m`) 안
- 모퉁이: 45° 넘게 꺾이는 꼭짓점에서 0.15 m 안
- 곧은 벽: 나머지

결과:

- 12-01 5_on의 2~4 cm 밖 31표본 중 29표본은 edge 2 끝 dip에 있다. 동쪽 벽을 따라 올라가 재연결 점으로 꺾이는 곳으로, (1.906~1.910, 0.164~0.216), yaw 76~104°, 틈 11.7~14.2 mm다. 나머지 2표본은 edge 2 시작 dip(남쪽 벽, 40.1~41.0 mm)이다. 곧은 벽 71표본과 모퉁이 53표본은 모두 2~4 cm 안이다.
- 그 29표본에서 [수로 확인] 다음을 봤다.
  - 몸 중심은 경로에서 최대 15.7 mm 벽 쪽으로 떨어져 있었다.
  - AMCL x는 참 자세보다 14.5~16.3 mm 동쪽(벽 쪽)이었다.
  - FollowWall `applied_shift`는 12표본에서 0이 아니었다(최대 약 10 mm, 벽 쪽).
  - FollowWall 기대 거리는 0.057~0.073 m, 잰 거리는 0.070~0.075 m였다. 라이다는 참 거리를 맞게 쟀고, AMCL이 벽 쪽으로 치우쳤다.
- 같은 자리의 낮은 틈은 끔 판에도 있다: 12-01 3_off 30표본(같은 edge 2 끝 dip, 동쪽 벽), 이번 6_off 10표본. 그래서 FollowWall만의 탓은 아니다.
- [추측] 남동 모퉁이를 돈 바로 뒤의 짧은 직선과 dip에서 모퉁이 넘침이 다 줄기 전에 AMCL 치우침이 겹친다.
- 이번 켬 판 셋에서는 이 자리 표본이 2~4 cm 밖으로 나가지 않았다. edge 2가 그 전(y 0.24~0.26)에 끝나고 물러났기 때문일 수 있지만, 판 수가 적어 가르지 못했다.
- 끔 판의 2~4 cm 밖 표본은 거의 다 4 cm 넘는 쪽(벽에서 먼 쪽)이다. edge 2 남쪽 벽의 dip·곧은 벽·모퉁이 구간 모두와 edge 3에 있다.

#### 11.5.4 기준 3 원인 나누기 (12-01 판과 이번 판의 bag)

`cause.py`의 `c3`는 먼 줄 표본 중 `applied_shift ≠ 0`인 것마다 FollowWall이 맞춘 직선(`line_start`·`line_end`, 몸 기준)의 가운데를 참 자세로 세계 좌표에 옮긴 뒤, 가장 가까운 것을 찾았다.

| 묶음 | shift ≠ 0 표본 | 가운데 진열대 둘(x 0.704~1.014, 1.264~1.574, y 0.364~0.404) | 남쪽 칸막이(x 0.24, 0.50) | 북쪽 진열대 | 바깥 벽 |
|---|---|---|---|---|---|
| 12-01 켬 판 셋 | 280 | 273 | 6 | 1 | 0 |
| 이번 켬 판 셋 | 304 | 302 | 2 | 0 | 0 |

- [수로 확인] 바깥 벽을 잡아서 생긴 표본은 0이다. 먼 줄의 shift는 모두 진열대 면이나 칸막이를 바깥 벽으로 잘못 믿어서 생겼다. 기대 거리가 0.02~0.14 m에 퍼져 있어 `max_expected_dist` 0.15로는 걸러지지 않는다.
- [흉내] 그 표본마다 참 자세의 몸 중심에서, 잰 직선(`line_start`·`line_end`)의 법선 쪽으로 광선 하나를 쏘아 `sim_shelves`와 견줬다. 12-01 280표본 중 276, 이번 304표본 중 286에서 그 광선은 어떤 진열대에도 닿지 않고 바깥 벽까지 간다. 실제 `isOuterWall`은 AMCL 자세에서 지도 기대 직선의 법선 쪽으로 `map_fine` 칸을 보므로, 이 흉내는 시작점·방향·지도가 다르다.
- 그때 몸 중심 x는 대부분 두 진열대 사이 틈(1.014~1.264: 12-01 210표본, 이번 249표본)이나 진열대 서쪽 끝 바깥(x < 0.704)에 있다.
- [추측, 위 흉내로 뒷받침되나 실제 지도·기대 법선으로 재현하지 않음] 결함은 `wall_geometry.cpp`의 `isOuterWall`이다. 이 함수는 몸 중심에서 지도 벽 법선 쪽으로 쏜 광선 하나로 "그 벽 뒤에 다른 점유 칸이 없는가"를 본다. 옆 창(60~120°, 0.3 m)은 진열대 끝 부분을 보는데 광선은 진열대 끝 옆으로 빠지는 자리에서, 진열대 면이 바깥 벽으로 통과된다. 보고만 하고 고치지 않았다.
- [추측] 광선이 진열대에 닿는 나머지 표본(12-01 4, 이번 18)은 AMCL 자세와 지도 칸이 참 자세·`sim_shelves`와 달라 흉내가 어긋난 것이다.

#### 11.5.5 정리

- 이 브랜치(`816ae729`)는 11.2 기준 중 3과 5를 채우지 못했다. 2는 이번 켬 판 셋에서 채웠다.
- 3은 12-01과 같이 먼 줄 shift가 모두 진열대·칸막이 면에서 생긴다(수로 확인). 그 면을 통과시키는 것은 `isOuterWall`의 광선 하나로 본다(추측, 흉내로 뒷받침).
- 5는 `5e6a378f`의 대신 쓰는 물러나기가 v7 edge 2에서 늘 쓰이면서 새로 생겼다. 앞으로 마치기가 거절되는 것은 `edge_clear`가 2점 지름길의 첫 자세를 선분 방향으로 돌린 넓힌 발자국으로 검사하기 때문이다.
- 결과 파일(`results/2026-12-01/cleaner_fix_gz2/`): `run_all.sh`, `analysis.jsonl`, `cause.py`, `cause_1201.jsonl`(12-01 판), `cause_1201b.jsonl`(이번 판), `edge2_finish_check.py`, `edge2_finish_check.txt`.

### 11.6 기준 3 원인 재현(실제 isOuterWall)

11.5.4의 추측을 실제 C++ 함수(`wall_geometry.cpp`의 `expectedPoints`·`fitLine`·`isOuterWall`·`raycast`를 그대로 함께 컴파일)와 실제 `map_fine`(`sim/fleet_gz_sim/maps/arena_v7_fine.yaml`, `nav2_map_server`의 `loadMapFromYaml`로 읽음)으로 재현한다. 플러그인 코드는 바꾸지 않는다. 도구는 `results/2026-12-01/cleaner_c3_repro/`.

#### 11.6.1 재현 기준 (도구를 돌리기 전에 적음, 결과를 본 뒤 바꾸지 않음)

- 표본: `cause.py`의 `c3`가 고른 것(줄 다리, 참 자세 몸 중심–바깥 벽 > 0.2 m, `applied_shift ≠ 0`). 12-01 켬 판 셋(280)과 이번 켬 판 셋(304). 끔 판은 FollowWall이 없어 표본이 없다.
- 자세: 플러그인은 bag에 없는 TF 자세(AMCL map→odom + odom)를 쓴다. 그래서 그 표본 시각 바로 앞의 `/pode3/amcl_pose`에, 그 AMCL 시각부터 표본 시각까지 참 자세가 움직인 양을 더한 자세를 쓴다(header 시각 기준).
- 기대 법선: bag에 scan이 없다. 그래서 방향은 Gazebo 라이다(640빔, −π~π) 빔 가운데 기록된 잰 직선(`line_start`–`line_end`, 몸 기준)을 비추는 방향으로 하고, 플러그인과 같은 파라미터(`params/cleaner_follow_wall.yaml`)로 `expectedPoints` → `fitLine`을 불러 기대 직선을 구한다. 법선은 플러그인처럼 `yaw + atan2(ny, nx)`.
- 재현 검증: 재현한 기대 직선이 맞춰지고(`ok`) 기대 거리가 기록된 `expected_dist`와 5 mm 안인 표본을 "검증된 표본"이라 한다. 묶음마다 검증된 표본이 80 % 밑이면 재현이 모자란 것으로 보고 판정하지 않는다.
- 판정 비율 R(묶음마다, 검증된 표본 중): 실제 `isOuterWall`이 참이고, 같은 자세·방향의 `raycast`가 처음 닿는 점유 칸이 바깥 벽(`site.bounds()` 밖 또는 2 cm 안)이며, 재현 기대 직선 가운데가 진열대·칸막이(`sim_shelves`)에서 3 cm 안인 표본의 비율.
- 판정: 두 묶음 모두 R ≥ 80 %면 "원인 확인", 한 묶음이라도 R < 50 %면 "원인 아님", 그 밖은 "일부만 설명"(남는 표본을 따로 나눈다).

#### 11.6.2 결과

판정: **11.6.1 기준으로는 판정하지 않는다.** 검증된 표본이 12-01 묶음 209/280(74.6 %), 이번 묶음 229/304(75.3 %)로, 미리 정한 80 %에 못 미친다. 기준은 결과를 본 뒤 바꾸지 않았다. 다만 검증된 표본 안의 R은 97.6 %, 98.7 %이고, 검증하지 않은 표본까지 넣어도 같은 꼴이 95 % 넘게 나온다(아래).

- 표본 수는 `cause.py`의 `c3`와 같다: 12-01 108 + 73 + 99 = 280, 이번 118 + 100 + 86 = 304. 끔 판 여섯은 FollowWall 상태가 없어 표본이 0이다.
- 지도와 플러그인 코드는 두 묶음을 돌린 `e14aa846` 이후 바뀌지 않았다(`git log e14aa846..HEAD -- sim/fleet_gz_sim/maps/arena_v7_fine.* pode/pode_follow_wall/src pode/pode_follow_wall/params`가 비어 있음).

자세 ctrl(AMCL + 참 자세 이동, 11.6.1의 자세):

| 묶음 | 표본 | 검증된 표본 | 그중 실제 `isOuterWall` 참 | 그중 광선이 바깥 벽에 처음 닿고 기대 직선이 진열대 면(R) | 광선이 진열대에 닿음 | 참고: 검증 안 한 것까지 같은 꼴 |
|---|---|---|---|---|---|---|
| 12-01 | 280 | 209 (74.6 %) | 204 | 204 (97.6 %) | 5 | 267/280 (95.4 %) |
| 이번 | 304 | 229 (75.3 %) | 226 | 226 (98.7 %) | 3 | 295/304 (97.0 %) |

- 판별(검증된 표본 중 R에 든 것 / 검증된 표본): 12-01 1_on 86/86, 4_on 54/58, 5_on 64/65. 이번 1_on 109/109, 4_on 71/71, 5_on 46/49.
- 기대 직선이 가리킨 지형(검증된 표본): 모두 가운데 진열대 둘이다(12-01 서쪽 162, 동쪽 46, 북쪽 1; 이번 서쪽 116, 동쪽 113). 바깥 벽과 칸막이는 0이다. 11.5.4의 칸막이 6·2표본은 검증된 표본에 들지 않았다.
- 몸 중심 x(참 자세, R에 든 것): 12-01 두 진열대 사이 틈 162, 서쪽 진열대 서쪽 끝 바깥(x < 0.704) 41, 동쪽 끝 바깥 1. 이번 틈 196, 서쪽 끝 바깥 19, 서쪽 진열대 옆 8, 동쪽 끝 바깥 3.
- 11.5.4 흉내와 나란히: 흉내는 "광선이 진열대에 닿지 않음" 12-01 276/280, 이번 286/304. 실제 함수 재현은 위 표대로 267/280, 295/304(검증 안 한 것까지), 검증된 것만 204/209, 226/229.
- 자세를 바꿔도 같은 꼴이다(두 묶음 합, 검증된 표본 중 R): AMCL 메시지 그대로 335/344(97.4 %, 검증 58.9 %), 참 자세 400/408(98.0 %, 검증 69.9 %).

검증이 80 %에 못 미친 까닭(검증 안 된 146표본, ctrl):

- 142표본은 기대 직선이 맞춰졌지만 기대 거리 차가 5 mm를 넘었다. 차의 중앙값 6.9 mm, 3사분위 8.8 mm, 최대 39.1 mm다. 4표본은 재현에서 기대 직선이 맞춰지지 않았다.
- 그 146표본 중 132표본도 실제 `isOuterWall` 참, 광선이 바깥 벽에 처음 닿음, 기대 직선이 진열대 면이었다.
- [추측] 재현은 scan 대신 기록된 잰 선분 위 빔 방향만 쓴다. 실제 창에는 라이다 잡음(σ 0.02 m)으로 0.3 m 경계를 오가는 점과 선분 밖 점(진열대 끝면 등)도 들어간다. 자세도 bag에 없는 TF 대신 근사다. 그래서 기대 직선이 몇 mm 달라진다.

#### 11.6.3 다른 설명이 남는가

- [확정, 코드] 실제 플러그인에서 `isOuterWall`이 거짓이면 보정이 걸릴 수 없다. `outer_wall_only: true`이면 `measureSide`가 `valid`를 `isOuterWall` 값으로 바꾸고(`wall_geometry.cpp:287-290`), `valid`가 거짓이면 `updateCorrection`이 0을 돌려준다(`follow_wall.cpp:277-279`). 그래서 shift ≠ 0인 표본은 모두 플러그인 안에서 `isOuterWall` 참, 각도·오차·`max_expected_dist` 검사 통과였다. 다른 검사를 지나 걸린 길은 없다.
- 재현에서 ctrl 자세로 `isOuterWall`이 거짓인 표본은 22개(두 묶음 합)다.
  - 18개는 광선이 진열대에 닿았다. 몸 중심이 진열대 끝 바로 옆이다: x 0.705~0.719(서쪽 진열대 서쪽 끝 0.704), 1.013(서쪽 진열대 동쪽 끝 1.014), 1.14~1.22. 그중 12개는 AMCL 그대로나 참 자세에서는 참이다.
  - [추측] 광선이 진열대 끝 모서리를 스치는 자리라, 자세 몇 mm와 기대 법선 차로 참·거짓이 갈린다. 다른 원인이 아니라 같은 꼴의 경계에 있는 표본이다.
  - 4개는 재현에서 기대 직선이 맞춰지지 않았다(방향 근사 탓, [추측]).
- 판정과 별개로 본 것: 가장자리 다리 edge 3(줄 기준 3에는 들지 않음)에서도 같은 꼴이 나온다. 가장자리 다리 shift ≠ 0 3107표본 중 검증된 2585에서, 기대 직선이 진열대 면인 것은 78표본(서쪽 가운데 진열대 76, 북쪽 진열대 2)이고, 그중 74표본은 `isOuterWall` 참이며 광선이 바깥 벽으로 빠졌다. 그 74표본은 모두 edge 3, 몸 중심 x가 거의 두 진열대 사이 틈(72)이다. edge 3의 shift ≠ 0 표본 855개 중 428개는 몸 중심–바깥 벽이 0.12 m를 넘었다. 왜 가장자리 다리가 벽에서 0.4~0.5 m까지 떨어지는지는 보지 않았다.

#### 11.6.4 고칠 방법 후보 (구현하지 않음, 재현 도구로 센 수)

실제 `isOuterWall`을 여러 번 불러, 모두 참일 때만 통과시킨다고 보고 셌다. 각 후보는 `repro.cpp`의 `cand_*` 열이다.

| 후보 | 줄 표본 걸러 냄(검증된 것 중 지금 참인 것) | 가장자리 다리에서 걸러 냄(검증된 것 중 지금 참인 2581) |
|---|---|---|
| 1. 기대 직선 양 끝 방향 광선 둘(몸 중심에서) | 12-01 204/204, 이번 226/226 | 74 (모두 진열대 면) |
| 2. 기대 점을 낸 창 방향 광선 모두 | 204/204, 226/226 | 85 (진열대 면 74 + 바깥 벽 11) |
| 3. 법선 방향 광선 둘을 기대 직선 양 끝 옆(몸을 지나는 평행선 위)에서 | 204/204, 226/226 | 74 (모두 진열대 면) |

- 셋 다 이번 줄 표본을 모두 걸러 낸다. 2는 바깥 벽을 본 가장자리 표본 11개도 막는다. 1과 3은 바깥 벽을 본 가장자리 표본을 하나도 막지 않았다.
- [추측] 다른 배치(진열대 끝이 바깥 벽에 가까운 곳, 모퉁이)에서는 1·3도 바깥 벽 보정을 막을 수 있다. 이번 v7 bag 밖에서는 세지 않았다.
- 걸러 낸 뒤 기준 3이 5 % 밑으로 가는지는 Gazebo 판을 다시 돌려야 안다. 이번 표본만 보면 먼 줄 shift ≠ 0 표본이 거의 모두 사라진다.

#### 11.6.5 도구와 결과 파일 (`results/2026-12-01/cleaner_c3_repro/`)

- `CMakeLists.txt`, `repro.cpp`: `pode/pode_follow_wall/src/wall_geometry.cpp`를 고치지 않고 함께 컴파일하고, 지도는 `nav2_map_server::loadMapFromYaml`로 읽는다.
- `extract.py`: `cause.py`의 다리·표본 고르기를 그대로 쓰고, 표본 수가 `cause.c3`와 같은지 함께 낸다.
- `summarize.py`: 11.6.1 판정 셈. `summary.json`(자세 셋 × 줄·가장자리 × 묶음), `rows_line.csv`(줄 표본마다 한 줄).
- `run_repro.sh`: 돌린 명령. 빌드와 중간 파일은 WSL `~/gg_build/cleaner_c3`.
- Codex 검토: 처음 `summarize.py`는 기대 직선 가운데에서 "가장 가까운 지형"이 진열대·칸막이일 때만 R에 넣어, 11.6.1 정의(진열대·칸막이에서 3 cm 안)보다 좁았다. 정의대로 고쳐 다시 셌다. 위 표의 수는 바뀌지 않았다(바뀐 것은 AMCL 자세의 검증 안 한 표본까지 센 참고 수 552 → 554뿐).

### 11.7 기준 3·5 고침과 Gazebo 6판 (12-01 밤, 브랜치 `feat/cleaner-c3c5-fix-2026-12-01`)

사용자 결정(12-01 저녁): 기준 3은 11.6.4의 후보 1로, 기준 5는 11.5.5의 원인에 맞게 고친 뒤 Gazebo 6판으로 11.2의 기준 6개를 판정한다.

#### 11.7.1 판정 기준 (코드를 바꾸거나 판을 돌리기 전에 적음, 결과를 본 뒤 바꾸지 않음)

- 고칠 것
  - 기준 3(후보 1): 바깥 벽 판정에서 지금 광선(몸 중심 → 기대 직선 법선)은 그대로 두고, 같은 몸 중심에서 기대 직선의 양 끝점(`expected.start`, `expected.end`) 방향으로 `isOuterWall`을 두 번 더 불러 세 광선이 모두 참일 때만 바깥 벽으로 본다(`repro.cpp`의 `cand_ends_dir`와 지금 광선의 곱).
  - 기준 5: 11.5.5의 원인(앞으로 마치기 거절 → 대신 쓰는 물러나기가 남쪽 벽에 닿음)을 코드로 확인하고 고친다. 고친 곳과 까닭은 11.7.2에 적는다. 고치는 방법이 정책 결정(청소 범위를 줄이는 것 등)이 되면 구현하지 않고 사용자에게 묻는다.
  - 둘 다 실패하는 시험을 먼저 쓰고, 실패를 본 뒤 고친다.
- 판: 11.2와 같다(v7, `scenario:=gz_v7`, `cleaners:=pode3`, headless, `end_after_clean_laps:=1`, `clean_edge_every: 1`만 바꾼 설정 사본, 켬·끔·끔·켬·켬·끔, 판 상한 15분, MemAvailable 1500 MB 밑이면 멈춤). 바꾸는 것은 빌드(`~/gg_build/cleaner_fix_1201c`)·판 폴더(`/home/pjw/gz_runs/cleaner_fix_1201c`)·done 파일 이름과, bag 토픽에 `/pode3/scan`(FollowWall `scan_topic: scan`, 이름공간 `pode3`)·`/pode3/tf`·`/pode3/tf_static`(Nav2와 로봇 노드는 TF를 이름공간 안으로 돌린다: `nav2.launch.py`의 `TF_REMAPS`)·`/tf`·`/tf_static`을 더한 것, 설정 사본의 원본을 빌드 폴더의 `src` 사본 대신 작업 폴더의 같은 파일로 읽는 것뿐이다(`results/2026-12-01/cleaner_fix_gz3/run_all.sh`).
- 기준 6개: 11.2 그대로이고 바꾸지 않는다. 잴 도구도 11.3·11.5와 같은 `cleaner_fix_gz/analyze.py`다. 여섯 기준을 모두 채우면 "기준 3·5 고침 확인", 하나라도 못 채우면 그 기준을 미달로 적는다.
- 원인 재현 다시 재기(11.6.1 그대로): 표본은 `cause.py`의 `c3`(줄 다리, 참 자세 몸 중심–바깥 벽 > 0.2 m, `applied_shift ≠ 0`). 다른 점은 자세와 기대 법선을 근사하지 않는 것뿐이다. 자세는 bag의 `/tf`(map→odom→base)로 표본 시각에 구하고, 창의 점은 그 시각 바로 앞의 실제 scan으로 만든다. 검증된 표본(재현 기대 직선이 맞춰지고 기대 거리가 기록과 5 mm 안)이 80 % 이상일 때만 판정하고, R과 판정 문턱(두 묶음 R ≥ 80 %면 원인 확인, 한 묶음이라도 < 50 %면 원인 아님)은 11.6.1과 같다. 이번 판은 한 묶음(켬 판 셋)이라 이 묶음만으로는 "원인 확인"이 될 수 없고, 이 묶음의 R만 적는다.
- 고친 뒤 표본이 적을 때: 줄 표본에서 shift ≠ 0이 거의 없을 것이다. 그래서 위 판정과 따로, 같은 재현(실제 scan·TF)으로 먼 줄 표본 모두에서 "고치기 전 판정(지금 광선 하나)이면 바깥 벽 참, 고친 뒤 판정(세 광선)이면 거짓"인 표본을 세고, 그 표본마다 세 광선 중 무엇이 거짓을 냈는지(시작 끝, 끝 끝, 둘 다)와 기대 직선 가운데가 진열대·칸막이에서 3 cm 안인지 센다. 이 셈의 재현이 맞는지는, 기록된 상태가 `wall_seen` 참인 표본에서 재현한 쪽·잰 거리·기대 거리가 기록과 5 mm 안인 비율로 보인다(고친 뒤에는 바깥 벽 판정에 걸린 표본의 기대 거리가 기록에 남지 않는다: `measureWall`이 두 쪽 모두 거짓이면 빈 값을 낸다).

#### 11.7.2 고친 것 (`d2dad00b`, `dccaeee3`)

- **기준 3 (`d2dad00b`, `wall_geometry.cpp` `measureSide`):** 11.7.1대로 법선 광선에 기대 직선 양 끝 쪽 광선 둘을 더해 셋 모두 `isOuterWall` 참일 때만 믿는다. 새 파라미터는 없다.
  - 시험(`test_wall_geometry.cpp`): `OuterOnlyIgnoresAShelfEndSeenFromAGap`(두 진열대 사이 틈 위 (1.02, 0.90)에서 서쪽 진열대 끝을 본다. 법선 광선은 틈으로 빠져 바깥 벽 참, 고치기 전 `valid` 참 → 실패를 봤다), `OuterOnlyKeepsTheOuterWallBesideTheShelves`(같은 지도에서 바깥 벽을 따라가는 네 자리는 고친 뒤에도 `valid`, 처음부터 통과).
- **기준 5 원인 확인(11.5 판 bag, `cleaner_fix_gz3/retreat_check.py`, 결과 `retreat_check_1201b.txt`):**
  - 앞으로 마치기 거절: `edge2_finish_check.txt`대로 관제가 본 멈춘 자리(AMCL)가 계획 dip보다 동쪽 벽 쪽으로 1~2 cm 붙어 있다. 지금 구현이 만드는 2점 지름길은 몸을 123~137°로 돌리고, 그때 몸 뒤 모서리(몸 중심 뒤 0.076 m)가 넓힌 발자국으로 벽을 넘는다(검사한 것은 이 2점 길뿐이다). [추측] 손셈으로는 dip 방향(112.8°)을 그대로 따라도 넓힌 뒤 모서리가 벽에서 약 0.082 m로, 멈춘 자리(벽에서 0.081~0.090 m)에 따라 걸린다. 다른 꼴의 길이나 다리 끝 자리를 바꾸는 구현은 보지 않았다. 넓힘(`edge_correction_m` 0.02)을 빼는 것은 쓸기 검사를 느슨하게 하는 것이라 하지 않았다.
  - 접촉: 물러나기 경로는 가장자리 선(벽 틈 3 cm) 위 꼭짓점을 거꾸로 따른다. 여섯 판 모두 남동 모퉁이(로봇 쪽에서 반지름 0.10 m로 둥글림)를 지난 뒤, 참 몸 중심이 둥글린 경로에서 남쪽 벽 쪽으로 벗어났다(약 0.35 s 간격 표본 중 최대 26.5~32.1 mm, x 1.77~1.80). [추측] 오래된 AMCL 메시지로 본 자리도 같은 쪽으로 벗어나 있어, 위치 추정 오차보다 후진 RPP(`FollowPathReverse`, 0.05 m/s)의 따라가기 오차로 본다. 3 cm 틈에서 3 cm 넘어가니 닿았다.
- **기준 5 고침 (`dccaeee3`, `cleaning.py` `CleanPlan.back_path`, `off_walls`):** 물러나기의 여유를 둔다. 물러나기는 쓸지 않으므로, 지나온 꼭짓점을 바깥 벽에서 원 검사 거리(`solid_reach` = 몸 반지름 0.083 + 벽 여유 0.03 = 0.113 m, 다른 이동이 벽에서 두는 거리)까지 떼어 따른다. 후보 순서: 다 뗀 길, 바로 뒤 꼭짓점만 그대로 둔 길, 지나온 선 그대로. 쓸기 검사(`edge_clear`)를 먼저 지나는 것을 쓴다(셋 다 걸리면 지나온 선 그대로 보내려다 전처럼 검사에서 거절된다).
  - 고른 까닭: 앞으로 마치기를 바로잡는 길로 본 것은 쓸기 검사를 느슨하게 하는 것뿐이었고(다른 길은 보지 않음), 원인이 된 접촉은 물러나기 경로가 벽 틈 3 cm 선 위로 모퉁이를 도는 데서 생긴다. 뗀 거리는 새 파라미터가 아니라 기존 원 검사 거리다. 청소 범위는 줄지 않는다(가장자리 다리는 이미 쓸었고, 물러나기는 다리를 센 뒤이거나 비키기다).
  - 두 번째 후보가 필요한 까닭: 11.5 판의 멈춘 자리 다섯에서 다 뗀 길은 첫 선분이 몸을 벽 쪽으로 돌리는 꼴이 되어 쓸기 검사에 걸린다(`edge_back_check.txt`). 바로 뒤 꼭짓점(동쪽 벽 dip 꼭짓점)을 그대로 두면 지나고, 남동 모퉁이와 남쪽 벽 꼭짓점은 벽에서 0.113 m가 된다.
  - 예상: 같은 따라가기 오차(약 32 mm)면 몸 틈은 0.113 − 0.056 − 0.032 ≈ 25 mm다. Gazebo로 확인한다(11.7.3).
  - 시험(`test_zone_clean_edge.py`): `test_the_back_off_keeps_the_wall_clearance_of_a_move_not_the_edge_line`(모퉁이 1 cm 앞에서 물러나기, 고치기 전 실패를 봤다), `test_the_v7_edge_2_back_offs_of_the_gazebo_runs_clear_the_south_corner`(11.5 판의 멈춘 자리 여섯, 다 뗀 길만 쓰는 첫 구현에서 실패를 본 뒤 두 번째 후보를 더했다).
  - [추측] 이 브랜치의 지도는 `edge_shelves: false`라 진열대를 따라가는 다리가 없다. `off_walls`는 바깥 벽만 보므로, 진열대를 따라가는 다리를 켜면 진열대 쪽 여유는 생기지 않는다(그때도 쓸기 검사는 그대로 걸린다).
  - 시험: `pode_follow_wall` 48개 모두 통과(`colcon test`, 0 failures). `fleet_core` 전체 1918 통과, 7 xfailed(전부터 xfail로 표시된 시험, 이번에 바꾸지 않음).

#### 11.7.3 Gazebo 결과 (12-01 22:43~23:23, 집 PC WSL, 도메인 57)

- 판을 돌린 코드: `b58cc599`(11.7.2의 `d2dad00b`, `dccaeee3` 포함). 빌드 `~/gg_build/cleaner_fix_1201c`. 판 폴더 WSL `/home/pjw/gz_runs/cleaner_fix_1201c/{1_on,2_off,3_off,4_on,5_on,6_off}`(bag 포함, 저장소에 넣지 않음). 무거운 실행 잠금(`.heavy_run.lock`)을 22:43:33에 잡고 23:23:26에 풀었다.
- 여섯 판 모두 모니터가 끝냈다(`scenario PASS`, 출고 8/8, 350~371 s). 시간 상한·메모리 멈춤 없음. MemAvailable 최저 10389 MB, gz sim RSS 최대 3723 MB, LOCALIZING 30 s 넘은 로봇 없음. `launch exit 1`은 11.3과 같은 종료 방식이다.
- 판정 숫자는 11.3·11.5와 같은 `cleaner_fix_gz/analyze.py`로 낸 `cleaner_fix_gz3/analysis.jsonl`이다(표는 `table.py`).

| 판 | CLEAN_STUCK | 출고 | 가장자리 틈 2~4 cm 비율 (p0/p50/p100 mm) | 먼 줄 shift ≠ 0 | 가장자리 다리 제자리 돌기 최대 | 최소 틈 바깥 벽 / 진열대 |
|---|---|---|---|---|---|---|
| 1_on | 0 | 8 | 84.4 % (16.0/26.3/42.5) | 0.00 % (1890 표본) | 2.70 s (edge 3) | 15.0 / 39.2 mm |
| 2_off | 0 | 8 | 61.8 % (20.4/38.2/58.8) | — | 2.90 s (edge 3) | 19.8 / 35.8 mm |
| 3_off | 0 | 8 | 61.1 % (27.0/38.2/59.6) | — | 2.85 s (edge 3) | 18.4 / 44.1 mm |
| 4_on | 0 | 8 | 100 % (21.3/25.4/38.5) | 0.00 % (1919 표본) | 3.00 s (edge 3) | 21.3 / 31.0 mm |
| 5_on | 0 | 8 | 100 % (21.4/25.6/35.2) | 0.00 % (1907 표본) | **3.30 s** (edge 3) | 18.7 / 34.2 mm |
| 6_off | 0 | 8 | 70.4 % (23.3/34.4/61.0) | — | 2.90 s (edge 3) | 16.5 / 39.1 mm |

11.2 기준 판정:

| # | 기준 | 결과 | 판정 |
|---|---|---|---|
| 1 | CLEAN_STUCK 켬 ≤ 끔 | 켬 0, 끔 0 | 통과 |
| 2 | 가장자리 틈 2~4 cm ≥ 90 % (켬 판 모두) | 84.4 %, 100 %, 100 % | **미달** (1_on) |
| 3 | 먼 줄 shift ≠ 0 ≤ 5 % (켬 판 모두) | 0.00 %, 0.00 %, 0.00 % | 통과 |
| 4 | 가장자리 다리 제자리 돌기 ≤ 3 s (켬 판) | 2.70, 3.00, 3.30 s | **미달** (5_on) |
| 5 | 접촉 없음 (모든 판) | 바깥 벽 최소 15.0 mm, 진열대 최소 31.0 mm | 통과 |
| 6 | 짝마다 출고 켬 ≥ 끔 − 1 | 8 대 8 세 짝 | 통과 |

- 고친 두 기준(3, 5)은 채웠다. 대신 11.5에서 채웠던 2와 4가 이번에는 한 판씩 못 채웠다. 그래서 이 브랜치는 이번에도 11.2 기준을 다 채우지 못했다. 기준은 결과를 본 뒤 바꾸지 않았다.
- 기준 5: 바깥 벽 5 mm 밑 표본이 여섯 판 모두 없다(`cause_1201c.jsonl`의 `wall_contacts_lt5mm` 빈 목록). v7 edge 2는 여섯 판 모두 여전히 앞으로 마치기가 거절되어 물러났다(`sent_edge_back` 1, `sent_edge_end` 0). 물러나기 경로는 남동 모퉁이 (1.867, 0.113), 남쪽 벽 꼭짓점 (1.568, 0.113)으로 뗀 길이었다(1~4판은 바로 뒤 꼭짓점을 그대로 둔 둘째 후보, 5·6판은 다 뗀 첫 후보). 물러나기 중 최소 몸 틈은 15.0~23.8 mm(11.5 판 −4.1~1.7 mm)다(`retreat_check_1201c.txt`). 모퉁이 뒤 벽 쪽으로 벗어난 양은 최소 틈 시점에서 29.5~37.7 mm, 약 0.35 s 간격 표본 중 최대 30.9~39.1 mm로 11.5 판(같은 셈 26.5~32.1 mm)보다 컸고, 11.7.2의 예상(약 25 mm)보다 틈이 작았다. 1·2·3·5·6판에서 판 전체 최소 바깥 벽 틈은 이 물러나기에서 났다.
- 기준 2 (1_on 미달): 2~4 cm 밖 33표본 중 30표본이 edge 2 끝 dip의 동쪽 벽(x 1.901~1.905, y 0.165~0.222)이다. 그때 AMCL x가 참 자세보다 12.5~20.7 mm 동쪽(벽 쪽)이었다(`cause_1201c.jsonl` `c2`). 11.5.3의 12-01 5_on(29표본, 같은 자리, 같은 AMCL 치우침)과 같은 꼴이다. [추측] AMCL 치우침이 틈을 줄였다고 보지만 인과는 확인하지 않았다. 남은 3표본은 edge 2 시작 dip(남쪽 벽, 40 mm 넘음). [추측] 기준 3의 고침은 이 자리(바깥 동쪽 벽)의 보정을 막지 않는다(그 표본들의 FollowWall 상태는 `wall_seen` 참). 이번 고침과 상관없이 전부터 있던 문제가 이번에 다시 나온 것으로 본다.
- 기준 4 (5_on 미달): edge 3의 제자리 돌기를 구간으로 나눴다(`spin_check.py`, `spin_check_1201c.txt`, 11.5 판은 `spin_check_1201b.txt`).
  - 다리 처음 2.5~2.7 s: 여섯 판 모두 edge 3 시작에서 w 0.16 rad/s로 돈다. 자리는 edge 2 물러나기가 끝난 재연결 점 근처 (1.46~1.48, 0.14~0.15)다. 11.5 판에서도 같은 자리에서 2.35~2.80 s 돌았다(그때는 w −0.16~−0.22로 반대쪽, 물러나기가 끝난 방향이 달랐다).
  - 다리 끝(서쪽 벽 끝 dip, (0.12~0.14, 0.32~0.34)): 5_on 0.60 s, 4_on 0.30 s. 그때 FollowWall `applied_shift`는 0.012~0.020이었다. 11.5 켬 판에서는 이 자리 돌기가 0.05~0.15 s였다.
  - 그래서 5_on의 3.30 s는 처음 돌기 2.70 s에 끝 돌기 0.60 s가 더해진 것이다. [추측] 처음 돌기는 물러나기가 끝난 방향에서 edge 3 방향으로 도는 것이라 FollowWall과 상관없고(끔 판도 2.5~2.7 s), 끝 돌기의 차이는 판마다 흔들리는 양일 수 있다. 판 수가 적어 가르지 못했다.
- 기준 3: 먼 줄 shift ≠ 0 표본이 켬 판 셋 모두 0이다.

#### 11.7.4 기준 3 원인 재현 다시 재기(실제 scan·TF)

- 도구: `cleaner_c3_repro/extract.py --scan`(bag의 `/pode3/tf`·`/pode3/tf_static`을 tf2 버퍼에 넣어 상태 header 시각의 map→base_footprint를 구하고, 상태 bag 시각 바로 앞 scan을 TF base_footprint←rplidar_link로 몸 기준 점으로 바꾼다), `cleaner_c3_repro/repro_scan.cpp`(실제 `measureSide`·`measureWall`·`isOuterWall`·`raycast`), `cleaner_fix_gz3/summarize_scan.py`. 돌린 명령은 `cleaner_fix_gz3/analysis.sh`. 근사 길(`extract.py` 기본, `repro.cpp`)은 그대로 두었다.
- TF·scan이 없어 재현하지 못한 표본은 0이다(세 판 모두 `no_scan` 0, `no_tf` 0). 라이다 자리는 TF로 (−0.017, 0, π)였다(근사 길의 `LIDAR_X`와 같다).
- **11.6.1 판정: 판정할 표본이 없다.** 이번 켬 판 셋의 판정 표본(`c3`: 먼 줄, `applied_shift ≠ 0`)이 0개라 검증 비율과 R을 낼 수 없다. 11.7.1대로 이번 판은 한 묶음이므로 어떤 경우에도 "원인 확인"은 될 수 없었다.
- 재현이 맞는지: 기록된 상태가 `wall_seen` 참인 2502표본에서, 이 빌드의 `measureWall`(재현)이 같은 쪽, 잰 거리·기대 거리 모두 5 mm 안인 것이 2479(99.1 %)다(판·다리 종류별은 `scan_summary.json`의 `verify_wall_seen`). 대부분 가장자리 다리(1823 중 1805)와 가까운 줄(667 중 664)이고, 먼 줄은 12표본 중 10이다. 11.6의 검증 비율(74.6~75.3 %, 먼 줄 shift ≠ 0 표본)과는 모집단이 달라 바로 견줄 수 없다. 걸러진 표본은 기록에 기대 거리가 남지 않아(11.7.1) 이 방법으로 검증할 수 없다.
- 고치기 전 판정과 같은 꼴인지(먼 줄 5716표본, 세 판 합):
  - 고치기 전 판정(법선 광선 하나)이면 한쪽이라도 바깥 벽으로 믿을 표본 643, 고친 뒤(세 광선)에도 믿는 표본 12. 걸러진 표본 631(98.1 %)이다. 남은 12표본은 기록에서도 `wall_seen` 참이었고 shift는 0이었다(데드밴드·거르기 안).
  - 걸러진 쪽 650개(한 표본에서 두 쪽이 걸리면 둘로 셈) 가운데, 거짓을 낸 광선은 양 끝 둘 다 601, 시작 끝만 20, 끝 끝만 29다. 650개 모두 재현 기대 직선 가운데가 진열대·칸막이에서 3 cm 안이다.
  - 걸러진 쪽 650개의 몸 중심 x(참 자세, 쪽마다 셈): 두 진열대 사이 틈 347, 서쪽 진열대 서쪽 끝 바깥 162, 동쪽 진열대 동쪽 끝 바깥 140, 서쪽 진열대 옆 1. 11.6.2의 고치기 전 판정 표본과 같은 자리(틈과 진열대 끝 바깥)다.
  - [추측] 고치기 전 판정이었다면 이 표본들은 진열대 면을 바깥 벽으로 믿었을 것이고, 후보 1의 양 끝 광선이 이를 막았다(확인한 것은 재현 기대 직선 가운데가 진열대·칸막이에서 3 cm 안이라는 것까지다). 11.6의 원인(법선 광선 하나가 진열대 끝 옆으로 빠짐)과 같은 꼴이다. 다만 이것은 11.6.1의 판정(R)이 아니다.

#### 11.7.5 남은 것

- 기준 2: v7 edge 2 끝 dip(동쪽 벽)에서 AMCL이 벽 쪽으로 12~21 mm 치우친 채 틈이 2 cm 밑으로 줄어드는 일([추측] 치우침이 원인)이 지금까지의 켬 판 아홉(12-01, 11.5, 이번 각 셋) 중 둘(12-01 5_on, 이번 1_on)에서 났다. 고치지 않았다.
- 기준 4: edge 3 시작의 제자리 돌기(2.5~2.7 s, 켬·끔 모두)가 3 s 상한의 대부분을 차지한다. 자리는 edge 2 물러나기가 끝난 곳이다([추측] 물러나기가 끝난 방향에서 edge 3 방향으로 돈다). 고치지 않았다.
- 기준 5의 여유: 물러나기 최소 틈 15.0 mm. 모퉁이 뒤 넘침(표본 중 최대 39.1 mm)이 그대로라 여유는 원 검사 거리에서 넘침을 뺀 만큼뿐이다.
- v7 edge 2의 앞으로 마치기는 여전히 늘 거절된다(관제가 본 멈춘 자리가 벽 쪽으로 1~2 cm 붙어 있음). 지금 구현의 2점 지름길이 걸리는 것만 확인했고, 다른 길이나 다리 끝 자리를 바꾸는 방법은 보지 않았다.
- Codex 검토(`79f22867..b58cc599`)가 [추측]으로 낸 것: `edge_clear`는 후진 경로도 진행 방향을 몸 앞으로 보고 발자국(앞 0.040, 뒤 0.076 m)을 쓸어, 실제 후진 자세와 앞뒤가 바뀐다. 이번 물러나기 경로는 바깥 벽에서 떼는 쪽이라 v7에서는 접촉이 없었지만, `edge_shelves`를 켜고 진열대를 다각형으로 볼 때는 검사가 실제보다 덜 엄격할 수 있다. 이번 변경 전부터 있던 검사 방식이라 고치지 않았다.
- 결과 파일(`results/2026-12-01/cleaner_fix_gz3/`): `run_all.sh`, `analysis.sh`, `analysis.jsonl`, `table.py`, `cause_1201c.jsonl`, `retreat_check.py`, `retreat_check_1201b.txt`, `retreat_check_1201c.txt`, `edge_back_check.py`, `edge_back_check.txt`, `spin_check.py`, `spin_check_1201b.txt`, `spin_check_1201c.txt`, `summarize_scan.py`, `scan_summary.json`, `scan_rows_c3.csv`(이번에는 머리줄뿐), `extract_scan.out`.

### 11.8 기준 2·4 고침 (12-02, 브랜치 `feat/cleaner-follow-wall-c2c4-2026-12-02`, 바탕 `de5ecd50`)

사용자 결정(12-02): 청소 2단계는 기준 4(제자리 돌기)부터 본다(`docs/STATUS.md` "12-02 정한 것"). 이번에는 11.2의 기준 2·4를 채우는 코드를 Gazebo 직전까지 만든다. Gazebo 판은 사용자가 "Gazebo 시작"이라고 할 때 돈다.

#### 11.8.1 판정 기준과 원인 판별 방법 (코드를 바꾸거나 판을 돌리기 전에 적음, 결과를 본 뒤 바꾸지 않음)

판정 기준

- 기준 6개는 11.2 그대로다. 숫자도 잴 도구(`results/2026-12-01/cleaner_fix_gz/analyze.py`)도 바꾸지 않는다.
- 판 설정도 11.2와 같다: v7, `scenario:=gz_v7`, `cleaners:=pode3`, headless, `end_after_clean_laps:=1`, `clean_edge_every: 1`만 바꾼 설정 사본, 판 상한 15분, MemAvailable 1500 MB 밑이면 멈춤.
- 판 수는 짝 5개(켬 5 · 끔 5)로 늘린다. 지난 두 번(11.5, 11.7) 모두 기준 하나가 한 판에서 갈렸으므로 더 엄격하게 본다. 순서는 켬, 끔, 끔, 켬, 켬, 끔, 끔, 켬, 켬, 끔이다. 짝은 (1, 2), (3, 4), (5, 6), (7, 8), (9, 10)이고 기준 6은 짝마다 본다. 기준 2·3·4는 켬 판 다섯 모두가 채워야 통과다.
- 바뀌는 것: 판을 이 PC(학원 PC, 도메인 77)에서 돈다. bag 토픽은 11.7.1에 `/pode3/odom`을 더한다(제자리 돌기 때 명령과 실제 회전을 견주려고).
- 참고 판 2개(판정 밖, 둘 다 켬): R1은 가장자리 다리 위에 상자 하나, R2는 가장자리 다리 끝 근처를 건너는 사람(원기둥) 하나다. 멈춤 → 미룸 → 물러나기가 접촉 없이 되는지 본다. 접촉은 기준 5와 같은 셈(참 자세 몸 발자국과 바깥 벽 · 진열대의 최소 틈 > 0 mm)에 상자 · 사람과의 틈을 더해 본다. 상자 · 사람의 자리와 때는 판 스크립트에 적는다.

기준 4의 가설과 판별 방법

- H4-a "edge 2의 앞으로 마치기 거절이 원인": 거절되면 물러나기를 쓰고, 물러나기가 끝난 자리에서 edge 3이 시작한다. 판별: 관제 계획 코드로 계획 경로 위의 이상적인 멈춤 자리(Nav2 goal checker xy 0.05 m 원에 처음 드는 점, 자세 오차 0)를 구해 `on_edge`인지 본다. 참이면 자세 오차가 없어도 마치기 · 물러나기 길로 들어가므로 구조 원인으로 본다. 그 자리에서 마치는 다리가 `edge_clear`를 지나는지도 본다.
- H4-b "물러나기가 끝난 방향과 edge 3 첫 구간 방향의 차가 원인": 판별: 물러나기 끝 참 yaw(`retreat_check_1201c.txt`)와 edge 3 첫 구간 방향(관제 계획 코드로 그 자리에서 계산)의 차를 구한다. RPP는 carrot 각이 `rotate_to_heading_min_angle`(0.70 rad)보다 크면 제자리에서 돈다(`rotate_to_heading_angular_vel` 1.0 rad/s, `max_angular_accel` 3.2 rad/s²). 그 차에서 0.70 rad를 뺀 각을 이 속도로 돌 때의 시간이 잰 돌기 시간(`spin_check_1201c.txt`)과 판마다 0.3 s 안이면 직접 원인으로 본다. `spin_check.py`가 찍는 w는 구간 첫 명령 하나라는 점도 함께 확인한다.
- 둘 다 맞으면 고칠 순서는 사용자 지시대로 ①(앞으로 마치기가 거절되지 않게: 검사는 그대로, 멈춘 자리나 다리 끝 자리를 고침) → ②(물러나기를 edge 3 방향으로 끝냄) → ③(edge 3 시작을 호로 이음)이다. 앞의 것으로 물러나기가 없어지면 뒤의 것은 하지 않는다.

기준 2의 가설과 판별 방법

- 판별 자료: 11.7까지의 bag은 집 PC WSL(`/home/pjw/gz_runs/...`)에만 있고 이 PC에는 없다. 그래서 저장소의 결과 파일만 쓴다. `cause_1201*.jsonl`의 `c2`에는 2~4 cm 밖 표본마다 참 자세, AMCL − 참, FollowWall 상태(`wall_seen`, `side`, 기대 거리 `exp`, 잰 거리 `meas`, `applied_shift`)가 있다. 세 묶음의 켬 판 9 · 끔 판 9를 모두 본다.
- H2-a "보정 상한 2 cm에 걸림": 미달 표본에서 `applied_shift`가 0.02에 붙어 있으면 참이다.
- H2-b "dip 안에서는 보정이 안 걸림": `wall_seen` 참인데 `applied_shift`가 0인 표본의 비율을 센다. 계획 경로로 그 자리의 경로 끝 taper 무게(남은 길이 / `shift_taper_length` 0.2 m)도 구한다. 그리고 보정의 방향을 본다. `e = meas − exp`가 양수면 FollowWall은 경로를 벽 쪽으로 옮긴다. 이 경우에는 보정이 더 걸렸어도 틈이 넓어지지 않으므로 원인이 아니라고 본다.
- H2-c "앞 벽이 창에 들어옴": `meas`와 참 몸 중심–벽 거리(`centre_wall`)의 차가 모든 미달 표본에서 5 mm 안이면, 잰 직선은 그 바깥 벽이고 앞 벽이 아니다.
- 더 보는 것: (1) FollowWall과 상관있는지 보려고, 끔 판에도 같은 자리(edge 2 동쪽 벽 dip)의 2 cm 밑 표본이 있는지 센다. (2) AMCL 틀에서 경로와 떨어진 양을 센다(`shift` 0 표본에서 0.086 − `exp`, 동쪽 벽 토막의 계획 선은 벽에서 0.086 m). (3) 이상 자세 RPP 흉내로 그 자리를 따라갈 때의 yaw와 몸 틈을 구해, 실제 yaw 흐름과 같은 꼴인지 본다(흉내는 판정 근거로 쓰지 않는다).
- 1번 고침(다리 끝 자리)으로 이 꼴이 사라질지는, 미달 표본 자리가 고침으로 바뀌는 경로 구간 안인지 밖인지로 판단한다.
- bag으로만 가를 수 있는 것은 이번 Gazebo 판에서 잰다. 잴 것은 원인 결과(11.8.2)를 본 뒤 11.8.5에 적는다. 이 판단은 판정 기준을 바꾸지 않는다.

#### 11.8.2 원인 결과 (기존 결과 파일, `results/2026-12-02/cleaner_c2c4/cause_check.py` → `cause_check.txt`)

기준 4

- H4-a 맞음(구조 원인). 계획 경로 위 이상적인 멈춤 자리(끝 0.05 m 앞)가 edge 2는 벽에서 98.4 mm(slack −14.6 mm)이다. 그래서 자세 오차가 없어도 `on_edge`이고 마치기 길로 들어간다. 이상 자리에서는 2점 마치기가 쓸기 검사를 지난다. 하지만 관제가 본 실제 멈춘 자리는 벽 쪽으로 1~2 cm 붙어 있었고(11.7), 그래서 늘 거절됐다. 단위 시험에서 멈춘 자리를 벽 쪽으로 2 cm 옮기면 Gazebo 판과 같은 사건이 나온다(`edge 2 cannot finish forward to its join point (the way to the join point does not pass the sweep), backs off instead`). 다른 다리의 이상 멈춤 자리도 선 밖 여유가 작았다: edge 0 −8.5, edge 1 −2.3, edge 3 −9.2 mm(경계 −10 mm).
- H4-b: 지금 코드(11.7 판 여섯)에서 맞음(직접 원인). 물러나기가 끝난 자리의 yaw와 edge 3 첫 구간 방향의 차가 160~179°였다. yaw는 `spin_check`가 찍은 edge 3 첫 돌기 시작 자세를 썼다. 이 자세는 물러나기 끝 참 자세와 같다(`retreat_check_1201c.txt` 1_on 끝 −15.6°, 돌기 시작 −15.6°). 이 차에서 0.70 rad를 뺀 각을 1.0 rad/s(각가속 3.2)로 돌 때의 예측 시간과 잰 돌기 시간을 견줬다. 11.7 판 여섯은 모두 0.3 s 안이었다(0.01~0.16 s). 11.5 판 여섯 가운데 넷은 0.3 s 안이었지만, 2_off와 6_off는 0.37 s, 0.36 s로 기준을 넘어 이 방법으로는 직접 원인이라고 판정하지 않는다(두 판 모두 예측이 잰 시간보다 짧은 쪽). `spin_check.py`의 처음 w ±0.16은 가속 제한 때문에 구간 첫 명령만 작게 찍힌 값이다.
- 그래서 사용자 지시 순서의 ①(다리 끝 자리)부터 고쳤다(11.8.3). ①로 계획대로의 흐름에서 물러나기가 없어지므로 ②(물러나기를 edge 3 방향으로 끝냄)와 ③(호로 잇기)은 하지 않았다. 양보나 미룸으로 생기는 물러나기 뒤에는 여전히 제자리 돌기가 날 수 있다.

기준 2 (2 cm 밑 표본은 모두 edge 2 동쪽 벽 토막, y 0.164~0.227, yaw 75~105°)

- H2-a 아님: 미달 표본의 `applied_shift`는 0~10.2 mm로, 상한 20 mm에 붙지 않았다.
- H2-b 원인 아님: `wall_seen` 표본 29~30개 가운데 17개가 shift 0이었고, 경로 끝 taper 무게도 0.37~0.64로 보정이 늦고 작게 걸렸다. 하지만 `e = meas − exp`가 +2~+15 mm(양수)여서 FollowWall은 경로를 벽 쪽으로 옮긴다. 보정이 더 걸렸어도 틈은 넓어지지 않으므로 원인이 아니다.
- H2-c 아님: `|meas − 참 몸 중심–벽|`이 최대 2.4 mm다. 잰 직선은 동쪽 벽이고, 앞 벽이 아니다.
- 더 본 것:
  - (1) 끔 판에도 같은 자리에서 2 cm 밑 표본이 나왔다. 12-01 3_off는 30표본 13.5~16.0 mm, 11.5 6_off는 6표본 19.6~19.8 mm였다. 켬 판에서는 12-01 5_on과 11.7 1_on 두 판에서 나왔다(켬 9판 중 2판). 그래서 FollowWall 없이도 생기는 꼴이다. 켬 판에서 FollowWall이 더한 몫은 이것으로 배제하지 못한다.
  - (2) 참 몸 중심은 경로보다 벽 쪽으로 4.8~15.7 mm 붙어 있었다. AMCL x − 참은 +8.6~+20.7 mm였다. shift 0 표본의 AMCL 틀 경로 편차는 벽 쪽으로 11~27 mm였다.
  - (3) 이상 자세 RPP 흉내로는 이 토막의 최소 몸 틈이 24.8 mm였다(20 mm 위로 여유 4.8 mm).
- 결론: 미달은 남동 모퉁이(호 반지름은 토막 길이 12.65 cm 때문에 약 6.3 cm로 줄어듦)를 돈 직후, 관제(AMCL) 틀에서 경로를 따라가는 오차와 함께 나타난다. 이 추종 오차를 원인으로 보지만, 결과 파일은 함께 나타난다는 것만 보여 주므로 인과는 [추측]이다. 흉내보다 큰 5~15 mm가 어디서 오는지(제어 지연, 회전 중 odom이나 AMCL 변화)도 [추측]이고, bag 없이는 가를 수 없다.
- FollowWall 보정은 AMCL 오차(라이다가 AMCL 예측보다 멀다고 봄)를 메우는 방향이라, 이 토막에서는 몸을 벽 쪽으로 더 민다. 켬 판에서 이 몫은 shift × taper 무게, 많아야 약 5 mm로 본다([추측]).
- 1번 고침과의 관계: 출구 꼬리는 끝 재연결 점(1.8625, 0.2875) 뒤에 붙는다. 그래서 미달 표본 자리(동쪽 토막과 dip 시작 모퉁이)의 경로는 바뀌지 않고, 이 꼴이 1번 고침으로 사라질 근거는 없다([추측], 꼬리가 taper와 제어에 주는 영향까지는 Gazebo 판에서 확인). 오히려 다리 끝이 0.075 m 멀어져 토막 위 taper 무게가 0.31~0.72에서 0.63~1.00으로 커진다. 그래서 켬 판에서는 벽 쪽 보정이 더 걸려 틈이 몇 mm 더 줄 수 있다([추측], 이번 Gazebo 판에서 잼).

#### 11.8.3 고친 것 (`2bc7b8b0`)

- `CleanPlan`이 가장자리 다리마다 출구 꼬리를 붙인다(`_exit`). Nav2가 멈추는 자리는 둥글린 경로에서 끝 0.05 m 원에 처음 드는 점이다(`stop_point`, `EDGE_STOP_M` = nav2_params goal checker xy 허용치). 그 자리를 FollowWall 보정 폭 2 cm만큼 벽 쪽으로 옮겨도 가장자리 선 밖(slack ≥ −0.01 + 0.02)이어야 한다(`stops_off`). 이미 그러면 그대로 두고, 아니면 끝 재연결 점에서 0.15 m 안의 청소 격자 빈칸 중심 하나를 더 잇는다.
- 꼬리 후보 조건: 꺾임 90° 이하, 멈춤 자리 조건, 이동 원 검사(`clear([재연결 점, 꼬리 끝])`), 다리 전체 쓸기 검사(`edge_clear`)를 모두 지나야 한다. 그중 가장 짧은 것을 쓰고, 지나는 것이 없으면 그대로 둔다(그때는 지금처럼 마치기·물러나기).
- 검사 기준(벽 틈 0.03 m, 원 검사 거리, `edge_clear`, `on_edge`)은 바꾸지 않았다. 다리의 벽 선 부분도 그대로라 청소 범위는 줄지 않는다. 길이 늘어날 뿐이다.
- 다리를 보내기(`_edge_leg`), 지나온 선(`edge_trail`), 마치는 다리, 물러나기가 모두 `plan.edges`를 쓰므로 꼬리가 함께 들어간다.
- v7에서 고른 꼬리:

  | 다리 | 꼬리 끝 | 꺾임 | 계획 멈춤 slack |
  |---|---|---|---|
  | edge 0 | (0.6875, 0.1875) | 47° | +25.2 mm |
  | edge 1 | (1.5125, 0.1625) | 12° | +16.4 mm |
  | edge 2 | (1.7875, 0.2875) | 67° | +16.7 mm |
  | edge 3 | (0.1875, 0.3125) | 72° | +18.6 mm |

- 기존 시험 둘은 꼬리 앞까지의 다리로 다시 정했다(기준 완화 아님). 마치는 다리 경로의 기대값에는 꼬리가 붙고, Gazebo 멈춤 자리 물러나기 시험은 dip 꼭짓점부터 거꾸로 간다.

#### 11.8.4 시험

- 고치기 전에 쓴 시험(`2aa4c772`, `test_zone_clean_edge_exit.py`)은 다섯 가운데 넷이 실패했다(멈춤 자리 slack, 벽 쪽 2 cm에서 물러나기 사건, 모든 다리 마치기 없음, `EDGE_STOP_M` 없음). 고친 뒤에는 다섯 모두 지난다.
- fleet_core 전체: 1922 passed, 7 xfailed. xfail 7개는 이번 변경 전부터 있던 것이다. 그 실행에서 실패한 1개는 다시 정한 Gazebo 멈춤 자리 시험이고, 고친 뒤 가장자리 시험 세 파일 54개가 모두 지났다.
- 헤드리스 확인(`results/2026-12-02/cleaner_c2c4/headless_check.py` → `headless_check.txt`): 교통 층에 다리마다 멈춤 자리를 넣어 차례와 다리 시작 회전 각을 봤다. 판정 근거는 아니다.
  - 꼬리 끔, 0 cm: edge 2 마치기 → 물러나기 → edge 3 시작 각 178.6°, 돌기 예측 2.57 s로 Gazebo(2.5~2.7 s)와 같은 꼴이다.
  - 꼬리 끔, 벽 쪽 1~2 cm: edge 0·1에서도 물러나기가 생겼다.
  - 꼬리 켬, 벽 쪽 0·1·2 cm: 물러나기 0이었고, 차례는 edge 0 → 1 → 2 → 3이었다. 다리 시작 돌기 예측은 edge 1 1.30~1.49 s, edge 2 0.23~0.43 s, edge 3 0 s였다.
  - edge 2 시작의 0.2~0.4 s는 edge 1 꼬리 끝에서 되돌아오는 꺾임 때문이다.

#### 11.8.5 Gazebo 판 준비 (돌리지 않음, `results/2026-12-02/cleaner_c2c4_gz/`)

- `build.sh`: 이 작업 폴더를 `~/gg_build/fw-c2c4`에 빌드한다(`fleet_gz_sim`까지, `nice -n 5`).
- `run_all.sh`: 시작 때 `~/ros2camp/.heavy_run.lock`을 잡고 `gz sim`이 돌고 있으면 그만둔다. 도메인은 77이다. 판정 10판을 11.8.1 순서로 돌고, 이어서 참고 2판을 돈다. bag에 `/pode3/odom`, `/pode3/amcl_pose`, `/pode3/scan`, tf가 들어가므로 기준 2의 남은 원인(모퉁이 뒤 odom · AMCL · 참 자세)을 이 판에서 가를 수 있다.
- 참고 판 자리는 사람·로봇 겹침 때문에 바꿨다. 사람의 처음 자리(1.78, 0.46)는 WORK_DOCK 칸(운송 로봇 도킹)이라, edge 1 끝으로 옮겼다.
  - R1: 상자 0.12 x 0.12 x 0.25 m를 (1.30, 0.086)에 둔다. edge 1이 나간 뒤 놓기 검사를 지나면 놓고, 60 s 뒤 치운다. 놓기 전에 pode3 x가 1.20 이상이 되면 놓지 않고 `skipped`로 끝난다(그 판은 참고 자료가 없음).
  - R2: edge 1이 나간 뒤 pode3 x가 1.00 이상이 되면 놓기를 시도한다. 원기둥 r 0.05 m를 (1.45, 0.29)에서 (1.45, 0.15)로 0.15 m/s로 옮기고, 12 s 서 있다가 돌아간다.
  - 두 판 모두, 놓기 전에 pode1~3 중심이 모두 0.35 m 밖이어야 한다. 원기둥은 어느 로봇이든 0.183 m 안이면 멈춘다. 1 s 안에 참 위치를 받지 못한 로봇이 있으면 가깝다고 보고 놓지도 움직이지도 않는다.
  - Gazebo 호출(create, remove, set_pose_vector)은 실제로 부르지 않았다. 판에서 처음 확인한다.
- `analysis.sh`: 배치가 끝난 뒤 analyze.py(판정 숫자), spin_check, cause.py를 돌리고, 참고 판은 `ref_check.py`(사건 차례, 장애물 · 벽 최소 틈)로 본다.

#### 11.8.6 사용자 결정이 필요한 것 (기준 2)

- 미달은 남동 모퉁이 직후 동쪽 벽 토막의 추종 오차와 함께 나타난다(인과는 [추측]). 이 꼴이 켬 9판 가운데 2판에서 나왔으므로, 켬 5판 모두 기준 2를 채울 가능성은 낮다([추측]: 2/9 비율이면 5판 모두 통과할 확률은 약 28 %). 1번 고침으로 사라질 근거도 없다.
- 청소 범위를 줄이지 않는 길:
  - (나) 가장자리 다리의 좁은 모퉁이를 더 천천히 돈다. FollowWall.rpp의 `regulated_linear_scaling_min_radius`나 속도를 바꾸는 방법이다. 흉내로는 효과를 볼 수 없어서 Gazebo로만 확인할 수 있다.
  - (다) 이번 배치 bag(odom, AMCL, 참 자세, cmd_vel)으로 모퉁이 뒤 오차가 어디서 오는지 먼저 가른다.
- 청소 범위를 줄이는 길: (가) 동쪽 벽 토막 선을 벽에서 1 cm쯤 떼거나 토막을 없앤다. 사용자 지시에 따라 하지 않았다.

#### 11.8.7 Codex 검토와 처리

- 코드 `5509fa4c..2bc7b8b0`: [확정] `stop_point`가 양 끝이 원 밖이면서 원을 가로지르는 선분을 놓친다. 확인했고, 시험을 먼저 쓴 뒤 `first_within`으로 고쳤다(`da782a98`). [추측] 후보가 없으면 꼬리 없이 그대로 둔다는 지적은 의도한 동작이고 커밋 메시지에 적혀 있어 고치지 않았다.
- 재검토 `2532d9e9..da782a98`: [확정] 판별식이 부동소수점 오차로 약 −1e-16이 되는 접선 근처 선분을 건너뛴다. 원 둘레에 1e-16 m 안으로 스치는 경우라 멈춤 판단이 실제로 달라지지 않으므로 고치지 않았다.
- 문서 11.8: H4-b 판정 범위(11.5 두 판은 0.3 s 기준을 넘음), 끔 판 근거의 한계, 기준 2 인과와 1번 고침 효과의 [추측] 표시, 참고 판 조건(R1 `skipped`, R2 x ≥ 1.00), 놓기 검사가 받은 위치만 보던 점을 지적받았다. 문서를 고치고, `ref_mover.py`는 위치를 받지 못한 로봇이 있으면 놓거나 움직이지 않게 고쳤다.

#### 11.8.8 Gazebo 결과 (12-03 02:57~04:15, 집 PC WSL, 도메인 77)

- 판을 돌린 코드: `f7f7cd5f`(11.8.3 고침 + `ref_check.py` 경로만 고침). 빌드 `~/gg_build/n3_fw-c2c4`. 판 폴더 WSL `/home/pjw/gz_runs/fw_c2c4_d3d/<번호>_<이름>/`(bag 포함, 저장소에 넣지 않음). 사용자 지시(12-03 0시)로 밤 대기열에서 돌았고, 무거운 실행 잠금은 대기열이 쥐었다.
- 학원 PC용 `run_all.sh` · `analysis.sh`를 이 PC 경로로 바꾼 사본으로 돌렸다. 바꾼 줄은 `results/2026-12-02/cleaner_c2c4_gz/home_pc/*.diff`다.
- **첫 배치는 버렸다.** 00:47~02:56에 돈 첫 배치는 사본에 `GALLIUM_DRIVER=d3d12`가 빠졌고, 실시간 비가 0.40~0.42였다(12-01 같은 배치는 0.997, d3d12를 넣은 다시 돌기는 0.997~1.001). lidar를 GPU가 아닌 소프트웨어로 그린 탓으로 보지만, 실제 렌더러는 확인하지 않았다([추측]). 판당 13~15분이 걸렸고 2_off · 3_off는 15분 상한에 걸렸다. 밤 계획의 "판마다 실시간 비 0.9 이상" 규칙대로 그때까지의 판(1_on~8_on 끝, 9_on 도중 멈춤)을 모두 버리고, d3d12를 넣어 12판을 처음부터 다시 돌았다. 버린 배치는 분석하지 않았다. 판마다 실시간 비는 `rtf_runs.txt`에 있다.
- 다시 돈 12판은 실시간 비 0.997~1.001이었다. 모두 모니터가 끝냈다(`scenario PASS`, 출고 8/8, 340~361 s). 시간 상한 · 메모리 멈춤은 없었고, MemAvailable 최저 10360 MB, gz sim RSS 최대 3772 MB, LOCALIZING이 30 s를 넘은 로봇은 없었다. `launch exit 1`은 11.3과 같은 종료 방식이다.
- `analysis.sh`는 이 PC에서 첫 줄의 `set -u` 때문에 `/opt/ros/jazzy/setup.bash`에서 멈췄다. 사본에서 `set -u`를 환경 설정 뒤로 옮겨 돌렸고, 저장소의 `analysis.sh`도 같이 고쳤다. 판정 숫자는 그대로 `cleaner_fix_gz/analyze.py`로 냈다(`analysis.jsonl`, 표는 `table.md`).

| 판 | CLEAN_STUCK | 출고 | 가장자리 틈 2~4 cm 비율 (p0/p50/p100 mm) | 먼 줄 shift ≠ 0 | 가장자리 다리 제자리 돌기 최대 | 최소 틈 바깥 벽 / 진열대 |
|---|---|---|---|---|---|---|
| 1_on | 0 | 8 | 100 % (20.1/25.0/37.9) | 0.00 % (1989 표본) | 1.10 s (edge 2) | 20.1 / 44.1 mm |
| 2_off | 0 | 8 | 53.0 % (25.9/37.6/58.3) | — | 1.10 s (edge 2) | 24.0 / 39.3 mm |
| 3_off | 0 | 8 | 42.5 % (24.9/44.3/58.0) | — | 1.10 s (edge 1) | 23.9 / 41.6 mm |
| 4_on | 0 | 8 | 99.1 % (21.9/27.1/41.8) | 0.00 % (1909 표본) | 1.20 s (edge 2) | 21.9 / 33.9 mm |
| 5_on | 0 | 8 | 100 % (21.2/27.1/37.9) | 0.00 % (1918 표본) | 1.30 s (edge 2) | 21.0 / 40.2 mm |
| 6_off | 0 | 8 | 51.3 % (24.4/39.7/58.5) | — | 1.45 s (edge 1) | 24.0 / 32.9 mm |
| 7_off | 0 | 8 | 59.3 % (23.8/39.5/59.8) | — | 1.15 s (edge 2) | 23.3 / 44.3 mm |
| 8_on | 0 | 8 | 100 % (21.9/26.4/37.3) | 0.00 % (1873 표본) | 1.10 s (edge 1) | 21.9 / 40.5 mm |
| 9_on | 0 | 8 | **86.0 %** (16.7/25.6/37.6) | 0.00 % (1866 표본) | 1.25 s (edge 2) | 16.7 / 42.3 mm |
| 10_off | 0 | 8 | 62.4 % (21.3/37.9/58.0) | — | 1.15 s (edge 2) | 19.6 / 37.7 mm |

11.2 기준 판정 (판 수와 짝은 11.8.1):

| # | 기준 | 결과 | 판정 |
|---|---|---|---|
| 1 | CLEAN_STUCK 켬 ≤ 끔 | 켬 0, 끔 0 | 통과 |
| 2 | 가장자리 틈 2~4 cm ≥ 90 % (켬 판 모두) | 100, 99.1, 100, 100, 86.0 % | **미달** (9_on) |
| 3 | 먼 줄 shift ≠ 0 ≤ 5 % (켬 판 모두) | 다섯 판 모두 0.00 % | 통과 |
| 4 | 가장자리 다리 제자리 돌기 ≤ 3 s (켬 판) | 1.10, 1.20, 1.30, 1.10, 1.25 s | 통과 |
| 5 | 접촉 없음 (모든 판) | 바깥 벽 최소 16.7 mm, 진열대 최소 32.9 mm | 통과 |
| 6 | 짝마다 출고 켬 ≥ 끔 − 1 | 다섯 짝 모두 8 대 8 | 통과 |

- 이 브랜치는 이번에도 11.2 기준을 다 채우지 못했다(기준 2, 켬 다섯 판 중 한 판). 기준은 결과를 본 뒤 바꾸지 않았다.
- 기준 4(고침 ①의 효과): 열 판 모두 가장자리 다리 끝의 마치기 · 물러나기가 없었다(`cause.jsonl`의 `sent_edge_end` 0, `sent_edge_back` 0). 11.7에서 2.5~2.7 s였던 edge 3 첫 제자리 돌기는 없어졌다. 켬 판의 edge 3 돌기는 다리 끝 서쪽 벽 dip에서만 0.55~0.75 s였다(`spin_check.txt`). 가장자리 다리 제자리 돌기 최대는 켬 1.10~1.30 s, 끔 1.10~1.45 s이고, 모두 edge 1 · 2에서 났다. edge 2는 판마다 0.90~1.30 s였다. 이 값은 다리 전체에서 돈 시간의 합이라, 11.8.4 헤드리스의 다리 시작 돌기 예측(edge 2 0.23~0.43 s)과 같은 양이 아니다.
- 기준 2(9_on 미달): 2~4 cm 밖 30표본이 모두 edge 2 끝 dip의 동쪽 벽(x 1.901~1.905, y 0.166~0.220, yaw 75~105°)이고, 틈은 16.7~19.3 mm다. 11.8.2의 꼴(남동 모퉁이 직후 동쪽 벽 토막)과 같은 자리다. 그때 AMCL x − 참은 +6.9~+17.2 mm(벽 쪽), 경로 편차는 7.3~10.7 mm였다. FollowWall은 30표본 모두 `wall_seen` 참이었고 `applied_shift`는 0~7.7 mm, e = meas − exp는 −7.0~+11.0 mm였다.
  - 같은 토막 표본(판마다 28~30개)은 다른 아홉 판(켬 4 · 끔 5)에서 모두 2~4 cm 안이었다. 11.8.2에서는 끔 판에도 같은 자리 미달이 있었지만(12-01 3_off, 11.5 6_off), 이번 끔 다섯 판에서는 나오지 않았다.
  - 켬 판에서 이 꼴이 나온 판은 지금까지 14판 중 3판이다(12-01 5_on, 11.7 1_on, 이번 9_on). 11.8.6의 예상(켬 5판 모두 통과할 확률 약 28 %, [추측])대로 이번에도 한 판에서 나왔다.
  - 이번 bag에는 `/pode3/odom` · `/pode3/amcl_pose` · 참 자세 · `cmd_vel`이 있어 11.8.6 (다)(모퉁이 뒤 오차의 출처 가르기)를 할 수 있다. 이번 밤에는 하지 않았다.
- 기준 5: 바깥 벽 5 mm 밑 표본은 열 판 모두 없었다(`wall_contacts_lt5mm` 빈 목록). 판 전체 최소 바깥 벽 틈 16.7 mm는 9_on의 위 dip에서 났다.
- 참고 2판(판정 밖): 두 판 모두 장애물을 놓지 못했다(`ref_mover.jsonl`의 `place` `ok: false`). launch는 자기 자식 프로세스에게만 `GZ_PARTITION=fleet_gz_<도메인>` · `GZ_IP`를 준다(`launch_parts.py`). `run_all.sh`가 따로 띄운 `ref_mover.py`에는 이 값이 없어 Gazebo 서비스를 찾지 못한 것으로 본다([추측], 코드로만 확인). R2의 `hold` 기록은 로봇 참 위치와 원기둥이 있어야 할 자리의 거리로 남는다. 생성 요청이 성공으로 확인되지 않았으므로(응답을 못 받은 경우도 `ok: false`다) 장애물이 실제로 있었는지는 기록으로 확정할 수 없고, 없었다고 본다([추측]). 그래서 `ref_check.jsonl`의 장애물 틈(−55.6 mm, −41.8 mm)은 쓰지 않는다. `run_all.sh`가 launch와 같은 값(`GZ_PARTITION`은 이미 있으면 그대로, 없으면 `fleet_gz_77`, `GZ_IP`는 늘 `127.0.0.1`)을 내보내게 고쳤다. launch가 쓰는 파티션은 바뀌지 않는다. 학원 PC에서도 `GZ_PARTITION`이 설정되지 않은 쉘이면 같은 문제가 났을 것이다([추측], 학원 PC 환경은 확인하지 않음).
- 참고 2판 다시 돌기(12-03 05:52~06:16, 판정 밖): 고친 `run_all.sh`(`c928fc97`)의 집 PC 사본으로 `11 12`만 돌았다(사본 차이 `home_pc/run_all_refs_rerun.diff`, 판 폴더 WSL `/home/pjw/gz_runs/fw_c2c4_refs2/`). 실시간 비는 R1 1.0, R2 0.999다(`rtf_refs_rerun.txt`). 결과는 `ref_check_rerun.jsonl`, `ref_lap_rerun.txt`, `ref_stuck_check.txt`(`ref_stuck_check.py`가 만듦)다.
  - R1(상자): 이번에는 놓기 조건에서 건너뛰었다(`skipped`). edge 1을 보낸 306.5 s에 pode3이 이미 x 1.335로 `x_max`를 지나 있었다. 상자가 없었으므로 R1이 보려던 멈춤 → 미룸 → 물러나기는 이번에도 보지 못했다. 바퀴는 420.4 s에 14/14줄, 덮은 비율 0.935로 끝났고, 바깥 벽 최소 틈은 20 mm다.
  - R2(사람): 이번에는 원기둥 생성이 성공했다(`place` `ok: true`, 284.0 s, (1.45, 0.29)). 그 뒤 0.95 s 동안 (1.45, 0.15)로 내리는 위치 요청을 보냈지만, `ref_mover.py`는 위치 요청의 응답을 확인하지 않는다. [확정] 그 뒤 pode3의 CLEAN 사건에 멈춤 · 미룸이 없고, 287 s 명령은 v 0.12 m/s · w 0.44 rad/s다. 287.5 s부터 판이 끝난 893 s까지 pode3의 참 자세가 (1.38, 0.083)에서 움직이지 않았다. 그동안 몸 발자국과 남쪽 벽의 틈은 −0.3 ~ −2.0 mm로, 기준 5의 셈으로는 접촉이다. [추측] 원기둥이 요청한 자리에 있었다면 pode3은 사람과 남쪽 벽 사이로 들어간 것이다. 요청한 위치로 잰 사람과의 최소 틈은 1.9 mm(287.26 s)지만, 실제 원기둥 위치로 잰 값은 아니다.
  - [확정] 참 자세가 멈춘 뒤에도 288~330 s의 표본에서 odom은 명령대로 움직였고(표본 v 0~0.12 m/s), AMCL도 odom을 따라갔다. 마지막 AMCL 갱신(339.9 s)은 (0.19, 0.03)으로, 참 자세와 약 1.2 m 어긋났다. 340 s 뒤로는 명령이 나오지 않았고(다음 `cmd_vel`은 판 끝 893.3 s의 0), 340 · 400 · 600 · 880 s 표본의 odom 위치는 같다(`ref_stuck_check.txt`, 회전은 따로 보지 않음). 관제는 이 추정으로 edge 1(290.4 s)과 edge 2(302.8 s)를 마쳤다고 기록했다. 339.7 s부터는 edge 3에서 "the way to the join point does not pass the sweep" → 물러나기 → "cannot back off the edge"(`CLEAN_STUCK`)를 111번 되풀이하다가 15분 상한(exit 124)에 끝났다.
  - [추측] 움직이지 않는 원기둥과 벽 사이 틈이 몸이 지나기에 모자라 끼였고, 바퀴가 헛돈 만큼 odom이 늘었다. AMCL이 라이다로 어긋남을 바로잡지 못한 까닭은 보지 않았다. 실제 사람은 비켜서므로 끝없이 끼인 것은 이 장면(움직이지 않는 원기둥) 탓이 크다. 그래도 (가) 가장자리 다리에서 앞을 막은 사람 앞에 멈추지 않은 점과 (나) 로봇이 못 움직이는데 관제가 위치 추정만 믿고 가장자리 다리를 마친 것으로 센 점은 장면과 상관없이 볼 거리다.
- 남은 것: R1은 첫 실행에서는 놓기 요청이 실패했고(`ok: false`), 다시 돌기에서는 놓기 조건(`x_max`)으로 건너뛰었다. 두 번 모두 상자가 놓였다고 확인되지 않아 R1은 아직 보지 못했다. R2의 (가) · (나) 원인 가르기, 기준 2의 남은 원인 가르기(11.8.6 (다)), 11.8.6의 사용자 결정.

#### 11.8.9 12-03 사용자 결정과 R2 코드 읽기 (코드만 읽음, 판은 돌리지 않음)

사용자 결정(12-03 오전, 결정 정리 2번 "제안대로"):

- 기준 2: 오늘 밤 집 PC에서 11.8.6 (다)(이번 bag으로 모퉁이 뒤 오차의 출처 가르기)를 먼저 하고, 그 결과로 (나)로 고칠지 그대로 받아들일지 정한다. 기준은 바꾸지 않았다.
- R2: (가) 사람 앞에서 멈추지 않은 문제는 오늘 코드를 읽는다(아래). (나) 끼였는데 진행으로 센 문제는 끼임을 알아챌 방법이 따로 필요해 Sprint 6으로 넘긴다.
- FollowWall과 가장자리 한 바퀴는 기본 꺼짐(`clean_edge_every: 0`) 그대로다. 실물 청소 판에서는 사람이 로봇 앞을 막지 않고 옆에서 건너기만 하고, STOP을 준비한다.

R2에서 멈춤 · 미룸이 없었던 까닭(바탕 `bffd0679`):

- [확정] **시뮬 판에서는 FollowWall 안 RPP의 충돌 검사가 꺼져 있었다.** 시뮬 launch 인자 `fixed_line_collision_check`의 기본이 false다(`sim/fleet_gz_sim/launch/gz.launch.py:61`).
  이 값이면 `sim_nav_params`가 FollowPath · Through · Reverse의 `use_collision_detection`을 false로 덮는다(`sim/fleet_gz_sim/fleet_gz_sim/launch_parts.py:198-204`).
  `with_follow_wall`은 FollowPath의 `use_collision_detection`을 FollowWall의 품은 RPP에 그대로 복사한다(`pode/pode_nav_config/launch/pode_nav_params.py:84`, `:92-93`). 참고 판의 `run_all.sh`는 이 인자를 주지 않았다.
- [확정] (12-03 낮 바로잡음) **실물 기본 설정에서도 고정 경로와 FollowWall의 충돌 검사는 꺼져 있다. 그래서 R2는 실물 기본과 같은 조건이었다.**
  - 저장소 원본 `pode/pode_nav_config/params/nav2_params.yaml`의 값은 true다(FollowPath `:128`, FollowPathThrough `:163`, FollowPathReverse `:198`). 하지만 실물은 원본을 그대로 쓰지 않는다.
  - `tools/real_pode/start.sh`의 `FIXED_LINE_CHECK` 기본이 0이다(이 브랜치 `:6`, `:57-63`, main `0fe2d70a`에서는 `:6`, `:65-70`). 0이면 `make_params.py`를 `--fixed-line-check` 없이 부른다(`start.sh:86`).
  - `make_params.py`는 그때 FollowPath · FollowPathThrough · FollowPathReverse의 `use_collision_detection`을 false로 쓴 사본을 만든다(`COLLISION_TARGETS` `:28-29`, `write_params` `:122-126`, 인자 `:170-171`).
  - `real_pode.launch.py`는 그 사본을 기본 `params_file`로 쓴다(`:96`). 청소 로봇(`CLEANER=1`, `follow_wall:=true`)이면 `nav2.launch.py:119-121`의 `with_follow_wall`이 FollowPath의 값을 FollowWall의 품은 RPP에 복사한다(`pode_nav_params.py:84`, `:92-93`). 그래서 실물 청소 로봇의 FollowWall도 기본은 충돌 검사 끔이다.
  - 마당 goal(FollowPathGoal)은 끄는 대상이 아니다. 실물은 `pode/pode_avoidance/params/avoidance.yaml:19`의 true 그대로이고(`make_params.py`는 이 파일의 속도만 바꾼다, `AVOID_TARGETS` `:30`), 시뮬도 저장소 기본 goal controller(RPP)에서는 늘 켠다(`launch_parts.py:116`, `:203-204`. `desired_linear_vel`이 없는 다른 플러그인으로 바꾼 경우에는 이 키를 넣지 않는다, `:198-200`).
  - 앞 판(`1a5aa509`)은 이 자리에 '실물 파라미터는 `use_collision_detection: true`라서 R2의 "멈추지 않음"은 실물 설정을 시험한 것이 아니다'라고 적었는데, 원본 파일만 보고 `start.sh` · `make_params.py`가 덮는 것을 놓친 틀린 문장이다.
  - 실물에서 `FIXED_LINE_CHECK=1`로 충돌 검사를 켰을 때 사람 앞에 서는지는 시뮬에서도 실물에서도 재지 않았다.
- [확정] `pode_fsm`의 막힘 검사(costmap에서 앞 0.5 m)는 로봇이 1 s 동안 서 있거나(odom 속도 기준), follow_path가 중단돼 기다리는 중이거나, 이미 막힘일 때만 돈다(`pode/pode_fsm/pode_fsm/obstacle_watch.py:20-39`).
  사람 · 물건 앞의 관제 미룸(`BLOCKED_WAIT` → `CLEAN_LINE_DEFERRED`, `cleaning.py:589-599`, `:1569-1580`)은 로봇의 BLOCKED 보고로 시작한다. 관제는 경로 검사 실패(`:562`)와 다리 실패(`:1417`)로도 미루지만, R2의 edge 1 · 2는 성공으로 끝났다.
- [추측] R2에서는 odom이 명령대로 움직여 "서 있음"이 되지 않았고, 충돌 검사가 꺼져 follow_path도 중단되지 않아 BLOCKED 보고가 나지 않은 것으로 본다. 기록된 odom 표본만으로는 선속도와 회전 속도가 함께 1 s 동안 문턱 밑이었던 적이 없는지, follow_path가 다른 까닭으로 중단되지 않았는지 확정하지 못한다.
- [확정] 원기둥의 실제 자리는 결과 파일로 확정할 수 없다. 브랜치에는 bag과 `ref_mover.jsonl` 원본이 없고, 기록된 원기둥 위치는 요청한 값이다. `ref_mover.py`의 위치 요청(`_push`)은 응답을 버린다(`:140-146`).
- [추측] 최종 참 자세 (1.38, 0.083)에서 발자국과 남쪽 벽의 틈은 −1.3 ~ −1.5 mm이고, 원기둥이 (1.45, 0.15)에 있었다면 원기둥과의 틈은 +2.7 ~ 3.3 mm다. (1.45, 0.29)라면 12.6 cm로 막을 것이 없다. 원기둥이 (1.45, 0.15)에 있었고 몸 폭(0.112 m)보다 좁은 틈(0.10 m)에 끼었다는 쪽과 맞는다. bag의 `/pode3/scan`을 287.5 s 뒤로 보면 확정할 수 있다(집 PC, 오늘 밤).

끼였는데 진행으로 센 까닭:

- [확정] 가장자리 다리의 완료는 위치 추정만 본다. Nav2 follow_path 성공(goal checker는 map 틀 추정 자세), `pode_fsm`의 성공 + 추정 자세 0.15 m 안(`core.py:250-255`), 관제의 보고 자세 0.15 m 안(`cleaning.py:1383-1401`)이다. 참 움직임이나 odom과 명령의 차이를 보는 검사는 없다.
- [추측] Nav2 진행 검사(`SimpleProgressChecker` 0.05 m / 10 s, `nav2_params.yaml:93-96`)도 odom 틀 자세로 재므로, 바퀴가 헛돈 만큼 odom이 늘면 걸리지 않는다.

다음에 할 것:

- (12-03 낮 바로잡음) 시뮬 참고 판을 `fixed_line_collision_check:=true`로 다시 돌리면, 기본이 아닌 설정(실물의 `FIXED_LINE_CHECK=1`에 해당)에서 사람 앞에 서는지를 잴 수 있다(켠다고 멈춤이 보장되지는 않는다). 이것은 실물 기본을 재는 판이 아니라 Sprint 6 정지 장치 후보를 보는 참고 판이다(11.8.10). 위치 요청 응답과 모델 자세도 기록한다.
- 실물 기본 설정에는 가장자리 다리에서 앞을 막은 사람 앞에 서게 하는 controller 충돌 검사가 없다. 오늘 실물 판은 사람이 앞을 막지 않는 조건이라 이것을 재지 않는다.

#### 11.8.10 12-03 낮 학원 PC 판: 충돌 검사를 켠 참고 판과 기준 2 원인 가르기 (방법, 판을 돌리기 전에 적음)

사용자 지시(12-03 낮): 밤에 집 PC에서 하려던 일을 학원 PC에서 당겨서 한다. 11.2 기준과 FollowWall 기본값(꺼짐)은 바꾸지 않는다. 이 절의 판은 모두 판정 밖이고, 11.2 판정은 11.8.8 그대로다. 아래 방법은 결과를 본 뒤 바꾸지 않는다.

공통

- 코드: 패키지 코드는 `4f1af88e`와 같다. 바뀌는 것은 `results/` 아래 스크립트뿐이다. 새 작업 폴더 `wt/fw-c2c4-1203`, 빌드 `~/gg_build/fw-c2c4-1203`, 판 폴더 `~/gz_runs/fw_c2c4_1203/<이름>/`(bag 포함, 저장소에 넣지 않음).
- 판 설정은 11.8.1과 같다: v7, `scenario:=gz_v7`, `cleaners:=pode3`, headless, `end_after_clean_laps:=1`, `clean_edge_every: 1`만 바꾼 설정 사본, `cleaner_follow_wall:=true`, 판 상한 15분, MemAvailable 1500 MB 밑이면 멈춤. 도메인은 61이다(MPPI 세션 65, 실물 6과 다름, `GZ_PARTITION=fleet_gz_61`). Gazebo는 `~/ros2camp/.heavy_run.lock`을 잡고 하나씩 돈다.
- odom 50 Hz(태그 버그): 시뮬 모델의 DiffDrive 태그가 `odom_publisher_frequency`로 적혀 있어 플러그인이 읽지 못한다(`sim/fleet_gz_sim/urdf/pode_sim.urdf.xacro:33`, 읽는 이름은 `odom_publish_frequency`). 그래서 이 절의 판은 모두 odom 50 Hz로 돌았다(실물 30 Hz, `b4_on` bag의 `/pode3/odom` 49.6 Hz). 지금까지의 Gazebo 판도 같다. 12-03 판을 도는 중에 알게 됐고(사용자 알림), 판이 섞이지 않게 이 절의 판은 끝까지 50 Hz로 돈다. 바로잡기는 다른 브랜치에 있다.
- 실시간 비: 판마다 bag의 `/pode3/sim/truth`로 (header 시각 구간) / (기록 시각 구간)을 낸다(`results/2026-12-03/cleaner_c2c4_gz/rtf.py`). 반올림하지 않은 값이 0.9 밑이면 그 판을 버리고 같은 이름으로 다시 돈다. 다시 돌기는 두 번까지다(다른 세션과 나눠 쓰는 잠금을 쥔 시간에 끝을 두려는 것이다). 세 번 모두 밑이면 그 이름은 판이 없다고 적는다. 버린 판은 분석하지 않고 `rtf_runs.txt`에 남긴다.
- 실행 스크립트는 `results/2026-12-03/cleaner_c2c4_gz/run_1203.sh`다. bag 토픽은 11.8.5에 `/pode3/plan`, `/pode3/received_global_plan`을 더했다(내는 노드가 없으면 비어 있다). 충돌 검사를 켠 판에는 `/pode3/local_costmap/costmap`과 `published_footprint`도 더한다.

(A) 충돌 검사를 켠 참고 판 4개 (`fixed_line_collision_check:=true`)

- 목적: 청소 줄 구간에 controller 충돌 검사를 켜는 방법이 Sprint 6 정지 장치 후보가 될 수 있는지 본다. 실물 기본을 재는 판이 아니다(11.8.9 바로잡음).
- `c1_ref_person_cc`, `c2_ref_person_cc`: 11.8.5의 R2(원기둥)와 같은 장면이다. `ref_mover.py`를 고쳐 위치 요청(`set_pose_vector`)의 응답을 `push`로, Gazebo가 `/world/arena/pose/info`로 알리는 모델의 실제 자세를 `model`로 기록한다(`tm`은 Gazebo 메시지의 시뮬 시각이고, 새 메시지가 오지 않으면 적지 않는다). `/pode3/scan`도 bag에 남는다.
- `c3_lap_cc`, `c4_lap_cc`: 장애물 없이 가장자리 한 바퀴를 포함한 청소 한 바퀴다.
- 적을 것과 정의(시간은 시뮬 시간):
  - 원기둥 앞에서 섰는가: 원기둥이 놓인 뒤 치워질 때까지 pode3의 참 속도가 0.01 m/s 밑인 구간이 1 s 넘게 이어졌고, 그동안 몸 발자국과 원기둥(기록된 실제 모델 자세, r 0.05 m)의 틈이 0보다 컸는가. 판 전체의 원기둥 최소 틈과 바깥 벽 최소 틈도 적는다. 틈이 0 이하면 접촉이다.
  - BLOCKED → 미룸: 그 구간에 `/pode3/state`가 BLOCKED를 보고했는가, 관제 사건에 가장자리 다리의 `CLEAN_LINE_DEFERRED`(또는 `CLEAN_LINE_SKIPPED`)가 있는가, 그 뒤 차례(물러나기, 다음 다리, 바퀴 끝)가 어떻게 이어졌는가.
  - 헛멈춤: 원기둥이 월드에 없는 동안의 가장자리 다리에서 (가) `launch.log`에 pode3 controller의 충돌 검사 기록(`collision ahead`)이 나온 때, (나) pode3이 BLOCKED를 보고한 때, (다) 다리 도중 명령 속도가 선속도 · 회전 모두 0으로 0.5 s 넘게 이어진 구간이다. 셋을 따로 세고, 구간마다 참 자세와 바깥 벽 틈을 적는다. (다)는 충돌 검사를 끈 (B) 여섯 판에서도 같은 방법으로 세어 견준다.
  - 기준 2 비율(참고): `analyze.py`의 가장자리 틈 2~4 cm 비율.

(B) 기준 2 원인 가르기 6판 (11.8.6 (다), `b1_on` ~ `b6_on`)

- 11.8.8의 켬 판과 같은 장면 · 설정이다(충돌 검사는 기본 끔). 12-03 밤 집 PC 배치의 bag은 집 PC에만 있어, 같은 설정으로 여섯 판을 새로 돈다. 집 PC bag(9_on 86.0 %) 분석은 밤에 할 일로 남는다.
- 토막: edge 2 다리의 표본 가운데 `analyze.py`의 가장자리 표본 거르기(몸 중심이 바깥 벽 0.12 m 안, 진행 방향이 벽과 15° 안)를 지나고 가장 가까운 바깥 벽이 동쪽인 표본이다(11.8.8에서 판마다 28~30개였던 자리).
- 표본마다 동쪽 벽 틈을 아래처럼 나눈다(벽 쪽이 +, mm). 미달 판이 안 나와도 모든 판의 토막에서 낸다.
  - 틈 = G0 − E − Y
  - G0(경로가 준 틈): 기준 경로에서 몸 중심에 가장 가까운 점의 벽 거리 − 몸 반폭. 기준 경로는 관제가 보낸 edge 2 경로(`fleet_record.jsonl`의 MoveCmd)를 `pode_fsm`의 둥글리기 함수(`geometry.rounded`, 반지름 `turn_radius_m` 0.10 m)로 둥글린 것이다. `pode_fsm`이 다리 시작에서 지금 자세와 잇는 부분(`rounded_rest`의 이음)은 넣지 않는다(토막은 다리 끝 쪽이다). 곧은 토막에서는 86 − 56 = 30 mm다.
  - Y(yaw 몫): 참 yaw에서 몸 발자국이 벽 쪽으로 나온 길이 − 몸 반폭.
  - E(참 자세 대 경로): 참 몸 중심이 기준 경로에서 벽 쪽으로 벗어난 양. E = A + O + S + R로 나눈다.
  - A(AMCL 오차): 그때 쓰이던 AMCL 갱신의 시각에서 (참 자세 − AMCL 자세)의 벽 쪽 성분.
  - O(odom 흐름): (참 자세 − 제어기가 쓴 추정 자세)의 벽 쪽 성분에서 A를 뺀 것. 추정 자세는 그 AMCL 갱신이 정한 map→odom에 `/pode3/odom`을 이은 것이다. AMCL 갱신 뒤 odom이 참 움직임과 어긋난 양이다.
  - S(FollowWall 보정): 그때 FollowWall이 몸 자리의 경로를 옮긴 양의 동쪽 성분이다. `applied_shift`(스칼라, + 벽 쪽) × 경로 끝 감쇠 무게 min(1, 남은 경로 길이 / `shift_taper_length` 0.20 m) × 잰 벽 법선의 동쪽 성분으로 낸다(`follow_wall.cpp:288-289`, `:306-307`, `wall_geometry.cpp:393-398`). 남은 경로 길이는 추정 자세에서 가장 가까운 기준 경로 점부터 끝까지, 법선은 상태 메시지의 맞춘 직선과 추정 yaw로 구한다. 감쇠 전 `applied_shift`도 함께 적는다.
  - R(제어 나머지): (추정 자세 − 기준 경로)의 벽 쪽 성분에서 S를 뺀 것. 제어기가 자기가 아는 자세로도 옮긴 경로를 못 따라간 양이다.
- 사용자 지시의 세 몫과의 관계: 지시는 "AMCL 오차(AMCL 자세 대 참 자세) · odom 흐름 · 경로 추종 오차(참 자세 대 경로)"였다. 참 자세 대 경로는 앞의 둘을 품은 전체(E)라서 셋이 서로 더해지지 않는다. 그래서 E를 전체로 적고, 더해지는 몫으로 A · O에 제어기가 본 추종 오차(S + R)를 따로 낸다.
- 판마다 토막 표본의 평균과, 틈이 가장 작은 표본에서의 값을 표로 적는다. 미달 꼴(토막 표본 가운데 틈 2 cm 밑이 하나라도 있는 판)의 수와 `analyze.py`의 기준 2 비율도 적는다.
- 추정 자세를 만든 방법이 맞는지는 bag의 tf(map→odom)와 견줘 확인하고, 차이를 적는다.

#### 11.8.11 c1 판 결과와 참고 판 방법 바꿈 (12-03 13:25, d 판을 돌리기 전에 적음)

c1 판(`c1_ref_person_cc`, `fixed_line_collision_check:=true`, 원기둥 장면, 13:05~13:20)

- 실시간 비 0.9585로 남긴 판이다. 판은 15분 상한에 걸렸다(`launch exit 124`).
- 원기둥은 놓이지 않았다. `ref_mover.jsonl`이 비어 있다: 청소 로봇이 edge 1 다리에 이르지 못해 놓기 조건(`CLEAN_SENT edge 1`)이 오지 않았다. 그래서 이 판으로는 원기둥 앞 멈춤과 가장자리 다리의 헛멈춤을 볼 수 없다.
- [확정] pode3의 마지막 CLEAN 사건은 219.5 s의 `CLEAN_YIELD goes for pode1 to (1.338, 0.537): stands in pode1's way`다. 그 뒤 판 끝(854 s)까지 청소 사건이 없다.
- [확정] `launch.log`의 `RegulatedPurePursuitController detected collision ahead!`는 pode1 565줄(7묶음), pode3 97줄(4묶음), pode2 21줄(1묶음)이다. `Controller patience exceeded`는 pode1 21번, pode3 4번, pode2 1번이고, pode1의 `pode_fsm`은 `RECOVERING -> BLOCKED`를 기록했다. pode1과 pode3의 첫 묶음은 같은 때(로그 시작 뒤 242 s)에 시작한다.
- [추측] 비키던 청소 로봇과 운반 로봇 pode1이 서로를 충돌 검사로 보고 섰고, 그 뒤 판이 풀리지 않았다(자리와 차례는 11.8.12에서 bag으로 확인한다).
- 이 스위치는 세 로봇 모두의 고정 경로 충돌 검사를 켠다. `README.md:145`는 충돌 검사를 켠 채로는 "세 대 경기는 끝나지 않는다"고 적고 있다. 그 근거인 `sim/fleet_gz_sim/results/fixed_line_results.md`의 "세 대 경기"(11-13, D2 배치) 표에서는 6판 가운데 1판(l3g3)만 8/8로 끝났다. 판 전체 스위치로는 청소 로봇이 가장자리 다리에 이르기 전에 판이 멈출 수 있어, 보려던 것을 재지 못한다.

바꾼 방법

- 청소 로봇에만 고정 경로 충돌 검사를 켜는 시뮬 전용 launch 인자 `cleaner_collision_check`(기본 false)를 더했다(`0eeb11d8`, 시험 먼저 `a720e663`, `sim/fleet_gz_sim/launch/gz.launch.py`). 켜면 `cleaners`에 든 로봇의 FollowPath · FollowPathThrough · FollowPathReverse가 켜지고, FollowWall은 FollowPath 값을 따른다. 운반 로봇은 `fixed_line_collision_check`(기본 끔)를 따른다. 기본값에서는 주행이 바뀌지 않는다.
- 참고 판 4개를 이 인자로 돈다(`run_1203b.sh`, 빌드 `~/gg_build/fw-c2c4-1203b`): `d1_ref_person_cleaner_cc` · `d2_ref_person_cleaner_cc`(원기둥), `d3_lap_cleaner_cc` · `d4_lap_cleaner_cc`(장애물 없음). c2~c4는 돌지 않는다.
- 적을 것과 정의는 11.8.10 (A) 그대로다. 바뀐 것은 충돌 검사를 켜는 대상(세 로봇 → 청소 로봇)뿐이다.
- 이 바꿈은 c1 결과를 본 뒤에 정했다. 지시는 `fixed_line_collision_check:=true`였지만, 지시의 목적("청소 줄 구간에 충돌 검사를 켜는 방법이 정지 장치 후보가 될 수 있는지")에는 청소 로봇만 켜는 쪽이 맞다고 판단했다.
- 한계: 청소 로봇의 줄 · 양보 · 가장자리 다리가 모두 켜진다. 그래서 청소 로봇이 운반 로봇을 보고 서는 일은 이 판에서도 생길 수 있다. 실물에는 같은 이름의 스위치가 없다. 실물은 로봇마다 `start.sh`를 따로 띄우므로, 청소 로봇만 `FIXED_LINE_CHECK=1`로 띄우면 같은 설정이 된다(실물에서 재지 않았다).

#### 11.8.12 기준 2 원인 가르기 결과 (12-03 13:21~14:08, `b1_on` ~ `b6_on`)

판

- 여섯 판 모두 첫 시도에서 남겼다(실시간 비 0.9865, 0.9881, 0.9948, 0.9998, 0.9989, 0.9994, `rtf_runs.txt`). 여섯 판 모두 모니터 PASS, 출고 8/8, CLEAN_STUCK 0, 바깥 벽 5 mm 밑 표본 0이다.
- 표 전체는 `results/2026-12-03/cleaner_c2c4_gz/tables.md`, 값은 같은 폴더의 `stub_split.jsonl` · `stub_split_e1s.jsonl` · `analysis_b.jsonl` · `cause_b.jsonl`에 있다.
- 이 판들은 판정 밖이다(11.8.10). 아래 비율은 11.2 기준 2와 같은 계산(`analyze.py`)이지만 참고 값이다.

기준 2 비율과 2~4 cm 밖 표본의 자리

| 판 | 기준 2 비율 | 끝낸 가장자리 다리 | 2 cm 밑 표본의 자리(표본 수) |
|---|---|---|---|
| b1_on | 87.7 % | 4/4 | edge 2 동쪽 벽 토막 26 |
| b2_on | 60.3 % | 3/4 (edge 0 미룸 3번 뒤 건너뜀) | edge 2 동쪽 벽 토막 30, edge 1 남쪽 벽 28 (4 cm 넘음 2: edge 2 남쪽 벽) |
| b3_on | 100 % | 3/4 (같음) | 없음 |
| b4_on | 100 % | 3/4 (같음) | 없음 |
| b5_on | 80.8 % | 3/4 (같음) | edge 1 남쪽 벽 28 |
| b6_on | 86.6 % | 4/4 | edge 2 동쪽 벽 토막 29 |

- 90 % 밑인 판은 여섯 가운데 넷이다(b1, b2, b5, b6). 동쪽 벽 토막 미달 꼴은 셋(b1, b2, b6)이다.
- **새로 본 것**: edge 1 남쪽 벽(x 1.28~1.37, yaw −15~+15°)에서도 2 cm 밑 표본이 두 판(b2, b5)에서 나왔다. 틈은 18.1~19.9 mm다. 11.8.8까지의 미달 표본은 모두 동쪽 벽 토막이었다. 이 꼴이 나온 두 판은 edge 0을 건너뛴 판이다(건너뛴 네 판 가운데 둘). edge 0을 돈 두 판(b1, b6)에서는 edge 1 표본의 x 범위가 1.17~1.39로 더 길고 2 cm 밑 표본이 없다.
- 지금까지 집 PC 켬 판에서는 동쪽 벽 토막 꼴이 14판 가운데 3판이었다(11.8.8). 이 PC 여섯 판의 비율(3/6, 기준 2 미달 4/6)이 더 높다. PC가 달라서인지는 가리지 않았다.

동쪽 벽 토막의 세 몫 (edge 2, 표본 평균, mm, 벽 쪽이 +, `stub_split.py`)

틈 = G0 − E − Y, E = A + O + S + R (정의는 11.8.10 (B))

| 판 | 표본 | 틈 | G0 | E 참 자세 대 경로 | A AMCL 오차 | O odom 흐름 | S FollowWall | R 제어 나머지 | Y yaw | 2 cm 밑 |
|---|---|---|---|---|---|---|---|---|---|---|
| b1_on | 29 | 18.8 | 30.5 | 8.6 | −12.7 | −0.1 | 6.7 | 14.7 | 3.0 | 26 |
| b2_on | 30 | 15.3 | 30.4 | 12.0 | −15.8 | −0.2 | 3.5 | 24.4 | 3.1 | 30 |
| b3_on | 29 | 23.0 | 31.1 | 5.0 | −9.5 | 0.0 | 0.7 | 13.8 | 3.1 | 0 |
| b4_on | 30 | 23.3 | 31.1 | 4.7 | −8.4 | −0.2 | 4.5 | 8.9 | 3.1 | 0 |
| b5_on | 30 | 24.0 | 31.0 | 4.0 | −14.6 | −0.1 | 2.1 | 16.5 | 3.1 | 0 |
| b6_on | 30 | 18.4 | 30.3 | 8.8 | −18.8 | −0.1 | 8.0 | 19.7 | 3.1 | 29 |

- 항등식 오차는 최대 0.0 mm, `analyze.py`의 틈과 차도 최대 0.0 mm, bag의 `map → odom` tf와 계산한 변환의 차도 0.0 mm다.
- 토막은 y 0.16~0.23의 약 1 s(29~30표본)이고 그동안 yaw가 75°에서 105°로 돈다. 그 안에 AMCL 갱신이 27~28번 있고, 갱신 나이는 0.06~0.24 s다.
- [확정] **이 토막 표본에서 odom 흐름(O)은 틈을 줄인 몫이 아니다.** 여섯 판 모두 절댓값 0.3 mm 안이다.
- [확정] **이 토막 표본에서 AMCL 오차(A)는 틈을 넓히는 쪽 값이다.** 여섯 판 모두 음수(−8.4 ~ −18.8 mm)다. AMCL이 로봇을 참 자세보다 벽 쪽으로 보고 있어서, 추정 자세로 경로를 따르는 로봇의 참 자세는 그만큼 벽에서 멀다. 11.7의 "[추측] 치우침이 원인"은 이 여섯 판의 분해값과 맞지 않는다. 다만 A가 없었다면 로봇이 어떻게 움직였을지는 이 분해로 알 수 없다(FollowWall 보정 S가 A에 따라 달라진다).
- [확정] **경로 추종 오차(E)가 미달 판과 통과 판을 가른다.** 미달 세 판은 8.6~12.0 mm, 나머지 세 판은 4.0~5.0 mm다. 경로가 준 틈(G0)이 30 mm이고 yaw 몫(Y)이 3 mm라, E가 약 7 mm를 넘으면 틈이 20 mm 밑으로 내려간다.
- [확정] E 안에서 벽 쪽 값은 제어 나머지(R)와 FollowWall 보정(S) 둘이고, 큰 쪽은 R이다. R은 추정 자세가 옮긴 경로보다 벽 쪽에 있는 양이고, 여섯 판 모두 8.9~24.4 mm다(토막 첫 표본부터 크다: 미달 판 16.9~22.2 mm). FollowWall 보정(S)은 0.7~8.0 mm로 벽 쪽이다(A를 되돌리는 방향, 경로 끝 감쇠로 작게 걸림).
- [추측] R은 남동 모퉁이를 돈 직후의 값이므로, 모퉁이에서 바깥쪽(동쪽 벽 쪽)으로 부푼 양으로 본다. 통과한 세 판도 R만으로는 7 mm를 넘는다(8.9~16.5 mm). 이 판들은 A가 R을 덜어 통과했다.

edge 1 남쪽 벽 (판을 본 뒤 더한 분석, 방법은 같고 `--leg "edge 1" --wall S`)

| 판 | 표본 | 틈 | G0 | E | A | O | S | R | Y | 2 cm 밑 |
|---|---|---|---|---|---|---|---|---|---|---|
| b1_on | 47 | 23.6 | 30.0 | 3.5 | −8.1 | 0.1 | 6.7 | 4.8 | 2.9 | 0 |
| b2_on | 30 | 18.8 | 30.0 | 8.0 | −6.9 | 0.1 | 7.4 | 7.4 | 3.1 | 28 |
| b3_on | 30 | 22.3 | 30.0 | 4.6 | −11.7 | 0.1 | 13.2 | 3.0 | 3.1 | 0 |
| b4_on | 30 | 23.5 | 30.0 | 3.3 | −12.8 | −0.2 | 14.5 | 1.8 | 3.1 | 0 |
| b5_on | 30 | 19.0 | 30.0 | 7.9 | −15.0 | −0.1 | 12.3 | 10.7 | 3.1 | 28 |
| b6_on | 51 | 27.2 | 30.1 | 0.0 | −12.1 | −0.2 | 9.5 | 2.9 | 2.8 | 0 |

- 여기서도 O는 0.2 mm 안이고 A는 모두 음수다. S(6.7~14.5 mm)가 A를 거의 되돌린다. 미달 두 판은 R이 7.4, 10.7 mm이고, 나머지는 1.8~4.8 mm다.
- 이 분석은 11.8.10에 미리 적지 않았다. 판을 본 뒤, 동쪽 벽 토막과 같은 식으로 더했다.

미달 판 수와 집 PC bag

- 지시의 "86 % 같은 미달 판"은 이 PC에서 세 판 나왔다(b1 87.7 %, b6 86.6 %, b2 60.3 %). 미달 꼴이 나오지 않은 경우의 문장은 쓸 일이 없었다.
- 집 PC의 12-03 밤 bag 분석은 오늘 밤 할 일로 남는다. 같은 스크립트(`stub_split.py`)로 돌리면 된다.

의견: (나) 모퉁이 감속으로 고칠지, 받아들일지

- 가른 결과로는 (나)가 겨냥하는 몫이 맞다([추측]). 벽 쪽 값 가운데 가장 큰 것이 R(모퉁이를 돈 뒤 추정 자세가 옮긴 경로 바깥에 있는 양)이고, 이 표본에서 AMCL과 odom 몫은 틈을 줄이지 않았다. R이 모퉁이를 도는 방식에서 온다는 것은 이 분해로 확정되지 않는다(R은 옮긴 경로와의 차라, 보정이 바뀌는 동안의 뒤따름도 들어 있다). (나)를 해 보면 그것이 가려진다.
- 다만 (나)만으로 기준 2를 채운다고 보기는 어렵다([추측]). 이유는 둘이다.
  - 동쪽 벽 토막은 통과 판도 R이 8.9~16.5 mm다. 통과는 AMCL 오차(A)가 반대쪽으로 덜어 준 덕이다. A는 고칠 대상이 아니라 그때그때 다른 값이므로, R 자체를 약 7 mm(여유 10 mm − yaw 몫 3 mm) 안으로 줄여야 한다. 절반 넘게 줄여야 하는 양이다.
  - edge 1 남쪽 벽 꼴(b2, b5)은 남동 모퉁이가 아니라 줄에 들어서는 자리다. 모퉁이만 늦추면 이 꼴은 남는다. 고친다면 "벽과 나란한 줄에 들어서는 구간"을 함께 늦춰야 한다.
- 받아들이는 쪽은 이 PC 결과로는 권하기 어렵다. 여섯 판 가운데 네 판이 90 % 밑이고, 최소 틈이 14.6 mm까지 내려갔다(접촉은 없음, 5 mm 밑 표본 0).
- 권하는 순서: (1) 오늘 밤 집 PC bag을 같은 스크립트로 갈라, 집 PC에서도 R이 같은 크기인지와 edge 1 꼴이 있는지 본다. (2) (나)를 한다면 모퉁이와 줄 진입을 함께 늦추고, 같은 여섯 판 · 같은 분해로 R이 줄었는지 본다. 기준과 기본값은 바꾸지 않았다. 고칠지 받아들일지는 사용자 결정이다.

#### 11.8.13 충돌 검사를 켠 참고 판 결과 (12-03, c1 13:05, d1~d4 14:09~14:54, 판정 밖)

판 (값은 `results/2026-12-03/cleaner_c2c4_gz/ref_cc.jsonl` · `analysis_cc.jsonl`, 표는 `tables.md`)

| 판 | 켠 대상 | 장면 | 실시간 비 | 판 끝 | 청소 로봇이 간 곳 |
|---|---|---|---|---|---|
| c1_ref_person_cc | 세 로봇 | 원기둥 | 0.9585 | 상한 15분 | 220.7 s에 격리(양보 이동이 `NAV_ABORTED` 3번). 가장자리에 이르지 못함 |
| d1_ref_person_cleaner_cc | 청소 로봇 | 원기둥 | 0.9990 | 상한 15분 | edge 0 끝, edge 1에서 원기둥 앞에 섬 |
| d2_ref_person_cleaner_cc | 청소 로봇 | 원기둥 | 0.9935 | 상한 15분 | 222.5 s에 격리(c1과 같은 꼴). 가장자리에 이르지 못함 |
| d3_lap_cleaner_cc | 청소 로봇 | 장애물 없음 | 0.9699 | 모니터 PASS, 출고 8/8 | 한 바퀴 끝(줄 14/14, 가장자리 4/4) |
| d4_lap_cleaner_cc | 청소 로봇 | 장애물 없음 | 0.9672 | 모니터 PASS, 출고 8/8 | 한 바퀴 끝(줄 14/14, 가장자리 4/4) |

- 다섯 판 모두 첫 시도에서 남겼다(0.9 이상). 출고는 다섯 판 모두 8건이다. 바깥 벽 최소 틈은 19.3~24.0 mm다.

원기둥 판 (원기둥이 놓인 판은 d1 하나다)

- 원기둥 요청과 실제 자세(d1): 놓기 성공(282.1 s, (1.45, 0.29)). 위치 요청 6번 가운데 응답 참이 3번이고, 3번은 0.5 s 안에 응답이 없었다(`ok: false`). 그래도 Gazebo가 알린 모델 자세는 요청한 자리와 같았다(최대 차 0.0 m, 283.8 s부터 (1.45, 0.15)). 응답이 없던 요청도 적용됐다. 응답을 기다리는 동안 걸음이 끊겨, 원기둥은 0.15 m/s로 고르게 걷지 않고 네 번에 나눠 옮겨졌다.
- scan(d1): 로봇이 선 때(284.8 s) 원기둥 겉면에 맞은 점이 62개다.
- [확정] **원기둥 앞에서 섰다(d1).** `collision ahead` 21줄(284.71~285.71 s), 명령 0은 284.71 s부터, 참 속도 0.01 m/s 밑은 284.8 s부터 판 끝까지다. 선 자리는 (1.314, 0.082, yaw 0.7°), 원기둥과의 틈은 56.9 mm, 바깥 벽 틈은 25.7 mm다.
- [확정] **BLOCKED → 미룸으로 이어졌다(d1).** 287.81 s에 BLOCKED 보고, 289.9 s에 `CLEAN_LINE_DEFERRED edge 1 (1): blocked for 2 s`.
- [확정] **그 뒤 풀리지 않았다(d1).** 미룬 직후부터 `CLEAN_STUCK cannot back off the edge: the way back does not pass the sweep, stands still`이 5 s마다 되풀이됐다(120번). 로봇은 판 끝까지 그 자리에 섰다. 원기둥 도구는 로봇 중심이 0.183 m 안이면 움직이지 않으므로(`hold`), 원기둥도 끝까지 남았다(제거 요청은 판이 끝날 때 실패).
- d2는 원기둥 앞 멈춤을 보지 못했다. 청소 로봇이 pode1 곁 (1.13, 0.51)에서 비키던 이동이 `collision ahead`로 네 번 섰고(213.6~222.5 s), `GOAL_FAILED NAV_ABORTED after 3 attempts` → `ROBOT_ISOLATED`가 됐다. c1의 청소 로봇도 같은 자리 (1.15, 0.51), 같은 차례였다(c1은 그 뒤 pode1도 351.6 s에 격리).

장애물 없는 판의 헛멈춤 (d3, d4, 원기둥이 없는 동안 가장자리 다리 안)

| 판 | (가) `collision ahead` 묶음 | (나) BLOCKED | (다) 명령 0이 0.5 s 이상 | 기준 2 비율(참고) |
|---|---|---|---|---|
| d3_lap_cleaner_cc | 0 | 0 | 0 | 81.9 % (최소 틈 19.3 mm, 동쪽 벽) |
| d4_lap_cleaner_cc | 0 | 0 | 0 | 100 % |

- [확정] **두 판의 가장자리 다리(바깥 벽 최소 틈 19.3, 21.7 mm)에서 헛멈춤은 0번이다.** d3는 판 전체에 `collision ahead`가 한 줄도 없다.
- 가장자리 밖: d4에서 양보 이동 중 (1.146, 0.498)에서 `collision ahead` 한 줄이 났다(208.4 s). 멈춤이나 재시도로 이어지지 않았다. c1 · d2가 격리된 자리와 같은 곳이다.
- 기준 2 비율(참고)의 나머지: d1은 100 %(edge 0과 edge 1 앞부분만), c1 · d2는 가장자리 표본이 없다.

정지 장치 후보로 본 판단 (Sprint 6 참고, [추측] 포함)

- 되는 것: 청소 로봇에만 controller 충돌 검사를 켜면 가장자리 위의 원기둥 앞에서 선다(한 판). 가장자리 다리의 헛멈춤은 없었다(두 판).
- 안 되는 것 1: 선 뒤에 가장자리에서 빠져나오지 못한다. 미룸은 됐지만 물러나는 길이 쓸기 검사를 지나지 못해 `CLEAN_STUCK`만 되풀이됐다. 이 구간의 처리가 없으면 정지 뒤에 판이 멈춘다.
- 안 되는 것 2: 가장자리가 아닌 양보 이동에서 운반 로봇을 보고 서서 격리된다. 청소 로봇만 켠 네 판 가운데 한 판(d2)에서 났고, 같은 자리에서 한 판(d4)은 한 줄만 나고 지나갔다. 세 로봇 모두 켠 c1도 같은 꼴이다.
- 그래서 지금 스위치 그대로는 후보가 되기 어렵다. 쓰려면 검사를 켜는 구간을 줄 · 가장자리 다리로 좁히고(양보 이동 제외), BLOCKED 뒤 가장자리에서 벗어나는 처리를 더해야 한다. 둘 다 Sprint 6 범위라 이번에는 만들지 않았다.
- 한계: 원기둥 앞 멈춤은 한 판(d1)의 관찰이다. 원기둥은 사람처럼 걷지 않고 네 번에 나눠 옮겨졌다. odom은 50 Hz다(11.8.10 공통).

#### 11.8.14 지시와 다르게 한 것, 검토, 느슨하게 한 기준 (12-03)

지시와 다르게 한 것

- 실물 `start.sh` 줄 번호: 지시의 "6 · 66~70행"은 main의 번호다(정확히는 65~70). 이 브랜치는 6 · 57~63이다. 11.8.9에 둘 다 적었다.
- 충돌 검사를 켠 판: 지시는 `fixed_line_collision_check:=true`로 4판이었다. 첫 판(c1)에서 이 스위치가 세 로봇 모두를 켜 청소 로봇이 가장자리에 이르기 전에 판이 멈추는 것을 보고, 청소 로봇에만 켜는 시뮬 전용 스위치 `cleaner_collision_check`(기본 끔)를 더해 나머지 4판(d1~d4)을 돌았다(11.8.11). c2~c4는 돌지 않았다. 참고 판은 모두 다섯이다.
- 세 몫: 지시의 세 몫(AMCL 오차, odom 흐름, 참 자세 대 경로)은 서로 더해지는 값이 아니다. 참 자세 대 경로(E)가 전체이고 AMCL(A) · odom(O)이 그 안의 몫이다. 그래서 E = A + O + S + R로 나누고 FollowWall 보정(S), 제어 나머지(R), yaw 몫(Y)을 함께 적었다(11.8.10).
- edge 1 남쪽 벽 분석: 지시와 미리 적은 방법에는 동쪽 벽 토막만 있었다. 판을 본 뒤 새 미달 자리가 보여 같은 방법으로 더했다(11.8.12).
- `/pode3/plan`, `/pode3/received_global_plan`: bag에 넣었지만 기준 경로로 쓰지 않았다. 기준 경로는 관제 기록의 MoveCmd 경로를 `pode_fsm.geometry.rounded`(반지름 0.10)로 둥글린 것이다.
- 도메인 61(11.8.5의 77 대신), 로컬 브랜치 이름 `wip/fw-c2c4-1203`(push는 c2c4 브랜치로), `ref_mover.py`는 12-02 폴더의 파일을 그대로 고쳤다.
- 분석 도구 결함을 스스로 찾아 고쳤다(`72e127e6`): 기록 시각을 시뮬 시각으로 바꿀 때 판 전체에 차 하나를 써서, 실시간 비 0.96인 c1에서 사건 시각이 18 s쯤 어긋났다. 참 자세 표본으로 보간하게 바꿨다. b 판 결과는 고친 뒤에 냈다.

Codex 검토와 처리 (12-03)

- 스크립트 `4f1af88e..a5b2fa53`: 세 번 고치고 다시 검토했다(`03342a1e`, `79760676`, `a5b2fa53`). 넷째 검토의 지적 셋은 고치지 않았다(세 번을 채웠고, 결과가 달라지지 않는다고 확인). (1) 충돌 기록 묶음의 겹침을 묶음의 첫 줄~끝 줄로 본다. 묶음은 1 s 안의 줄만 잇기 때문에 어긋날 수 있는 폭은 1 s 안이다. (2) 명령 0은 0.5 s "이상"으로 세고 문서는 "넘게"라고 적었다. 정확히 0.5 s일 때만 다르다. (3) `stub_split.py`는 자료가 없으면 오류 줄을 내고 0으로 끝난다. 표에는 "분석 실패"로 나온다.
- 스위치 `a5b2fa53..0d058f2b`: 지적 셋을 확인하고 모두 고쳤다(`72e127e6`, `14e60ecd`). `build_b.sh` 기본 빌드 폴더, 11.8.11의 README 인용(6판 가운데 1판 완주), FollowWall을 켠 청소 로봇에 닿는지 보는 시험.
- 결과 절과 도구 `14e60ecd..31cff805`(한 번만 검토): 지적 넷을 확인하고 고쳤다. `analysis_1203.sh`에서 옛 결과를 지우는 줄이 깨져 있었다(고친 뒤 다시 돌려 결과 파일이 같음을 확인). 11.8.12의 "벽 쪽으로 미는 몫은 R 하나"(S도 벽 쪽), O · A에 대한 [확정]의 범위(이 표본 안), 11.8.13의 "벽 틈 2~4 cm" 표현(d3 최소 틈 19.3 mm)을 고쳤다.
- 고침 `0d058f2b..14e60ecd`: 원기둥 앞 멈춤 자리의 yaw 표기는 고쳤다(`55d4199c`). 참 자세 기록 범위 밖의 사건 시각이 끝 표본 시각으로 묶인다는 지적은 고치지 않았다. 참 자세는 bag 처음부터 끝까지 기록되고, 가장자리 다리와 원기둥 구간은 그 안에 있다.

느슨하게 한 기준

- 실시간 비 0.9 밑인 판의 다시 돌기를 2번으로 막았다(지시는 횟수를 정하지 않음, 이유는 11.8.10). 이번에 버린 판은 없다.
- 새 분석 스크립트에 린트 예외 표시(`# noqa`)가 있다: 경로를 넣은 뒤의 import(E402)와 한 줄 lambda(E731)다.
- 11.2 기준, FollowWall 기본값(꺼짐), 기존 파라미터 값은 바꾸지 않았다. `cleaner_collision_check`는 기본 끔이고 시뮬에서만 쓴다.

판 폴더: `~/gz_runs/fw_c2c4_1203/`(학원 PC, bag 포함, 저장소에 넣지 않음). 빌드: `~/gg_build/fw-c2c4-1203`(b 판 · c1, `4f1af88e`), `~/gg_build/fw-c2c4-1203b`(d 판, `0eeb11d8`).

#### 11.8.15 FollowWall이 실제로 건 보정 (12-03 오후, b1~b6 bag만 읽음, Gazebo 없음)

사용자 결정(12-03 오후): 기준 2는 "한 번만 고쳐 보기"로 간다. 11.2 기준과 기본값은 바꾸지 않는다. 먼저 오늘 bag으로 두 자리(모퉁이 직후 동쪽 벽 토막, edge 1 남쪽 벽 진입)에서 FollowWall이 실제로 보정을 걸었는지 본다. AMCL 갱신 주기를 줄이는 방안은 하지 않는다.

방법 (`results/2026-12-03/cleaner_c2c4_gz/fw_corr_check.py`, 표는 `tables.md` (C), 값은 `fw_corr.jsonl`)

- 구간: 그 다리의 `CLEAN_SENT`부터 기준 2 표본 끝까지. 표본 앞을 "앞", 표본 구간을 "토막"이라 부른다.
- 주기(`/pode3/FollowWall/state` 한 건)마다 기록된 값(성공 여부, e, 거른 값, 옮긴 양)을 읽는다.
- 거부된 주기는 진단 값이 0으로만 남는다. 그래서 그 주기의 scan · 1 cm 지도 · 추정 자세로 `wall_geometry.cpp`의 판정을 다시 계산해, 벽 쪽 옆이 어느 검사에서 걸렸는지 낸다. 거부 주기에 어느 scan이 쓰였는지는 기록으로 가릴 수 없어, 기록 시각으로 가장 새 scan의 사유를 내고 바로 앞 scan으로도 같은 사유인지 센다. 그래서 거부가 있었다는 것은 기록이고, 사유는 다시 계산한 값이다. `tools/follow_wall_bag_check.py`의 이식 코드에 `max_expected_dist`와 `outer_wall_only`를 더했다.
- 다시 계산한 값의 확인: 두 자리 여섯 판 1773 주기 가운데 판정(성공 · 거부)이 기록과 같은 주기 1771, 잰 거리가 기록과 같은 scan을 찾은 성공 주기 1200(성공 1528 가운데)에서 e 차 최대 2.1 mm. 거부 245 주기 가운데 바로 앞 scan으로도 사유가 같은 주기는 211이다. map → odom을 앞뒤 두 값 사이에서 읽지 못한 주기는 없다.
- 이 확인에서 찾은 것: controller가 쓰는 추정 자세는 "가장 새 AMCL 값"이 아니다. AMCL은 map → odom을 `transform_tolerance`(1.0 s)만큼 앞선 시각으로 내고, controller는 지금 시각의 값을 tf에서 읽는다. 그래서 약 1 s 전에 낸 값이 읽힌다(bag의 map → odom header 시각이 기록 시각보다 0.95~0.98 s 앞선다). 추정 자세를 이 방식으로 다시 만들어야 기록된 e와 맞았다(가장 새 값을 쓰면 b2 동쪽 토막 구간에서 e 차가 최대 20.8 mm).

결과 1: 벽 맞추기 성공 · 거부

| 자리 | 토막 안 거부 | 토막 앞 거부 | 토막 앞의 초기화(거른 값이 0으로 돌아감) |
|---|---|---|---|
| edge 2 동쪽 벽 토막 | 여섯 판 모두 0 (주기 20~21) | 판마다 1~3 주기 | 다섯 판(b4 제외)에서 남동 모퉁이를 도는 중(참 yaw 44~48°), 토막 0.97~1.04 s 전. 가장 새 scan으로 다시 계산한 사유는 모두 `max_angle_diff`이지만, 바로 앞 scan으로 계산하면 12 주기 가운데 4 주기만 같은 사유다(사유는 [추측]). 직전에 옮긴 양 15.0~20.0 mm(남쪽 벽 쪽)가 0이 된다 |
| edge 1 남쪽 벽 | 여섯 판 모두 0 (주기 21~36) | b2~b4는 2 주기, b1 · b5 · b6은 35~139 주기 | b2~b4는 줄에 들기 전 제자리 회전 중 `min_points`(토막 약 2 s 전). b1 · b5 · b6의 거부는 대부분 `max_expected_dist`(벽에서 0.15 m보다 먼 자리)다 |

- 거부 사유에 `max_fit_rms`, `outer_wall_only`는 한 번도 없었다. `max_error`는 b6 edge 1의 한 주기뿐이다.
- b4는 남동 모퉁이에서 거부 없이 같은 옆 창이 남쪽 벽에서 동쪽 벽으로 넘어갔고, 거른 값이 남쪽 벽 값에서 이어졌다.

결과 2: 토막 안의 보정 (mm, 벽 쪽이 +, 처음 / 평균 / 끝)

| 판 | 동쪽 토막: 잰 e | 거른 값 | 옮긴 양 | 옮긴 양 0인 주기 | edge 1 남쪽: 잰 e | 옮긴 양 |
|---|---|---|---|---|---|---|
| b1 | 11.4 / 11.5 / 9.0 | 4.1 / 8.5 / 10.1 | 0.0 / 8.1 / 10.1 | 2 / 20 | 5.6 / 6.2 / 4.1 | 8.4 / 6.7 / 6.7 |
| b2 | 6.6 / 10.6 / 15.7 | 0.4 / 5.6 / 10.9 | 0.0 / 4.3 / 10.9 | 10 / 20 | 4.6 / 7.2 / 5.3 | 8.1 / 7.7 / 7.3 |
| b3 | 3.0 / 5.6 / 7.8 | −1.3 / 2.2 / 5.7 | 0.0 / 0.8 / 5.7 | 17 / 20 | 11.7 / 12.5 / 10.8 | 14.6 / 13.8 / 11.9 |
| b4 | 8.9 / 5.6 / 8.6 | 6.8 / 6.0 / 5.6 | 6.8 / 4.8 / 5.6 | 5 / 21 | 15.7 / 14.7 / 12.7 | 14.9 / 15.0 / 14.0 |
| b5 | 1.6 / 7.6 / 13.1 | 2.0 / 4.9 / 8.4 | 0.0 / 2.8 / 8.4 | 12 / 21 | 11.6 / 14.3 / 17.4 | 11.6 / 13.0 / 14.7 |
| b6 | 8.1 / 14.1 / 14.4 | 4.6 / 9.9 / 14.0 | 0.0 / 9.7 / 14.0 | 1 / 21 | 9.0 / 10.1 / 13.2 | 10.2 / 9.7 / 11.7 |

- 보정은 걸렸다. 두 자리 모두 e가 +다. 추정 자세가 참 자세보다 벽에 가깝다는 뜻이고, FollowWall은 경로를 벽 쪽으로 옮긴다. 즉 이 토막들에서 FollowWall 보정은 틈을 넓히는 쪽이 아니라 추정 오차를 되돌리는 쪽으로 일한다.
- 동쪽 토막: 모퉁이에서 초기화된 다섯 판은 필터가 0에서 다시 시작해, 옮긴 양이 e에 못 미친다(평균 0.8~9.7 mm, e를 바로 썼다면 3.7~14.1 mm). 초기화가 없던 b4는 4.8 mm로 e를 바로 쓴 값 4.5 mm와 같다. 데드밴드(5 mm) 때문에 옮긴 양이 0인 주기가 1~17개 있다.
- edge 1 남쪽: 필터가 이미 따라붙어 옮긴 양이 e와 2 mm 안으로 같다.

결과 3: 돌기 시작 때의 추정 자세와 토막 결과 (동쪽 토막, mm)

돌기 시작은 토막 앞에서 |w| ≥ 0.45 rad/s가 이어진 구간의 첫 주기다. "앞섬"은 추정 자세 − 참 자세의 진행 방향(동쪽) 성분이고, 벗어남은 기준 경로의 오른쪽(벽 쪽)이 +다.

| 판 | 기준 2 비율 | 돌기 시작 참 x | controller 추정 자세 앞섬 | 가장 새 AMCL 값 앞섬 | 돌면서 가장 안쪽(참) | 토막: 참 벗어남 평균 |
|---|---|---|---|---|---|---|
| b1 | 87.7 % | 1.800 | −17.1 | −9.2 | −8.9 | 8.7 |
| b2 | 60.3 % | 1.807 | −22.1 | −20.1 | −10.6 | 12.2 |
| b6 | 86.6 % | 1.809 | −18.0 | −12.2 | −9.5 | 8.9 |
| b3 | 100 % | 1.786 | −1.6 | −0.8 | −18.9 | 5.0 |
| b4 | 100 % | 1.788 | −4.9 | −3.1 | −14.2 | 4.8 |
| b5 | 80.8 % | 1.793 | −7.4 | −6.2 | −13.8 | 4.0 |

- 동쪽 토막이 2 cm 밑으로 내려간 세 판(b1, b2, b6)은 돌기 시작 때 추정 자세가 참 자세보다 진행 방향으로 17.1~22.1 mm 뒤처져 있었다. 나머지 세 판은 1.6~7.4 mm다. 두 무리가 겹치지 않는다.
- 뒤처진 판은 참 자세로 7~23 mm 늦게 돌기 시작했고(참 x 1.800~1.809 대 1.786~1.793), 도는 동안 안쪽으로 덜 들어갔다가(−8.9~−10.6 대 −13.8~−18.9), 토막에서 8.7~12.2 mm 바깥으로 나왔다. 틈 여유는 약 7 mm다(11.8.12).
- 추정 자세의 동서 오차는 모퉁이를 도는 동안 바뀐다. 돌기 전(토막 3.0~2.5 s 전) 평균이 b1 −15.4, b2 −16.5, b6 −8.5, b3 +1.1, b4 −1.1, b5 −4.2 mm이고, 토막 안 평균은 +11.7, +10.7, +14.3, +5.5, +5.5, +7.5 mm다(+가 동쪽 벽 쪽). 미달 세 판은 1.5~2 s 사이에 23~27 mm, 나머지는 4~12 mm 움직였다. controller가 맞춰 따라가던 틀이 도는 중에 벽 쪽으로 옮겨진 셈이라, 토막에 들어설 때 controller가 본 추종 오차가 커진다(아래 값).
- 이 오차는 벽을 따라가는 방향의 오차라, 옆 창(몸 옆 60~120°)만 보는 FollowWall은 모퉁이를 돌기 전에는 잴 수 없다. 동쪽 벽이 옆 창에 들어오는 것은 돈 뒤다.
- 모퉁이 모양도 한몫한다: `rounded(path, 0.10)`은 가운데 토막 길이의 절반까지만 둥글려서, 길이 0.126 m인 동쪽 토막 앞 모퉁이는 반지름이 0.063 m다. RPP는 이 구간에서 v ≈ 0.05 m/s, w = 0.48 rad/s(반지름 0.104 m 이상)로 돈다. 그래서 추정 오차가 없어도 안쪽으로 들어갔다가 토막에서 바깥으로 나온다.

결과 4: edge 1 남쪽 벽 (mm)

| 판 | 2 cm 밑 표본 | 토막: 참 벗어남 평균 | controller가 본 추종 오차(추정 자세 − 옮긴 경로) 평균 | 남은 보정(e − 옮긴 양) 평균 |
|---|---|---|---|---|
| b2 | 28 / 30 | 8.1 | 8.2 | −0.5 |
| b5 | 28 / 30 | 8.0 | 9.9 | 1.4 |
| b3 | 0 | 4.7 | 3.8 | −1.3 |
| b4 | 0 | 3.4 | 3.3 | −0.3 |
| b1 | 0 | 3.7 | 3.2 | −0.6 |
| b6 | 0 | 0.2 | 0.7 | 0.3 |

추종 오차는 추정 자세가 기준 경로에서 벗어난 양에서 몸 자리의 경로가 실제로 옮겨진 양(옮긴 양 × 경로 끝 감쇠 × 벽 법선의 벽 쪽 성분)을 뺀 값이다. 동쪽 토막의 같은 값은 b1 12.5, b2 18.9, b3 9.2, b4 4.8, b5 8.3, b6 14.0 mm다.

- 여기서는 보정이 다 걸려 있고(남은 보정 −1.3~1.4 mm), 참 벗어남이 controller 스스로 본 추종 오차와 같다. 로봇이 줄에 비스듬히(b2~b5에서 참 yaw −58~−82°) 들어와 w = 0.48 rad/s로 돌면서 줄 아래로 7~10 mm 내려갔다가 올라온다. 표본(벽과 15° 안)은 바로 그 내려간 구간이다.
- 미달 두 판(8.1, 8.0)과 같은 길로 든 통과 판 b3 · b4(4.7, 3.4)의 차는 3~5 mm다. b1 · b6은 edge 0을 마치고 들어와 진입 길이 다르다.

보정이 작았던 까닭 가르기

- (가) 필터가 느림: 동쪽 토막에서 사실이다[확정]. 초기화된 다섯 판은 토막 시작 때 벽을 다시 본 지 0.84~0.99 s밖에 되지 않아, 옮긴 양 평균이 e 평균의 14~70 %다. 기록된 주기의 e는 +다[확정]: 그 주기에 필터 없이 e를 썼다면 경로는 벽 쪽으로 더 옮겨졌다. 그래서 필터만 빠르게 하는 후보가 이 토막의 틈을 넓힌다고 보기 어렵다[추측: 필터를 바꾸면 그 뒤 주행과 e도 달라지므로 확정은 아니다. 단순 모형에서는 변화가 없었다].
- (나) 도는 중 맞추기 거부: 있다[확정]. 다섯 판에서 1~3 주기, 사유는 `max_angle_diff`. 이 거부가 필터를 0으로 돌려 (가)를 만든다. 다만 모퉁이 초기화는 동쪽 토막이 미달인 세 판 모두와 통과한 b3 · b5에 있었고 b4에만 없었다. 초기화가 있고 없음이 미달과 통과를 가르지 못한다. 미달의 원인으로 보기 어렵다[추측].
- (다) 그 밖: 두 자리의 원인이 다르다.
  - 동쪽 토막: 모퉁이에 들 때 추정 자세가 진행 방향으로 뒤처진 것[확정: 여섯 판에서 미달과 겹치지 않고 갈림. 인과는 추측]. 옆 벽만 보는 보정으로는 잴 수 없는 오차다.
  - edge 1 남쪽: 줄에 비스듬히 들 때 RPP 자체의 지나침[확정: 참 벗어남과 controller가 본 추종 오차가 2 mm 안으로 같고 남은 보정이 −1.3~1.4 mm다. 지나침이 lookahead에서 온다는 것은 추측]. 보정이 모자란 것은 아니다.

11.8.12에 대한 바로잡기

- 11.8.12의 분해에서 추정 자세를 "그때 쓰이던 AMCL 갱신"(기록 시각 기준 가장 새 값)으로 만들었다. controller가 실제로 쓴 값은 약 1 s 전 값이라, 그 분해의 R(제어 나머지)에는 "controller 추정 자세와 가장 새 AMCL 값의 차"가 섞여 있다. 동쪽 토막 평균으로 1.3~7.3 mm다(가장 새 값 쪽이 벽에 더 가깝다. b1 1.3, b2 5.3, b3 4.6, b4 3.3, b5 7.3, b6 4.9).
- 그래서 11.8.12의 "A는 틈을 넓히는 쪽, R이 벽 쪽 값 가운데 가장 크다"는 방향은 그대로지만, R의 크기를 controller의 추종 오차로 읽으면 안 된다. controller가 본 추종 오차는 이 절의 값(동쪽 토막 4.8~18.9 mm)이다.
- 11.8.12 의견의 "(나)가 겨냥하는 몫이 맞다[추측]"는 이 절의 결과와 맞지 않는다. 여섯 판 모두 모퉁이를 최저 속도(0.05 m/s)로 돌았고, 동쪽 토막의 미달은 돌기 시작 때 추정 자세의 진행 방향 오차와 함께 나타났다[추측: 여섯 판의 상관].

단순 모형으로 본 방향 (Gazebo 아님, [추측])

- RPP를 운동학만으로 흉내 냈다(lookahead는 속도 × 0.8 s를 0.10~0.25 m로 자름, 곡률 반지름 0.25 m 밑에서 감속, 최저 0.05 m/s). 추정 오차가 없으면 동쪽 토막 벗어남은 평균 1.7 mm, 미달 판 꼴의 오차(진행 방향 −17 mm, 돈 뒤 +13 mm)를 넣으면 14.0 mm로, 판의 값(4.0~5.0, 8.7~12.2 mm)과 순서가 같다.
- 같은 모형에서 속도만 0.05 m/s로 낮추면 13.7 mm로 그대로다. lookahead가 하한(0.10 m)에 묶여 있어 속도를 낮춰도 도는 모양이 같기 때문이다. lookahead 하한을 0.05 m로 낮추면 12.0 mm, 모퉁이에 들기 전에 앞 벽으로 진행 방향 오차를 재서 경로를 옮기면 2.1~3.9 mm다.
- edge 1 진입은 같은 모형에서 lookahead 하한 0.05 m일 때 벗어남 평균이 14.3 → 3.7 mm로 준다. 속도만 낮추면 14.1 mm로 그대로다. 이 모형의 edge 1 값은 판의 값(0.2~8.1 mm)보다 크므로 크기는 믿지 않고 방향만 본다.
- 모형 스크립트는 저장소에 넣지 않았다(가늠용). 후보의 효과는 11.8.16의 Gazebo 판으로만 판정한다.

#### 11.8.16 한 번만 고쳐 보기: 후보와 비교 기준 (12-03, 판을 돌리기 전에 적음)

사용자 결정: 후보는 많아야 둘(12-03 18시 덧붙임, 판 전: 셋으로 늘려 `amcl`을 더한다), 모두 기본 끔 플래그. 같은 6판, 같은 분해(`stub_split.py`), 11.2 기준 2 그대로. 이번 한 번으로 기준 2를 못 채우면 멈추고 보고한다. 11.2 기준, 기본값, 기존 파라미터 값은 바꾸지 않는다.

후보 (플래그는 `gz.launch.py cleaner_follow_wall_options:="<이름들>"`, 기본 빈 값. `nav2.launch.py follow_wall_options`로 청소 로봇의 FollowWall에만 간다)

| 이름 | 쪽 | 바꾸는 것 | 겨냥 |
|---|---|---|---|
| `front` | 보정 | FollowWall `front_wall: true`. 옆 벽을 따라가는 동안 몸 앞 ±15°, 0.40 m 안의 바깥 벽으로 진행 방향 오차를 잰다. 맞추기와 판정은 옆 벽과 같되, 창 거리가 0.40 m라 `max_expected_dist`(0.15 m)는 보지 않고, 벽 법선이 몸 앞에서 45° 넘게 벗어나면 믿지 않는다. 잰 거리에서 scan이 찍힌 뒤 나아간 거리(속도 × 지연)를 뺀다. 필터 0.1 · 데드밴드 5 mm · 상한 20 mm는 옆 벽과 같다. 그 값만큼 경로를 앞 벽 법선 쪽으로 옮긴다. 모퉁이를 돌아 그 벽이 옆 벽이 되면 옆 필터가 0이 아니라 앞 벽 값에서 이어 가고, 옆 필터가 보는 벽은 앞 벽으로 다시 재지 않는다. 앞 벽이 안 보이면 0.5 s까지만 값을 쥐고, 새 경로를 받으면 버린다 | 동쪽 벽 토막(11.8.15 (다): 모퉁이에 들 때 진행 방향 추정 오차, 모퉁이 초기화 뒤 필터가 0에서 다시 시작) |
| `corner` | (나) 감속 | 품은 RPP(`FollowWall.rpp`)의 `min_lookahead_dist` 0.10 → 0.05. lookahead는 속도 × 0.8 s라, 굽은 곳에서 줄인 속도(0.05 m/s)만큼 짧아진다 | edge 1 남쪽 벽 진입(11.8.15 (다): 줄에 들 때 지나침)과 모퉁이 |
| `amcl` | 추정 자세 | 청소 로봇의 AMCL만: `transform_tolerance` 1.0 → 0.3, `update_min_d` 0.15 → 0.05 (시뮬 판에서만 쓴다) | 동쪽 벽 토막의 앞뒤 오차(11.8.15: controller가 약 1 s 묵은 map → odom을 읽는 것, 갱신 간격) |

- `amcl`은 12-03 18시 사용자 덧붙임이다. 앞선 지시의 "AMCL 갱신 주기를 줄이는 방안은 하지 않는다"를 사용자가 바꿨다. 이름은 같은 플래그(`cleaner_follow_wall_options`)에 싣지만 FollowWall 블록이 아니라 그 로봇의 `amcl` 파라미터 둘만 바꾼다(시험: `test_the_amcl_option_only_changes_two_values_of_the_cleaner_s_amcl`).
- (나)를 지시대로 "더 늦추기"로 하지 않은 까닭: 두 자리 모두 이미 최저 속도(0.05 m/s)로 돈다(11.8.15). lookahead가 하한 0.10 m에 묶여 있어 속도를 더 낮춰도 도는 길이 같다(단순 모형, [추측]). 그래서 "줄인 속도가 길에 반영되게 하는 것"을 (나)의 형태로 삼았다. 속도 값(`desired_linear_vel`, `regulated_linear_scaling_min_speed`)은 그대로다.
- 안전: 세 후보 모두 충돌 검사와 옆 벽 판정 조건을 바꾸지 않는다(앞 벽 판정은 위 표의 차이만 있다). `amcl`은 map → odom을 앞당겨 내는 폭을 0.3 s로 줄이므로, TF를 읽는 쪽이 0.3 s 넘게 늦으면 외삽 오류가 난다. 그래서 판마다 TF 외삽 경고 수를 적는다. `front`가 경로를 옮기는 양은 옆 벽과 같은 상한(20 mm, 목표 틈 − 1 cm)을 넘지 않고, 옆 벽 몫과 더한 뒤에도 어느 벽 법선 쪽으로든 상한을 넘지 않게 줄인다. `outer_wall_only`도 그대로 건다.
- 끄면 전과 같다: 플러그인 시험 `FrontWallOffByDefault`(RPP와 같은 출력, `front_state` 토픽 없음), launch 시험(옵션이 비면 파라미터 파일이 같음).

판

- 조건은 b1~b6(11.8.10)과 같다: v7, `scenario:=gz_v7`, `cleaners:=pode3`, headless, `end_after_clean_laps:=1`, `clean_edge_every: 1` 사본, `cleaner_follow_wall:=true`, 고정 경로 충돌 검사 끔(시뮬 기본), odom 50 Hz(태그 버그 그대로), 판 상한 15분, MemAvailable 1500 MB 밑이면 멈춤. 스크립트 `results/2026-12-03/cleaner_c2c4_gz/run_1203c.sh`, bag 토픽은 b 판과 같고 `/pode3/FollowWall/front_state`만 더한다. 판마다 `nav2_cpu.txt`(pode3 nav2 컨테이너의 CPU 시간 · 산 시간)를 남긴다.
- 세 묶음, 여섯 판씩: g1~g6 = `corner`, a1~a6 = `amcl`, h1~h6 = `front corner`. 순서는 g, a, h다(덧붙임 전에는 g, h 두 묶음이었다).
- `amcl`은 사용자 지시대로 다른 후보와 섞지 않고 따로 본다. `amcl`은 edge 1 남쪽 벽 진입을 겨냥하지 않으므로, 그 자리 때문에 미달인 판(b 판에서 여섯 가운데 둘)이 a 묶음에도 나올 수 있다. 이것은 판정을 바꾸지 않고, 자리별 분해 표로 따로 읽는다.
- h는 덧붙임 전에 적은 대로 `front corner`다(`front`와 `corner`는 겨냥하는 자리가 달라 둘을 함께 켠 것이 기준 2를 채울 수 있는 시도이고, `front`의 몫은 h와 g의 동쪽 토막 차로 본다). 덧붙임의 "조합 판은 돌지 않는다"가 h에도 해당하는지는 사용자에게 물었다. h를 시작하기 전에 사용자가 `front`만으로 보라고 하면 h 대신 f1~f6 = `front`를 돈다(스크립트에 이름만 미리 넣어 둔다). 이 선택은 g · a의 결과와 무관하게 사용자 말로만 정한다.
- 따로 적는 값(모든 묶음, `amcl_check.py`): TF 외삽 경고 수(launch.log), AMCL 갱신 수와 평균 간격(bag의 `/pode3/amcl_pose`), pode3 nav2 컨테이너의 CPU(PC 값, Pi 판정에는 쓰지 않는다). 판정에는 쓰지 않는다.
- 견줄 대상은 오늘의 b1~b6(후보 없음, `4f1af88e`)이다. 같은 날 같은 PC가 아니면(집 PC) 그 PC의 12-03 밤 켬 판을 함께 적는다.
- 실시간 비가 0.9 밑인 판은 버리고 다시 돈다(2번까지, 11.8.10과 같음). 버린 판도 적는다.
- 차례: `~/ros2camp/.heavy_run.lock`을 잡고 돈다. 학원에서 차례가 안 오면 밤에 집 PC에서 같은 스크립트로 돈다(W · B · R · DOMAIN을 환경 변수로).

판정 (결과를 본 뒤 바꾸지 않는다)

- 기준 2: 11.2 그대로. `analyze.py`의 "가장자리 다리 몸–벽 틈 2~4 cm 비율"이 **묶음의 여섯 판 모두** 90 % 이상이면 그 묶음은 기준 2를 채운 것이다. 한 판이라도 밑이면 미달이다. 버린 판 때문에 남은 판이 여섯보다 적으면, 남은 판이 모두 90 % 이상이어도 채웠다고 적지 않는다(모자란 판을 다시 돌 수 있으면 돈다).
- 11.2의 나머지 가운데 켬 판만으로 볼 수 있는 것은 함께 본다: 기준 4(가장자리 다리마다 제자리 돌기 ≤ 3 s), 기준 5(접촉 없음), 기준 3(바깥 벽에서 0.2 m 넘게 떨어진 줄의 `applied_shift ≠ 0` ≤ 5 %). 기준 2를 채워도 이 가운데 하나가 b 판보다 나빠져 미달이 되면 "채웠다"고 적지 않는다. 기준 1 · 6(켬과 끔의 짝)은 끔 판이 없어 판정하지 않고, CLEAN_STUCK 수와 출고 수만 적는다.
- `front`의 보정은 `applied_shift`(옆 벽)에 들어가지 않으므로, h 묶음은 `front_state.applied_shift ≠ 0`인 표본도 같은 문턱으로 본다: 몸 중심(참 자세)이 바깥 벽에서 0.2 m 넘게 떨어진 표본 가운데 5 % 이하. 11.2에 없던 검사이고 더 엄격한 쪽이다.
- 분해: `stub_split.py`(동쪽 벽 토막, edge 1 남쪽 벽)와 `fw_corr_check.py`를 b 판과 같은 인자로 돈다. 볼 값은 토막의 참 벗어남 평균, controller가 본 추종 오차, 돌기 시작 때 추정 자세 앞섬, 모퉁이 초기화 수다. 두 스크립트는 옆 벽 보정(`applied_shift`)만 알기 때문에, h 묶음에서 S와 추종 오차에는 앞 벽 보정으로 옮긴 양이 남아 있다. h 묶음의 후보 효과는 참 벗어남과 틈으로 본다.
- 미리 적는 예상([추측], 단순 모형): 동쪽 토막 참 벗어남 평균이 미달 판 꼴에서 14 mm → `corner` 12 mm, `front corner` 0~4 mm. edge 1 남쪽은 `corner`로 절반 밑. 모형의 크기는 믿지 않는다(11.8.15).
- `amcl`의 예상([추측], 11.8.15의 표에서): 돌기 시작 때 추정 자세의 뒤처짐은 미달 세 판에서 controller가 읽은 값으로 17.1~22.1 mm, 가장 새 AMCL 값으로 9.2~20.1 mm였다. `transform_tolerance`를 줄여 얻는 몫은 그 차(b1 7.9, b2 2.0, b6 5.8 mm)를 넘지 못하고, 나머지는 AMCL 값 자체의 오차다. `update_min_d`를 줄였을 때 그 오차가 어떻게 변하는지는 bag으로 알 수 없다. 그래서 `amcl`만으로는 동쪽 토막 미달이 일부만 줄 것으로 본다.
- 결과가 기준 2 미달이면 후보를 더 만들지 않고 멈춘다. 그다음("실물 데모는 FollowWall 끄고 줄 청소만")은 사용자 결정이다.

판 도중 바꾼 것 (12-03 18:48, g1 뒤 · a와 f 판 전)

- g1(`corner`)에서 pode3가 가장자리 다리에 이르지 못했다. controller_server의 "Failed to make progress"가 5번, NAV_ABORTED 3번이 나고 시뮬 103.5 s에 ROBOT_ISOLATED가 됐다(청소 줄 1/14, 판은 상한 15분까지 돌았다). b1 · b3의 launch.log에는 같은 오류가 0번이다. g2도 시작 140 s 안에 같은 오류 2번, NAV_ABORTED 1번이 났다.
- 그래서 g2를 손으로 멈추고(폴더 `g2_corner.stopped_184816`) g3~g6는 돌지 않았다. `corner`는 기준 2를 재기 전에 주행이 깨져 실패다(g 묶음: 판 1, 기준 2 비율 없음). 같은 여섯 판을 채우지 않은 것은 미리 적은 계획과 다르다. g3~g6의 결과는 확인하지 않았다(돌았다면 통과했을 수도 있다). 멈춘 까닭은 첫 판이 주행 실패이고 둘째 판도 같은 오류로 시작했는데 남은 다섯 판(약 75분)에 잠금 시간을 쓰지 않으려는 것이다.
- `corner`가 든 h(`front corner`)도 같은 까닭으로 돌지 않는다. 셋째 묶음은 f1~f6 = `front`만으로 돈다. 순서는 f 다음 a다. 위에서 "h냐 f냐는 g · a의 결과와 무관하게 사용자 말로만 정한다"고 적었으나 지키지 못했다: 사용자 답이 오기 전에 g1의 주행 실패를 보고 내가 f로 정했다(기준 2 값이 아니라 주행이 깨진 것을 보고 정했다). 아래 판정에서 h 묶음에 건 것(`front_state.applied_shift` 검사, 분해 값 읽는 법)은 f 묶음에 그대로 건다. `front`와 `amcl`은 edge 1 남쪽을 겨냥하지 않으므로, 그 자리 때문에 미달인 판이 나올 수 있다는 점은 위에 적은 대로다.
- 판정 규칙(묶음의 여섯 판 모두 90 % 이상)과 11.2 기준은 그대로다.

판 전 검산과 검토 (Gazebo 없음)

- b1~b6 bag으로 `front`의 규칙을 열린 고리로 다시 계산했다(가늠용 스크립트, 저장소에 넣지 않음). 처음 구현은 앞 벽 거리를 그대로 썼는데, scan이 찍힌 뒤 로봇이 벽 쪽으로 나아간 만큼(0.12 m/s × 0.05~0.15 s) 앞 벽이 6~18 mm 멀게 재져, 통과 판 b3에서 경로를 앞 벽 쪽으로 10 mm쯤 옮기게 됐다. 속도 × 지연을 빼게 고친 뒤에는 앞 벽 오차가 추정 자세의 동서 오차와 1~2 mm 안으로 맞았다.
- 고친 규칙으로, 돌기 앞 1 s(토막 3~2 s 전)의 "남은 동서 오차"(추정 오차 − 걸었을 보정) 평균은 b1 −14.2 → −2.7, b2 −17.1 → −1.7, b6 −12.2 → −6.7 mm이고, 통과 판은 그대로다(b3 2.6 → 2.1, b4 −0.8 → −1.0, b5 −4.1 → −4.2). 토막 안은 지금과 1~2 mm 안으로 같다. 열린 고리 계산이라 로봇이 달라진 경로를 따라간 뒤의 값은 아니다([추측]).
- 같은 열린 고리 계산을 b2 · b3 한 판 전체에 돌리면, `front`가 경로를 옮기는 자리는 남동 모퉁이 앞(b2에서만, −6~−18 mm, 53 주기)과 남서쪽 (0.17, 0.30) 근처에서 남쪽 벽을 앞에 둔 자리(두 판 모두 +5~+10 mm, 29 주기)다. 바깥 벽에서 0.2 m 넘게 떨어진 곳에서는 0 주기다. 남서쪽 자리는 겨냥한 곳이 아니므로 h 판에서 그 자리의 틈을 따로 본다.
- Codex 검토(`121fb215..223ef171`) 지적 일곱을 확인해 모두 반영했다: 새 경로를 받아도 앞 벽 값이 남던 것, 같은 주기에 새 앞 벽이 보이면 인계가 빠지던 순서, 한 벽을 앞 · 옆 필터가 함께 보정하던 것, 배치에 없는 청소 로봇 이름으로 옵션을 줘도 launch가 지나가던 것(코드), 판 수가 모자랄 때의 판정 · 분해 값 읽는 법 · 앞 벽 판정 차이(이 절).

코드: 시험 먼저 `14ed46d8` · `e8a9c7f9`, 구현 `7a4d89f0`(옵션 연결) · `dd5275dd`(앞 벽 판정) · `630c28e7`(플러그인), 검산과 검토 뒤 고침은 이 절을 고친 커밋과 그 앞 시험 커밋. 판을 돈 코드는 판 폴더의 `code_*.txt`에 남는다. 빌드 `~/gg_build/fw-c2c4-1203c`. 실물 `start.sh`와 `deploy.sh`는 건드리지 않았다(시뮬 전용 시도).

#### 11.8.17 한 번만 고쳐 보기: 결과 (12-03 밤, 학원 PC)

판은 12-03 18:29~20:32에 학원 PC에서 돌았다(도메인 61, 빌드 `8ff0b685`, 판 폴더 `~/gz_runs/fw_c2c4_1203c`). 표와 분해 값은 `results/2026-12-03/cleaner_c2c4_gz/try1/`(`tables.md`, `*_*.jsonl`)에 있다. 판정은 11.8.16에 미리 적은 규칙 그대로다.

판정

| 후보 | 묶음 | 기준 2 (여섯 판 모두 90 % 이상) | 판별 비율 |
|---|---|---|---|
| 없음 (견줄 값, 낮) | b1~b6 | 미달 (넷이 90 % 밑) | 87.7, 60.3, 100, 100, 80.8, 86.6 % |
| `corner` | g1 (g2 멈춤, g3~g6 안 돎) | 실패: 주행이 깨져 기준 2를 재지 못함 | 비율 없음 |
| `front` | f1~f6 | 미달 (f4 79.6 %, f6 77.9 %, f3 비율 없음) | 100, 99.5, —, 79.6, 91.0, 77.9 % |
| `amcl` | a1~a6 | **채움** | 여섯 판 모두 100 % |

- `amcl`: 가장자리 틈 최소 21.0~23.8 mm(목표 2~4 cm), 제자리 돌기 최대 1.1~2.05 s(기준 4, 3 s 이하), 바깥 벽 최소 틈 20.2 mm · 진열대 최소 틈 35.6 mm(접촉 없음), 먼 줄 보정 비율 0.0 %(기준 3), CLEAN_STUCK 0, 출고 8, 모니터 PASS가 여섯 판 모두다. 11.8.16의 "다른 기준이 b 판보다 나빠져 미달이면 채웠다고 적지 않는다"에 걸리는 것이 없다. 기준 1 · 6(켬과 끔의 짝)은 끔 판이 없어 판정하지 않았다.
- `corner`: 11.8.16 "판 도중 바꾼 것"에 적은 대로다. lookahead 하한 0.05에서 왜 나아가지 못하는지는 조사하지 않았다.
- `front`: f4 · f6는 edge 1 남쪽 벽에서 미달이다(아래 분해). f6는 제자리 돌기 4.3 s로 기준 4(3 s)도 넘었고 모니터 FAIL이다. f4 · f6에는 CLEAN_STUCK(P-1로 못 돌아가 5 s 섬)이 1번씩 있다(b 판과 a 판은 0). f3는 운반 로봇 pode1 · pode2가 청소 시작 뒤 8 s와 16 s에 NAV_ABORTED 세 번씩으로 고립돼 출고 0으로 끝났고, pode3는 가장자리 다리를 돌지 못했다. 청소 로봇의 후보와 이어지는 기록은 찾지 못했다([추측]: 후보와 무관한 시작 실패). 실시간 비 규칙으로는 버릴 수 없는 판이라 "비율 없음"으로 남겼다. `front_state.applied_shift ≠ 0`인 먼 곳 표본은 다섯 판 모두 0 %다(최대 보정 9.4~15.9 mm).

두 자리의 분해 (mm, 벽 쪽이 +, `tables.md`에서)

| 묶음 | 동쪽 토막: 2 cm 밑으로 내려간 판 | 참 벗어남 평균 | 돌기 시작 때 추정 앞섬 | edge 1 남쪽: 2 cm 밑으로 내려간 판 | 참 벗어남 평균 |
|---|---|---|---|---|---|
| b (후보 없음) | 6판 가운데 3 (b1, b2, b6) | 4.0~12.2 | −22.1~−1.6 | 6판 가운데 2 (b2, b5) | 0.2~8.1 |
| f (`front`) | 5판 가운데 0 | 2.1~6.1 | −8.4~−1.6 | 5판 가운데 3 (f4, f5, f6) | −2.8~8.7 |
| a (`amcl`) | 6판 가운데 0 | −0.5~6.4 | −8.7~+2.0 | 6판 가운데 0 | 0.1~4.7 |

- `amcl`: 돌기 시작 때 추정 자세의 뒤처짐이 여섯 판 모두 9 mm 안이다(b의 미달 세 판은 17.1~22.1 mm). 겨냥한 대로 움직였다. 11.8.16의 예상("동쪽 토막 미달이 일부만 준다")은 틀렸다: 동쪽 토막 미달이 없었다.
- `amcl`은 겨냥하지 않은 edge 1 남쪽에서도 미달이 없었다(참 벗어남 평균 0.1~4.7 mm, b의 미달 두 판은 8.0~8.1 mm). 까닭은 이 분해로 알 수 없다([추측]: 줄에 들어설 때 controller가 덜 묵은 자세를 써서 지나침이 준다). 후보 없는 판과 `front` 판을 합치면 그 자리 미달이 11판 가운데 5판이므로, 여섯 판이 우연히 모두 통과했을 가능성은 낮지만 없지는 않다.
- `front`: 동쪽 토막 미달은 없었다. 다만 f 묶음은 돌기 시작 때 추정 자세의 뒤처짐도 다섯 판 모두 작았다(1.6~8.4 mm). b의 미달 판 같은 큰 뒤처짐(17 mm 이상)이 나온 판이 없어서, 이 결과로 `front`가 그 경우를 고치는지는 가릴 수 없다. edge 1 남쪽은 예상대로 그대로다(겨냥하지 않음).

따로 적은 값 (판정에 쓰지 않음)

- TF 외삽 경고: a 묶음에서 pode3의 것은 0줄이다. a5에 1줄(pode2 scan_filter, 시뮬 시작 1 s 때 "map ← rplidar_link" 과거 외삽)이 있고, 같은 시작 때 경고가 f3 · f4 · f6에도 1줄씩 있다. `transform_tolerance` 0.3과 이어지는 경고는 없었다.
- AMCL 갱신(`/pode3/amcl_pose` 수): a 1065~1133(평균 간격 0.30~0.40 s), f 1051~1183(0.30~0.43 s, 청소 로봇이 돌지 못한 f3의 7회 · 1.58 s는 뺐다). 차이가 없다. `update_min_d`를 줄였는데도 수가 같으므로, 이 토픽 수는 갱신 간격의 변화를 보여 주지 못한다(왜 같은지는 조사하지 않았다).
- pode3 nav2 컨테이너 CPU(PC): a 55.4~62.1 %, f 61.6~63.9 %(f3 54.1 %는 뺐다), g1 59.5 %. PC에서는 오르지 않았다. Pi 4에서의 값은 재지 않았다.
- 실시간 비: f1 첫 시도 0.898(버림, 그 판도 참고로 100 %였다), 다시 돈 f1 0.921, 그 밖은 0.99 이상(g1 0.952). 18:30~19:00에는 같은 PC에서 실물 판의 관제와 RViz가 함께 돌았다.

미리 적은 계획과 다르게 한 것

- g 묶음을 한 판으로 끝내고 h(`front corner`) 대신 f(`front`)를 돌았다(11.8.16 "판 도중 바꾼 것").
- (나) 감속을 "더 늦추기"가 아니라 lookahead 하한 낮추기(`corner`)로 만들었고, 그 후보가 주행을 깨뜨렸다. 지시대로의 "모퉁이와 줄 진입을 늦추기"는 이번에 돌아보지 않은 채로 남았다.
- 분석 스크립트 세 개(`front_check.py`, `amcl_check.py`, 앞서의 것)에 `# noqa: E402`(와 `front_check.py`의 E731)가 있다. `sys.path`를 고친 뒤 import하는 이 폴더의 기존 관례다.

남은 것 (사용자 결정)

- `amcl`은 시뮬 판에서만 기준 2를 채웠다. 실물 승인이 아니다. 실물에서는 AMCL이 Pi 4에서 돌므로 `transform_tolerance` 0.3 s 안에 map → odom이 나오는지(TF 외삽 오류)와 `update_min_d` 0.05의 CPU를 따로 봐야 한다. 기본값은 그대로 끔이고, 실물 `start.sh` · `deploy.sh`는 건드리지 않았다.
- 같은 날 같은 PC의 여섯 판이다. 12-02 밤 집 PC의 켬 판은 후보 없이도 다섯 가운데 넷이 통과했으므로(11.8.8), 판 수를 늘려 다시 볼지는 사용자가 정한다.
- 집 PC bag 분해(12-02 밤 판, 같은 `stub_split.py`)는 학원 PC에서 할 수 없어 하지 않았다.
