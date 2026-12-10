# Smac State Lattice 1차 준비 (2026-12-09, 기본값은 그대로)

목표: 운반 로봇의 Nav2 goal 전역 계획기를 NavFn 대신 Smac State Lattice로 고를 수 있게 하고, HALL 다리에서 계획 시간 · 실패 · 경로 길이를 잰다.
이 문서는 바뀐 것, 만든 설정, Pi 4 측정 순서를 적는다. Pi 4 측정은 아직 하지 않았다(실물 세션에서 사용자가 한다).

## 0. 무엇이 바뀌었나 (기본 동작은 그대로)

- 시작 인자 넷을 더했다. 주지 않으면 전과 같다(NavFn, 전역 costmap 사각형, padding 0.01, 해석적 확장 켬).

  | 인자(`nav2.launch.py` · `real_pode.launch.py`) | 실물 `start.sh` 환경 변수 | 기본 | 고르는 값 |
  |---|---|---|---|
  | `global_planner` | `PLANNER` | `navfn` | `lattice` |
  | `global_footprint` | `GLOBAL_FOOTPRINT` | `box` | `poly`(local과 같은 14점 다각형) |
  | `global_footprint_padding` | `GLOBAL_PAD` | 비움(파일 값 0.01) | 0 ~ 0.05 m |
  | `lattice_analytic_expansion`(2차 후보, 12-09 오후 늦게) | `LATTICE_AE` | `true` / 비움(켬) | `false` / `off`(Lattice일 때만, `analytic_expansion_max_length` 0) |
  | `lattice_file`(nav2.launch.py만) | 없음 | 설치된 `params/lattice/diff_r015_res0025.json` | 다른 움직임 조각 파일 |

- `start.sh`는 기본값이면 이 인자들을 launch에 넘기지 않는다. 그래서 옛 명령줄과 같다(시험 `test_start_planner_and_global_footprint`).
- 운반 로봇만 대상이다. `PLANNER=lattice`를 `CLEANER=1`과 함께 주면 `start.sh`가 거절한다. `NO_MOTION=1`과 함께 주어도 거절한다. `LATTICE_AE=off`는 `PLANNER=lattice` 없이 주면 거절한다.
- 함수는 `pode/pode_nav_config/launch/pode_nav_params.py`의 `with_planner`, `with_global_footprint`다. planner 이름 `GridBased`는 그대로 둔다. 그래서 행동 트리와 관제, 길 유지 노드는 바꾸지 않는다.

## 1. 움직임 조각 (Nav2 생성 도구)

- 도구: navigation2 `jazzy` 브랜치 `c704655`(2026-11-17)의 `nav2_smac_planner/lattice_primitives/generate_motion_primitives.py`. 필요한 것은 numpy, matplotlib, Rtree다(PC의 임시 venv에서 돌렸고 저장소에는 넣지 않았다).
- 설정(`pode/pode_nav_config/params/lattice/diff_r015_res0025_config.json`, 저장소에 같이 둔다):

  | 키 | 값 | 까닭 |
  |---|---|---|
  | `motion_model` | `diff` | 차동 구동. 앞으로 가는 조각 + 한 방향 칸씩 제자리 회전 |
  | `grid_resolution` | 0.025 | 전역 costmap 칸(2.5 cm)과 같아야 한다 |
  | `turning_radius` | 0.15 | 생성 도구가 요구하는 최소 회전 반지름(m). 제자리 회전이 따로 있으므로 호 조각의 곡률만 정한다 |
  | `num_of_headings` | 16 | 생성 도구 기본 |
  | `stopping_threshold` | 5 | 생성 도구 기본 |

- 명령: `python3 generate_motion_primitives.py --config diff_r015_res0025_config.json --output diff_r015_res0025.json`
- 결과(`diff_r015_res0025.json`): 조각 88개, 방향 16개. 그중 제자리 회전 32개(방향마다 왼쪽 · 오른쪽 한 칸)다. 나머지는 직진과 호이고 길이는 0.05 ~ 0.19 m다.
- 후진은 없다. 생성 도구는 앞 조각만 만들고, Lattice의 `allow_reverse_expansion`을 `false`로 둔다. 시험 `test_the_primitive_file_is_diff_drive_at_2_5_cm_with_in_place_turns_and_no_reverse`가 모든 조각의 끝점이 시작 방향 앞쪽인지 본다.

## 2. Lattice 파라미터

Nav2 기본값을 그대로 쓰고 다섯만 준다.

| 키 | 값 | 까닭 |
|---|---|---|
| `lattice_filepath` | 위 조각 파일 | 필수 |
| `allow_reverse_expansion` | `false` | 후진 없음(기본도 false지만 적어 둔다) |
| `tolerance` | 0.05 | NavFn 값을 옮겼다. Nav2 기본은 0.25다. 막힌 goal을 대신할 점을 찾는 범위가 NavFn과 같아야 관제의 막힌 goal 처리가 바뀌지 않는다 |
| `allow_unknown` | `true` | NavFn 값을 옮겼다(Nav2 기본도 true) |
| `rotation_penalty` | 0.5 | 12-09 오후 사용자 결정. 우리 로봇은 제자리에서 돈 뒤 곧게 간다(NavFn + RotationShim). Nav2 기본 5.0이면 돌지 않고 크게 원을 그리며 돈다(첫 판 진단) |

- Nav2 기본값에서 벗어난 것은 `tolerance`와 `rotation_penalty` 둘이다. 둘 다 Lattice를 고를 때만 들어가고, 계획기 기본(NavFn)은 그대로다.
- Lattice는 켤 때 거리 휴리스틱 표를 미리 계산한다. PC(i7-10750H)에서도 planner_server의 Lattice 설정에 4.6 ~ 6.7 s가 걸렸다(도구 시험 6.7 s, 본판 5.1 · 4.6 s). Pi 4에서는 더 길어지므로 측정 순서 4번에서 잰다.

## 3. 헤드리스 비교 (PC)

판 기준, 도구, 결과는 `results/2026-12-09/lattice_prep/`에 있다. 지금 기본(`rotation_penalty` 0.5)으로 다시 잰 25 다리 x 20회 결과는 아래와 같다(기준 `criteria_v2.md`, 판 전 커밋 `49e88e7b`, 원자료 `raw_v2/`).

| 갈래 | 실패 다리 | p50 ms | p95 ms | 최대 ms | 길이 합 m |
|---|---|---|---|---|---|
| NavFn(사각형, padding 0.01) | 0 | 0.1 | 0.2 | 6.1 | 13.446 |
| Lattice(다각형, padding 0) | 0 | 7.3 | 232.1 | 431.6 | 14.757 |
| Lattice(다각형, padding 0.01) | 0 | 7.8 | 178.3 | 401.3 | 14.352 |

- 두 Lattice 갈래 모두 판 전 기준(실패 다리 0, PC p95 ≤ 250 ms)을 맞아 Pi 4 측정 후보다.
- 이 판은 다른 세션들의 판과 함께 돌아 PC load가 63 ~ 75였다. 시간은 부풀려졌지만 경로는 부하와 무관하게 같다. 같은 부하에서 5.0과 0.5를 번갈아 잰 진단에서는 0.5가 조금 빨랐다(p95 32.1 → 25.9 ms).
- Nav2 기본 5.0일 때의 첫 판(기준 `criteria.md`)은 길이 합이 17.990 m(padding 0), 19.759 m(padding 0.01)였다. 0.5에서는 NavFn보다 0.1 m 넘게 긴 다리가 둘(`O_OUT->O_IN`, `M_E->Q2`)만 남는다.
- 진단(기준 밖, padding 0과 0.01 모두): 이 두 다리에는 Smac 충돌 규칙을 통과하는 짧은 길이 있다(반지름 0.05 m 조각 판이 NavFn 길이 수준 경로를 냈다).
  - O_OUT->O_IN은 벌점(`rotation_penalty` · `cost_penalty` · `non_straight_penalty` · `change_penalty`)을 바꿔도 NavFn 수준이 되지 않고, 조각의 최소 회전 반지름(0.15 m)을 0.05 m로 줄여야 된다. 원인은 최소 회전 반지름이다.
  - M_E->Q2는 padding 0에서는 `rotation_penalty` 5.0, padding 0.01에서는 `non_straight_penalty` 1.0, 두 padding 모두에서 해석적 확장 끄기와 반지름 0.05 m가 NavFn 수준으로 줄인다. 벌점 하나의 문제로 보기 어렵고, 반지름 0.15 m Dubins 해석적 확장이 붙는 자리 문제로 짐작한다(확인하지 않음).
  - 반지름 0.05 m 조각은 다른 여섯 다리를 0.1 ~ 0.25 m 늘리므로, 조각이나 해석적 확장을 바꿀지는 2차에서 정한다(결과 README의 "진단 (기준 밖): 0.5로도 남는 두 다리").
- 한 planner_server에 Lattice 계획기를 둘 이상 올리면 안 된다. Smac Lattice의 움직임 표가 프로세스 안에서 공유되어(`static`) 값이 섞인다.
- 2차 후보 고르기(12-09 오후 늦게, 기준 `criteria_v3.md`, 원자료 `raw_v3/`): 반지름 0.05 조각, 해석적 확장 끄기, 둘 다를 padding 0 · 0.01로 9 갈래 x 25 다리 x 20회 쟀다. 판 전 규칙으로 **해석적 확장 끔 · padding 0**을 골랐다. 실패 0, p95 11.6 ms, 길이 합 13.555 m(NavFn 13.446 m)이고, NavFn보다 0.1 m 넘게 긴 다리는 `O_OUT->O_IN`(0.622 m) 하나다. 같은 판(부하 4 ~ 9)에서 지금 설정의 p95는 28.8 ms였다. 위 표의 232.1 ms는 부하 탓이 크다. 표 전체는 결과 README의 "2차 후보 고르기" 절에 있다.

## 4. Pi 4 측정 순서 (실물 세션, 사용자)

**4차 Gazebo 결과(12-10 17:46): Lattice `lattice_r005_noae_pad001`(3차 후보 + 전역 padding 0.01) 미달**([결과 README](../results/2026-12-10/lattice_gz4/README.md)). 사용자 순서의 첫 칸 M_E→Q2에서 5판 중 1판이 3차와 같은 진열대 모서리에 닿아 25 s 서 있다 ABORTED였다. 판정이 첫 칸에서 났으므로 남은 칸(기록용)과 참고 칸은 돌지 않았다. 사용자 규칙대로 시연은 NavFn으로 가고, 라티스는 더 고치지 않고 결과 정리로 넘어간다.

**3차 Gazebo 결과(12-10 16:19): Lattice `lattice_r005_noae_pad0`(반지름 0.05 m 조각) 실패**([결과 README](../results/2026-12-10/lattice_gz3/README.md)). O_OUT→O_IN 고리는 없어졌다(5판 통과). M_E→Q2에서 1판이 진열대 모서리에 닿았고(0.35 cm), 카트 장면에서는 4판이 RPP 충돌 검사로 통로에서 서서 10 s 멈춤 · ABORTED였다. 같은 실패가 두 번 넘게 나와 사슬이 멈췄고 카트 장면 NavFn 칸은 돌리지 않았다. 고칠지는 사용자가 정한다. 실물은 12-14에 본다.

**2차 Gazebo 결과(12-10 00:29): Lattice `lattice_noae_pad0` 실패**([결과 README](../results/2026-12-09/lattice_gz/README.md)). O_OUT→O_IN 5판 가운데 1판이 10 s 멈춤을 어겼다(목표 남쪽 0.24 m에서 제자리 회전을 오감). 나머지 두 장면과 NavFn 세 칸은 통과했다. 판 기준대로 실물 주행 짧은 판 순서는 넣지 않았다. 아래 Pi 4 측정은 Lattice를 더 볼 때(결과 README "판 뒤" 제안 2 · 3)만 한다.

측정 로봇은 **pode3**(192.168.0.202, 자리 P-3)이다. pode2는 오늘 FollowWall 판에 쓴다. 로봇에 새로 설치하지 않은 상태에서 시작한다. 갈래는 셋이다: NavFn(비교 기준), 지금 Lattice 설정(padding 0), 2차 후보 고르기에서 고른 설정(해석적 확장 끔, padding 0). 고른 까닭은 결과 README의 "2차 후보 고르기" 절에 있다. Lattice 갈래는 `rotation_penalty` 0.5로 잰다. 0.5는 Lattice를 고르면 저절로 들어간다. 바퀴는 움직이지 않는다. ComputePathToPose만 부르고 Nav2 goal은 보내지 않으며, 관제(fleet)도 띄우지 않는다.

1. 패키지 확인(로봇, 배포 전이므로 ROS 기본 환경만): `source /opt/ros/jazzy/setup.bash && ros2 pkg prefix nav2_smac_planner`. 없으면 여기서 멈춘다. 설치(`sudo apt install ros-jazzy-nav2-smac-planner`)는 사용자가 정한다.
2. 배포는 사용자 말이 있을 때만 한다. 이 브랜치나, 이 브랜치가 병합된 main을 pode3에 배포한다. 실행서(`docs/real-week-runbook-2026-12-07` 브랜치) 2절 묶음과 같은 방법이다. PC에서 아래를 친다(`SRC` = 이 브랜치 작업 폴더, `RB` = 실행서 브랜치 작업 폴더, `kit_check.sh`가 거기 있다).

   ```bash
   P3=pinky@192.168.0.202; SRC=<이 브랜치 작업 폴더>; RB=<실행서 브랜치 작업 폴더>
   ssh $P3 'cat ~/nav2fleet_ws/src/SOURCE_COMMIT'   # 배포 전 표식: 적어 둔다(되돌릴 때 견준다)
   { [ -z "$(git -C $SRC status --porcelain)" ] \
     && $SRC/tools/real_pode/deploy.sh $P3 \
     && ssh $P3 'source /opt/ros/jazzy/setup.bash && cd ~/nav2fleet_ws && colcon build' \
     && ssh $P3 "echo $(git -C $SRC rev-parse --short HEAD) > ~/nav2fleet_ws/src/SOURCE_COMMIT" \
     && $RB/tools/real_pode/kit_check.sh $P3 $SRC; } || echo "멈춤: pode3 배포 · 빌드 · 확인 중 한 단계가 실패했다"
   ```

   확인: `kit_check.sh`가 `같음`, `멈춤:`이 없음. 로봇에서(새 터미널, `source ~/nav2fleet_real/env.sh` 뒤) `ls $(ros2 pkg prefix pode_nav_config)/share/pode_nav_config/params/lattice/diff_r015_res0025.json`.
3. 기록을 켠다.
   - 판 bag: `~/nav2fleet_real/bag_record.sh start pode3 lattice_pi4`
   - CPU: `python3 ~/nav2fleet_real/cpu_log.py --out ~/nav2fleet_real/logs/cpu_lattice_pi4.csv --interval 1 &` (planner_server는 Nav2 컨테이너 `component_container` 안에 있다)
   - PC에서 RViz를 띄우고 `/pode3/plan`을 본다.
   - PC에 결과 폴더를 만든다: `mkdir -p results/<날짜>/lattice_pi4` (plan_time.py는 폴더를 만들지 않는다)
4. 갈래마다 아래를 한 번씩 한다. 순서는 `navfn` → `lattice_pad0` → `lattice_noae_pad0`이다.

   | 갈래 | 무엇 | 로봇 시작 명령 |
   |---|---|---|
   | `navfn` | 지금 실물 설정(비교 기준) | `~/nav2fleet_real/start.sh pode3 0.64 0.10 1.5708` |
   | `lattice_pad0` | 지금 Lattice 설정 | `PLANNER=lattice GLOBAL_FOOTPRINT=poly GLOBAL_PAD=0 ~/nav2fleet_real/start.sh pode3 0.64 0.10 1.5708` |
   | `lattice_noae_pad0` | 고른 2차 후보(해석적 확장 끔) | `PLANNER=lattice GLOBAL_FOOTPRINT=poly GLOBAL_PAD=0 LATTICE_AE=off ~/nav2fleet_real/start.sh pode3 0.64 0.10 1.5708` |

   1. 로봇을 P-3(0.64, 0.10, 북쪽)에 두고 시작한다(실행서 자리표: P-1 pode2 (0.12, 0.10), P-2 pode1 (0.38, 0.10), P-3 pode3 (0.64, 0.10), 모두 북쪽).
   2. 켜는 시간: 실물 launch 기록은 warn 수준이라 `Configuring` 같은 INFO 줄이 남지 않는다. 그래서 start.sh부터 planner_server가 active가 될 때까지를 잰다. start.sh를 치기 바로 전에 로봇의 다른 터미널(`cd ~/nav2fleet_real && SUPER=1 source env.sh` 뒤)에서 아래를 띄운다. `ros2` 명령 자체가 1 ~ 2 s 걸리므로 몇 초 단위로만 본다. NavFn 갈래도 같은 방법으로 재서 차이를 본다.
      `t0=$(date +%s); for i in $(seq 120); do ros2 lifecycle get /pode3/planner_server 2>/dev/null | grep -q '^active' && break; sleep 1; done; echo "$(( $(date +%s) - t0 )) s"`
      start.sh가 실패하거나, `logs/launch_*.log`에 "Failed to"가 있거나, 위 명령이 120번 안에 끝나지 않으면 그 갈래는 멈추고 기록한다.
   3. 고른 것이 맞는지(로봇의 다른 터미널, `cd ~/nav2fleet_real && SUPER=1 source env.sh` 뒤): `ros2 param get /pode3/planner_server GridBased.plugin`, `ros2 param get /pode3/global_costmap/global_costmap footprint_padding`. Lattice 갈래는 `ros2 param get /pode3/planner_server GridBased.rotation_penalty`가 0.5여야 한다. `ros2 param get /pode3/planner_server GridBased.analytic_expansion_max_length`는 `lattice_noae_pad0`에서 0.0, `lattice_pad0`에서 3.0(Nav2 기본)이어야 한다.
   4. 메모리: `ps -o rss= -p $(pgrep -f component_container | head -1)`를 측정 앞뒤에 적는다.
   5. PC(새 터미널, `SUPER=1 source tools/real_pode/pc_env.sh` 뒤): `python3 tools/real_pode/plan_time.py --ns pode3 --repeat 20 --label <갈래> --out results/<날짜>/lattice_pi4/<갈래>.csv; echo $? > results/<날짜>/lattice_pi4/<갈래>.rc`. 파일 이름은 갈래 이름 그대로 둔다(요약 도구가 그 이름과 끝 코드 `.rc`를 읽고, `.rc`가 0이 아니거나 없으면 "불완전"으로 적는다). 끝 코드가 0이 아니면 다음 갈래로 가지 않고 기록한다.
   6. `~/nav2fleet_real/stop.sh`
5. 요약(PC): `python3 results/2026-12-09/lattice_prep/summarize.py results/<날짜>/lattice_pi4`. 계획 시간은 서버가 돌려준 `planning_time`이라 망 시간이 들어가지 않는다(망 시간까지 든 값은 CSV의 `wall_ms`).
6. 끝나면 bag과 CPU 기록을 끄고 PC로 가져온다(`bag_record.sh stop`, `kill %1`).

7. 측정 뒤 pode3을 main으로 되돌린다(같은 날 다른 판이 써도 같은 코드여야 한다). 스택과 기록을 끈 뒤(6), 실행서의 main 작업 폴더(`$WT/rw-main`)로 2와 같은 묶음을 친다. 그 폴더의 커밋이 2에서 적은 배포 전 표식과 같은지 먼저 본다. 다르면 사용자에게 어느 커밋으로 되돌릴지 묻는다.

   ```bash
   P3=pinky@192.168.0.202; SRC=$WT/rw-main; RB=<실행서 브랜치 작업 폴더>
   git -C $SRC rev-parse --short HEAD   # 2에서 적은 배포 전 표식과 같아야 한다
   { [ -z "$(git -C $SRC status --porcelain)" ] \
     && $SRC/tools/real_pode/deploy.sh $P3 \
     && ssh $P3 'source /opt/ros/jazzy/setup.bash && cd ~/nav2fleet_ws && colcon build' \
     && ssh $P3 "echo $(git -C $SRC rev-parse --short HEAD) > ~/nav2fleet_ws/src/SOURCE_COMMIT" \
     && $RB/tools/real_pode/kit_check.sh $P3 $SRC; } || echo "멈춤: pode3 main 되돌리기 중 한 단계가 실패했다"
   ```

   확인: `kit_check.sh`가 `같음: 로봇 소스 = <main 커밋>`, 로봇에 `params/lattice/`가 없다(`deploy.sh`가 패키지를 `--delete`로 보낸다): `ssh $P3 'ls ~/nav2fleet_ws/src/pode/pode_nav_config/params/lattice 2>&1 | head -1'`가 `No such file or directory`.

제안(사용자가 정함): Pi 4에서 Lattice 갈래가 실패 다리 0이고 p95 ≤ 1 s(행동 트리 재계획 1 Hz)이면 계획 시간은 실물에서 문제가 없다고 본다. 2차 Gazebo 주행 비교는 Pi 4보다 먼저 돌렸다(이 절 머리의 결과).
