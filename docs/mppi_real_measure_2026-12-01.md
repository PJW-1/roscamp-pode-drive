# 실물 MPPI L1 계산 시간 측정 체크리스트 (3주차, 2026-12-01 준비)

목표: Pi 4가 Nav2 goal용 MPPI L1(500 × 56, model_dt 0.05)을 20 Hz(한 주기 50 ms) 안에 계산하는지 잰다.
이 문서는 준비물과 순서다. 아직 로봇에서 돌리지 않았다.

## 0. 무엇이 바뀌었나 (기본 동작은 그대로)

- `MPPI=1 start.sh ...`를 줄 때만 켜진다. 주지 않으면 실물 controller 목록·행동 트리·인자는 전과 같다(`start.sh`가 `mppi_timed:=true`를 넘기지 않는다).
- 켜면 `nav2.launch.py`의 `mppi_timed:=true`가 셋을 한다.
  1. 실물 `controller_plugins` 끝에 `FollowPathMPPI`를 더한다.
  2. 그 블록은 `nav2_params.yaml`의 `FollowPathMPPI`(RotationShim + MPPI)에 L1 값(`batch_size` 500, `time_steps` 56, `model_dt` 0.05)을 넣고, RotationShim과 MPPI 사이에 TimingShim을 끼운 것이다: `primary_controller: pode_timing_shim::TimingShim`, `timed_controller: nav2_mppi_controller::MPPIController`, `summary_period_s` 10, `slow_ms` 50, `summary_level` warn. `vx_max`는 그 판의 FollowPath 속도(start.sh SPEED, 기본 0.12)다. 함수는 `pode/pode_nav_config/launch/pode_nav_params.py`의 `with_mppi_timed`다.
  3. 행동 트리(기본 또는 길 유지 `_goal_keep`)의 사본을 만들어 `ControllerSelector`의 `default_controller`만 `FollowPathGoal`에서 `FollowPathMPPI`로 바꾸고, bt_navigator가 그 사본을 읽게 한다.
- 실물 L1 값은 시뮬 `sim/fleet_gz_sim/nav_overrides/mppi_levels_20hz.yaml`의 `FollowPathMPPI_L1`과 같다. TimingShim 키 넷만 다르다. 시험 `pode/pode_nav_config/test/test_nav_config.py::test_the_real_mppi_is_the_sim_l1_block_with_the_timing_shim_between`이 이것을 지킨다(SPEED 0.12 기준).
- `CLEANER=1`과 함께 주면 `start.sh`가 거절한다. 청소 로봇은 Nav2 goal로 달리지 않아 잴 것이 없다. `NO_MOTION=1`과 함께 주어도 거절한다.
- FollowPathGoal 블록(pode_avoidance 값)은 그대로 실린다. 다만 Nav2 goal이 그것을 고르지 않는다.

### 왜 트리 사본으로 고르나

- `controller_selector` 토픽으로 고르는 방법도 있다(시뮬 bench가 latched로 한 번 보낸다). 하지만 보내는 노드가 하나 더 있어야 하고, 시뮬에서 한 번 보낸 선택을 놓쳐 세 번 보낸 적이 있다.
- 트리의 기본값을 바꾸면 보낼 것도 놓칠 것도 없다. 같은 트리에서 바뀌는 곳은 그 한 글자뿐이다(시험 `test_the_mppi_tree_differs_only_in_the_default_goal_controller`).
- 고정 경로(FollowPath, FollowPathThrough, FollowPathReverse)는 pode_fsm이 controller id를 직접 주므로 영향이 없다.

## 1. 선행 조건

1. Pi에 MPPI 패키지를 설치한다(사용자나 팀이 한다. 이 작업은 설치하지 않는다):
   `sudo apt install ros-jazzy-nav2-mppi-controller`
2. `pode/pode_timing_shim`과 이 측정 묶음은 12-01 main에 병합되었다(`9268313c`). main을 배포하면 된다. `deploy.sh` 목록에 있으므로 배포하는 커밋에 이 패키지가 없으면 deploy가 멈춘다.
3. 배포와 빌드: PC에서 `tools/real_pode/deploy.sh pinky@<로봇 주소>`, 로봇에서 `cd ~/nav2fleet_ws && colcon build`.
4. 설치 확인(로봇, `source ~/nav2fleet_real/env.sh` 뒤):
   - `ros2 pkg prefix nav2_mppi_controller`
   - `ros2 pkg prefix pode_timing_shim`
   - `grep -l TimingShim $(ros2 pkg prefix pode_timing_shim)/share/pode_timing_shim/*.xml` (plugin 설명 파일)
   - 셋 중 하나라도 실패하면 `MPPI=1`로 시작하지 않는다.

## 2. 시작과 선택 확인

1. 판 bag을 먼저 켠다: `~/nav2fleet_real/bag_record.sh start pode1 <판 이름>`.
2. 계산 시간 bag은 여기서 켜지 않는다. 워밍업 주행이 끝난 뒤 켠다(3절).
   토픽 이름은 TimingShim 약속(`<controller 이름>/compute_ms`, Float32)을 따른다. TimingShim 문서와 다르면 그쪽을 따른다.
3. CPU · 온도 기록을 켠다: `python3 ~/nav2fleet_real/cpu_log.py --out ~/nav2fleet_real/logs/cpu_<판 이름>.csv --interval 1 &`
   (기본으로 명령줄에 `component_container`가 든 프로세스, 곧 Nav2 컨테이너를 본다. pode_fsm도 보려면 `--match component_container --match pode_fsm`.)
4. `MPPI=1 ~/nav2fleet_real/start.sh pode1 0.12 0.10 1.5708`.
5. 실제로 선택된 controller를 확인한다. 아래가 모두 맞아야 MPPI로 잰 판이다. `ros2` 확인 명령은 로봇의 다른 터미널에서 `cd ~/nav2fleet_real && SUPER=1 source env.sh` 뒤에 친다(디스커버리 서버를 쓰면 SUPER 없이는 노드와 토픽을 못 찾을 수 있다).
   - 시작 기록(`logs/launch_*.log`)에 `real_pode: MPPI measure on, Nav2 goals use FollowPathMPPI (L1 + TimingShim)` 줄이 있다. "Failed to load"나 active가 되지 못한 노드가 없다.
   - 트리: `ros2 param get /pode1/bt_navigator default_nav_to_pose_bt_xml`가 `/tmp/nav2_tree_mppi_*.xml`을 가리키고, 그 파일에 `default_controller="FollowPathMPPI"`가 있다(`grep default_controller <그 파일>`).
   - 실제 계산: Nav2 goal 구간을 달리는 동안 `ros2 topic hz /pode1/FollowPathMPPI/compute_ms`가 약 20 Hz다. 고정 경로 구간과 RotationShim이 제자리에서 도는 동안에는 나오지 않는다. 이 토픽이 안 나오면 MPPI가 쓰이지 않은 것이다.
   - TimingShim 요약 줄 `timing FollowPathMPPI: n=.. p50=.. p95=.. max=.. over_slow=..`에서 `total_n`이 늘어난다(`n`은 창 하나의 호출 수라 창마다 새로 센다). 실물 launch의 로그 수준이 warn이라 요약 줄도 `summary_level: warn`으로 낸다. 줄이 보이지 않으면 `compute_ms` bag에서 같은 값을 낸다. 첫 창 줄은 activate부터 첫 호출까지라 `n=1`에 `window_s`가 길게 나올 수 있다.

## 3. 돌릴 주행과 기록할 것

- 주행: 관제에서 HALL 마당 구간을 Nav2 goal(move_to nav_goal)로 가는 일을 보낸다. 같은 구간을 적어도 5번 오간다. 처음 한 번은 워밍업이다.
- 워밍업이 끝나면 계산 시간 bag을 켠다(bag_record.sh 목록에 없다). 판정은 이 bag으로 하므로 워밍업은 들어가지 않는다:
  - 환경은 앞에서 읽는다. 디스커버리 서버(기본)를 쓰면 `SUPER=1`이 있어야 이 터미널이 전체 그래프를 보고 토픽을 찾는다(`bag_record.sh`와 같다): `cd ~/nav2fleet_real && SUPER=1 source env.sh`
  - 녹화기만 뒤로 보내고 번호를 적어 둔다: `ros2 bag record -s mcap -o bags/<판 이름>_mppi /pode1/FollowPathMPPI/compute_ms & MPPI_BAG=$!`
  - 몇 초 뒤 녹화기 출력에 `Subscribed to topic '/pode1/FollowPathMPPI/compute_ms'`가 보이는지 확인한다. 안 보이면 SUPER와 디스커버리 서버를 먼저 본다.
- 대조: 같은 날 같은 구간을 `MPPI` 없이(RPP FollowPathGoal) 같은 횟수 돈다. CPU · 품질 비교의 기준이다.
- 판마다 남길 것:
  - `bags/<판 이름>_mppi`(compute_ms, 워밍업 뒤. 판정에 쓴다)
  - TimingShim 요약 줄(`logs/launch_*.log`에서 `grep "timing FollowPathMPPI"`, 워밍업 포함. 대조용)
  - `logs/cpu_<판 이름>.csv`(Nav2 컨테이너 프로세스 · 스레드 CPU, 보드 CPU, `vcgencmd measure_temp`, `vcgencmd get_throttled`)
  - 판 bag(`bags/<판 이름>`, 경로 오차 · 여유 · 접촉을 볼 scan, odom, cmd_vel, amcl_pose, plan)
  - 시작 · 끝 시각, 배터리, 주위 온도 메모
- 끝나면 `stop.sh` → 두 bag을 SIGINT로 멈춤(`bag_record.sh stop`, 따로 켠 녹화기는 같은 터미널에서 `kill -INT $MPPI_BAG; wait $MPPI_BAG`. 스크립트 안에서 `&`로 켜 INT가 무시되면 `kill -TERM $MPPI_BAG; wait $MPPI_BAG`. 끝나면 `bags/<판 이름>_mppi/metadata.yaml`이 생겼는지 본다) → cpu_log를 Ctrl+C(또는 `kill -INT`).
- 판정(PC, 로봇에서 가져온 bag으로): `python3 tools/mppi_timing/timing_report.py --bag <bags/<판 이름>_mppi> --controller FollowPathMPPI --max-p95 <기준> --max-ms <기준> --max-over-slow <기준>`. 종료 코드 0은 통과, 1은 기준 미달, 2는 자료 없음이다. bag 값은 그대로 견준다(`exact=yes`). 기준 값은 4절에서 정한다.
- 로그(`--log <launch_*.log>`)는 bag이 없을 때만 대신 쓴다. 로그의 누적 요약에는 워밍업이 들어가고, 값은 찍힌 자리수의 반 단위를 더해 보수적으로 견주므로(`exact=no`) 기준과 같은 값도 미달로 나올 수 있다. `--log`와 `--bag`을 한 명령에 함께 주면 둘 중 하나만 미달이어도 미달이 되므로, 판정에는 함께 주지 않는다.
- `get_throttled`가 0x0이 아니면 그 판은 쓰로틀이 끼었다고 적는다(비트 0 저전압, 1 클럭 제한, 2 쓰로틀, 3 온도 한계. 16~19는 부팅 뒤 한 번이라도 있었음).

## 4. 판정 기준 (2026-12-02 사용자 결정, 측정 전에 고정)

- 통과: 워밍업 뒤 계산 시간 bag(`bags/<판 이름>_mppi`)에서 Nav2 goal 구간의 `compute_ms`가 **p95 25 ms 이하**이고 **50 ms(한 주기) 초과가 0번**이다.
- 판정 명령: `python3 tools/mppi_timing/timing_report.py --bag bags/<판 이름>_mppi --controller FollowPathMPPI --max-p95 25 --max-over-slow 0`. `over_slow`는 50 ms를 넘은 호출 수다(`--slow-ms` 기본 50, TimingShim도 `ms > slow_ms`로 센다).
- 쓰로틀: 판 시작과 끝에 `vcgencmd get_throttled`를 적는다. 비트 0~3(지금 상태)이 켜진 판은 따로 적고 판정에서 뺀 뒤, 전원 · 온도를 고쳐 다시 잰다. 비트 16~19(부팅 뒤 한 번이라도 있었음)만 켜진 판은 판정에 넣고 그 사실을 적는다. 쓰로틀이 자주 생기면 그것도 MPPI를 실물에 쓰기 어려운 이유로 보고서에 적는다.
- 결과를 본 뒤 기준을 바꾸지 않는다.

## 5. 미달일 때

- 기준을 못 채우면 실물 Nav2 goal은 RPP(FollowPathGoal)로 돌아간다. `MPPI` 없이 시작하면 된다(기본값).
- 그때만 시뮬 단계 1a를 한다: 56단계 · 20 Hz는 그대로 두고 batch만 줄인다(300 · 200 · 100 × 56, Drive `MPPI_경량화_계획` 단계 1). 채우면 1a는 하지 않는다.

## 6. 품질도 함께 본다

계산 시간만 채워서는 MPPI로 바꾸지 않는다. 같은 구간의 RPP 판과 견준다.

- 경로 오차: 계획 경로(plan)에서 벗어난 거리(평균 · 최대)
- 여유: scan 기준 가장 가까운 장애물 · 진열대까지 거리
- 접촉: 닿음 · 멈춤 · 사람이 들어 올린 횟수
- 도착 시간과 Nav2 goal 실패 수

## 7. 한계

- L1은 시험 후보이지 검증된 최종 후보가 아니다. 시뮬 2차에서도 후보 규칙을 채운 단계가 없었고 L1은 약한 근거의 잠정 표시다(`docs/report_2026-11-27_mppi_light.md` 6.6절). 같은 보고의 c_moving L1은 성공 8/10, 접촉 5판, 주기 놓침 82였다.
- 실물 선속도 응답 지연은 0.055~0.084 s로 Gazebo(0.019~0.048 s)보다 길다(`docs/report_2026-11-26_rl_sysid.md` 1절, RL 갈래 문서라 이 main에는 없다). 시뮬에서 맞춘 MPPI 값이 실물에서 같은 품질을 낸다고 보지 않는다.
- `vx_max`는 FollowPath 속도를 따르므로, SPEED를 0.12보다 낮게 주면 시뮬 L1과 그 값 하나가 다르다.
- `cpu_log.py`의 스레드 이름은 커널이 15자로 자른 이름이라 컨테이너 스레드는 모두 `component_conta...`로 보일 수 있다. 스레드는 tid로 가른다.
- 이 묶음은 PC에서만 확인했다. 단위 시험에 더해, 실물 `nav2.launch.py`를 같은 인자로 PC(WSL)에서 띄워 plugin 로딩, 트리 선택, compute_ms 20 Hz, warn 요약 줄, `timing_report.py`를 확인했다(`results/2026-12-01/mppi_prep_smoke/README.md`). `real_pode.launch.py` 자체와 로봇에서는 돌린 적이 없다.
- 끝낼 때 Nav2 컨테이너가 SIGSEGV로 죽는 것은 MPPI 없이도 같다(위 스모크). `timing_total` 줄은 그 전에 남는다.
