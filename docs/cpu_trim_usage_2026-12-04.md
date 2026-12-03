# 로봇 CPU 줄일 후보: 누가 쓰고 무엇이 기대는가 (2026-12-04 준비, 저장소 조사만)

- 목적: 12-03 밤 pode2 주문 판에서 MPPI `G`의 Pi 4 계산 시간이 설계 9절 상한(p95 25 ms 이하, 50 ms 초과 0)을 넘었다. 판에 필요 없는 CPU를 줄일 후보마다 (1) 얼마를 쓰는지, (2) 우리 코드 · 분석이 그것에 기대는지, (3) 저장소에서 끌 수 있는지를 적는다.
- 로봇에 접속하지 않았다. 로봇에서만 알 수 있는 것은 `docs/robot_cpu_check_2026-12-04.md`에 확인 명령으로 넘긴다. 판 순서는 `docs/cpu_trim_plan_2026-12-04.md`다.
- 바탕 브랜치: `exp/mppi-g-real-bundle-2026-12-03` `d2fa2e23`(pode2에 올라간 로봇 코드 `1f7cf743`과 그 문서).
- 자료(읽기만): `origin/exp/mppi-0b6-2026-12-03`의 `results/2026-12-03/mppi_0b6/real_plan/`(README 7 · 8절, `robot/top_1203_c{1,2}.txt`, `robot/1203_c1/` bag, `robot/launch_201326.log`, `runs/run_1203_c{1,2}.log`). 아래에서 이 브랜치의 파일은 `0b6:경로`로 적는다.
- 제조사 패키지는 WSL `~/pinky_deps_ws/src/pinky_pro`(`pinklab-art/pinky_pro` `014a09f2`, 2026-09-21) 사본을 읽었다. **로봇의 `~/pinky_pro`와 같은지는 모른다.** 그 사본에 기댄 줄은 모두 [추측]이다. 파일 md5는 로봇 확인 목록 2절에 적었다.

## 1. 지금 누가 CPU를 쓰나 (C1 · C2 top)

`results/2026-12-04/cpu_trim/top_avg.py`로 `0b6:.../robot/top_1203_c{1,2}.txt`를 다시 셌다. 창은 run 로그의 "관제 시작"부터 Ctrl+C 앞까지다(C1 20:14:12 ~ 20:16:06, C2 20:18:45 ~ 20:20:45, `0b6:.../runs/run_1203_c{1,2}.log`). 한 코어 = 100 %다.

```bash
python3 results/2026-12-04/cpu_trim/top_avg.py top_1203_c1.txt --from 20:14:12 --to 20:16:06
python3 results/2026-12-04/cpu_trim/top_avg.py top_1203_c2.txt --from 20:18:45 --to 20:20:45
```

| 프로세스(top 이름) | 정체 | C1 (bag 켬) | C2 (bag 끔) | 근거 |
|---|---|---|---|---|
| `component_conta` | Nav2 한 묶음 | 110.4 | 105.4 | launch 로그 pid 3506 |
| `pode_fsm_node` | 우리 `pode_fsm` | 44.7 | 43.6 | pid 3508 |
| `bringup` | 제조사 구동부(모터 · odom · `/joint_states` 30 Hz) | 26.4 | 27.5 | pid 3503 |
| `sllidar_node` | LiDAR | 20.8 | 22.8 | pid 3502 |
| `joint_state_pub` | 제조사가 띄우는 `joint_state_publisher` | 17.0 | 17.1 | pid 3501 |
| `ros2` (3073) | 로봇 bag 녹화기 | 14.2 | 없음 | bag을 켜고 나서 뜬 pid, C2에 없음 |
| `python3` (3236 · 6543) | `cpu_log.py`(측정 도구) | 11.5 | 10.8 | 아래 1.1 |
| `python3` (3505 · 6793) | `cmd_watchdog.py`(우리 cmd_vel 감시) | 6.6 | 6.1 | launch 로그 `cmd_watchdog-6` pid 3505 |
| `robot_state_pub` | 제조사가 띄우는 `robot_state_publisher` | 5.1 | 5.2 | pid 3500 |
| `top` | 측정 도구 | 4.3 | 4.2 | |
| `plymouthd` · `polkitd` · `dbus-daemon` · `gnome-shell` · `bluetoothd` | 데스크톱 · 시스템 | 3.1 · 1.6 · 1.4 · 0.8 · 0.4 | 3.1 · 2.0 · 1.6 · 0.8 · 0.7 | |
| `kworker/...brcmf_wq` | Wi-Fi 드라이버 | 3.1 | 2.8 | |
| `plan_keep` · `battery_publish` | 우리 길 유지 · 제조사 배터리 | 1.7 · 0.4 | 1.7 · 0.5 | |
| 보드 바쁨 평균 · p95 (네 코어 평균, %) | | 74.0 · 87.9 | 70.1 · 85.2 | `%Cpu(s)` 줄의 id |

- [확정] 계획 문서의 값(Nav2 83 %, `pode_fsm` 35 %, `joint_state_publisher` 27 %, bag 22 %, `python3` 17 %, 보드 p95 98 → 94 %)은 파일 전체(기동 · 내리기 포함) 평균이다. 같은 도구로 파일 전체를 세면 Nav2 84.6 · 81.7, `joint_state_pub` 26.3 · 28.3, 보드 p95 97.7 · 94.3이 나온다. 주문 중만 보면 위 표다.
- [확정] "bag 22 %(C2 4 %)"는 `ros2` 이름의 두 프로세스 합이다. 녹화기(3073, 18.1 %)와 `start.sh`의 `ros2 launch`(3382, 3.7 %)다. C2의 4 %는 `ros2 launch`(6685, 3.7 %)다.
- [확정] `joint_state_pub`는 주문 중 17 %로 고르다. 파일 전체 평균이 26 ~ 28 %로 높은 것은 내릴 때(C1 20:16:20 ~ 20:16:48) 한 코어를 거의 다(56 ~ 96 %) 쓰기 때문이다. 두 판 모두 그때 `stop.sh`가 "still alive after 20 s: joint_state_pub"를 냈다(`0b6:.../runs/run_1203_c{1,2}.log`).
- [확정] `battery_publish`는 0.4 ~ 0.5 %다. 줄일 몫이 없다.

### 1.1 정체 모를 `python3`

- [확정] 주문 중 CPU를 쓴 `python3`는 둘이다. pid 3505(C2 6793)는 launch 로그에 `cmd_watchdog-6`으로 찍힌 우리 `cmd_watchdog.py`다(`0b6:.../robot/launch_201326.log`, `real_pode.launch.py:144`).
- [추측] pid 3236(C2 6543)은 `cpu_log.py`다. `order_g.sh`는 bag(`ros2` 3073) → `cpu_log.py` → `top`(3296) 순으로 띄우고(`0b6:.../scripts/order_g.sh:135 · 144 · 146`), 이 pid는 그 사이에 있다. launch보다 먼저 떠서 launch 로그에는 없다. 명령줄로는 확인하지 않았다.
- [확정] 부팅 때부터 있는 `python3` 둘(C1 pid 1403 · 2034)은 주문 중 CPU를 거의 쓰지 않는다(상위 25에 없다). 정체는 로봇 확인 목록 1절로 본다.
- 뜻: 계획 문서의 "`python3` 17 %"는 측정 도구(약 11 %)와 안전 감시(약 6.5 %)의 합이다. 실제 운영에는 `cpu_log.py`가 없다.

## 2. `/joint_states`와 바퀴 TF

### 2.1 누가 띄우나

- [확정] 우리 `real_pode.launch.py`는 제조사 `pinky_bringup/launch/bringup_robot.launch.xml`을 통째로 들인다(`tools/real_pode/real_pode.launch.py:133-142`). `bringup_only.launch.py`도 같다. 우리 `start.sh` · launch · `pode_nav_config`에는 `robot_state_publisher`나 `joint_state_publisher`를 띄우는 줄이 없다(`grep -rn "robot_state\|joint_state" tools/real_pode pode/pode_nav_config/launch pode/pode_fsm/launch` → 없음).
- [확정] 로봇 launch 로그의 순서는 `robot_state_publisher-1`, `joint_state_publisher-2`, `sllidar_node-3`, `bringup-4`, `battery_publisher-5`, `cmd_watchdog-6`, Nav2 컨테이너, `plan_keep`, `pode_fsm_node`다(`0b6:.../robot/launch_201326.log`).
- [추측] 사본 기준으로 `bringup_robot.launch.xml`이 `pinky_description/launch/upload_robot.launch.py`를 들이고(8행), 그 파일이 `robot_state_publisher`(22-43행)와 `joint_state_publisher`(45-59행)를 띄운다. `joint_state_publisher` 인자는 `source_list: ['joint_states']`, `rate: 20.0`이다.

### 2.2 우리 쪽 사용처

- [확정] `pode/` · `tools/real_pode/`의 코드 · 설정에 `joint_states`, `JointState`, 바퀴 · 캐스터 프레임(`l_wheel`, `r_wheel`, `caster_*`)을 쓰는 곳이 없다(`grep -rnE "wheel|joint_state|JointState" pode tools/real_pode --include=*.py --include=*.cpp --include=*.hpp --include=*.yaml --include=*.xml`, 시험 제외 → 없음). `/joint_states`를 쓰는 것은 시뮬(`sim/fleet_gz_sim`)뿐이다.
- [확정] Nav2 · AMCL · costmap이 쓰는 틀은 `map` · `odom` · `base_footprint`다(`pode/pode_nav_config/params/nav2_params.yaml:11 · 16 · 25 · 63-64 · 315-316 · 354-355 · 416-418`). `pode_fsm` · `pode_peer_obstacles` · `vision_stand_in`도 `base_footprint`다(`pode/pode_fsm/pode_fsm/node.py:84`, `pode/pode_peer_obstacles/pode_peer_obstacles/node.py:56`, `pode/pode_avoidance/pode_avoidance/vision_stand_in.py:16`).
- [확정] PC RViz 설정에 RobotModel이 없다(`tools/real_pode/rviz_config.py:24-50`: Grid, Map, PoseWithCovariance, ParticleCloud, Path, MarkerArray).

### 2.3 틀 사슬과 바퀴 링크

- [확정] C1 bag의 `/pode2/tf_static`에는 고정 joint 13개가 있다. `base_footprint → base_link → rplidar_mount → rplidar_link`가 그 안에 있다(bag `0b6:.../robot/1203_c1/`을 읽음). scan의 틀은 `rplidar_link`다(사본 `bringup_robot.launch.xml:14`, [추측]).
- [확정] 그래서 Nav2가 쓰는 사슬 `map →(AMCL) odom →(bringup) base_footprint →(static) base_link →(static) rplidar_link`에 바퀴 · 캐스터 링크는 끼지 않는다. 그 링크들은 `base_link`의 잎이다.
- [추측] 사본 URDF에서 `l_wheel_joint` · `r_wheel_joint` · `caster_rotate_joint` · `caster_wheel_joint`는 `continuous`다(`pinky.urdf.xacro:54 · 111 · 138`, xacro로 펼쳐 확인). `robot_state_publisher`는 이 넷의 TF를 `/joint_states`를 받을 때만 낸다. `joint_state_publisher`가 없으면 이 네 링크의 TF가 사라진다.
- [확정] C1 bag의 `/pode2/tf`(10480개, 159.5 s)를 변환 묶음별로 세면 다음과 같다.

| 묶음 | 초당 | 낸 쪽 |
|---|---|---|
| `odom → base_footprint` | 29.4 | `bringup`(사본 `bringup.py:163-172`, [추측]) |
| 빈 메시지(변환 0개) | 14.7 | 모름. [추측] `robot_state_publisher`가 URDF에 없는 joint 이름만 든 `/joint_states`를 받았을 때 |
| `base_link → l_wheel, r_wheel`, `caster_mount_link → caster_roate_link`, `caster_roate_link → caster_wheel` | 11.7 | `robot_state_publisher`(바퀴 · 캐스터 joint) |
| `map → odom` | 9.8 | AMCL |

- [추측] 사본 `bringup.py`는 `/joint_states`에 `left_wheel_joint` · `right_wheel_joint`를 30 Hz로 낸다(19 · 27-28 · 88 · 185-195행). URDF 이름은 `l_wheel_joint` · `r_wheel_joint`라 맞지 않는다. 그래서 바퀴 TF는 `joint_state_publisher`가 내는 0 rad 값뿐이고, 바퀴 각을 실제로 보여 주는 것도 아니다. `joint_state_publisher`는 자기가 내는 `joint_states`를 `source_list`로 다시 받는다.
- [추측] 빈 TF 14.7/s는 `joint_state_publisher`를 꺼도 남을 수 있다(bringup의 `/joint_states`가 그대로이므로).

### 2.4 끄면 무엇이 바뀌나

- [확정] 우리 코드 · Nav2 설정 · PC RViz는 바퀴 · 캐스터 TF를 쓰지 않는다(2.2 · 2.3).
- [추측] 꺼서 줄어드는 것: `joint_state_pub` 17 %, `robot_state_publisher` 5 % 가운데 일부, `/tf` 11.7/s(전체 62.9/s의 19 %). `/tf`는 Nav2 묶음 안의 여러 TF 수신기, `pode_fsm`, `plan_keep`, bag이 모두 받으므로 그쪽 몫도 조금 준다. 얼마인지는 재 봐야 안다.
- [확정] 내릴 때 한 코어를 쓰며 20 s 넘게 남던 프로세스(1절)가 없어진다.
- [추측] 잃는 것: 제조사 도구(예: RViz RobotModel, 제조사 내비게이션 예제)가 바퀴 링크 TF를 기다리면 경고가 난다. 로봇 확인 목록 3절에서 `/joint_states` 구독자를 본다.

### 2.5 저장소에서 끌 수 있나 → 로봇에서만

- `joint_state_publisher`는 제조사 launch 안의 노드다. 우리 launch는 그 파일을 통째로 들이므로 그 노드만 뺄 인자가 없다(사본 `bringup_robot.launch.xml`에 인자는 `use_sim_time` · `wheel_radius` · `wheel_separation`뿐, [추측]).
- 프로세스를 따로 죽이는 방법은 쓰지 않는다. `real_pode.launch.py:158-160`은 어느 프로세스든 끝나면 전체를 내린다(bringup이 모터를 끈다).
- 그래서 이 저장소에 옵션을 넣지 않았다. 고를 수 있는 길(사용자가 정함):
  - (가) 로봇의 제조사 파일 `upload_robot.launch.py`에서 `jsp_node`를 빼고 그 패키지를 다시 빌드한다. 제조사 이미지를 바꾼다.
  - (나) 우리 launch에 제조사 `bringup_robot.launch.xml`과 같은 내용을 옮겨 적되 `joint_state_publisher`만 뺀 판을 옵션으로 둔다. 제조사 파일은 그대로지만, 로봇의 제조사 launch 내용과 같은지 먼저 확인해야 하고(로봇 확인 목록 2절), 제조사가 launch를 바꾸면 따라가야 한다.

## 3. 로봇 bag 녹화

### 3.1 토픽별 양과 쓰는 곳

C1 bag(`0b6:.../robot/1203_c1/`, 166.6 s, 20717개, 풀어서 메시지 몸 22.6 MB, 약 136 kB/s)을 토픽별로 셌다. "판정"은 12-04 판의 판정(계산 시간 · 주기 놓침)과 G 유효 확인에 쓰는지다. 0b6 경로는 모두 `0b6:results/...`다.

| 토픽 | 초당 | 몸 크기 몫 | 판정 | 쓰는 곳(`file:line`) | `BAG_LEAN=1` |
|---|---|---|---|---|---|
| `scan` | 9.7 | 41.8 % | 아니오 | `results/2026-12-02/mppi_pi4_real/analysis/stall_e3.py:129 · 212 · 241`(0b6), `results/2026-11-26/keeper_blocked/extract.py:43 · 68`, `0b6:.../real_plan/spike_align.py:34`(수신 끊김 사건) | 뺌 |
| `particle_cloud` | 0.7 | 16.6 % | 아니오 | 없음(`keeper_blocked/extract.py:41`은 건너뛴다) | 뺌 |
| `local_costmap/costmap` (`BAG_MPPI_DIAG`) | 1.5 | 16.4 % | 아니오 | `0b6:.../real_plan/spike_align.py:395`(사건 표시만. README 8절: 거의 모든 호출 곁에 있어 가르지 못함) | 뺌(DIAG를 주지 않음) |
| `odom` | 28.2 | 15.0 % | 예 | `results/2026-12-04/cpu_trim/scripts/g_valid.py:73-75`(odom 간격), `0b6:.../real_plan/real_legs.py:114`, `0b6:.../real_plan/phase_split.py:81`, `0b6:.../sim/pred_error.py:89-92` | 둠 |
| `tf` | 62.9 | 6.5 % | 예(자세) | `results/2026-12-04/cpu_trim/scripts/bagio.py:71-79`(`map → odom`), `real_legs.py` · `phase_split.py:81`, `0b6:results/2026-12-02/mppi_pi4_real/analysis/handoff_classify.py:223` | 둠 |
| `FollowPathMPPI_G/delay_comp_pred` | 2.0 | 1.1 % | 예 | `scripts/g_valid.py:73 · 85` | 둠 |
| `local_costmap/published_footprint` (`BAG_MPPI_DIAG`) | 4.6 | 0.7 % | 아니오 | 없음(두 브랜치 grep) | 뺌(DIAG를 주지 않음) |
| `state` | 4.6 | 0.6 % | 아니오 | `results/2026-12-02/rl_real/analysis/summary.py:58-70`, `results/2026-12-02/turn_stall/extract_replay_inputs.py:154` | 둠 |
| `plan` · `plan_kept` | 0.2 · 0.1 | 0.8 % | 아니오 | `0b6:.../real_plan/real_legs.py:122`(`plan_kept`), `handoff_classify.py:363`, `spike_align.py:392` | 둠 |
| `cmd_vel` | 7.1 | 0.3 % | 아니오 | `real_legs.py:120`, `0b6:.../sim/hesitation.py:124`, `0b6:.../real_replay/replay_pred.py:104` | 둠 |
| `amcl_pose` | 0.7 | 0.2 % | 아니오 | `bagio.py:81`(자세를 AMCL로 볼 때), `spike_align.py:390` | 둠 |
| `FollowPathMPPI_G/compute_ms` · `FollowPathMPPI/compute_ms` | 2.0 · 0 | 0 % | 예 | `tools/mppi_timing/timing_report.py:194`, `scripts/g_valid.py:80` | 둠 |
| `controller_selector` · `navigate_to_pose/_action/status` · `tf_static` | 0 | 0 % | 아니오 | `real_legs.py:143-147`, `spike_align.py:397 · 402` | 둠 |
| `transformed_global_plan` · `optimal_trajectory` (`BAG_MPPI_DIAG`) | 0 | 0 % | 아니오 | `0b6:tools/mppi_timing/timing_report.py:50 · 214-222`(visualize 판 가리기) | DIAG를 주지 않아 빠짐. 이 판은 visualize를 켤 수 없다(이 브랜치 `start.sh`에 그 옵션이 없음) |

- [확정] 판정에 쓰는 것은 `compute_ms`, `odom`, `delay_comp_pred`와 launch 로그(TimingShim 창 줄, 요약 줄, "Control loop missed")다. `compute_ms`는 PC도 따로 받는다(`scripts/order_g.sh`의 `pcbag_<TAG>`).
- [확정] 계산 시간 판정은 로봇 bag 없이도 된다. `timing_report.py`는 PC bag(`--bag runs/pcbag_<TAG>`)이나 launch 로그(`--log`)를 받는다(`tools/mppi_timing/timing_report.py:4-8`).

### 3.2 줄이는 안과 기대 몫

- 수치 근거: 녹화기는 주문 중 한 코어의 14.2 %를 쓴다(C1). bag을 끈 C2는 보드 평균 74.0 → 70.1 %, p95 87.9 → 85.2 %다(1절 표). 판이 하나씩이라 bag만의 효과라고 단정할 수 없다(README 7절).
- 안 A (`BAG_LEAN=1`, 이번에 넣음): `scan`, `particle_cloud`를 빼고 DIAG 토픽(costmap, footprint)을 담지 않는다. 메시지 수는 약 125/s → 108/s(−14 %), 몸 크기는 약 −75 %다.
  - [추측] 녹화기 CPU가 메시지 수에 비례하면 약 2 %p, 크기에 비례하면 약 11 %p(한 코어 기준) 준다. 어느 쪽인지 재지 않았다. bag을 끈 몫(C2)이 위 끝이다.
  - 잃는 것: 장애물 · 위치 추정 분석(`stall_e3.py`의 scan 점, 파티클)을 그 판 bag으로 못 한다. 12-04 CPU 판은 장애물을 두지 않으므로 판정에는 영향이 없다.
- 안 B (`BAG=0`, 이미 있음): 로봇 bag을 끈다. 계산 시간 판정은 PC bag과 로그로 한다. `g_valid.py`의 odom 간격과 `delay_comp_pred` 수는 없어진다(요약 줄은 로그에 남는다).
- 압축: 로봇에서 압축하지 않는다. mcap zstd 압축은 CPU를 더 쓴다. PC로 가져온 뒤 `.mcap.zst`로 줄이는 지금 방식을 둔다.
- 주기 줄이기: rosbag2 녹화에는 토픽별 주기 낮추기가 없다. throttle 노드를 더하면 그 노드가 CPU를 쓴다. 넣지 않는다.
- [추측] 녹화기는 디스커버리 서버의 슈퍼 클라이언트로 전체 그래프를 보며 새 토픽을 찾는다(`bag_record.sh`의 `SUPER=1`). 그 몫은 재지 않았다. 바꾸지 않는다.

## 4. 그 밖의 후보

| 후보 | 주문 중 몫(한 코어 %) | 저장소에서 | 판단 |
|---|---|---|---|
| 감시 ssh 접속(`order_g.sh` `health_watch`) | 몰림 초에 보드 idle 33 ~ 37 → 21 ~ 23 %(README 8절) | 끌 수 있음: `SSH_MUX=1` · `WATCH_S` (이미 있음) | 12-04 첫 판 |
| `cpu_log.py`(측정 도구) | 11.5 · 10.8 | 끌 수 있음: `CPU_LOG=0`(이번에 사본 `order_g.sh`에 넣음). `top` 기록은 그대로 | 운영에 없는 몫. 다만 끄면 스레드별 CPU를 잃는다 |
| 로봇 bag | 14.2 | `BAG=0`(있음), `BAG_LEAN=1`(이번에 넣음) | 3절 |
| `joint_state_publisher` | 17.0 · 17.1 | 로봇에서만 | 2절 |
| 데스크톱 세션(`gnome-shell` · `polkitd` · `dbus-daemon` · `bluetoothd` · `plymouthd`) | 평균 합 7.3 · 8.2. 몰림 초에 함께 돈다(README 8절) | 로봇에서만 | 기본 부팅 대상 바꾸기는 사용자가 정함(로봇 확인 목록 5절) |
| `cmd_watchdog.py` | 6.6 · 6.1 | 끌 수 있지만 끄지 않는다 | 안전 감시다. 옵션을 넣지 않았다 |
| `battery_publisher` | 0.4 · 0.5 | 로봇에서만 | 줄일 몫이 없다(5 s 주기, 사본 `battery_publisher.py:24`) |
| `sllidar_node` | 20.8 · 22.8 | 로봇에서만(제조사 launch가 `scan_mode: DenseBoost`를 고정, 사본 `bringup_robot.launch.xml:17`) | 위치 추정 품질과 엮여 이번에 다루지 않는다 |
| `pode_fsm_node` | 44.7 · 43.6 | 우리 코드 | 이번 범위 밖. Nav2 다음으로 크므로 따로 본다 |

- `start.sh`에는 새 옵션을 넣지 않았다. `start.sh`가 띄우는 것 가운데 끌 수 있는 후보는 `cmd_watchdog.py`뿐이고, 그것은 안전 감시라 끄지 않는다.
