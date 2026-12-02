# 실기 bag 재생 입력 목록 (2026-12-02)

만든 스크립트: `results/2026-12-02/turn_stall/extract_replay_inputs.py` (pode-drive, 브랜치 feat/fsm-turn-replay-inputs-2026-12-02).
파일 형식은 각 json.gz의 run, robot, source, notes, pose, speed, cmd_vel, state, legs. pose는 TF map→odom ∘ odom→base_footprint(각각 stamp ≤ t인 최신 값)를 0.05 s마다 뽑았다. state의 t는 RobotState.stamp(0이면 bag 수신 시각)이다.
LOCAL_YIELD 수 = state가 RECOVERING이고 local_yield가 비지 않은 줄로 들어간 횟수, BLOCKED 수 = BLOCKED로 들어간 횟수(둘 다 state 토픽 기준).
legs 열: nav_goal / follow_path / nav2_direct / 그 밖(retreat). 도킹(DockCmd)은 base 구간이 아니라 legs에 넣지 않았다.

| 날짜 | 판 | 로봇 | bag | 길이 s | pode_fsm 주행 | legs nav/follow/direct/기타 | LOCAL_YIELD | BLOCKED | pose 표본 | 메모 |
|---|---|---|---|---|---|---|---|---|---|---|
| 2026-11-23 | 1123_ds_off2 | pode1 | `/home/ane/ros2camp/podedrive_ws/src/roscamp-pode-drive/results/2026-11-23/robot/1123_ds_off2/pode1/bag` | 382.9 | 예 | 7/21/0/1 | 4 | 0 | 7496 | 두 로봇 판(pode1, pode2)인데 bag은 pode1만 있다. 원본 bag은 PC에 없고 저장소 zstd 사본뿐이다. 구간 시각은 관제 PC 시계, pose · state는 로봇 시계(두 시계 차이는 따로 재지 않음). |
| 2026-11-24 | 1124_step2_stand | pode2 | `/home/ane/ros2camp/real_data/2026-11-24/pode2/1124_step2_stand_pode2` | 2137.3 | 아니오 | 0/0/0/0 | 0 | 0 | 0 | 2~3단계(라이다 · 명령 계단 cmd_step_probe, 경기장 밖). state 토픽이 없고 주행 목표도 없다. measure_2026-11-24.md: 전원이 끊겨 mcap이 마무리되지 않아 reindex한 bag. AMCL이 없어 map→odom tf가 없으므로 pose는 비어 있다(odom→base_footprint와 speed는 있음). |
| 2026-11-24 | 1124_amcl_base | pode2 | `/home/ane/ros2camp/real_data/2026-11-24/pode2/1124_amcl_base_pode2` | 1333.6 | 아니오 | 0/0/6/0 | 0 | 0 | 26609 | 4단계 AMCL 기준값. 목표는 PC CLI navigate_to_pose로 직접 보냈다(관제 · pode_fsm move_to 없음). pode_fsm은 떠 있어 state는 나오지만 주행을 맡지 않았다. 21:37:23~21:43:40은 initialpose를 잘못 준 구간. |
| 2026-11-26 | 1126_express | pode2 | `/home/ane/ros2camp/real_data/2026-11-26/bags/1126_real` | 202.5 | 예 | 2/6/0/1 | 1 | 1 | 4048 | 급행 판(pode2 혼자). bag 1126_real은 하루 전체(4606 s) 녹화라 관제 기록 구간만 잘랐다. 자른 구간 1795688083.0~1795688285.6 (관제 기록 처음 − 5 s ~ 끝 + 5 s). 구간 시각은 관제 PC 시계, pose · state는 로봇 시계(두 시계 차이는 따로 재지 않음). |
| 2026-11-26 | 1126_run1 | pode2 | `/home/ane/ros2camp/real_data/2026-11-26/bags/1126_real` | 218.3 | 예 | 3/11/0/1 | 0 | 0 | 4380 | 두 로봇 첫째 판(keeper 꺼짐). bag 1126_real에서 관제 기록 구간만 잘랐다. 자른 구간 1795691233.0~1795691451.3 (관제 기록 처음 − 5 s ~ 끝 + 5 s). 구간 시각은 관제 PC 시계, pose · state는 로봇 시계(두 시계 차이는 따로 재지 않음). |
| 2026-11-26 | 1126_run1 | pode1 | `/home/ane/ros2camp/real_data/2026-11-26/bags/1126_real_pode1` | 218.3 | 예 | 3/11/0/1 | 2 | 1 | 4376 | 두 로봇 첫째 판(keeper 꺼짐). bag에서 관제 기록 구간만 잘랐다. 자른 구간 1795691233.0~1795691451.3 (관제 기록 처음 − 5 s ~ 끝 + 5 s). 구간 시각은 관제 PC 시계, pose · state는 로봇 시계(두 시계 차이는 따로 재지 않음). |
| 2026-11-26 | 1126_run2 | pode2 | `/home/ane/ros2camp/real_data/2026-11-26/bags/1126_real` | 206.9 | 예 | 3/11/0/1 | 0 | 0 | 4138 | 두 로봇 둘째 판(keeper 켬). bag 1126_real에서 관제 기록 구간만 잘랐다. 자른 구간 1795691614.3~1795691821.2 (관제 기록 처음 − 5 s ~ 끝 + 5 s). 구간 시각은 관제 PC 시계, pose · state는 로봇 시계(두 시계 차이는 따로 재지 않음). |
| 2026-11-26 | 1126_run2 | pode1 | `/home/ane/ros2camp/real_data/2026-11-26/bags/1126_real_pode1` | 206.9 | 예 | 3/11/0/1 | 0 | 0 | 4138 | 두 로봇 둘째 판(keeper 켬). bag에서 관제 기록 구간만 잘랐다. 자른 구간 1795691614.3~1795691821.2 (관제 기록 처음 − 5 s ~ 끝 + 5 s). 구간 시각은 관제 PC 시계, pose · state는 로봇 시계(두 시계 차이는 따로 재지 않음). |
| 2026-12-02 | 1202_dry2 | pode2 | `/home/ane/ros2camp/podedrive_ws/mppi_pi4_2026-12-02/robot/1202_dry2` | 36.9 | 아니오 | 0/0/0/0 | 0 | 0 | 628 | MPPI 준비 시험 녹화(42 s). cmd_vel · plan 0개, 주행 없음. |
| 2026-12-02 | 1202_l1 | pode2 | `/home/ane/ros2camp/podedrive_ws/mppi_pi4_2026-12-02/robot/1202_l1` | 136.4 | 아니오 | 0/0/6/0 | 0 | 0 | 2646 | MPPI L1 계산 시간 판. laps.sh가 navigate_to_pose로 직접 보냈다(pode_fsm은 떠 있으나 주행을 맡지 않음). controller MPPI. |
| 2026-12-02 | 1202_rpp | pode2 | `/home/ane/ros2camp/podedrive_ws/mppi_pi4_2026-12-02/robot/1202_rpp` | 112.6 | 아니오 | 0/0/6/0 | 0 | 0 | 2170 | RPP 대조 판. laps.sh가 navigate_to_pose로 직접 보냈다(pode_fsm은 떠 있으나 주행을 맡지 않음). controller RPP. |
| 2026-12-02 | 1202_l1_once | pode2 | `/home/ane/ros2camp/podedrive_ws/mppi_pi4_2026-12-02/robot/1202_l1_once` | 202.4 | 아니오 | 0/0/4/0 | 0 | 0 | 3953 | MPPI(RotationShim 한 번) 판. laps.sh가 navigate_to_pose로 직접 보냈다(pode_fsm은 주행을 맡지 않음). lap2 B가 120 s 시간 초과(NO_RESULT). |
| 2026-12-02 | 1202_cpu_p12_1 | pode2 | `/home/ane/ros2camp/podedrive_ws/mppi_pi4_2026-12-02/robot/1202_cpu_p12_1` | 141.5 | 예 | 4/0/0/0 | 1 | 0 | 2755 | TT-56 pode_fsm CPU 판(p12 빌드). fsm_laps.py가 관제 heartbeat를 흉내 내고 move_to nav_goal을 보냈다. controller RPP. |
| 2026-12-02 | 1202_cpu_nop12 | pode2 | `/home/ane/ros2camp/podedrive_ws/mppi_pi4_2026-12-02/robot/1202_cpu_nop12` | 145.4 | 예 | 4/0/0/0 | 1 | 0 | 2833 | TT-56 pode_fsm CPU 판(main 빌드, P1 · P2 없음). fsm_laps.py move_to nav_goal. controller RPP. |
| 2026-12-02 | 1202_cpu_p12_2 | pode2 | `/home/ane/ros2camp/podedrive_ws/mppi_pi4_2026-12-02/robot/1202_cpu_p12_2` | 145.1 | 예 | 4/0/0/0 | 1 | 0 | 2810 | TT-56 pode_fsm CPU 판(p12 빌드, 둘째). fsm_laps.py move_to nav_goal. controller RPP. |

## 찾은 곳

- `find /home/ane/ros2camp` 에서 metadata.yaml, *.mcap, *.db3, *.zst (build, install, log, `.claude/worktrees` 제외). `/home/ane/ros2camp/wt/*` 는 저장소 worktree 사본이라 원본과 같은 파일로 보고 세지 않았다. `find / -xdev` 로 1123_*, 1124_amcl*, 1126_real*, 1202_*mcap* 이름도 찾았다(다른 세션 scratchpad 사본만 더 나옴).
- `/home/ane/ros2camp/real_data/2026-11-24/pode2` (원본: 1124_amcl_base_pode2, 1124_step2_stand_pode2, logs/, probe/)
- `/home/ane/ros2camp/real_data/2026-11-26` (원본: bags/1126_real, bags/1126_real_pode1, fleet_{express,run1,run2}.jsonl, *_launch.log, bags/pode{1,2}_logs/)
- `/home/ane/ros2camp/podedrive_ws/mppi_pi4_2026-12-02` (원본: robot/1202_*, legs_1202_*.txt, laps.sh, fsm_laps.py, run_*.log)
- pode-drive `results/2026-11-23/robot/1123_ds_off2/pode1/bag` (zstd, 원본 없음, 이것을 씀), `results/2026-11-23/runs/*.jsonl`
- pode-drive `results/2026-11-24/robot/pode2/bag_*`, `results/2026-11-26/robot/pode*/bag_*`, `results/2026-12-02/{mppi_pi4_real,tt56_pi4_cpu}/robot/pode2/*`: real_data · mppi_pi4_2026-12-02 원본의 zstd 사본이라 세지 않았다.
- `/home/ane/ros2camp/nav2fleet_ws/src/roscamp-nav2fleet/results/2026-11-2{3,4,6}`: pode-drive results와 같은 사본.

## 찾았지만 재생 입력으로 만들지 않은 bag

| bag | 까닭 |
|---|---|
| `podedrive_ws/mppi_pi4_2026-12-02/robot/1202_dry`, `1202_dry2_mppi` | 메시지 0개(metadata duration 0, 토픽 목록 없음) |
| `podedrive_ws/mppi_pi4_2026-12-02/robot/1202_l1_mppi`, `1202_l1_once_mppi` | 토픽이 `/pode2/FollowPathMPPI/compute_ms` 하나뿐(pose · state 없음). 같은 판의 주행은 1202_l1, 1202_l1_once bag에 있다 |
| `podedrive_ws/aisle_pass_2026-11-25/runs/*`, `aisle_pass_2026-11-27/runs/*` | Gazebo 판(/clock, /pode2/sim/truth 토픽). 실기 아님 |
| `podedrive_ws/cleaner_v7_stuck_2026-12-02/*` | Gazebo 판(sim 판, pode1~3 셋). 실기 아님 |
| `docs/pode_fsm_cpu_2026-11-27/quiet_2026-11-30/bag_cost/rec_*` | metadata.yaml만 있고 mcap이 없다(녹화 비용 측정 기록) |
| 11-23 `1123_ds_off`, `1123_ds_on`, `1123_pode2_ds_on` 판 | 로봇 bag이 없다(launch 로그 · vmstat · 관제 jsonl만). 1123_ds_off2도 pode2 bag은 없다 |

## 알 수 없거나 근사한 것

- 11-23 · 11-26 구간 시각은 관제 PC 시계, pose · state는 로봇 시계다. 11-26 급행 E-1에서 관제 LOCAL_YIELD wait 19:16:18.35, 로봇 state RECOVERING 19:16:18.20이라 차이는 약 0.15 s로 보인다(따로 재지 않음).
- 12-02 laps.sh 판(1202_l1, 1202_rpp, 1202_l1_once)은 bag에 goal 기록이 없어 legs 파일의 PC 시각(1 s 단위, CLI가 결과를 낸 뒤 찍음)과 걸린 시간으로 시작 · 끝을 정했다. TT-56 판의 clock_*.txt 두 열 차이는 약 0.28 s다(열의 뜻은 확인하지 않음, PC · 로봇 시계 비교로 보임).
- 12-02 목표 yaw는 bag에 없어 laps.sh · fsm_laps.py 규칙(앞 점 → 목표 방향, 첫 구간은 P-1 (0.12, 0.10)에서)으로 다시 계산했다.
- 11-24 amcl_base: 로봇 launch 로그에 bt_navigator goal 줄이 없어(INFO 안 나옴) /plan 묶음의 첫 수신으로 시작을, 마지막 0 아닌 cmd_vel로 끝을 잡았다. 21:41:26 plan 하나는 measure 기록에 없는 목표라 target null이다(plan 끝점 (0.665, 0.725)). 21:37:47 O_IN 취소 구간의 plan 끝점은 (0.69, 0.875)로 O_IN이 아니다(initialpose를 O_X로 잘못 준 상태).
- 11-24 step2_stand: AMCL이 없어 map→odom이 없으므로 pose가 비어 있다.
