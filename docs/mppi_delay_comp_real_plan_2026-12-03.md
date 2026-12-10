# MPPI 지연 보상 G 실물 판 계획 (2026-12-03, 준비만 함 · 돌리지 않음)

- 이 문서는 실물 판을 돌리기 전에 커밋한다. 판을 돌리는 것, 배포, 로봇 빌드는 사용자가 말할 때만 한다.
- **12-03 저녁 덧붙임(시뮬 결과):** `G`는 3.2절은 통과했지만 P · 최종 칸은 통과하지 못했다(`results/2026-12-03/mppi_0b6/delay_comp_PF.md`: 재개입 · 시간은 좋아졌으나 목표 앞 · 장애물 앞 멈춤이 남고, once 모드 · 주기 놓침 · `c_moving`에서 못 채움). 앞 문서 6절대로면 "실물로 가져갈 설정"이 아니다. 그래도 이 판을 돌릴지는 사용자가 정한다(4.1절 9번).
- **준비 상태:** `DRY=1`(명령 출력) 미리 돌리기는 확인했다. Gazebo 스택에 PC 쪽 명령을 실제로 보내는 `pc_sim_dry.sh`(6.1절)는 만들기만 하고 아직 돌지 않았다. `run_g.sh` · `real_legs.py`에는 실물 판 전에 고칠 것이 남아 있다(8절, 7개).
- 근거: 설계 `docs/mppi_delay_comp_design_2026-12-03.md`(5 · 6 · 7 · 9절), 시뮬 결과 `results/2026-12-03/mppi_0b6/delay_comp_G.md`(G가 3.2절 통과),
  판정 `docs/mppi_sim_tune_criteria_2026-12-02.md` 8절 · 9절 5번, `docs/mppi_0b6_time_rule_2026-12-03.md` 2절 표의 "실물 판정" 줄(바꾸지 않는다),
  12-02 실물 판 `results/2026-12-02/mppi_pi4_real/`(README, prereg, `scripts/`, `analysis/`).
- 실행 스크립트: `results/2026-12-03/mppi_0b6/real_plan/scripts/run_g.sh`. 구간 나누기: `results/2026-12-03/mppi_0b6/real_plan/real_legs.py`.

## 1. 판 구성

| 항목 | 값 | 12-02와 |
|---|---|---|
| 로봇 | pode2 (192.168.0.201), 도메인 6 | 같다 |
| 구간 | O_OUT (0.18, 0.62) ↔ E-3 (0.64, 0.24), 도착 방향 = 가는 방향 | 같다 |
| 출발 | P-1 (0.12, 0.10) 북쪽(yaw 1.5708). 첫 구간 P-1 → O_OUT은 RPP로 가고 세지 않는다 | 12-02는 첫 구간을 셌다(0.52 m) |
| 속도 | 0.12 m/s (`start.sh` 기본, MPPI `vx_max`도 FollowPath 속도) | 같다 |
| controller | L1 `FollowPathMPPI`, G `FollowPathMPPI_G`, RPP `FollowPathGoal`, 각 10구간(두 방향 5번씩) | 12-02는 판마다 하나 |
| 구간 시간 상한 | 120 s(넘으면 CLI가 goal을 취소) | 같다 |
| 관제 | 없음. PC에서 `navigate_to_pose`를 직접 보냄 | 같다 |
| MPPI visualize | 끔(판정용 판. 9절 5번) | 같다 |

### 1.1 G 설정 (실물 Nav2)

- `MPPI_G=1 start.sh` → `real_pode.launch.py mppi_g:=true` → `nav2.launch.py`가 `pode_nav_params.with_mppi_g`로 controller 목록 끝에 둘을 더한다.
  - `FollowPathMPPI`: 12-02 L1과 같은 블록(`with_mppi_timed` 그대로. 시험 `test_mppi_g_keeps_the_l1_block_of_the_l1_run`).
  - `FollowPathMPPI_G`: 같은 블록에서 `timed_controller: pode_delay_comp::DelayCompShim`, `inner_controller: nav2_mppi_controller::MPPIController`,
    `delay_comp_enabled: true`, `delay_comp_delay_s: 0.055`, `delay_comp_tau_s: 0.065`, `delay_comp_use_stamp_age: true`만 다르다. 체인은 RotationShim → TimingShim → DelayCompShim → MPPI L1.
    시뮬 `mppi_0b6.yaml`의 `FollowPathMPPI_G`와 값이 모두 같다(시험 `test_the_real_g_is_the_sim_g_block`).
- **기본 controller는 RPP 그대로다.** `mppi_g`는 행동 트리를 바꾸지 않는다(`MPPI=1`과 다른 점. 둘을 함께 켜면 `start.sh`가 거절).
- **요약 줄의 로그 수준:** 실물 launch의 `log_level` 기본이 `warn`(`real_pode.launch.py`)이라 L1 블록에 이미 `summary_level: warn`이 있다. DelayCompShim은 같은 이름의 `summary_level`을 읽으므로(`delay_comp_shim.cpp`) G의 요약 줄도 warn으로 나온다.
- **요약 줄은 deactivate 때만 나온다.** 12-02 세 판 모두 TimingShim의 `timing_total` 줄(역시 deactivate 때)이 로그에 없었다(`stop.sh`의 SIGTERM으로 내림). 그래서 `run_g.sh`는 내리기 전에 Nav2 navigation 묶음을 PAUSE한다(`lifecycle_manager_navigation/manage_nodes` command 1). 이것이 deactivate를 부른다.
- 예측 토픽: `/pode2/FollowPathMPPI_G/delay_comp_pred`(켰을 때만). 명령 토픽: `/pode2/cmd_vel`(실물 controller_server가 바로 내는 토픽. 로봇 base가 받는 토픽과 같다).
- DelayCompShim이 꺼진 기본 경로는 그대로다: `MPPI_G`를 주지 않으면 controller 목록 · 트리 · 값이 바뀌지 않는다(시험 `test_without_mppi_g_there_is_no_g`, `test_start_mppi_g`의 빈 값 · 0).

### 1.2 controller를 번갈아 바꾸는 방법

**고른 방법: 스택을 한 번 띄운 채, 묶음 사이 로봇이 멈춘 동안 `/pode2/controller_selector`(std_msgs/String)로 고른다.**
한 묶음 = 한 controller로 O_OUT → E-3, E-3 → O_OUT 두 구간. 묶음 15개의 순서는 시뮬 bench의 `metrics.run_order(r, [L1, G, RPP])`를 r = 0..4로 이은 것이다:

`L1 G RPP | G RPP L1 | RPP L1 G | RPP G L1 | L1 RPP G` (각 controller가 각 자리에 고르게 온다. 시험 `test_dry_run_legs_alternate_with_10_counted_legs_each_in_run_order`)

까닭:
- 시뮬 bench(`tools/nav_bench/bench_node.py`)가 구간마다 같은 토픽으로 고른다. 실물 행동 트리에도 같은 `ControllerSelector`(기본 `FollowPathGoal`, 토픽 `controller_selector`)가 있다. 시뮬 G 칸과 같은 방법이라 견주기 쉽다.
- 스택을 controller마다 다시 띄우면(15번) 매번 AMCL 초기 자세를 다시 줘야 하고(로봇이 O_OUT에 있을 때 자세를 정확히 알아야 한다), Nav2가 뜨는 데 1~3분 걸리며, launch · stop의 실패 가능성이 15배가 된다. 12-02에 `stop.sh`는 세 판 모두 `joint_state_publisher` 때문에 실패로 나왔다.
- 고르는 때는 구간 사이(goal이 없을 때)뿐이다. 주행 중에는 바꾸지 않는다. 메시지는 transient_local로 남고, 행동 트리가 다음 goal의 첫 tick에서 읽는다(bench와 같이 보낸 뒤 2 s 기다림).
- 스택을 다시 띄우면 트리 기본값 RPP로 돌아온다. 판이 끝나거나 멈출 때 스크립트가 `FollowPathGoal`을 다시 보낸다.
- **고른 것이 실제로 돌았는지 구간마다 확인한다.** 구간 동안 PC에서 두 MPPI의 `compute_ms`를 하나씩 지켜(`ros2 topic echo --once`), 고른 MPPI만 메시지가 오고(RPP면 둘 다 안 오고) 다르면 판을 멈춘다. bag에서도 `real_legs.py`가 창 안 `compute_ms` 수로 다시 확인한다(`selection_ok`).
- 묶음을 2구간으로 둔 까닭: 두 방향을 같은 controller가 한 번씩 돌아 방향이 controller와 섞이지 않고, 바꾸는 횟수(15번)를 줄인다.

## 2. 기록

- 로봇 쪽 판 bag(판마다 반드시): `BAG_MPPI_G=1 BAG_MPPI_DIAG=1 ./bag_record.sh start pode2 <TAG>`
  - 기본: scan, odom, cmd_vel, amcl_pose, particle_cloud, plan, plan_kept, tf, tf_static, state
  - `BAG_MPPI_DIAG`: local_costmap/costmap, local_costmap/published_footprint, FollowPathMPPI/compute_ms(visualize를 끄므로 transformed_global_plan · optimal_trajectory는 비어 있다)
  - `BAG_MPPI_G`(새로 더함): FollowPathMPPI/compute_ms, FollowPathMPPI_G/compute_ms, FollowPathMPPI_G/delay_comp_pred, controller_selector, navigate_to_pose/_action/status(구간 창. 숨은 토픽이라 `--include-hidden-topics`)
- 로봇 CPU · 온도 · 쓰로틀: `cpu_log.py`(12-02와 같다).
- launch 로그(요약 줄, TimingShim 창 줄, 주기 놓침 경고), PC의 구간 기록 `runs/legs_<TAG>.csv`(구간마다 controller, CLI 시간, 상태, compute_ms 확인), 판 기록 `runs/run_<TAG>.log`.
- PC RViz: `RVIZ_MPPI=1 tools/real_pode/rviz_pc.sh pode2`(스크립트가 띄운다. 전체 창에 plan_kept를 더한다).
- 가져온 bag은 `results/2026-12-03/mppi_0b6/real_plan/robot/`에 놓인다. 저장소에는 12-02처럼 `.mcap.zst`로만 넣는다.

## 3. 적는 값과 내는 스크립트

모든 값은 controller별(세는 30구간만)로 적는다. 시각은 로봇 시계(bag 수신 시각)다.

| 값 | 정의 | 스크립트 |
|---|---|---|
| 성공 수 | 구간 상태 SUCCEEDED 수 / 10 | `runs/legs_<TAG>.csv`, `real_legs.py` summary `succeeded` |
| A↔B 시간 | 12-02와 같은 CLI 시간(`ros2 action send_goal` 실행 시간) | `legs_<TAG>.csv` `cli_s`, summary `cli_s_mean` · `cli_s_sd` |
| 제자리 회전 시간 | 12-02 `motion.py`와 같은 0.5 s odom 칸 분류의 rotate 칸(v ≤ 0.03, \|w\| > 0.15) 시간 | `real_legs.py` `rot_odom_s`(구간), `rot_odom_s_sum` |
| 재개입 | 중간 경로 재개입의 RotationShim 회전 **명령** 시간/구간(구간 첫 경로 · goal 5 cm 안 제외). 시뮬 판정과 같은 `tools/nav_bench/shim_metrics.leg_shim`. RPP 구간은 값 없음 | `real_legs.py` `mid_reint_cmd_s`, summary `mid_reint_cmd_s_mean` |
| 10 s 넘는 멈춤 | goal에서 5 cm 밖에서 10 s 동안 5 cm 덜 움직임, 가장 긴 멈춤 > 10 s(시뮬 `stall_far`와 같다) | `real_legs.py` `stall_far_s`, summary `stall_over_10s` |
| 주기 놓침 경고 | launch 로그 "Control loop missed its desired rate" 줄을 그 줄 시각으로 구간에 넣어 셈 | `real_legs.py --log` `missed` |
| 지나침(넘김 꼴 비율) · 넘길 때 \|w\| | A4 정의(`results/2026-12-03/mppi_a4/real/README.md` 1절). 넘김 csv의 `cls`, `w_odom_h` | `results/2026-12-02/mppi_pi4_real/analysis/handoff_classify.py --windows analysis/<TAG>/windows_<controller>.csv` |
| 넘긴 뒤 머뭇거림 | 설계 10절 정의 | `results/2026-12-03/mppi_0b6/sim/hesitation.py --windows ...` |
| 예측 오차(G) | 설계 6절. 예측함 · 안 함, 전체와 도는 중 | `results/2026-12-03/mppi_0b6/sim/pred_error.py --pred-topic /pode2/FollowPathMPPI_G/delay_comp_pred` |
| 예측기 재생(기록만) | 판 bag의 odom · cmd_vel로 예측기를 재생(controller와 무관, 판 전체) | `results/2026-12-03/mppi_0b6/real_replay/replay_pred.py --bag ...` |
| Pi 4 계산 시간 | `compute_ms`(TimingShim. G는 예측 + MPPI가 함께 잡힘) p50 · p95 · 최대 · 50 ms 초과 | `tools/mppi_timing/timing_report.py --bag <bag> --controller <이름> --max-p95 25 --max-over-slow 0` |
| 예측 계산 시간 · 유효 조건 | 요약 줄 `predict_us_mean` · `predict_us_max` · `predict_over_500us`, `predicted`/`calls` ≥ 90 %, `unknown_cmd`/`calls` ≤ 5 %, odom 간격 0.03~0.04 s | `results/2026-12-03/mppi_0b6/sim/g_valid.py --run robot/<TAG>_gvalid --ns /pode2 --name FollowPathMPPI_G --others FollowPathMPPI`(스크립트가 bag · 로그 링크 폴더를 만든다) |

- 실물 bag에 쓸 수 있음을 확인한 것: `real_legs.py`의 구간 값 계산을 12-02 `1202_l1` bag에 돌려(창은 plan_kept goal로 나눔) 재개입 합 20.26 s/6구간을 얻었다. 12-02 분석의 실물 값 20.3 s(`docs/mppi_sim_tune_criteria_2026-12-02.md` 4절 A 재현 문턱)와 같다.
  `handoff_classify.py`(실물 · 시뮬 공용, `--windows`), `hesitation.py` · `pred_error.py` · `replay_pred.py`(`--bag`, `--ns` 인자)는 실물 bag 토픽 이름을 그대로 받는다.
- 쓰지 않는 것: 12-02 `motion.py` · `rotshim_timeline.py` · `stall_e3.py` · `cmd_delay.py`는 12-02 판 이름이 코드에 박혀 있어 그대로 돌릴 수 없다(같은 정의를 `real_legs.py`가 가져다 쓴다). `straight_wobble.py`는 창 인자가 없어 controller별로 나누지 못한다.

## 4. 판정 (8절 그대로 옮김. 새 문턱을 만들지 않는다)

`docs/mppi_sim_tune_criteria_2026-12-02.md` 8절의 실물 판정:

> 6/6 성공, A↔B 시간 평균이 같은 날 RPP + 1 s 이내, 제자리 회전 시간이 RPP의 1.1배 이내, 10 s 넘는 멈춤 0, 주기 놓침 경고가 RPP보다 3번 넘게 많지 않다.

같은 날 RPP는 이 판 안에서 번갈아 돈 RPP 10구간이다. `docs/mppi_0b6_time_rule_2026-12-03.md` 2절 표대로 이 시간 규칙은 바꾸지 않는다.

계산 시간 상한(설계 9절, 돌리기 전에 고정된 값):
- `compute_ms`: p95 25 ms 이하, 50 ms 초과 0(`docs/mppi_real_measure_2026-12-01.md` 4절). L1 · G 따로.
- 예측: 평균 0.05 ms 이하, 0.5 ms를 넘는 호출이 전체의 1 % 이하.

### 4.1 정하실 것

1. **10구간 판에서 "6/6 성공"을 어떻게 읽을지.** 8절은 6구간(3바퀴) 기준이다. 제안 없이 묻는다: 10/10으로 읽을지, 다른 수로 읽을지.
2. **"제자리 회전 시간"을 합으로 볼지 구간 평균으로 볼지.** 모든 구간이 성공하면 같은 수(10)라 같지만, 실패 구간이 있으면 달라진다. 정의는 12-02 README와 같은 odom 칸 분류로 잰다.
3. **"주기 놓침 경고가 RPP보다 3번 넘게 많지 않다"를 10구간에 그대로 쓸지.** 12-02는 판 전체(6구간과 구간 사이 쉼)의 수였다. 이 판은 구간 창 안 경고만 controller별로 센다(구간 사이 쉼과 고르는 시간의 경고는 어느 controller에도 넣지 않는다).
4. **G와 L1을 견주는 규칙.** 8절은 RPP 대비만 정한다. 시뮬 3.2절의 "재개입이 L1의 절반 이하"를 실물에서도 판정에 쓸지, 기록만 할지.
5. **계산 시간 상한을 넘으면 판을 멈출지.** 스크립트는 묶음 사이에 TimingShim 창 줄에서 50 ms 넘은 호출(`over_slow` > 0)이 보이면 멈춘다(그 controller는 9절 상한을 이미 못 채움). 멈추지 않고 L1 · RPP 비교를 끝까지 볼지.
6. **한 구간이 실패하면.** 스크립트는 12-02 `laps.sh`처럼 그 자리에서 판을 멈춘다. 이어서 새 TAG로 남은 묶음을 돌지, 처음부터 다시 돌지.
7. **배포할 커밋.** G 코드는 `exp/mppi-0b6-2026-12-03`(이 준비 브랜치의 바탕 `3d10ae6f`)에만 있다. 이 브랜치는 main과 갈라진 지점(`5191b286`) 뒤 main에 없는 커밋이 78개이고, 그 뒤 main의 커밋 452개가 없다. main에 합친 뒤 배포할지, 이 브랜치를 그대로 배포할지.
8. **visualize 진단 판(9절 5번).** 이 판은 판정용이라 visualize를 끈다. 진단용 한 판을 따로 돌지.
9. **시뮬 최종 칸을 통과하지 못한 `G`로 실물 판을 돌릴지.** 실물 지연에서 재개입이 실제로 주는지를 보는 확인 판으로 돌 수는 있으나, 목표 앞 멈춤(특히 E-3)은 시뮬에서 그대로 남았다. 돌린다면 판정이 아니라 기록 판으로 할지도 함께 정한다.

## 5. 멈추는 조건과 방법

### 5.1 멈추는 조건

| 보이는 것 | 누가 | 근거 |
|---|---|---|
| 진열대 · 기둥에 닿을 듯 가까워짐(접촉 위험) | 사람(RViz · 눈) → Ctrl+C | 설계 7절(앞당긴 자세로 장애물 옆 접촉 · goal 근처 멈춤을 본다), A4 `S_open`의 접촉 |
| goal 밖에서 10 s 넘게 거의 안 움직임 | 사람 → Ctrl+C. 120 s가 지나면 스크립트가 goal을 취소하고 멈춘다 | 12-02 `1202_l1_once` E-3 앞 멈춤(120 s 시간 초과), 8절 "10 s 넘는 멈춤 0" |
| 위치 추정 튐(RViz의 AMCL 자세 · 입자가 로봇 실제 자리에서 뛰거나 퍼짐) | 사람 → Ctrl+C | 11-23 실물(벽 충돌 뒤 위치를 잃음) |
| 구간이 SUCCEEDED가 아님 | 스크립트가 멈춘다 | 12-02 `laps.sh`와 같다 |
| 고른 controller와 `compute_ms`가 맞지 않음 | 스크립트가 멈춘다 | 1.2절 |
| MPPI 호출 50 ms 초과(`timing ...: over_slow` > 0) | 스크립트가 묶음 사이에 멈춘다 | 설계 9절 상한(50 ms 초과 0) |
| 과열 · 전압: `vcgencmd get_throttled`의 지금 비트(0x1 저전압, 0x2 주파수 제한, 0x4 쓰로틀, 0x8 소프트 온도 제한) | 스크립트가 묶음 사이에 멈춘다 | 12-02 드라이런의 `0x80008`(80~82 °C) |
| DelayCompShim "모름" 경고가 계속 나옴(명령 토픽이 안 물림) | 판이 끝난 뒤 `g_valid.py`가 유효하지 않음으로 낸다. 그 판의 G 값은 쓰지 않는다 | 설계 6 · 7절 |

### 5.2 멈추는 방법 (PC 터미널은 `SUPER=1 source tools/real_pode/pc_env.sh` 뒤)

- **판 스크립트 터미널에서 Ctrl+C:** 도는 `send_goal`에 INT가 가 goal이 취소되고, 정리 단계가 RPP로 되돌림 → Nav2 PAUSE → `stop.sh` → CPU 기록 · bag 정지 → 가져오기를 한다. 정리 중 Ctrl+C는 듣지 않는다.
- 스크립트가 없을 때 goal 모두 취소:
  `ros2 service call /pode2/navigate_to_pose/_action/cancel_goal action_msgs/srv/CancelGoal "{}"`
- 바퀴 멈춤: `ros2 topic pub --once /pode2/cmd_vel geometry_msgs/msg/Twist "{}"`(로봇의 `cmd_watchdog.py`도 움직이는 명령이 0.4 s 끊기면 0을 보낸다)
- 스택 정지: `ssh pinky@192.168.0.201 'cd ~/nav2fleet_real && ./stop.sh'`, bag 마무리: `ssh pinky@192.168.0.201 'cd ~/nav2fleet_real && ./bag_record.sh stop'`
- 그래도 움직이면 로봇을 들어 올리고 전원을 끈다.
- 기본 controller를 RPP로(스택을 띄운 채):
  `ros2 topic pub --once -w 1 --keep-alive 3 --qos-durability transient_local --qos-reliability reliable /pode2/controller_selector std_msgs/msg/String "{data: FollowPathGoal}"`
  다시 띄울 때는 `MPPI_G` 없이 `./start.sh pode2 ...`로 띄운다(G · L1이 아예 뜨지 않는다).
- 배포 되돌리기: 배포 전에 로봇이 돌던 커밋을 적어 두고, 그 커밋을 체크아웃한 저장소에서 `tools/real_pode/deploy.sh pinky@192.168.0.201` → 로봇에서 `cd ~/nav2fleet_ws && colcon build`. 옛 커밋의 `deploy.sh` 목록에는 `pode_delay_comp`가 없어 로봇에 그 폴더가 남지만, `MPPI_G`를 주지 않으면 불러오지 않는다.

## 6. 사전 조건

- **배포 · 빌드는 사용자가 말할 때만.** `deploy.sh` 목록에 `pode/pode_delay_comp`를 더했다(시험 `test_deploy_copies_the_delay_comp_package`). 배포할 커밋은 4.1절 7번.
- 로봇 쪽 빌드: `nav2_mppi_controller`, `pode_timing_shim`은 12-02에 이미 있다. 새로 `pode_delay_comp`가 빌드돼야 한다(의존: rclcpp, nav2_core, nav2_util, nav2_costmap_2d 등 이미 깔린 것).
- 도메인: pode2는 6(`net.sh`). PC 디스커버리 서버(`tools/real_pode/discovery_server.sh`)가 먼저 돌아야 한다.
- DelayCompShim이 꺼진 기본 경로는 그대로다(1.1절). 운반 · 청소 판의 `start.sh` 인자는 바뀌지 않는다.
- pode2의 자동 업데이트 타이머는 12-02에 껐다(같은 README). 시작 온도가 70 °C를 넘으면 식힌 뒤 시작한다(12-02 판들의 온도 63.7~80.8 °C).
- 같은 PC에서 Gazebo 판이 돌면 실물 쪽 PC 명령이 느려질 수 있다. 실물 판 동안 Gazebo는 돌리지 않는다.

## 6.1 PC만 미리 돌리기 (Gazebo, 실물 전에)

- `results/2026-12-03/mppi_0b6/real_plan/scripts/pc_sim_dry.sh`: PC Gazebo 스택(headless, 도메인 65, `pode1`, 출발 P-1)에 `PC_SIM=1 run_g.sh`의 PC 쪽 명령(고르기, compute_ms 지켜보기, goal, PAUSE)을 실제로 보낸다. 로봇 명령(ssh · scp · bag_record · start.sh · stop.sh · vcgencmd)은 출력만 한다. L1 · G · RPP 한 묶음씩(출발 구간 + 6구간), 전체 10분 제한.
- 시뮬 인자는 `tune_cell.sh` · `run_bench.sh`와 같다: `mppi_auto:=false cmd_response:=v_delay=0.03,v_tau=0.065,w_delay=0.03,w_tau=0.072 sim_angular_accel:=20 sim_odom_hz:=30 lidar_noise:=0.003`.
- controller는 `make_pc_sim_overrides.py`가 `with_mppi_g` 결과에서 뽑은 nav_overrides로 올린다(이름은 실물과 같은 `FollowPathMPPI` · `FollowPathMPPI_G`). 시뮬 launch에 `mppi_g` 인자를 새로 물리면 `fleet_gz_sim`을 다시 빌드해야 하므로, 이미 빌드된 설치(`~/ros2camp/wt/mppi-0b6-run-ws/install`)를 그대로 쓰는 overrides 방식을 골랐다. 시뮬의 `sim_nav_params`로 합친 결과에서 두 블록이 overrides와 같음을 Gazebo 없이 확인했다.
- PC bag은 벽시계 수신 시각으로 남기고(launch 로그 시각과 같은 시계), 끝나면 `real_legs.py` · `g_valid.py`를 그 bag과 `launch_sim.out`에 돌려 한 줄 결과를 낸다.
- 시뮬이 실시간보다 느리면(RTF < 1) `real_legs`의 시간 값(구간 시간, 회전 시간, 10 s 정지 창)이 벽시계로 늘어난다. `g_valid`의 odom 간격은 헤더(시뮬 시각)라 기준이 다르다. PC만 돌리기의 시간 값은 흐름 확인용이고, 판정에 쓰지 않는다.
- 종료 코드 0은 run_g · real_legs · g_valid가 모두 0이고 요약 줄이 있을 때다. 분석도 10분 제한 안에서 끊는다.

## 7. 사용자가 칠 명령 (순서대로)

PC 저장소 폴더를 `R`이라 한다(이 브랜치를 체크아웃한 곳). `P=$R/results/2026-12-03/mppi_0b6/real_plan`.

1. `ssh pinky@192.168.0.201 'cat ~/nav2fleet_ws/src/SOURCE_COMMIT 2>/dev/null; ls ~/nav2fleet_ws/src/pode'` — 배포 전 로봇 코드를 적어 둔다(되돌리기용).
2. (사용자 결정 뒤) `$R/tools/real_pode/deploy.sh pinky@192.168.0.201` — 커밋된 HEAD의 패키지와 실행 묶음을 pode2에 복사한다.
3. `ssh pinky@192.168.0.201 'cd ~/nav2fleet_ws && colcon build'` — 로봇에서 빌드한다(pode_delay_comp 포함).
4. `ssh pinky@192.168.0.201 'bash -lc "source ~/nav2fleet_ws/install/setup.bash && ros2 pkg prefix pode_delay_comp"'` — 새 패키지가 깔렸는지 본다.
5. 새 터미널에서 `$R/tools/real_pode/discovery_server.sh` — PC 디스커버리 서버를 띄운다(판 내내 둔다).
6. `DRY=1 $P/scripts/run_g.sh | less` — 로봇 없이 명령 순서(구간 31개, 고르기 17번, bag · RViz · PAUSE · 정지 · 가져오기)를 본다.
7. 로봇을 P-1 (0.12, 0.10)에 북쪽으로 놓는다. 진열대 · 기둥 주변에 다른 물건이 없는지 본다.
8. `$P/scripts/run_g.sh` — 판을 돈다(어림 25~30분: 구간 31개 × 약 15 s, 구간마다 쉼 2 s, 고르기 15번, 띄우기 · 내리기). RViz가 함께 뜬다. 다른 TAG는 `TAG=1204_g $P/scripts/run_g.sh`.
9. 판이 끝나면 스크립트가 낸 계산 시간 판정 두 줄(`timing_report.py`), `g_valid.py` JSON, `real_legs.py` summary를 본다.
10. 넘김 꼴 · 머뭇거림(controller마다, `<ctl>`는 `FollowPathMPPI` · `FollowPathMPPI_G` · `FollowPathGoal`):
    `python3 $R/results/2026-12-02/mppi_pi4_real/analysis/handoff_classify.py --bag $P/robot/1203_g --ns /pode2 --windows $P/analysis/1203_g/windows_<ctl>.csv --out $P/analysis/1203_g/handoffs_<ctl>.csv --summary $P/analysis/1203_g/handoffs_<ctl>.json`
    `python3 $R/results/2026-12-03/mppi_0b6/sim/hesitation.py --bag $P/robot/1203_g --ns /pode2 --windows $P/analysis/1203_g/windows_<ctl>.csv --out $P/analysis/1203_g/hesitation_<ctl>.csv`
11. 예측 오차: `python3 $R/results/2026-12-03/mppi_0b6/sim/pred_error.py --bag $P/robot/1203_g --ns /pode2 --pred-topic /pode2/FollowPathMPPI_G/delay_comp_pred --out $P/analysis/1203_g/pred_error.csv`
12. 예측기 재생(기록만): `python3 $R/results/2026-12-03/mppi_0b6/real_replay/replay_pred.py --bag $P/robot/1203_g --ns /pode2 --out $P/analysis/1203_g/replay.csv`
13. 커밋 전 bag 압축: `zstd --rm $P/robot/1203_g/*.mcap` — 저장소에는 `.mcap.zst`만 넣는다.

(9~12번 PC 명령은 `source /opt/ros/jazzy/setup.bash` 뒤에 친다.)

## 8. 실물 판 전에 고칠 것 (12-03 Codex 검토에서 남은 것, 아직 고치지 않음)

1. `run_g.sh`: bag 시작이 성공하기 전에 `started=1`이 되어, 시작에 실패하면 정리 단계가 이미 녹화 중이던 다른 bag을 멈출 수 있다.
2. `run_g.sh`: 행동 트리를 확인하는 `ros2 param get`이 실패해도 통과한다.
3. (12-03 19:30 고침) `run_g.sh`: `compute_ms` 지켜보기가 INT에 끝나지 않으면 3 s 뒤 KILL한다(`stop_watches`: 이 셸이 띄워 아직 도는 것에만 신호를 보내고, 둘을 한꺼번에 끝내며, `timeout`의 자식부터 죽인다).
4. `run_g.sh`: 50 ms 초과 감시가 묶음 경계 직전의 초과를 놓칠 수 있고 마지막 묶음 뒤에는 확인하지 않는다.
5. `real_legs.py`: 시작 상태 없이 끝 상태만 본 goal도 구간으로 센다(회전 · 멈춤 · 경고가 0으로 나올 수 있다).
6. `pc_sim_dry.sh`를 Gazebo로 한 번 돌려, ros2 CLI의 `controller_selector` 메시지를 행동 트리가 읽는지와 TimingShim → DelayCompShim 체인이 실물과 같은 설정으로 뜨는지 확인한다.
7. (12-03 19:30 일부 고침) `run_g.sh`: 로봇에 보내는 ssh에 `ServerAliveInterval=5` · `ServerAliveCountMax=3`을 더해, 연결이 끊기면 15 s쯤 뒤 ssh가 끝난다. 연결은 살아 있는데 로봇 쪽 명령이 멈추는 경우의 제한은 여전히 없다. 그때는 5.2절의 명령을 다른 터미널에서 직접 친다.

## 9. 배포 기록 (12-03 19:12, 사용자 지시. pode2만)

- 사용자 결정(12-03 저녁): `G`를 실물 **확인 판**으로 돈다(판정 아님. `docs/mppi_0b6_time_rule_2026-12-03.md` 5.7절). 4.1절 9번은 이것으로 정해졌고, 구간 수는 각 10(시간이 모자라면 각 6: `BLOCKS=9`)이다.
- 올린 것: **main `ae89155d` 위에 `pode_delay_comp`와 `MPPI_G=1` 경로만 얹은 묶음** `exp/mppi-g-real-bundle-2026-12-03` `1f7cf743`(이 브랜치가 아니다). `MPPI_G`를 주지 않으면 main과 같은 경로라서, 세 대 판 전에 되돌릴 필요는 없다(되돌리려면 main에서 `deploy.sh` → 로봇 `colcon build`).
- 배포 전 pode2: `SOURCE_COMMIT` `ae89155d`, 도는 스택 없음(실물 판 B는 18:58에 끝났다고 그 세션이 알림).
- 빌드: 로봇에서 `pode_nav_config`, `pode_delay_comp`(`-DBUILD_TESTING=OFF`, 1분 22초)만. 끝난 뒤 62.8 °C, `throttled=0x0`. `ros2 pkg prefix pode_delay_comp`와 플러그인 `.so`, `with_mppi_g` 설치를 확인했다.
- md5(PC 묶음 = pode2): `delay_comp_shim.cpp` `7d7cac1d…`, `delay_predictor.cpp` `b5a3bdf1…`, `pode_nav_params.py` `175c78a6…`, `nav2.launch.py` `d106061d…`, `start.sh` `6d8312a5…`, `bag_record.sh` `69672241…`, `real_pode.launch.py` `b14c4bf1…`. `make_params.py`는 main과 같다(`f2a15786…`).
- 판은 이 브랜치(`exp/mppi-0b6-2026-12-03`)의 `run_g.sh`를 PC에서 돌린다. 로봇이 받는 명령(`MPPI_G=1 start.sh`, `BAG_MPPI_G=1 BAG_MPPI_DIAG=1 bag_record.sh`, `cpu_log.py`, `stop.sh`)은 묶음에 모두 있다.

## 10. `G` 주문 판 스크립트 (12-03 19:27 만듦, 19:30 고침)

- `results/2026-12-03/mppi_0b6/real_plan/scripts/order_g.sh`: 12-02 RL 주문 판 틀(pode2만 실물, `DOCK_STUB=1`, central · 팔은 PC의 가짜, 주문 R-001 한 건)에 `MPPI_G=1`과 `controller_selector` = `FollowPathMPPI_G`를 끼운 것이다. 사용자 결정(12-03 19:29): 한 판 돈다(확인 판, 판정 아님).
- `G`가 모는 것은 Nav2 goal 구간뿐이다(12-02 기록 기준 E-1 → Q2, O_OUT → E-1). 고정 경로 · 후진 · 도킹은 `pode_fsm`이 RPP 계열 controller를 직접 고른다.
- Codex 검토 뒤 판 전에 고친 것: 정리는 Nav2 PAUSE(10 s 제한) 다음 바로 `stop.sh`(selector 되돌림을 기다리지 않는다), selector는 트리의 구독자를 기다려 보냄, `G`의 `compute_ms` 첫 메시지 확인, 15 s마다 쓰로틀 비트 · 50 ms 초과 확인(켜지면 판을 멈춤), 시작 전 트리 확인, 관제 종료 코드 전달.
- 남은 것: `ros2 launch`가 INT에 끝나지 않으면 정리에 닿지 못한다(그때는 5.2절의 `stop.sh` 명령을 직접 친다). 로봇 `start.sh` 도중 ssh가 끊기는 경우의 경쟁은 다루지 않았다.
- **12-03 19:38 첫 주문 판 `1203_g_order`:** `G`가 몬 E-1 → Q2 구간에서 MPPI 호출이 50 ms를 4번 넘어(최대 83.8 ms) 스크립트가 멈췄다(멈춘 자리는 W 도킹 뒤. 감시가 15 s 간격이라 늦게 알아챘다).
- **느슨하게 한 것(사용자 결정 12-03 19:42, 이 한 판만):** 둘째 주문 판 `1203_g_order2`는 `OVER_SLOW_STOP=0`으로 돈다. 50 ms 초과는 적기만 하고 멈추지 않는다. 까닭: 주문 한 건을 `G`로 끝까지 보려는 확인 판이다. 설계 9절 상한(50 ms 초과 0)은 그대로이고 이 판도 그 상한으로 적는다. 쓰로틀 비트에 멈추는 것과 기본값(`OVER_SLOW_STOP=1`)은 그대로다.
- **12-03 20:20 `order_g.sh` 감시 고침(판 뒤 Codex 검토, 실물로는 다시 돌리지 않음):** 멈출 때 프로세스 그룹 전체가 아니라 관제 launch와 스크립트에만 INT를 보낸다. 쓰로틀 비트를 둘째 조회보다 먼저 본다. 로봇 답을 세 번 잇달아 못 받으면 멈춘다. 트리 이름을 읽지 못하면 시작하지 않는다. `G`의 `compute_ms`를 한 번도 못 봤으면 관제가 0으로 끝나도 4로 끝낸다. `OVER_SLOW_STOP`은 빈 값을 받지 않는다.
- **남은 한계:** 50 ms 초과 감시는 로봇 로그의 창 줄을 15 s마다 읽는다. 창 줄은 다음 호출이 올 때 찍히므로 Nav2 goal 구간 끝의 초과는 다음 `G` 구간이 시작돼야 보인다(12-03 3번 판에서 48 s 늦게 찍혔다). 판 뒤 `timing_report.py`는 bag으로 모두 센다.
