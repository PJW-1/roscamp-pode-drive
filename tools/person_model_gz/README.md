# 사람 모형 · 카트 Gazebo 판 도구

기준: `docs/person_model_gz_criteria_2026-12-10.md`(1 · 2 · 3 · 4 · 5절). 설계: `docs/design_person_model_2026-12-10.md`.
판은 무거운 작업 잠금을 잡은 셸에서 돌린다(스크립트는 잠금을 잡지 않는다). 판 직전에 이 worktree 소스로 빌드한다.

## 파일

| 파일 | 하는 일 |
|---|---|
| `person_cells.py` | 장면(2절) · 칸 · 판 수 · 차례(3절) · 칸마다 launch 인자. 한 곳에만 둔다 |
| `run_person_gz.sh` | 칸마다 `one_pode.launch.py`를 한 번 띄우고 `person_run.py`를 부른 뒤 끈다. 끝나면 판정 |
| `person_run.py` | 떠 있는 Pode 한 대로 칸 하나의 판을 이어 돈다. 판마다 JSON 기록, 조기 종료(5절) |
| `person_judge.py` | 기록 JSON으로 G0 ~ G12 판정(순수 파이썬). `ROOT/verdict.json`을 쓴다 |

## 실행

```bash
source /opt/ros/jazzy/setup.bash; source <이 worktree>/install/setup.bash
tools/person_model_gz/run_person_gz.sh --domain 97 --dry-run          # 칸 · 판 수 · 명령만
tools/person_model_gz/run_person_gz.sh --domain 97                    # 26칸 모두
tools/person_model_gz/run_person_gz.sh --domain 97 --only base p_stay_rpp
python3 tools/person_model_gz/person_judge.py results/<날>/person_model_gz # 다시 판정
```

- 도메인은 96~99만 받는다(시뮬 launch가 43~101만 받고, 그 안에서 다른 세션이 쓰지 않는 칸). `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, 디스커버리 서버 · Fast DDS 설정 변수 해제,
  소프트웨어 렌더 변수 해제 + NVIDIA 렌더 변수. 시작 전에 그 도메인에 토픽이 보이면 멈춘다(종료 5).
- 끄기는 스크립트가 띄운 launch 프로세스 묶음(PID)에만 한다.
- 모든 칸 `lidar_near_filter:=true`. MPPI 칸은 `--mppi-overrides`(기본 `sim/fleet_gz_sim/nav_overrides/mppi_v2_V4s_ef.yaml`,
  커밋 57dbaa32의 A3f 후보)와 `mppi_auto:=false cmd_response:=... sim_angular_accel:=20 sim_odom_hz:=30
  fsm_controller_id:=FollowPathMPPI_G_settle_A3_e_f`(exp/mppi-v2 `v2_chain.sh`와 같은 값)를 준다.
  nav_goal 다리는 `/pode1/controller_selector`로 같은 controller를 고른다.
  설치된 `one_pode.launch.py`에 그 인자가 없거나 `pode_delay_comp`가 없으면 MPPI 칸을 거부한다.
- 칸이 두 번 못 끝나면(Nav2 안 뜸, 준비 실패) 전체를 멈춘다(종료 4). 조기 종료한 칸은 `EARLY_STOP`에 까닭을 남기고 다음 칸으로.

## 판마다 기록(`<칸>/trial_<k>.json`)

- `truth`: Gazebo `/world/arena/dynamic_pose/info`의 로봇 참 자세 50 Hz `[sim t, x, y, yaw]`
  (안 오면 `/pode1/sim/truth` 30 Hz, `truth_source`에 적음)
- `cmd` `[t, vx, wz]`, `states` `[t, state, obstacle_kind, x, y]`, `plans` · `plans_kept` `[t, [[x, y], ...]]`
- `logs` `[sim t, 벽 t(rosout stamp), 줄]`: `/rosout`에서 이름에 `pode_fsm`이 든 `PERSON_*` 줄
- `object` · `object_track` `[t, x, y]`(지운 뒤 `null`), `events`: `leave_start` · `leave_end` · `model_removed` · `vision_cut`
- `rtf`, `result`(MoveTo), `params`(pode_fsm `person_wait_s` 등, 못 읽으면 기본값과 `from: default`),
  `footprint`(local costmap 발자국), `zone_rects`(그 배치 HALL), `amcl_start_err_m`, `start_ok`

## 장면 사건

- 사람: 반지름 0.04 m, 높이 0.25 m 원기둥 모델 + `/sim/person_markers`. 카트: 길 방향 0.10 × 가로 0.12 × 0.25 m 상자 +
  `/sim/obstacle_markers`. 판마다 만들고 판 끝에 지운다.
- 비키기(`p_leave`): 첫 `PERSON_STOP` 1.5 s 뒤 0.15 m/s로 (1.00, 0.70)까지. 지우기(`p_noroom`): 20 s 뒤.
- 비전 끊기(`v_cut`): 첫 `PERSON_STOP` 1.0 s 뒤 이 판 묶음의 `vision_stand_in` 프로세스를 `SIGSTOP`, 판 끝에 `SIGCONT`.
- 판 사이: 로봇을 Gazebo에서 시작 자리로 옮기고 `initialpose` 세 번, 두 costmap 비움, AMCL이 3 cm 안에 들 때까지(10 s까지) 기다림.

## 판정 시간

로그 줄 사이(기다림 `wait_s` · `cart_settle_s`)는 pode_fsm이 쓰는 벽시계(rosout stamp)로, 움직임이 끼는 시간은 시뮬 시간으로 잰다.
목표 도착 = MoveTo 성공 + 참 자세가 목표 0.10 m 안. 접촉 = 발자국과 물체 외곽 0.005 m 이하(nav_bench `collision_m`).
G0(판정할 수 없음): 필드 빠짐, `truth` · `cmd` · `states` · `footprint` 빔, nav_goal 다리에 Nav2 길 없음, `start_ok` 거짓,
시작 AMCL 오차 없음이나 0.03 m 넘음, Gazebo 장면 사건 실패(`scene_errors`). `--only`로 돈 때만 판정이 `--partial`(빠진 칸을 실패로 세지 않음).
