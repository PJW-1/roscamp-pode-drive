# 회전 넘김 시험 기준 (12-15, pode3 한 대, A3g, 장애물 없음)

판 전에 커밋하고, 결과를 본 뒤에는 바꾸지 않는다.

## 1. 무엇을 보나

- 회전 전용 단계(RotationShim)가 1 rad/s로 돌다가, 남은 각도 11.5°(`angular_disengage_threshold` 0.2)에서 MPPI로 넘긴다. 이때 그 기세로 20 ~ 36° 더 돈다.
- 12-14 8단계 첫 출발은 89° → −27°(경로 −4°)였다.
- 넘기는 문턱과 회전 속도를 바꾸면 넘침이 줄어드는지 칸마다 한 판씩 본다. 판 수는 사용자 지시이고, 결정 전에 살펴보는 판이다.
- 왜 실물인가: 넘침은 실제 바퀴 · 지연 · 관성이 만든다. 8단계 실물에서 본 값을 같은 자리에서 줄이는지 보는 시험이다.

## 2. 칸

| 칸 | `angular_disengage_threshold` | `rotate_to_heading_angular_vel` |
|---|---|---|
| A | 0.4 (23°) | 1.0 |
| B | 0.2 (11.5°) | 0.6 |
| C | 0.4 | 0.6 |
| 대조(돌리지 않음) | 0.2 | 1.0 |

- 블록: `nav_ctl_blocks.yaml`의 `FollowPathMPPI_G_settle_A3_e_f_g`(RotationShim → TimingShim → MPPI)이다.
- 그대로 둘 값: `angular_dist_threshold` 0.5(29°에서 회전 시작), `max_angular_accel` 3.2, `rotate_to_goal_heading` true, `forward_sampling_distance` 0.15.
- 로봇 코드: pode3에 깔린 8e95427a 그대로이다. 칸마다 위 두 값만 바꾼다.
- 시작 방식: 혼자 띄운다(`NAV_CTL=a3g start.sh`). 8단계와 달리 `PEER_ROBOTS` · `DOCK_STUB`는 쓰지 않는다. 다른 로봇이 없어 peer 층이 할 일이 없다.

### 값 바꾸는 법 (판 전 확인)

- `ros2 param set`은 쓰지 않는다.
  - pode3의 Nav2 RotationShim은 1.3.12이다(`dpkg -l`).
  - 그 원본의 실행 중 변경 함수(`dynamicParametersCallback`, 1.3.12 소스 419 ~ 439행)는 아래 값만 받는다.
    - 실수: `angular_dist_threshold`, `forward_sampling_distance`, `rotate_to_heading_angular_vel`, `max_angular_accel`, `simulate_ahead_time`
    - 참거짓: `rotate_to_goal_heading`, `rotate_to_heading_once`, `closed_loop`, `use_path_orientations`
  - `angular_disengage_threshold`는 이 목록에 없다. set하면 `param get`에는 새 값이 보이지만 동작은 0.2 그대로이다.
- 그래서 칸마다 다시 띄운다(`scripts/run_rot.sh`).
  1. 로봇 배포 사본 `~/nav2fleet_ws/src/pode/pode_nav_config/params/nav_ctl_blocks.yaml`에서 A3g 블록의 두 줄만 바꾼다(`scripts/robot_patch.py`).
     - 배포 md5 `2c87f213…`일 때만 바꾼다.
     - 바꾼 뒤 YAML을 읽어, 두 값 밖에 바뀐 것이 없는지 본다.
  2. `start.sh`로 띄우고 IDLE이 되면 바로 원본으로 되돌린다. 되돌린 뒤 md5가 배포본과 같은지 본다.
  3. 뜬 노드에서 `param get`으로 6개 값(바꾼 둘 + 그대로 둘 넷)을 확인한다. 하나라도 다르면 판을 하지 않는다.
- 저장소 파일은 바꾸지 않는다. 로봇에 설치하는 것도 없다. 원본 사본은 로봇 `/tmp/rot1215/`에 두고, 끝나면 지운다.

## 3. 판

| 판 | 칸 | 장면 | 다리(판정 다리는 굵게) |
|---|---|---|---|
| 1 | A | ① 출발 꺾기 | P-3에서 고정 길 E-3(RPP, 8단계 첫 다리와 같은 길) → 2 s 멈춤 → **A3g Nav2 goal Q2 (1.66, 0.15, 0°)** → RPP로 E-3에 돌아옴 |
| 2 | B | ① | E-3(북쪽 보기)에서 다시 띄움 → **A3g Q2** → RPP E-3 |
| 3 | C | ① | 2와 같다 |
| 4 | 1 ~ 3에서 안전을 통과한 칸 중 넘침 각도가 가장 작은 칸 | ② O 출발 | O 도킹 자세에서 **고정 길 O → O_OUT**(8단계와 같은 길) → **A3g Q2** → RPP E-3 |

- 첫 출발 goal은 8단계와 같다: 고정 길 (0.64, 0.10) → (0.64, 0.24), 그 뒤 Q2 (1.66, 0.15, 0°). 경로는 약 90° 오른쪽으로 꺾인다.
- 판 2 · 3은 E-3에 선 채로 띄운다. 띄울 때 AMCL 시작 자리는 앞 판 끝 AMCL 자세로 준다.
  - 판 1도 2 s 멈춘 뒤 Q2를 보내므로, 세 판 모두 "E-3에 서서 북쪽을 본 채 시작"이 같다.
  - 8단계는 고정 길 끝에서 바로 이어졌다. 이 차이는 결과에 적는다.
- 고정 길은 pode_fsm과 같은 모양으로 보낸다(`scripts/rot_leg.py`: `joined_rest` 반지름 0.10, 이음 0.02 / 3.0, 5 cm 간격, `free_heading_goal_checker`).
- 장면 ② 알림(판 전에 확인한 것)
  - O → O_OUT 고정 길은 `FollowPath`로 간다. 이 이름은 RPP이다(`nav2_params.yaml` 114행, pode_fsm `controller_id` 기본 `FollowPath`).
  - 따라서 칸 값은 이 다리의 벽 틈 · 넘침을 바꾸지 않는다. 판 4의 벽 틈은 칸과 무관한 반복 측정으로 적는다.
  - 칸 값이 걸리는 것은 O_OUT에서 Q2로 꺾는 A3g 다리뿐이다.
  - 12-14 8단계 README의 "A3g가 꺾는 점보다 서쪽으로 크게 돌아"라는 문장은 틀렸다. 그 다리는 RPP였다.
- O 도킹 자세: 마커 도킹은 PC 도크 서버와 카메라 송출이 있어야 해서 쓰지 않는다.
  - 사용자가 pode3을 O 도킹 자리(서쪽 ID 3 마커를 보고)에 놓는다.
  - AMCL 시작 자리는 8단계 도킹 끝 자세 셋의 평균 (0.270, 0.897, 179°)로 준다.
  - 실제 출발 자세(AMCL)를 적고, 8단계 세 번과 비교한다.

## 4. 판정

판정 다리마다 아래를 잰다. 재는 법은 `rot_judge.py`의 정의이다.

### 안전 (통과/불통)

1. 판정 다리 결과가 SUCCEEDED이다.
2. 접촉 0: 사용자가 눈과 영상으로 본다.
3. 10 s 정지 0: 처음 움직인 뒤 목표 5 cm 안에 들기 전까지, odom |v| < 0.01 m/s이고 |w| < 0.05 rad/s인 구간이 10 s 넘게 이어지지 않는다.
4. O 출발 벽 틈(판 4): 기존 O 출발 판정 한도를 그대로 쓴다.
   - 한도는 12-14 `o_exit_arc/README.md`와 5단계 기준 3이다: 모든 번이 2.2 cm보다 크고, 그 판의 평균이 4.8 cm보다 크다.
   - 판 4는 O 출발이 한 번뿐이다. 그래서 그 한 값이 2.2 cm와 4.8 cm를 모두 넘어야 통과이다.
   - 재는 법: map 자세(tf map → odom → base_footprint), Nav2 발자국 다각형, 서쪽 벽 x = 0. `measure_o_exit.py`(429f0468)와 같다.

### 품질

- **넘침 각도**: 넘김 시각부터 3.0 s 동안, 경로 방향을 회전 방향으로 지나친 최대 각(도).
  - 넘김 시각은 회전 단계(linear.x = 0, |angular.z| > 0.05) 뒤 처음 linear.x > 0.005가 나온 cmd_vel 시각이다.
  - 경로 방향은 그 시각 직전 /plan에서 로봇과 가장 가까운 점부터 0.15 m 앞 점으로 가는 방향이다.
- **좌우 흔들림**: 넘김 뒤 목표 0.15 m 안에 들기 전까지 센다. 방향 오차의 이웃한 극값이 부호가 반대이고 둘 다 5° 이상이면 한 번이다.
- **멈칫**: 처음 움직인 뒤 목표 5 cm 안에 들기 전까지 센다. 위 3의 정지 조건이 0.5 s 넘게 이어지면 한 번이다.
- **되넘김**: 넘김 뒤 목표까지 0.15 m 넘게 남은 동안, 회전 단계 모양(|linear.x| < 0.005, |angular.z| > 0.05)이 0.3 s 넘게 다시 나오면 한 번이다. **1번 이상이면 그 칸은 불합격**이다.
- **시간**: goal 보냄 → 결과까지 잰다. 대조 · 다른 칸과 20 % 넘게 차이 날 때만 적는다.
- 판 4의 O 출발 다리(RPP)는 12-14 `o_exit_arc` 품질 정의를 따른다.
  - 내려가는 줄(y 0.80 ~ 0.665)에서 줄 x 0.20보다 서쪽으로 간 최대 거리(넘침)를 잰다.
  - 동 · 서 1 cm를 모두 넘었는지(흔들림)를 본다.
  - 넘김 항목은 적용하지 않는다.

### 칸 고르기 (보고만, 시연 프로필에 넣지 않음)

- 안전을 통과하고 되넘김이 0인 칸 가운데 넘침 각도가 가장 작은 칸을 고른다.
- 칸마다 한 판이라 차이가 작으면 잡음일 수 있다. 넘침 차이가 3° 안이면 그 사실을 함께 적는다.
- 시연 프로필 반영은 하지 않는다(사용자 결정 뒤).

### 대조 줄

- 8단계 pode3 bag(`test/integrated-1214`의 `results/2026-12-14/real_s8_integrated/robot/pode3`)을 같은 `rot_judge.py`로 판 전에 잰다. 결과는 `control_s8/`에 둔다.
  - 첫 출발 Q2 다리: 넘김 시각 · 넘침 각도 · 흔들림 · 멈칫 · 되넘김 · 시간.
  - O 출발 세 번: 벽 틈 · 넘침.

## 5. 멈추는 조건

- 접촉이면 바로 정지한다(스택 내림). 그 판을 기록한다.
- 실패한 판이 있어도 멈추지 않고 기록한 뒤 다음 판으로 간다.
- 같은 실패가 두 번이면 그 항목은 멈추고 기록한다.
- 판 4가 안전 불통이면 다음 순위 칸으로 O 출발을 한 번 더 한다(사용자 지시). 그것도 같은 실패면 멈춘다.
- 배터리는 막지 않고 읽은 값만 적는다. 온도 · throttled도 판마다 적는다.

## 6. 기록

- 로봇 bag(판마다): cmd_vel, odom, amcl_pose, plan, tf, tf_static, scan과 키트 기본 토픽을 담는다.
  - 키트 기본: particle_cloud, plan_kept, state.
  - `BAG_MPPI_A3=g`로 더하는 것: A3g compute_ms · delay_comp_pred, controller_selector, navigate_to_pose 상태.
- 판이 끝나면 bag을 바로 PC로 옮겨 90 MB 조각으로 나누고 push한다. 로봇 bag_record.sh(8e95427a)에는 조각 나누기가 없다.
- `runs/`: 판 로그, 다리 시각(`legs_<TAG>.csv`), 끝 자세.
- `robot/`: bag, launch 로그.
