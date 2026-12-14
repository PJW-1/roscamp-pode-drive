# MPPI(A3g) ETA 프로필 값 재기: 판 전 기준 (2026-12-14)

브랜치 `feat/eta-mppi-2026-12-14` = 개인 main `b73b671cb` + `feat/eta-rpp-values-2026-12-11`(`7ac9e19a8`) 병합(`b4e5136f7`).
이 문서는 분석을 돌리기 전에 커밋한다. 분석 뒤에 기준을 바꾸면 바꾼 까닭을 이 문서 끝에 따로 적고, 원래 기준의 판정도 함께 낸다.

재는 것: `docs/eta_profile.md`의 mppi 프로필 세 값 `nav_eta_speed_ratio`, `nav_turn_rps`, `nav_goal_tolerance_m`(지금 빈 값).
비교 대상(지금 값)은 지금 시연이 쓰는 rpp 값 1.0 / 1.0 / 0.05다. 기본 `eta_profile: rpp`는 바꾸지 않는다.

## 1. 단계와 자료

- 단계: 로그 재생(실물 관제 기록 재생). 로봇 · Gazebo를 쓰지 않는다.
  - 까닭: 재려는 것은 실물 A3g 주행이 Nav2 goal 조각에 실제로 쓴 시간이고, 그 시간이 오늘 실물 관제 기록(받은 자세, 조각 끝 사건)에 이미 있다. 관제 ETA 계산은 재생으로 같은 순간에 다시 낼 수 있다.
- 자료: 오늘(12-14) 실물 A3g 판의 관제 기록(`/home/ane/iponic_runs/transport_cleaner/`). 세 판 모두 운반 pode1 · pode3, 청소 pode2, 기록 params의 rpp 세 값은 1.0 / 1.0 / 0.05, `nav_speed_mps` 0.12, `nav_pass_m` 0.12, `eta_from_plan` 켬.

| 판 | 기록 | 그 판을 돌린 관제 코드(`pc/fleet_core` · `tools/replay.py`) | 확인한 곳 |
|---|---|---|---|
| s3 | `fleet_1214_s3.jsonl` | `39ef22a21` | `run_1214_s3.log`의 commit, 로봇 시작 로그 `NAV_CTL=a3g` |
| s5_a3g | `fleet_1214_s5_a3g.jsonl` | `470f1d030` | `~/real_1214/step5/fleet5.sh`가 이 커밋과 같은지 확인하고 덧씌운 빌드로 띄움, `NAV_CTL a3g` |
| s7_a3g | `fleet_1214_s7_a3g.jsonl` | `d2c7a43f3` | `~/real_1214/step7/fleet7.sh`가 이 커밋과 같은지 확인하고 덧씌운 빌드로 띄움, `NAV_CTL a3g` |
| (참고) s5_rpp2 | `fleet_1214_s5_rpp2.jsonl` | `470f1d030` | 5단계 판 1, `NAV_CTL=rpp`. 판정에 쓰지 않는다 |

- 로봇 쪽 코드는 세 판 모두 C(`8e95427ae`, `~/ros2camp/wt/c-1214`)다. 운반 로봇의 Nav2 goal은 A3g 블록(`pode/pode_nav_config/params/nav_ctl_blocks.yaml`의 `FollowPathMPPI_G_settle_A3_e_f_g`)으로 달렸고, 청소 로봇(pode2)은 RPP다.
- 운반 로봇의 nav_goal 조각만 쓴다. 청소 로봇 조각은 분석 코드가 처음부터 뺀다(12-11과 같음).

## 2. 세 값을 내는 방법 (`eta_mppi.py`)

12-11 RPP 기준(`results/2026-12-11/eta_rpp/criteria.md` 3절)과 `eta_rpp.py`의 규칙 · 상수를 그대로 쓴다. 바뀌는 것은 아래뿐이다.

- 재생 코드: 판마다 위 표의 커밋(분리 작업 폴더)으로 재생한다. 한 프로세스에 두 코드가 섞이지 않게 판마다 따로 띄운 프로세스가 `eta_rpp.replay_run`을 돈다. 재생이 "same as recorded"가 아니면 그 판은 뺀다(12-11 6절과 같은 뜻: 다름, 비교 못 함, 잘린 끝 줄, 기록 뒤 비교 못 한 줄).
- 자세: 기록의 `on_robot_state`(실물은 AMCL 자세다. 12-11 Gazebo처럼 참 자세와 견주지 않는다).
- `nav_goal_tolerance_m`: A3g 블록에는 goal checker가 없다. A3g로 보낸 Nav2 goal도 같은 BT(`navigate_to_pose_w_replanning_and_recovery_goal*.xml`)의 `goal_checker_id="general_goal_checker"`를 쓰고, launch는 `ControllerSelector` 기본 controller만 바꾼다(`pode_nav_params.py` `tree_with_goal_controller`). 그래서 값은 로봇 코드 C의 `nav2_params.yaml` `general_goal_checker.xy_goal_tolerance`(0.05)에서 읽는다.
- `nav_turn_rps` 출발점(참고): A3g 블록의 RotationShim `rotate_to_heading_angular_vel`(1.0).

## 3. 바꿈 / 유지 판정

값마다 바꿈 후보 조건은 12-11 4절과 같다(비율: |잰 값 − 1.0| > 0.03이고 판마다 같은 쪽, 0.01 단위, 1.0 상한 / 회전: 재기 조각 5개 이상이고 10 % 넘게 다름, 0.05 단위 / tolerance: 읽은 값이 0.05와 다를 때만).

- 후보가 하나라도 있으면 세 값을 함께 제안 프로필로 놓고, 둘을 모두 채워야 "바꿈"이다.
  1. 판단 ETA(`_eta_left_s(..., PASS)`)의 깨끗한 조각 MAE가 제안 프로필에서 rpp 값보다 5 % 이상 작다.
  2. 판 하나 빼고 맞추기에서 나아진 판이 절반을 넘는다(3판이면 2판 이상).
- 쓸 수 있는 판이 3판 아래면 "판정 못 함"이다.
- 깨끗한 nav_goal 조각이 30개 아래면 판정은 "재지 못함"이다(12-11의 늘리기 조건 대신. 판을 더 돌리지 않는다).
- 끝 회전 재기 조각이 5개 아래면 `nav_turn_rps`는 "재지 못함"이고 제안 프로필에서 rpp 값 1.0을 쓴다. 판정 줄에 적는다.
- 판정이 "바꿈"이면 두 yaml(`fleet_params.yaml`, `fleet_params_real.yaml`)의 `eta_profiles.mppi`에 제안 값을 채운다. "유지"면 mppi 프로필에 rpp 값을 채우지 않고 빈 값 그대로 둔다(빈 값은 관제가 시작하지 않게 막는 장치이고, 재서 rpp 값과 같다고 나온 것이 아니면 채우지 않는다). 시연 프로필의 `eta_profile`을 mppi로 바꾸는 일은 사용자 결정 뒤에 한다.
- `--scan` 참고 표는 판정에 쓰지 않는다.

## 4. 보고

- 판정 한 줄, 세 값(잰 값, 조각 bootstrap 95 % 구간, 판마다 값), 깨끗한 조각 MAE(rpp 값 대 제안 값, 판별과 모두), 판 하나 빼고 맞추기 표, 뺀 판과 까닭.
- 참고(판정에 안 씀): s5_rpp2를 같은 코드로 재생해 rpp 값의 깨끗한 조각 MAE를 낸다. 판 하나라 `eta_rpp.py` 규칙으로는 "판정 못 함"이고, 오차 표만 쓴다.

## 5. 멈춤

- 같은 까닭으로 판이 두 번 빠지면(재생 다름 두 번 등) 그 까닭을 보고하고, 남은 판으로 판정을 낼 수 있어도 판정 못 함 여부를 위 규칙대로 적는다. 재생 코드나 분석 규칙을 고쳐 다시 넣지 않는다.
