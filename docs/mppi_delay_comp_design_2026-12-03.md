# MPPI 0b-6 (가): 지연 보상 DelayCompShim 상세 설계 (2026-12-03, 칸을 돌리기 전)

- 이 문서는 (가) 칸을 돌리기 전에 커밋 · push한다. 판정은 `docs/mppi_0b6_time_rule_2026-12-03.md` 3.2절 그대로이고, 칸 구성은 그 문서 5.3절에 적는다. 결과를 본 뒤에는 이 문서의 9 · 10절과 그 문서의 3.2 · 5.3절을 바꾸지 않는다.
- 사용자 결정(12-03 오후): (가) 상세 설계로 넘어간다. 근거는 A4 결과(`results/2026-12-03/mppi_a4/README.md`, 반응 지연 지지) 하나다. 0b-6 (나) 칸은 "③ 못 채움"이라 근거로 쓰지 않는다. N06은 후보에서 빼고 참고 줄로 둔다. 재현 규칙 ③은 그대로 두고 (가) 판정에는 쓰지 않는다.
- 출처: Drive `MPPI_실물적용_계획_2026-12-02.md` 0b-6 (가) 의사코드와 단계 3b, Nav2 Jazzy 소스(설치판 1.3.13, `ros-navigation/navigation2` `jazzy` 가지에서 12-03에 읽음).
- Gazebo 칸은 사용자가 이 설계를 확인한 뒤에 돈다. 구현과 단위 시험은 그 전에 진행한다.

## 1. 무엇을 하나

- 로봇은 명령을 받은 뒤 약 0.055 s 지나서 반응하기 시작하고, 그 뒤 시정수 약 0.065 s로 따라간다(실물 계단 응답 11-24 · 11-26, 12-02 bag). MPPI는 이를 모르고 "지금 자세 · 속도에서 명령이 바로 먹힌다"고 보고 굴린다.
- DelayCompShim은 MPPI에 넘기는 시작 상태를 "지금 계산하는 명령이 먹히기 시작할 때의 예상 자세 · 속도"로 바꾼다. 이미 보냈지만 아직 다 먹히지 않은 명령을 1차 응답으로 따라가며 앞으로 굴려서 구한다.
- Nav2 원본은 고치지 않는다. MPPI가 내는 명령도 고치지 않는다. 바꾸는 것은 안쪽 controller에 넘기는 자세와 속도 둘뿐이다.

## 2. 구조와 끼울 자리

새 패키지 `pode/pode_delay_comp`, 플러그인 `pode_delay_comp::DelayCompShim`(`nav2_core::Controller`). `pode_timing_shim`과 같은 틀이다: 안쪽 controller를 pluginlib로 만들고 같은 이름으로 configure해서, 안쪽 controller가 자기 파라미터를 그대로 읽는다.

```
RotationShim (primary_controller)
  └ TimingShim (timed_controller)        … compute_ms에 예측 시간이 함께 잡힌다
      └ DelayCompShim (inner_controller) … 자세 · 속도만 앞당겨 넘긴다
          └ MPPI L1
```

**자리: RotationShim 안쪽, MPPI만 감싼다(기본 제안대로).** 까닭은 소스에서 확인한 세 가지다.

| 확인한 것 | 위치(jazzy) | 뜻 |
|---|---|---|
| RotationShim의 각도 검사는 넘겨받은 자세가 아니라 TF로 한다(`use_path_orientations` 기본 false: 경로 점을 base frame으로 변환해 `atan2`) | `nav2_rotation_shim_controller.cpp` `computeVelocityCommands` · `transformPoseToBaseFrame` | 바깥에 두어도 넘기는 시점은 당겨지지 않는다. Drive 계획이 바깥 자리에 기대한 이점이 Jazzy에는 없다 |
| RotationShim의 `closed_loop` 회전 명령은 넘겨받은 속도에 `max_angular_accel × dt`를 더해 만든다 | 같은 파일 `computeRotateToHeadingCommand` | 바깥에 두면 앞당긴 속도가 들어가 회전이 더 빨리 오른다. A4의 `S_open`과 같은 쪽 변화이고, `S_open`은 넘길 때 \|w\|가 더 컸으며 장애물 옆에서 접촉을 냈다. 지연 보상의 효과와 섞인다 |
| goal 도달 판정은 controller_server가 자기 자세로 한다 | `controller_server.cpp` `isGoalReached` → `getRobotPose` | 앞당긴 자세는 goal 판정에 쓰이지 않는다 |

안쪽에 두면 RotationShim의 동작은 L1과 같고, 바뀌는 것은 MPPI가 보는 시작 상태뿐이라 한 가지 원인만 시험한다.

**안쪽 자리의 조건: 보낸 명령을 토픽에서 받는다.** RotationShim이 도는 동안에는 안쪽 controller가 불리지 않는다. 그래서 DelayCompShim이 자기 반환값만 기억하면, 넘겨받는 순간에 가장 중요한 "방금까지 나간 회전 명령"이 기록에 없다. 3절처럼 controller_server가 실제로 내보낸 명령 토픽을 구독해 시각표를 만든다.

## 3. 보낸 명령 시각표

- 출처: controller_server가 발행하는 명령 토픽(파라미터 `delay_comp_cmd_topic`, 기본 `cmd_vel`. controller_server 노드의 namespace 기준). RotationShim 회전 명령, MPPI 명령, goal이 끝날 때의 0 명령이 모두 들어온다. 시뮬에서는 응답 노드 앞, 실물에서는 로봇 base가 받는 토픽과 같다(둘 다 `/<ns>/cmd_vel`).
- 메시지 꼴은 `enable_stamped_cmd_vel`을 따른다(지금 false: `Twist`).
- 시각: 받은 때의 노드 시계(`now()`, 시뮬에서는 sim 시각)를 쓴다. `TwistStamped`의 머리 시각은 쓰지 않는다(MPPI와 RotationShim이 자세 시각을 넣으므로 보낸 시각이 아니다).
- 보관: 최근 `delay_comp_history_s`(기본 1.0 s). 구독 콜백과 계산 스레드가 달라 뮤텍스로 잠근다.
- 조회 `u(t)`: 시각이 `t − d` 이하인 기록 가운데 가장 늦은 것(0차 유지).
- **모르는 구간:** 그런 기록이 없거나, 그 기록이 `t − d`보다 `delay_comp_cmd_hold_s`(기본 0.2 s, 명령 주기 0.05 s의 4배) 넘게 오래됐으면 "모름"이다. 모르는 구간에서는 명령을 지금 모형 속도와 같다고 본다(속도는 그대로, 자세만 그 속도로 나아간다). 호출마다 모르는 구간이 있었는지 세어 요약 줄에 남기고, 5 s에 한 번 경고를 낸다.
- `reset()`에서 기록을 지우지 않는다(이미 나간 명령은 goal이 바뀌어도 로봇에 먹힌다).

## 4. 예측

상태는 평면 자세 `(x, y, θ)`와 속도 `(v, w)`다. 모형은 순수 지연 `d` 뒤의 1차 응답(시정수 `τ`)이고, 선속도와 회전에 같은 값을 쓴다(Drive 단계 3d의 M2 가운데 shim이 맡는 몫).

- 시작 시각 `t0`: `delay_comp_use_stamp_age`가 참이면 넘겨받은 자세의 머리 시각(odom TF 시각), 거짓이면 `now`. 나이 `now − t0`는 `[0, delay_comp_age_max_s]`(기본 0.1 s)로 자른다.
- 끝 시각 `t1 = now + d`. 지금 계산하는 명령이 먹히기 시작하는 때다.
- `[t0, t1]`을 `u(t)`가 바뀌는 시각으로 조각낸다. 바뀌는 시각은 둘이다: 명령이 먹히기 시작하는 `기록 시각 + d`와, 그 명령이 낡아 "모름"이 되는 `기록 시각 + d + delay_comp_cmd_hold_s`(그 전에 더 새 기록이 먹히기 시작하면 없다). 한 조각(명령 `c`, 길이 `h`, `a = exp(−h/τ)`) 안에서는 닫힌 식으로 푼다. 모르는 조각은 `c`를 그 조각 시작의 모형 속도로 둔다.

```
v1 = c.v + (v0 − c.v)·a
w1 = c.w + (w0 − c.w)·a
θ1 = θ0 + c.w·h + (w0 − c.w)·τ·(1 − a)
x, y: 조각을 5 ms 이하로 다시 나눠, 각 토막의 가운데 시각의 v · θ(위 식)로 더한다
τ = 0이면 a = 0으로 본다(순수 지연만: 속도가 곧바로 명령이 된다)
```

- 의사코드의 Euler 적분(`v += dt/τ·(cmd.v − v)`)을 닫힌 식으로 바꿨다. `dt`가 `τ`에 견줘 크면(0.05 대 0.065) Euler는 한 걸음에 77 %를 따라가 실제(54 %)보다 빨리 붙는다. 닫힌 식은 걸음 크기와 무관하고, 단위 시험의 손 계산과 그대로 맞춘다.
- 시작값: `d = 0.055 s`, `τ = 0.065 s`(실물 계단 응답 범위 d 0.053~0.084, τ 0.061~0.080 안). 시뮬 응답 노드(D1: 지연 0.03 + Gazebo 자체 지연, τ 0.065 · 0.072)도 같은 계단 응답에 맞춘 것이라 같은 값을 쓴다.
- 크기 어림: 넘길 때 \|w\| 0.75 rad/s면 d 0.055 s 동안 약 0.04 rad(2.4°), 나이 0.017 s를 더하면 약 0.054 rad(3.1°)를 앞당긴다. 0.12 m/s 직진이면 약 7~9 mm다.

### 4.1 넘기는 것과 그대로 두는 것

- 안쪽 controller에 넘기는 자세: 위치 x · y와 yaw만 예측값으로 바꾼다. 머리(frame, 시각)는 그대로 둔다(MPPI가 이 시각으로 경로를 변환하므로 미래 시각을 넣으면 TF가 실패한다). z · roll · pitch는 그대로 둔다.
- 넘기는 속도: `linear.x`와 `angular.z`만 예측값으로 바꾼다.
- 안쪽 controller가 돌려준 명령은 그대로 돌려준다. 예외도 그대로 올린다.
- `setPlan`, `setSpeedLimit`, `cancel`, `reset`, `activate`, `deactivate`, `cleanup`은 그대로 넘긴다.
- **기본 끔.** `delay_comp_enabled: false`(기본)이면 구독을 만들지 않고, 넘겨받은 자세 · 속도 객체를 손대지 않고 넘긴다. 켰더라도 `d = 0`이고 나이를 쓰지 않으면 예측 구간이 0이라 입력이 그대로 나간다. 두 경우 모두 L1과 같은 출력이다.

## 5. 파라미터 (`<controller 이름>.` 아래)

| 이름 | 기본 | 뜻 |
|---|---|---|
| `inner_controller` | (필수) | 감쌀 controller 플러그인. `pode_delay_comp::DelayCompShim` 자신은 거절한다 |
| `delay_comp_enabled` | `false` | 끄면 입력을 그대로 넘긴다 |
| `delay_comp_delay_s` | `0.055` | 순수 지연 d. `[0, 0.5]` 밖이면 configure에서 거절 |
| `delay_comp_tau_s` | `0.065` | 시정수 τ. `[0, 1.0]` 밖이면 거절. 0이면 순수 지연만 |
| `delay_comp_use_stamp_age` | `true` | 자세 머리 시각부터 굴린다(4절). 거짓이면 의사코드처럼 `now`부터 |
| `delay_comp_age_max_s` | `0.1` | 나이 상한 |
| `delay_comp_cmd_topic` | `cmd_vel` | 보낸 명령 토픽 |
| `delay_comp_cmd_hold_s` | `0.2` | 이보다 오래된 명령은 "모름" |
| `delay_comp_history_s` | `1.0` | 명령 보관 길이 |

- 값은 configure 때 한 번 읽는다(칸은 override 파일로 정하므로 실행 중 변경은 두지 않는다).
- 이름에 `delay_comp_` 접두어를 붙인 까닭: 겹친 shim들이 같은 파라미터 namespace를 읽는다(RotationShim `primary_controller`, TimingShim `timed_controller`와 같은 방식).

## 6. 기록 (판정 밖, 확인용)

- 요약 줄(deactivate 때, TimingShim의 `summary_level`을 따라 info 또는 warn):
  `delay_comp <이름>: calls=.. predicted=.. unknown_cmd=.. horizon_ms_mean=.. dyaw_abs_mean=.. predict_us_mean=.. predict_us_max=.. predict_over_500us=..`
  `calls`는 안쪽 controller를 부른 횟수, `predicted`는 그 가운데 예측 구간이 0보다 커서 자세 · 속도를 바꿔 넘긴 횟수, `unknown_cmd`는 예측 구간에 "모름" 조각이 하나라도 있던 횟수다. 켰는데 `predicted`가 0이거나 `unknown_cmd`가 크면 토픽이 잘못 물린 것이다. goal을 새로 받은 직후 한두 주기는 앞 명령이 낡아 "모름"이 정상이다.
- 예측 토픽 `<이름>/delay_comp_pred`(`nav_msgs/Odometry`, 켰을 때만): 머리 시각 = `t1`, 자세 · 속도 = 예측값. bag에서 그 시각의 실제 odom과 견줘 **예측 오차**(yaw · 위치)를 잰다. 견줄 기준은 "예측하지 않았을 때의 오차"(`t0`의 자세와 `t1`의 실제 자세 차이)다. 예측이 맞지 않았는데 주행이 좋아졌거나, 맞았는데 좋아지지 않은 경우를 가르는 데 쓴다.

## 7. 알려진 한계와 조심할 것

- **τ의 남은 몫은 MPPI 안에 없다.** shim은 "이미 보낸 명령"의 지연과 1차 응답만 앞당긴다. MPPI가 앞으로 낼 명령이 τ로 늦게 먹히는 것은 MPPI의 motion model이 여전히 모른다(Drive 단계 3c, 패키지 사본 필요). 그래서 지나침이 모두 없어지리라 기대하지 않는다.
- **자세만 미래다.** costmap과 경로 자르기는 지금 시각인데 시작 자세만 `t1`이다. 앞당기는 거리가 1 cm · 3° 안팎이라 작다고 보지만, `e3_box`(기둥 옆)의 접촉과 goal 근처 멈춤을 판정 항목(3.2절 1번)으로 본다.
- **낡은 제어열(A4-b)은 건드리지 않는다.** RotationShim이 도는 동안 MPPI 제어열이 갱신되지 않는 문제는 그대로다.
- `open_loop: true`와 같이 켜지 않는다(MPPI가 넘겨받은 속도를 버린다). L1은 false다.
- 명령 토픽이 끊기면 예측은 "속도 유지"로 물러난다(3절). 조용히 L1처럼 되는 것을 막으려고 요약 줄과 경고를 둔다.
- RPP와 RL에 쓰는 것은 이 설계의 범위 밖이다.
- 실물에 올리려면 `deploy.sh`의 패키지 목록에 `pode/pode_delay_comp`를 더해야 한다. 이번에는 하지 않는다(로봇 배포는 사용자 말이 있을 때).

## 8. 단위 시험 (gtest, ROS 없는 예측기 + 플러그인)

예측 계산은 ROS에 기대지 않는 클래스(`DelayPredictor`: 기록 넣기, 조회, 예측)로 떼어 시험한다.

| # | 시험 | 기대 |
|---|---|---|
| 1 | `d = 0`, 나이 0 | 자세 · 속도가 입력과 비트까지 같다 |
| 2 | 끔(`delay_comp_enabled: false`) | 안쪽 controller가 받은 자세 · 속도가 입력과 같고, 구독이 없다 |
| 3 | 일정 명령 한 조각(v0 0, 명령 0.1 m/s, d 0.05, τ 0.05, 나이 0) | `v1 = 0.1·(1 − e⁻¹) = 0.063212`, `x1 = 0.1·0.05 − 0.1·0.05·(1 − e⁻¹) = 0.0018394`(손 계산) |
| 4 | 회전 한 조각(w0 0.8, 명령 0, d 0.055, τ 0.065) | `w1 = 0.8·e^(−0.055/0.065)`, `θ1 = 0.8·0.065·(1 − e^(−0.055/0.065))`(손 계산) |
| 5 | 구간 안에서 명령이 바뀌는 열(두 조각) | 조각별 닫힌 식을 이어 푼 값 |
| 6 | 호(v · w 모두 0 아님, 일정 속도) | 원호의 닫힌 해와 1e-6 안 |
| 7 | `τ = 0` | 속도가 곧 명령, `θ1 = θ0 + c.w·h` |
| 8 | 기록이 빈 경우 | 속도 그대로, 자세는 일정 속도로 d만큼 나아감, "모름" 1 |
| 9 | 기록이 끊긴 경우(마지막 명령이 hold보다 오래됨, 예측 구간 처음부터 낡은 경우와 구간 중간에 낡는 경우) | 낡기 전 조각은 명령을 따르고, 낡은 뒤 조각은 속도 유지, "모름" 1 |
| 10 | 나이(자세 시각이 `now`보다 0.03 s 앞) 켬 · 끔 | 켬: 구간 `d + 0.03`, 끔: `d`. 나이가 상한을 넘거나 음수면 잘림 |
| 11 | 보관 길이를 넘은 기록 | 지워지고, 조회는 남은 것만 본다 |
| 12 | 플러그인: 가짜 안쪽 controller | 켰을 때 받은 자세 · 속도가 예측기 결과와 같고 머리 시각은 그대로, 돌려준 명령은 그대로 |
| 13 | 플러그인: `inner_controller` 없음 · 자기 자신 · 범위 밖 d, τ | configure에서 거절 |
| 14 | pluginlib로 겹쳐 불러오기(RotationShim → TimingShim → DelayCompShim → MPPI) | configure · activate · cleanup이 된다 |
| 15 | 후보 설정 `G`(`tools/test/test_mppi_tune.py`) | L1과 다른 것이 `timed_controller`, `inner_controller`, `delay_comp_*`뿐이다 |

## 9. Pi 4 추가 계산 시간: 재는 법과 상한

- 재는 법(실물 판을 돌릴 때, 이번에는 돌리지 않는다):
  1. 요약 줄의 `predict_us_mean` · `predict_us_max` · `predict_over_500us`(예측 한 번에 걸린 시간, shim 안에서 `steady_clock`으로 잰다).
  2. `compute_ms`: TimingShim이 DelayCompShim을 감싸므로 예측 + MPPI가 함께 잡힌다. 같은 날 같은 구간의 L1 판과 나란히 적는다.
- 상한(돌리기 전 고정):
  - 예측 평균 0.05 ms 이하, 0.5 ms를 넘는 호출이 전체의 1 % 이하.
  - `compute_ms`는 기존 Pi 4 기준 그대로: p95 25 ms 이하, 50 ms 초과 0(`docs/mppi_real_measure_2026-12-01.md` 4절). L1 실측 p95 18.09 ms라 여유는 약 6.9 ms다.
- PC 값은 (가) 칸의 로그 · bag에서 함께 적지만 Pi 4 판정에는 쓰지 않는다.

## 10. 칸과 판정

칸 구성은 기준 문서 5.3절에 같은 내용으로 적는다(그 절이 기준이다).

- 같은 칸에서 `FollowPathMPPI_L1`과 `FollowPathMPPI_G`(L1 + DelayCompShim 켬, d 0.055, τ 0.065, 나이 켬)를 번갈아 돈다. 장면은 `oe3` 두 방향 각 10판과 `e3_box` 두 구간 각 10판이다. `oe3` 칸에는 RPP(`FollowPathGoal`)도 넣는다(3.2절이 RPP 대비 차이를 적으라고 한다. 판정에는 쓰지 않는다).
- **모든 controller가 `ODOM_HZ=30`으로 돈다**(실물과 같게. 예측의 시작 시각이 odom 시각이다). 그 밖의 조건은 5.1절과 같다(응답 노드 D1 값, 각가속도 한계 20, 도메인 65, 잠금 하나, 실시간 비 0.9 미만 판은 버리고 보충).
- 판정: 3.2절 그대로(성공 10/10 · 10 s 넘는 멈춤 0 · 접촉 판이 L1보다 늘지 않음, A↔B가 L1보다 2 SE 넘게 느리지 않음, 재개입이 L1의 절반 이하).
- 기록만(판정에 쓰지 않음): 지나침 비율, 넘길 때 \|odom w\|, 제자리 회전 s/구간, RPP 대비 차이, **넘긴 뒤 머뭇거림 s/구간**, 예측 오차(6절), PC `compute_ms`, 요약 줄.
- **넘긴 뒤 머뭇거림**의 정의(`results/2026-12-03/mppi_0b6/sim/hesitation.py`): 회전 명령 조각(A4와 같은 도구)이 끝난 뒤 첫 명령부터, 선속도 명령의 크기가 처음 0.02 m/s 이상이 되는 명령까지의 시간. 그 전에 다음 회전 조각이 시작되거나 구간이 끝나거나 명령이 끊기면 거기서 끊는다. 구간마다 더해 s/구간으로 적는다. 참고로 구간 안에서 회전 조각이 아닌 명령 가운데 0.02 m/s 미만인 시간 전체(`low_v_s`)도 함께 적는다.
  - 칸을 돌리기 전에 `N_oe3` bag(odom 50 Hz)으로 먼저 잰 값: L1 0.02 ± 0.01 s/구간(최대 0.23), N06 0.40 ± 0.27(최대 4.6), N04 0.64 ± 0.29(최대 3.5). `low_v_s`는 L1 0.03, N06 0.63, N04 1.25(최대 13.1).
  - **L1에는 이 머뭇거림이 거의 없다.** (나) 결과 문서의 "L1 평균 3.1 s/구간"은 구간 표의 멈춘 시간(RotationShim 회전이 느리게 오르는 동안이 대부분)을 잘못 읽은 것이라 그 문서에서 바로잡았다. 그래서 (가)가 L1의 머뭇거림을 줄이는지는 볼 것이 거의 없고, 이 칸에서는 "(가)가 머뭇거림을 새로 만들지 않는가"를 본다.

## 11. Drive 의사코드와 다르게 한 것

| 다르게 한 것 | 까닭 | 끄는 법 |
|---|---|---|
| 보낸 명령을 자기 반환값이 아니라 명령 토픽에서 받는다 | 안쪽 자리에서는 RotationShim 회전 명령이 반환값에 없다(2절) | 없음(안쪽 자리의 조건) |
| 예측을 `now`가 아니라 자세 시각부터 굴린다 | controller가 받는 자세는 odom TF의 마지막 값이라 30 Hz에서 평균 약 17 ms(0~33 ms) 묵었다. 계단 응답의 d는 odom 머리 시각 기준으로 잰 값이라 이 나이가 들어 있지 않다 | `delay_comp_use_stamp_age: false` |
| Euler 적분을 닫힌 식으로 | 걸음 크기에 따라 응답이 달라지지 않게(4절) | 없음 |
| 예측 토픽과 요약 줄 | 예측이 맞았는지와 켜졌는지를 bag · 로그로 확인(6절) | 끄면 발행하지 않음 |

## 12. 정하실 것

1. 이 설계(자리, 명령 토픽, 나이 켬)로 (가) 칸을 돌려도 되는지. 나이를 끈 의사코드 그대로가 좋으시면 후보 `G`의 `delay_comp_use_stamp_age`만 false로 바꾼다.
2. `oe3` 칸에 RPP를 넣는 것(판 수가 20구간 늘어난다).
3. 3.2절 3번 "재개입이 L1의 절반 이하"를 `oe3` 칸 20구간 평균으로 재는 것(5.3절에 적은 방식. `e3_box`의 재개입은 기록만).
4. d · τ ±20 % 민감도 칸(Drive 계획)은 `G`가 통과한 뒤에 따로 기준을 적고 돈다. 이번 칸에는 넣지 않는다.
