# MPPI 넘김 정착(settle) 설계 (2026-12-04, 칸을 돌리기 전)

- 브랜치 `exp/mppi-settle-2026-12-04`(바탕 `exp/mppi-0b6-2026-12-03` `642a6ac2`). main에 합치지 않는다. 실물 · 배포는 이 문서의 범위 밖이다.
- 사용자 결정(12-04 아침): RotationShim은 두고 넘김만 고친다. 넘겨줄 때 "살짝 텀"을 두어, 아직 빠르게 도는 채로 MPPI에 넘기지 않는다.
- 판정 기준과 칸은 `docs/mppi_settle_criteria_2026-12-04.md`에 따로 적는다.

## 1. 왜 하나

- [확정] 12-03 실물에서 RotationShim이 제자리 회전을 끝내고 MPPI에 넘길 때 로봇이 아직 빠르게 돌고 있었고, 그 관성으로 방향이 지나갔다. 넘길 때 \|odom w\| ≥ 0.4 rad/s인 넘김에서 지나침이 많았다(A4 `results/2026-12-03/mppi_a4/README.md`, 0b-5).
- [확정] RotationShim을 뺀 `G_noshim`은 시뮬에서 미달이었다(`origin/exp/mppi-noshim-2026-12-03`의 `results/2026-12-03/mppi_noshim/README.md`: 성공 18/20 · 10/20, 10 s 멈춤 4 · 11구간).
- 그래서 지금 `G` 사슬(RotationShim → TimingShim → DelayCompShim(d 0.055, τ 0.065, 나이 켬) → MPPI L1)을 그대로 두고, 넘긴 직후 회전을 먼저 줄인 뒤 MPPI에 맡긴다.

## 2. 동작

RotationShim이 MPPI 쪽으로 넘긴 직후, 지연 보상이 예측한 회전 속도의 크기가 `delay_comp_settle_w_thresh`(0.3 rad/s) 아래가 될 때까지, 최대 `delay_comp_settle_max_s`(0.4 s) 동안 회전을 줄이는 명령을 낸다. 그 뒤에는 MPPI 명령을 그대로 낸다. **기본 끔.**

호출마다(넘김이 아니면 아무것도 바꾸지 않는다):

```
w_pred = 지연 보상이 예측한 t1(= now + d)의 회전 속도(예측 구간이 0이면 넘겨받은 velocity.angular.z)
넘김 = (앞 호출이 없었거나 now − 앞 호출 > settle_gap_s) 이고 기록의 마지막 명령이 v == 0, w != 0
넘김이면: |w_pred| ≥ settle_w_thresh일 때 정착을 시작한다(시작 시각, w_prev = 기록의 마지막 w)
정착 중이면:
  안쪽 MPPI를 부른다(예측한 자세 · 속도로, 지금과 같다)
  끝 조건: |w_pred| < settle_w_thresh 또는 now − 시작 ≥ settle_max_s → 정착을 끝내고 MPPI 명령을 돌려준다
  아니면: w_cmd = w_prev를 0 쪽으로 settle_decel × dt만큼 줄인 값(0을 넘어가지 않는다), w_prev = w_cmd
          돌려주는 명령 = MPPI 명령의 머리 그대로, twist는 linear.x 0, angular.z w_cmd, 나머지 0
```

- 끝 조건을 본 그 호출에서 바로 MPPI 명령을 낸다(빈 주기가 없다).
- `dt`는 controller 주기 `1 / controller_frequency`(controller_server 파라미터, 지금 20 Hz → 0.05 s)다. RotationShim도 같은 값으로 각가속도를 제한한다.

## 3. 자리: DelayCompShim 안

| 까닭 | 근거 |
|---|---|
| 끝 조건이 "지연 보상이 예측한 회전 속도"다. 그 예측과 보낸 명령 기록이 DelayCompShim 안에 이미 있다 | `pode/pode_delay_comp/src/delay_comp_shim.cpp` `computeVelocityCommands`, 설계 `docs/mppi_delay_comp_design_2026-12-03.md` 3 · 4절 |
| RotationShim 안쪽이라 넘김이 보인다. RotationShim이 도는 동안 안쪽 controller는 불리지 않는다 | Nav2 Jazzy `nav2_rotation_shim_controller.cpp` `computeVelocityCommands`(12-04에 `jazzy` 가지 소스로 다시 확인): 회전 명령을 낼 때는 `primary_controller_`를 부르지 않는다 |
| TimingShim 안쪽이라 정착 주기도 `compute_ms`가 찍힌다. 정착 명령과 RotationShim 회전 명령(`compute_ms` 없음)을 bag에서 가를 수 있다 | `tools/nav_bench/shim_metrics.py` `label_cmds` |
| Nav2 원본을 고치지 않는다 | |

RotationShim 바깥에 새 shim을 두는 안은 버렸다. RotationShim이 언제 넘겼는지를 바깥에서는 알 수 없고(공개 상태 · 토픽이 없다, 4절), 넘긴 뒤 다시 회전으로 돌아가는 판단도 RotationShim 안에 있어서 겹친다.

## 4. 넘김을 알아보는 법

- [확정] Nav2 Jazzy(설치판 1.3.13) RotationShim은 토픽을 발행하지 않는다. `is_rotating_to_heading` 같은 토픽이나 공개 상태는 없다(12-04 `jazzy` 가지 `nav2_rotation_shim_controller.cpp` 확인, 설치 헤더 `/opt/ros/jazzy/include/nav2_rotation_shim_controller/`). 그래서 토픽으로 알아볼 수 없다.
- **호출 사이 빈틈:** 회전하는 동안 DelayCompShim이 불리지 않으므로, 앞 호출에서 `delay_comp_settle_gap_s`(0.125 s, 주기 0.05 s의 2.5배) 넘게 지나서 불리면 그 사이에 RotationShim이 돌았을 수 있다.
- **보낸 명령 꼴:** 빈틈만 보면 주기 놓침(MPPI가 달리며 돌던 중)도 넘김으로 잘못 볼 수 있다. 그때 정착하면 달리던 로봇을 세운다. 그래서 명령 기록(이미 구독하는 `cmd_vel`)의 마지막 명령이 RotationShim 꼴(`v == 0`, `w != 0`, 정확히 0)일 때만 넘김으로 본다. MPPI 명령의 선속도가 정확히 0일 일은 사실상 없다 [추측: 연속 잡음 표본의 평균이라서. A4 도구도 같은 가정으로 RotationShim 명령을 가른다, `handoff_classify.py` `is_rot`].
- 회전 명령이 한 번뿐인 넘김(빈틈 0.1 s)은 일부러 넘김으로 보지 않는다. `G`는 `angular_dist_threshold` 0.25에 `angular_disengage_threshold`를 정하지 않아 기본 0.3925 rad이므로, 새 경로 각이 0.25~0.39 rad면 한 주기만 회전 명령을 내고 넘긴다(`docs/mppi_sim_tune_criteria_2026-12-02.md` 43줄). 이것은 제자리 회전을 끝낸 넘김이 아니고, 여기서 기다리면 구간 시간만 는다. 회전 명령이 두 번 이상(빈틈 0.15 s 이상)인 넘김만 본다.
- `reset()`은 정착을 끝내고 앞 호출 기록을 지운다(다음 호출은 빈틈으로 본다. 위 명령 꼴 조건이 그대로 걸린다).

## 5. 기다리는 동안 내는 명령

- 선속도 0: RotationShim 회전 명령과 같다. 아직 방향이 맞지 않았을 수 있다.
- 회전: 마지막으로 보낸 회전 명령에서 `delay_comp_settle_decel`(3.2 rad/s²) × dt씩 0 쪽으로 줄인다. 첫 값의 출처는 기록의 마지막 명령(RotationShim이 마지막으로 낸 것)이고, 그 뒤로는 정착이 직전에 낸 값이다(토픽이 늦게 들어와도 같은 값이 되게).
  - 기본 3.2는 Nav2 RotationShim `max_angular_accel`의 기본값이다. `G`의 RotationShim은 2.0으로 회전을 올리고, 남은 각에서 멈출 수 있는 속도 √(2·2.0·남은 각)와 `rotate_to_heading_angular_vel` 1.0으로 자른다. 넘김 문턱이 0.39 rad라 넘길 때 회전 명령은 1.0 rad/s까지 될 수 있다(√(2·2.0·0.39) = 1.25 > 1.0).
  - 2.0으로 줄이면 1.0 → 0.3 rad/s에 0.35 s가 걸리고, 예측 회전은 τ만큼 더 늦어 최대 0.4 s에 자주 걸린다 [추측]. 3.2면 0.22 s에 0.3이 되고 예측은 약 0.29 s에 내려온다. 그동안 더 도는 각은 약 0.14 + 0.05 rad로 남은 각 0.39 rad보다 작다 [추측, 손 계산].
  - 0으로 한 번에 떨어뜨리지 않는 까닭: 실물에서 미끄러짐이 관찰됐다(사용자 12-04). 시뮬 응답 노드의 각가속도 한계(20 rad/s²)보다는 훨씬 작다.
  - 크기 어림 [추측]: 넘길 때 명령 0.75 rad/s(12-03 설계의 예)면 0.3 rad/s까지 0.14 s, 예측 회전이 0.3 아래로 내려오기까지 약 0.2 s다. 정착 길이는 대개 3~6주기다.
- 안쪽 MPPI는 정착 중에도 매 주기 부르고 명령만 버린다. 까닭: (1) MPPI 제어열이 예측한 자세 · 속도로 계속 갱신되어 넘길 때 낡지 않는다(A4-b 낡은 제어열을 조금 덜어 준다 [추측]), (2) 돌려줄 명령의 머리(frame, 시각)를 MPPI가 정한 그대로 쓴다, (3) MPPI가 예외를 내면 지금과 똑같이 올라간다. 단점: MPPI는 자기가 낸 첫 명령이 먹혔다고 보고 제어열을 민다 [추측: 영향은 정착 길이(최대 8주기) 동안뿐].

## 6. 파라미터 (`<controller 이름>.` 아래, configure 때 한 번 읽는다)

| 이름 | 기본 | 범위(밖이면 configure에서 거절) | 뜻 |
|---|---|---|---|
| `delay_comp_settle_enabled` | `false` | | 끄면 지금과 같다 |
| `delay_comp_settle_w_thresh` | `0.3` | (0, 2] rad/s | 예측 \|w\|가 이 아래면 MPPI에 맡긴다 |
| `delay_comp_settle_max_s` | `0.4` | (0, 2] s | 정착 최대 길이 |
| `delay_comp_settle_decel` | `3.2` | (0, 50] rad/s² | 회전 명령을 줄이는 빠르기 |
| `delay_comp_settle_gap_s` | `0.125` | (0, 1] s | 이보다 긴 호출 빈틈을 넘김 후보로 본다 |

- 정착을 켜려면 `delay_comp_enabled`도 켜야 한다(예측과 명령 기록이 필요하다). 끈 채 정착만 켜면 configure에서 거절한다.
- 끄면(기본) 새 상태를 만들거나 보지 않고, 요약 줄과 반환값이 지금과 같다(단위 시험으로 보인다).

## 7. 기록 (판정 밖, 확인용)

- 정착을 켰을 때만, deactivate 때 기존 요약 줄 뒤에 한 줄을 더 남긴다(같은 `summary_level`):
  `delay_comp_settle <이름>: handoffs=.. settles=.. timeouts=.. wait_s_mean=.. wait_s_max=.. w_start_abs_mean=.. w_end_abs_mean=..`
  `handoffs`는 넘김으로 본 수, `settles`는 그 가운데 정착을 시작한 수, `timeouts`는 최대 길이로 끝난 수, `wait_s`는 정착 시작부터 MPPI 명령을 낸 호출까지(노드 시계), `w_start` · `w_end`는 시작 · 끝의 예측 \|w\|다.
- 기존 `delay_comp <이름>:` 줄은 바꾸지 않는다(`g_valid.py`가 읽는다). 새 줄은 이름 앞이 `delay_comp_settle `라 그 정규식에 걸리지 않는다.
- bag에서는 정착 명령을 "`compute_ms`가 맞물린 명령 가운데 선속도가 정확히 0인 것"으로 가른다(기준 문서 3절).

## 8. Pi 4 계산 부담

- 정착 판단은 비교 몇 개와 곱셈 하나다. 예측은 지연 보상이 이미 하는 것을 그대로 쓴다. 추가 시간은 1 µs 아래로 본다 [추측, 실측 안 함].
- 정착 중에도 MPPI를 부르므로 그 주기의 계산 시간은 보통 MPPI 주기와 같다. RotationShim이 도는 동안에는 MPPI가 불리지 않았으므로, 정착 길이(최대 0.4 s)만큼 MPPI 호출이 늘어난다. 주기마다의 상한(`compute_ms` p95 25 ms, `docs/mppi_real_measure_2026-12-01.md` 4절)은 바뀌지 않는다.

## 9. 한계와 조심할 것

- 넘김을 직접 알 수 없어 "빈틈 + 마지막 명령 꼴"로 미룬다. RotationShim 판이 바뀌어 넘기기 전에 다른 꼴의 명령을 내면 놓친다.
- 정착 중에는 장애물 검사를 따로 하지 않는다. 선속도 0, 회전은 줄어들기만 하므로 RotationShim 회전보다 휩쓰는 영역이 넓어지지 않는다 [추측]. RotationShim의 회전 충돌 검사(`simulate_ahead_time`)는 정착 명령에 걸리지 않는다.
- 회전이 같은 방향으로 조금 더 이어진다. 남은 각이 작을 때(넘김 문턱보다 훨씬 안에서 넘긴 경우) 방향을 수 도 넘길 수 있고, 그것은 MPPI가 고친다. 문턱 0.3 · 최대 0.4 s는 사용자 제안 값이고 칸에서 바꾸지 않는다.
- 정착이 길어진 만큼 구간 시간이 늘 수 있다. 판정은 "`oe3` 구간 평균이 `G` 이하"로 본다(기준 문서).
- 예측 회전 속도는 모형 값이다. 실물에서 τ가 더 길면 정착이 길어진다(상한 0.4 s).
- 실물에 올리려면 `deploy.sh`와 실물 설정은 사용자 결정 뒤에 따로 한다.

## 10. 단위 시험 (gtest, `pode/pode_delay_comp/test/test_delay_comp_shim.cpp`)

| # | 시험 | 기대 |
|---|---|---|
| S1 | 정착 끔(기본), 회전 꼴 기록 + 빈틈 | 안쪽 명령을 그대로 돌려주고, 요약 줄은 지금 형식, 정착 줄 없음 |
| S2 | 켬, 회전 꼴 기록(w 0.8) 뒤 빈틈 | 첫 반환이 v 0, w 0.64(= 0.8 − 3.2 × 0.05), 머리는 안쪽 명령 그대로, 안쪽은 불렸다. 음수 w도 대칭 |
| S3 | S2에 이어 정착 명령을 기록에 넣으며 0.05 s마다 부름 | w가 0.16씩 줄다가 예측 \|w\| < 0.3이 된 호출에서 안쪽 명령을 낸다. 그 뒤로는 그대로 |
| S4 | 예측 \|w\|가 내려오지 않음 | 0.4 s가 된 호출에서 안쪽 명령, timeouts 1 |
| S5 | 빈틈 뒤지만 마지막 명령이 v ≠ 0(주기 놓침) | 정착 안 함 |
| S6 | 빈틈 없음(0.05 s 간격), 회전 명령 한 번(빈틈 0.1 s) | 정착 안 함 |
| S7 | 빈틈 + 회전 꼴이지만 예측 \|w\| < 0.3 | 정착 안 함, handoffs 1 settles 0 |
| S8 | 정착 켬 + 지연 보상 끔, 범위 밖 값 | configure에서 거절 |
| S9 | 요약 줄 | `delay_comp_settle <이름>: ...` 형식 |
| S10 | pluginlib로 겹쳐 불러오기(정착 켬) | configure · activate · cleanup이 된다 |
