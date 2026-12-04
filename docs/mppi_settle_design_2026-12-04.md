# MPPI 넘김 정착(settle) 설계 (2026-12-04, 칸을 돌리기 전)

- 브랜치 `exp/mppi-settle-2026-12-04`(바탕 `exp/mppi-0b6-2026-12-03` `642a6ac2`). main에 합치지 않는다. 실물 · 배포는 이 문서의 범위 밖이다.
- 사용자 결정(12-04 아침): RotationShim은 두고 넘김만 고친다. 넘겨줄 때 "살짝 텀"을 두어, 아직 빠르게 도는 채로 MPPI에 넘기지 않는다.
- 판정 기준과 칸은 `docs/mppi_settle_criteria_2026-12-04.md`에 따로 적는다.
- 첫 판은 `e7734f2d`에 커밋했다. Codex 설계 검토 지적 5건을 반영해 2 · 4 · 5 · 6 · 9 · 10절을 고쳤다(11절 "검토 반영"). 구현은 고친 설계를 따른다.

## 1. 왜 하나

- [확정] 12-03 실물에서 RotationShim이 제자리 회전을 끝내고 MPPI에 넘길 때 로봇이 아직 빠르게 돌고 있었고, 그 관성으로 방향이 지나갔다. 넘길 때 \|odom w\| ≥ 0.4 rad/s인 넘김에서 지나침이 많았다(A4 `results/2026-12-03/mppi_a4/README.md`, 0b-5).
- [확정] RotationShim을 뺀 `G_noshim`은 시뮬에서 미달이었다(`origin/exp/mppi-noshim-2026-12-03`의 `results/2026-12-03/mppi_noshim/README.md`: 성공 18/20 · 10/20, 10 s 멈춤 4 · 11구간).
- 그래서 지금 `G` 사슬(RotationShim → TimingShim → DelayCompShim(d 0.055, τ 0.065, 나이 켬) → MPPI L1)을 그대로 두고, 넘긴 직후 회전을 먼저 줄인 뒤 MPPI에 맡긴다.

## 2. 동작

RotationShim이 MPPI 쪽으로 넘긴 직후, 지연 보상이 예측한 회전 속도의 크기가 `delay_comp_settle_w_thresh`(0.3 rad/s) 아래가 될 때까지, 최대 `delay_comp_settle_max_s`(0.4 s) 동안 회전을 줄이는 명령을 낸다. 그 뒤에는 MPPI 명령을 그대로 낸다. **기본 끔.**

호출마다(넘김이 아니고 정착 중도 아니면 아무것도 바꾸지 않는다):

```
w_pred = 지연 보상이 예측한 t1(= now + d)의 회전 속도(예측 구간이 0이면 넘겨받은 velocity.angular.z)
빈틈 = 앞 호출이 없었거나(처음 · reset 뒤) now − 앞 호출 > settle_gap_s
빈틈이면: 하던 정착은 버린다(그 사이 RotationShim이 다시 돌았을 수 있다)
  넘김 = 기록의 마지막 명령 c가 v == 0, w != 0 이고, c를 받은 시각이 마지막 reset보다 뒤이고,
         now − c 시각 ≤ delay_comp_cmd_hold_s(0.2 s)
  넘김이고 |w_pred| ≥ settle_w_thresh면 정착을 시작한다(시작 시각, w_prev = c.w)
안쪽 MPPI를 부른다(예측한 자세 · 속도로, 지금과 같다)
정착 중이면:
  끝: |w_pred| < settle_w_thresh 또는 now − 시작 ≥ settle_max_s → 정착을 끝내고 MPPI 명령을 돌려준다
  base  = w_prev와 w_pred의 부호가 같으면 min(|w_prev|, |w_pred|), 다르면 0
  w_cmd = sign(w_pred) · max(0, base − settle_decel · dt)
  충돌 검사(5.1절)에 걸리면 정착을 끝내고 MPPI 명령을 돌려준다
  아니면 w_prev = w_cmd, 돌려주는 명령 = MPPI 명령의 머리 그대로, twist는 angular.z = w_cmd, 나머지 0
```

- 끝 조건을 본 그 호출에서 바로 MPPI 명령을 낸다(빈 주기가 없다).
- `dt`는 controller 주기 `1 / controller_frequency`(controller_server 파라미터, 지금 20 Hz → 0.05 s)다. RotationShim도 같은 값으로 각가속도를 제한한다.

## 3. 자리: DelayCompShim 안

| 까닭 | 근거 |
|---|---|
| 끝 조건이 "지연 보상이 예측한 회전 속도"다. 그 예측과 보낸 명령 기록이 DelayCompShim 안에 이미 있다 | `pode/pode_delay_comp/src/delay_comp_shim.cpp` `computeVelocityCommands`, 설계 `docs/mppi_delay_comp_design_2026-12-03.md` 3 · 4절 |
| RotationShim 안쪽이라 넘김이 보인다. RotationShim이 회전 명령을 내는 주기에는 안쪽 controller가 불리지 않는다 | Nav2 Jazzy `nav2_rotation_shim_controller.cpp` `computeVelocityCommands`(12-04에 `jazzy` 가지 소스로 다시 확인) |
| TimingShim 안쪽이라 정착 주기도 `compute_ms`가 찍힌다. 정착 명령과 RotationShim 회전 명령(`compute_ms` 없음)을 bag에서 가를 수 있다 | `tools/nav_bench/shim_metrics.py` `label_cmds` |
| costmap을 받는다(configure 인자). 정착 회전의 충돌 검사를 여기서 할 수 있다 | `nav2_core::Controller::configure` |
| Nav2 원본을 고치지 않는다 | |

RotationShim 바깥에 새 shim을 두는 안은 버렸다. RotationShim이 언제 넘겼는지를 바깥에서는 알 수 없고(공개 상태 · 토픽이 없다, 4절), 넘긴 뒤 다시 회전으로 돌아가는 판단도 RotationShim 안에 있어서 겹친다.

## 4. 넘김을 알아보는 법

- [확정] Nav2 Jazzy(설치판 1.3.13) RotationShim은 토픽을 발행하지 않는다. `is_rotating_to_heading` 같은 토픽이나 공개 상태는 없다(12-04 `jazzy` 가지 `nav2_rotation_shim_controller.cpp` 확인). 그래서 토픽으로 알아볼 수 없다.
- **호출 사이 빈틈:** RotationShim이 회전 명령을 낸 주기에는 DelayCompShim이 불리지 않는다. 그래서 앞 호출에서 `delay_comp_settle_gap_s`(0.075 s, 주기 0.05 s의 1.5배) 넘게 지나서 불리면 그 사이에 한 주기 이상 RotationShim이 돌았을 수 있다. **회전 명령이 한 번뿐인 넘김(빈틈 0.1 s)도 넘김으로 본다.** 정착할지는 주기 수가 아니라 넘길 때 예측 \|w\|로만 정한다(검토 2).
  - `G`는 `angular_dist_threshold` 0.25에 `angular_disengage_threshold`를 정하지 않아 기본 0.3925 rad이다(`docs/mppi_sim_tune_criteria_2026-12-02.md` 43줄). 새 경로 각이 0.25~0.39 rad면 한 주기만 회전 명령을 내고 넘긴다. 그때 로봇이 이미 빠르게 돌고 있었다면(closed_loop라 회전 명령 = 잰 w + 2.0 × 0.05) 예측 \|w\|가 0.3 이상이고, 정착한다.
- **보낸 명령 꼴:** 빈틈만 보면 주기 놓침(MPPI가 달리며 돌던 중)도 넘김으로 잘못 볼 수 있다. 그때 정착하면 달리던 로봇을 세운다. 그래서 명령 기록(이미 구독하는 `cmd_vel`)의 마지막 명령이 RotationShim 꼴(`v == 0`, `w != 0`, 정확히 0)일 때만 넘김으로 본다. MPPI 명령의 선속도가 정확히 0일 일은 사실상 없다 [추측: 연속 잡음 표본의 평균이라서. A4 도구도 같은 가정으로 RotationShim 명령을 가른다, `handoff_classify.py` `is_rot`].
- **정착 중 재개입(검토 3):** 정착 중에 빈틈이 보이면 RotationShim이 한 주기 이상 끼어든 것이다(반대 방향일 수 있다). 하던 정착을 버리고 새 넘김으로 다시 본다. 이때 `w_prev`는 기록의 마지막 명령(RotationShim의 새 회전 명령)이다. 주기 놓침으로 빈틈이 났고 마지막 명령이 정착 명령이면 정착을 새로 시작한 것으로 센다(최대 길이도 새로 잰다).
- **이전 goal의 명령(검토 5):** `reset()`은 정착을 끝내고, 앞 호출 기록을 지우고, 그 시각을 남긴다. 그 시각 이전에 받은 명령으로는 정착을 시작하지 않는다(취소의 정지 명령이 아직 구독 콜백에 닿지 않아 기록의 마지막이 이전 goal의 회전 명령이어도). 또 마지막 명령이 `delay_comp_cmd_hold_s`(0.2 s)보다 오래됐으면 넘김으로 보지 않는다. 예측 자체(지연 보상)는 지금처럼 이미 나간 명령을 계속 쓴다.

## 5. 기다리는 동안 내는 명령

- 선속도 0: RotationShim 회전 명령과 같다. 아직 방향이 맞지 않았을 수 있다.
- 회전(검토 4): `w_cmd = sign(w_pred) · max(0, min(|w_prev|, |w_pred|) − decel · dt)`(부호가 다르면 0).
  - **예측 \|w\|를 넘지 않는다.** 마지막 명령이 1.0이고 지연 때문에 예측이 0.4면 첫 정착 명령은 0.3이다(0.9가 아니다). 0.9는 0.4로 도는 로봇을 다시 가속한다.
  - **줄이기만 한다.** 앞 정착 명령보다 커지지 않고, 한 주기에 `decel · dt`씩 줄인다.
  - `decel` 기본 2.0 rad/s²는 `G`의 RotationShim `max_angular_accel` 2.0(`sim/fleet_gz_sim/nav_overrides/mppi_0b6.yaml:301`)과 같다. 첫 판의 3.2는 그 한계보다 커서 버렸다.
  - 크기 어림 [추측, 손 계산]: RotationShim은 √(2·2.0·남은 각)와 `rotate_to_heading_angular_vel` 1.0으로 회전을 자르므로 넘길 때 회전 명령은 1.0 rad/s까지 될 수 있다(넘김 문턱 0.39 rad, √(2·2.0·0.39) = 1.25). 1.0에서 2.0으로 줄이면 0.3까지 0.35 s이고 예측은 τ만큼 더 늦어 최대 0.4 s에 걸릴 수 있다. 0.75면 0.3까지 0.23 s다. 그동안 더 도는 각은 대략 w²/(2·2.0) + w·τ로, 1.0에서 0.32 rad이고 남은 각 0.39 rad보다 작다.
  - 0으로 한 번에 떨어뜨리지 않는 까닭: 각가속도 한계를 지키고, 실물에서 미끄러짐이 관찰됐다(사용자 12-04).
- 안쪽 MPPI는 정착 중에도 매 주기 부르고 명령만 버린다. 까닭: (1) MPPI 제어열이 예측한 자세 · 속도로 계속 갱신되어 넘길 때 낡지 않는다(A4-b 낡은 제어열을 조금 덜어 준다 [추측]), (2) 돌려줄 명령의 머리(frame, 시각)를 MPPI가 정한 그대로 쓴다, (3) MPPI가 예외를 내면 지금과 똑같이 올라간다. 단점: MPPI는 자기가 낸 첫 명령이 먹혔다고 보고 제어열을 민다 [추측: 영향은 정착 길이(최대 8주기) 동안뿐].

### 5.1 충돌 검사 (검토 1)

- 정착 명령은 MPPI가 검사한 명령과 다르고, 정착 중에도 물체가 움직인다. 그래서 정착 명령을 낼 때마다(시작 · 이어갈 때) 남은 정착 회전을 발자국으로 costmap에 검사한다.
- 검사 범위: 지금 자세의 yaw부터 예측 yaw + sign(w_pred) · (\|w_pred\|² / (2 · decel) + \|w_pred\| · τ)까지를 0.05 rad 이하 간격으로(양 끝 포함), 위치는 예측 위치. 감속해 서기까지 도는 각에 응답 시정수만큼 더한 것이다.
- 걸림의 정의는 RotationShim `isCollisionFree`와 같다: `FootprintCollisionChecker::footprintCostAtPose`(costmap의 `getRobotFootprint()`) 값이 `LETHAL_OBSTACLE`(254) 이상, 모름(255)은 costmap이 모름을 추적할 때만. costmap이 없으면 걸린 것으로 본다(정착하지 않는다). costmap 뮤텍스를 잡고 본다.
- 걸리면 정착하지 않고(이어가던 중이면 끝내고) 그 주기의 MPPI 명령을 그대로 낸다. MPPI는 자기 명령을 CostCritic으로 검사한다.

## 6. 파라미터 (`<controller 이름>.` 아래, configure 때 한 번 읽는다)

| 이름 | 기본 | 범위(밖이면 configure에서 거절) | 뜻 |
|---|---|---|---|
| `delay_comp_settle_enabled` | `false` | | 끄면 지금과 같다 |
| `delay_comp_settle_w_thresh` | `0.3` | (0, 2] rad/s | 예측 \|w\|가 이 아래면 MPPI에 맡긴다 |
| `delay_comp_settle_max_s` | `0.4` | (0, 2] s | 정착 최대 길이 |
| `delay_comp_settle_decel` | `2.0` | (0, 50] rad/s² | 회전 명령을 줄이는 빠르기 |
| `delay_comp_settle_gap_s` | `0.075` | (0, 1] s | 이보다 긴 호출 빈틈을 넘김 후보로 본다 |

- 정착을 켜려면 `delay_comp_enabled`도 켜야 한다(예측과 명령 기록이 필요하다). 끈 채 정착만 켜면 configure에서 거절한다. `controller_frequency`가 0 이하여도 거절한다.
- 끄면(기본) 새 상태를 만들거나 보지 않고, 충돌 검사도 하지 않으며, 요약 줄과 반환값이 지금과 같다(단위 시험으로 보인다).

## 7. 기록 (판정 밖, 확인용)

- 정착을 켰을 때만, deactivate 때 기존 요약 줄 뒤에 한 줄을 더 남긴다(같은 `summary_level`):
  `delay_comp_settle <이름>: handoffs=.. settles=.. timeouts=.. blocked=.. wait_s_mean=.. wait_s_max=.. w_start_abs_mean=.. w_end_abs_mean=..`
  `handoffs`는 넘김으로 본 수, `settles`는 정착 명령을 하나라도 낸 정착 수, `timeouts`는 최대 길이로 끝난 수, `blocked`는 충돌 검사로 시작하지 못했거나 끝난 수, `wait_s`는 정착 시작부터 끝난 호출까지(노드 시계, 정착 명령을 낸 정착만), `w_start` · `w_end`는 시작 · 끝의 예측 \|w\|다.
- 기존 `delay_comp <이름>:` 줄은 바꾸지 않는다(`g_valid.py`가 읽는다). 새 줄은 이름 앞이 `delay_comp_settle `라 그 정규식에 걸리지 않는다.
- bag에서는 정착 명령을 "`compute_ms`가 맞물린 명령 가운데 선속도가 정확히 0인 것"으로 가른다(기준 문서 3절).

## 8. Pi 4 계산 부담

- 정착 판단은 비교 몇 개다. 예측은 지연 보상이 이미 하는 것을 그대로 쓴다.
- 충돌 검사: 정착 명령 한 번에 발자국 비용을 최대 약 10번(1.0 rad/s에서 범위 0.32 rad + 예측 각, 0.05 rad 간격) 잰다. 발자국 변을 따라 칸을 읽는 계산이라 한 번에 수십 µs 안팎으로 본다 [추측, 실측 안 함]. 정착 주기(최대 8주기/넘김)에만 든다.
- 정착 중에도 MPPI를 부르므로 그 주기의 계산 시간은 보통 MPPI 주기 + 충돌 검사다. RotationShim이 도는 동안에는 MPPI가 불리지 않았으므로, 정착 길이(최대 0.4 s)만큼 MPPI 호출이 늘어난다. 주기마다의 상한(`compute_ms` p95 25 ms, `docs/mppi_real_measure_2026-12-01.md` 4절)은 바뀌지 않는다. `compute_ms`는 TimingShim이 재므로 충돌 검사 시간도 들어간다.

## 9. 한계와 조심할 것

- 넘김을 직접 알 수 없어 "빈틈 + 마지막 명령 꼴 + 최신성"으로 미룬다. RotationShim 판이 바뀌어 넘기기 전에 다른 꼴의 명령을 내면 놓친다.
- 충돌 검사는 정지한 costmap 한 장에 대한 것이고 움직이는 물체의 앞날은 보지 않는다(RotationShim과 같다).
- 회전이 같은 방향으로 조금 더 이어진다. 남은 각이 작을 때(넘김 문턱보다 훨씬 안에서 넘긴 경우) 방향을 넘길 수 있고, 그것은 MPPI가 고친다. 문턱 0.3 · 최대 0.4 s는 사용자 제안 값이고 칸에서 바꾸지 않는다.
- 한 주기 회전 뒤에도 정착하므로(검토 2) 그런 넘김이 잦으면 구간 시간이 는다. 판정은 "`oe3` 구간 평균이 `G` 이하"로 본다(기준 문서).
- 예측 회전 속도는 모형 값이다. 실물에서 τ가 더 길면 정착이 길어진다(상한 0.4 s).
- 실물에 올리려면 `deploy.sh`와 실물 설정은 사용자 결정 뒤에 따로 한다.

## 10. 단위 시험 (gtest, `pode/pode_delay_comp/test/`)

| # | 시험 | 기대 |
|---|---|---|
| S1 | 정착 끔(기본), 회전 꼴 기록 + 빈틈 | 안쪽 명령을 그대로 돌려주고, 충돌 검사 없음, 요약 줄은 지금 형식, 정착 줄 없음 |
| S2 | 켬, 회전 꼴 기록(w 0.8) 뒤 빈틈 | 첫 반환이 v 0, w 0.7(= 0.8 − 2.0 × 0.05), 머리는 안쪽 명령 그대로, 안쪽은 불렸다. 음수 w도 대칭 |
| S3 | S2에 이어 정착 명령을 기록에 넣으며 부름 | 매 호출 2절 식(예측은 같은 기록의 DelayPredictor로 계산)과 같고, 예측 \|w\| < 0.3이 된 호출에서 안쪽 명령을 낸다. 그 뒤로는 그대로. 요약 줄 형식 |
| S4 | 예측 \|w\|가 내려오지 않음 | 0.4 s가 된 호출에서 안쪽 명령, timeouts 1, 정착 중에도 안쪽을 불렀다 |
| S5 | 빈틈 뒤지만 마지막 명령이 v ≠ 0(주기 놓침) | 정착 안 함 |
| S6 | 빈틈 없음(0.05 s 간격) · 회전 명령 한 번(빈틈 0.1 s) | 앞은 정착 안 함, 뒤는 예측 \|w\| ≥ 0.3이라 정착(검토 2) |
| S7 | 빈틈 + 회전 꼴이지만 예측 \|w\| < 0.3 | 정착 안 함, handoffs 1 settles 0 |
| S8 | 정착 켬 + 지연 보상 끔, 범위 밖 값 | configure에서 거절, 범위 끝은 받음 |
| S10 | pluginlib로 겹쳐 불러오기(정착 끔 · 켬) | configure · activate · cleanup이 된다 |
| R1 | 명령 경계(검토 4): 마지막 1.0 · 예측 0.4, 0.8 · 0.9, 부호 다름, 음수 | 0.3, 0.7, 0, −0.3. 예측 \|w\|를 넘지 않음 |
| R2 | 충돌 검사(검토 1): 검사 범위와 간격, 시작에서 걸림, 도중에 걸림 | 지금 yaw부터 5.1절 끝 yaw까지 0.05 rad 이하 간격. 걸리면 안쪽 명령, blocked 1, 시작에서 걸리면 settles 0 |
| R3 | 실제 costmap 발자국 비용 | LETHAL 벽에 걸친 자세는 254 이상, 빈 자리는 아래, costmap이 없으면 LETHAL |
| R4 | 정착 중 한 주기 반대 방향 재개입(검토 3) | 앞 정착을 버리고 새 넘김(handoffs 2), 명령 부호가 새 회전을 따른다 |
| R5 | reset 전 명령 · 낡은 명령(검토 5) | 정착 안 함. reset 뒤 새 회전 명령이면 정착 |
| P1 | `DelayPredictor::last` | 시각 순서로 가장 늦은 기록 |

## 11. 검토 반영 (Codex 설계 검토, 주 세션이 12-04에 전달)

| # | 지적 | 반영 |
|---|---|---|
| 1 | [확정] 정착 명령에 충돌 검사가 없다 | 5.1절. 시작 · 이어갈 때 남은 정착 회전을 발자국으로 검사하고, 걸리면 MPPI 명령을 그대로 낸다. 시험 R2 · R3 |
| 2 | [확정] 한 주기 회전 뒤 빠른 넘김을 빼면 예측 \|w\| ≥ 0.3인데도 MPPI에 맡긴다 | 빈틈 문턱을 0.125 → 0.075 s(1.5주기)로 내려 한 주기 회전 뒤도 넘김으로 본다. 정착은 예측 \|w\|로만 정한다(4절). 시험 S6 |
| 3 | [확정] 정착 중 짧은 재개입 뒤 이전 w_prev로 계속 명령할 수 있다 | 빈틈이 보이면 하던 정착을 버리고 기록의 마지막 명령으로 새로 본다(4절). 시험 R4 |
| 4 | [확정] 감속 3.2가 G의 각가속도 한계 2.0보다 크고, 첫 명령이 실제 회전을 더 가속할 수 있다 | 기본 2.0, 명령은 min(\|w_prev\|, \|w_pred\|)에서 줄인다(5절). 시험 R1 |
| 5 | [추측] reset 뒤에도 이전 goal의 명령으로 정착을 시작할 수 있다 | reset 시각보다 늦게 받은 명령, 0.2 s 안의 명령만 넘김으로 본다(4절). 시험 R5 |
