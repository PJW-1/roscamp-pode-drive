# MPPI v2 시뮬 기준: goal 앞 멈춤과 느린 회전 고치기 (2026-12-09, 판을 돌리기 전)

- 이 문서는 Gazebo 칸을 돌리기 전에 커밋한다. 결과를 본 뒤에는 2 ~ 5절(후보, 지표, 판정, 칸)을 바꾸지 않는다. 돌리는 도중에 실행 방법이 바뀌면 9절에 까닭과 함께 덧붙인다.
- 사용자 지시(12-09 밤, 원문 요지): MPPI v2 — goal 앞 멈춤과 느린 회전 고치기(밤샘). 한 번에 하나씩 바꾸고 앞 단계를 통과한 것 위에 다음 단계를 쌓는다. A1 회전 가속 2.0 → 3.2, A2 내다보는 단계 56 → 40 · 30(따로), A2' Path 계열 `threshold_to_consider` 0.25 → 0.10(A2와 따로), A3 A2 · A2'로 안 되면 DelayCompShim에 goal 15 cm 앞부터 RPP식 마무리로 넘기는 도착 단계(기본 끔), A4 고른 설정으로 장애물 장면 안전 확인. 장면 `oe3` · `e3_box`. 판정: 10 s 멈춤 0, 성공 20/20, 접촉 0, 지나침 · 제자리 회전 시간은 RPP 이하. Gazebo 하나, 메모리 안전장치, 실시간(RTF 1). 배포 · Drive · Jira 손대지 않음. 실물 2차 판은 다음 주(12-14 ~ 15)라 오늘은 시뮬까지.
- 이 세션에 더한 사용자 말: 학원 PC에서 돌리고, 다른 창에 Gazebo를 최대한 양보한다(6절).
- 브랜치 `exp/mppi-v2-2026-12-09`. main에 합치지 않는다. 실물 · 배포는 범위 밖이다.

## 0. 왜 이 단계인가 (`docs/시험_단계_안내.md` 2절 6번)

- **Gazebo**: 바꾸는 것이 MPPI · RotationShim의 주행(회전 응답, goal 앞 명령, 몸과 기둥 사이 거리)이라 Nav2 · 라이다 · 몸 접촉이 결과를 바꾼다. 헤드리스(가짜 로봇)는 Nav2 controller를 돌리지 않는다.
- **짧은 장면**: 문제 구간(출고대 ↔ E-3, E-3 옆 기둥 상자)만 재현하는 `oe3` · `e3_box`를 쓴다. 주문 8건 게임은 쓰지 않는다.
- **실시간**: 컨트롤러 비교라 RTF > 1을 쓰지 않는다(안내 2절 5번). 구간의 실시간 비가 0.9 미만이면 버린다(5절).
- **판 수**: 컨트롤러 선택에 쓰는 판이라 칸마다 10판이다(안내 2절 3번). 여기서 칸은 controller × 장면 × 방향이고, 장면마다 20구간(방향마다 10)이 된다.
- A3의 코드는 먼저 단위 시험(gtest)으로 확인한 뒤 Gazebo에 올린다(안내 1절 순서).

## 1. 바탕과 바탕을 고른 까닭

- 바탕 설정은 사용자가 말한 TT-74 실물 묶음의 G다: L1(500 × 56, 0.05 s) + TimingShim + DelayCompShim(지연 보상 켬) + 넘김 정착 v3, RotationShim 안. 시뮬 controller 이름은 `FollowPathMPPI_G_settle`이다(`tools/nav_bench/mppi_tune.py` `G+settle`).
- 묶음 브랜치(`exp/mppi-tt74-real-bundle-2026-12-05`, 그 고침 `fix/tt74-bundle-2026-12-06` `0f9d82c9`)에는 시뮬 응답 노드(`cmd_response`) · 각가속도 한계 · odom 30 Hz 인자와 칸 도구(`tune_cell.sh` · `mppi_tune.py` · 장면 파일)가 없다. 그래서 그 도구가 모두 있는 정착 v3 브랜치(`exp/mppi-settle-v3-2026-12-04` `849f1ce3`)에서 이 브랜치를 땄다.
  - [확정] 두 브랜치의 `pode/pode_delay_comp` · `pode/pode_timing_shim`은 같다(`git diff` 비어 있음).
  - [확정] 묶음의 실물 정착 덧씌우기(`pode_nav_params.with_mppi_g_settle`)는 `delay_comp_settle_enabled: true` 하나만 켜고, 나머지 정착 값은 기본값이다. 시뮬 `G+settle`과 같다(묶음 주석에도 "시뮬 G_settle과 같다").
  - 묶음의 regen 스위치는 기본 꺼짐이고 이 칸들도 끈다(`regenerate_noises: false`).
- 실물 2차 판에 쓰려면 고른 값(A1 · A2 · A2')과 A3 코드를 묶음 쪽으로 옮겨야 한다. 이 문서의 범위 밖이다.

## 2. 후보 (한 번에 하나, 앞 단계 위에 쌓음)

| 단계 | id(`mppi_tune.py`) | 바꾸는 것 | 노리는 것 |
|---|---|---|---|
| 바탕 | `G+settle` → `FollowPathMPPI_G_settle` | 없음 | 기준선 |
| A1 | `+A1` | RotationShim `max_angular_accel` 2.0 → 3.2(RPP `FollowPathGoal`과 같음) | 제자리 회전 시간 |
| A2 | `+A2_40`, `+A2_30`(따로) | MPPI `time_steps` 56 → 40(2.0 s), 30(1.5 s) | 가설 a: goal 너머 비용 때문의 goal 앞 멈춤 |
| A2' | `+A2p` | `PathAlignCritic` · `PathAngleCritic`의 `threshold_to_consider` 0.25 → 0.10 | 가설 b: goal 앞 25 cm "빈 띠" |
| A3 | `+A3` | DelayCompShim 도착 단계 켬(8절 설계, 기본 끔) | goal 앞 멈춤을 구조로 없앰 |
| A4 | 고른 설정 | 바꾸지 않음 | 장애물 장면 안전 |

- **A2' 해석:** 사용자 말은 "Path 계열 critic의 `threshold_to_consider` 0.25 → 0.10"이다. 지금 값이 0.25인 Path 계열은 `PathAlignCritic` · `PathAngleCritic` 둘이다. `PathFollowCritic`은 0.5라 바꾸지 않는다. `PreferForwardCritic`(0.25)은 Path 계열이 아니라 바꾸지 않는다.
- 각 후보가 바탕과 다른 키가 표의 값뿐인 것은 `tools/test/test_mppi_tune.py` `test_v2_candidates_change_only_their_values_over_g_settle`로 확인한다.
- **쌓는 규칙(돌리기 전 고정):**
  1. **A1 채택:** 같은 칸의 바탕과 견주어, 두 장면 모두에서 ① 제자리 회전 시간 평균(3절)이 바탕보다 작고 ② 성공 · 10 s 멈춤 · 접촉의 구간 수가 바탕보다 나쁘지 않으면(성공은 같거나 많고, 멈춤 · 접촉은 같거나 적음) A1을 채택한다. 아니면 바탕을 그대로 둔다. 이 뒤의 "지금 바탕"은 채택한 쪽이다.
  2. **A2 · A2':** 지금 바탕 위에 `A2_40` · `A2_30` · `A2p`를 따로 하나씩 겹쳐 한 칸에서 번갈아 돈다. 4절 통과(①~④ 모두)인 후보가 있으면, 그 가운데 두 장면 40구간의 구간 시간 평균이 가장 작은 것을 고른다.
  3. **A3:** A2 · A2' 셋 가운데 4절 ①(성공) · ②(10 s 멈춤 0) · ③(접촉 0)을 모두 채운 후보가 하나도 없을 때만 돈다. 지금 바탕(A1 채택 여부를 따른 것) 위에 `A3`를 겹친다. 4절 통과면 고른다.
  4. A2 · A2' 가운데 ①~③을 채운 후보가 있는데 ④만 못 채우면 A3를 돌지 않는다(A3는 멈춤을 노리는 고침이다). 이때 통과 후보는 없다.
  5. **A4:** 2 · 3번에서 고른 후보가 있을 때만 그 후보로 돈다. 없으면 돌지 않고 "통과 후보 없음"으로 적는다.

## 3. 지표 (돌리기 전 고정)

자료는 bench 구간 기록(`legs/*.json`)과 칸 bag이다. 자세는 `sim/truth`(참값), 명령은 `/pode1/cmd_vel`, 계산 시간은 `<controller>/compute_ms`다.

- **성공 · 접촉 · 10 s 멈춤:** 정착 v3 칸과 같은 도구 · 정의다(`tools/nav_bench/metrics.py` `leg_metrics`).
  - 성공: Nav2 SUCCEEDED이고 끝 거리 ≤ 0.10 m.
  - 접촉: 몸 최소 거리 `body_min_m` ≤ 0.005 m인 구간.
  - 10 s 멈춤: BLOCKED 사건이 있거나 goal 밖 멈춤 `stall_far_s`가 10 s를 넘는 구간.
- **제자리 회전 시간(s/구간):** `metrics.time_split`의 `turn_s`(선속도 명령 \|v\| < 0.005이고 \|w\| ≥ 장면의 `turn_wz`(0.3 rad/s)인 명령이 이어진 시간). controller에 상관없이 같은 정의라 RPP와 견줄 수 있다. 장면마다 20구간 평균.
- **지나침(°):** A4 도구 `results/2026-12-02/mppi_pi4_real/analysis/handoff_classify.py`를 controller마다 구간 창으로 칸 bag에 돌린 `overshoot_size`(넘김 뒤 1.5 s 안에 경로 각 오차가 처음 부호의 반대쪽으로 간 최대 크기)를 도로. **RPP에도 같은 도구를 돌린다**(넘김 = v == 0, w != 0 명령 조각 뒤 첫 v != 0 명령이라 RPP의 제자리 회전 뒤에도 생긴다). 장면마다 그 controller의 모든 넘김 평균. 넘김이 하나도 없으면 그 장면의 지나침 평균은 0으로 둔다.
- 숫자로만 적는 것(판정 밖): 구간 시간(방향별 평균 ± SE), 재개입 시간(정착 v3 3절 정의), 넘길 때 \|odom w\|, 지나침 비율, 정착 요약 줄, `stop_s`, compute p50 · p95 · 최대 · 50 ms 초과, 주기 놓침, 10 s 멈춤 자리(`settle_extra.py`, E-3 목표 앞 표시).

## 4. 판정 (후보마다, 돌리기 전 고정, 허용 오차 없음)

비교 RPP는 **같은 칸에서 번갈아 돈 `FollowPathGoal`**이다. 장면마다(`oe3` · `e3_box` 따로) 아래를 모두 채우면 **통과**다.

1. 성공 20/20.
2. 10 s 멈춤 구간 0.
3. 접촉 구간 0.
4. 지나침 평균(°) ≤ 같은 칸 RPP의 지나침 평균, 그리고 제자리 회전 시간 평균 ≤ 같은 칸 RPP의 평균.

- **미달:** 하나라도 못 채운다. 어느 항목, 어느 장면인지 적는다. 본 실패(실패 구간 · 멈춤 · 접촉)는 값을 모르는 구간이 있어도 미달이다.
- **판정 못 함:** 본 실패가 없는데 구간이 모자라거나(controller마다 방향마다 10판), 몸 거리 · 시간을 모르는 구간이 있거나, 칸이 유효하지 않을 때(5절).
- 통과는 "실물용 합격"이 아니다. 실물 2차 판(12-14 ~ 15)에 올릴지는 사용자가 정한다.
- **A4 판정:** 고른 후보로 `c_moving` · `e_corridor`(`tools/nav_bench/scenarios.yaml`) · `f_cart`(`docs/mppi_light_2026-11-27/gz_demo.yaml`) 각 10판, **접촉 0이면 통과**. 성공 · 10 s 멈춤 · 구간 시간은 숫자로 적는다. RPP는 돌지 않는다(12-02 기록: 세 장면 모두 접촉 0).

## 5. 칸 (돌리기 전 고정)

| 칸 | 장면 | controller (칸 안에서 번갈아, 각 10판) | 구간 수 |
|---|---|---|---|
| `V1_oe3` · `V1_e3box` | `oe3` · `e3_box` 두 방향 | `FollowPathGoal`, `FollowPathMPPI_G_settle`, `FollowPathMPPI_G_settle_A1` | 장면마다 60 |
| `V2_oe3` · `V2_e3box` | 같음 | `FollowPathGoal`, 지금 바탕 + `A2_40` · `A2_30` · `A2p` | 장면마다 80 |
| `V3_oe3` · `V3_e3box` | 같음 | `FollowPathGoal`, 지금 바탕 + `A3` | 장면마다 40 |
| `V4_c_moving` · `V4_e_corridor` · `V4_f_cart` | 각 장면 | 고른 후보 | 각 10 |

- 장면 파일: `docs/mppi_sim_tune_2026-12-02/oe3.yaml` · `e3_box.yaml`. 덮어쓰기 파일은 단계마다 `mppi_tune.py`로 만든 `sim/fleet_gz_sim/nav_overrides/mppi_v2_<단계>.yaml`이고, 그 단계 칸을 돌리기 전에 커밋한다.
- 실행 조건은 정착 v3 칸과 같다: 응답 노드 D1(`v_delay=0.03,v_tau=0.065,w_delay=0.03,w_tau=0.072`), 각가속도 한계 20, `ODOM_HZ=30`, 라이다 잡음 0.003, `mppi_auto:=false`, headless, bag 토픽 정규식(`run_settle.sh`와 같음).
- PC: 학원 PC(Linux), 도메인 88, localhost(`academy_1207_pm/simenv.sh 88`). 빌드 `~/gg_build/mppi-v2/install`. 원자료 `~/gz_runs/mppi_v2_2026-12-09/`(git에 넣지 않음).
- **실시간 비:** 구간의 실시간 비가 0.9 미만인 판(controller, 판 번호)은 버리고, 같은 조건의 보충 칸(`<칸>_r1`)에서 모자란 판만큼 붙인다(`a4_analyze.merge_cell` 규칙). 버린 판의 수와 까닭을 적는다.
- **칸이 유효한 조건:** bag의 odom 머리 시각 간격 가운데값이 0.03 ~ 0.04 s. 지연 보상 controller(바탕과 모든 후보)는 지연 보상 요약 줄의 `predicted` ≥ `calls`의 90 %, `unknown_cmd` ≤ `calls`의 5 %(`g_valid.py`). 정착 요약 줄이 있고 `handoffs` > 0, `settles` > 0. A3 후보는 도착 단계 요약 줄이 있고 도착 단계에 들어간 주기 > 0. 요약 줄이 있어야 할 때 없으면 "모름"이고 유효로 치지 않는다.
- **조기 종료:** 칸 안의 모든 controller가 각자 앞 3판(구간 3개)을 모두 같은 실패(같은 Nav2 상태, SUCCEEDED 아님)로 끝내면 칸을 멈춘다(설정이 먹지 않은 것으로 본다). 같은 칸이 두 번 이렇게 멈추면 그 단계는 멈추고 기록한다.
- **같은 실패 두 번:** A2 · A2'가 모두 10 s 멈춤(4절 2번)으로 못 채우고 A3도 같은 항목으로 못 채우면 v2를 멈추고 기록한다. 칸이 환경 문제(Nav2가 안 뜸, 메모리 안전장치 멈춤, 실시간 비 모자람)로 두 번 같은 꼴로 실패해도 멈춘다.
- 예상 시간 [추측]: 12-04 정착 v3 칸은 60구간에 17분이었다. V1 칸 둘 약 36분, V2 둘 약 48분, V3 둘 약 24분, V4 셋 약 20분에 Gazebo 띄우기와 양보 대기가 더해진다.

## 6. Gazebo 양보와 메모리 안전장치

- 이 작업이 오늘 가장 긴 Gazebo 일이라, 다른 창이 Gazebo를 쓰려 하면 먼저 쓰게 한다. 칸 실행은 `results/2026-12-09/mppi_v2/scripts/v2_chain.sh`가 한다.
  - 칸을 시작하기 전에 이 사슬 밖의 `gz sim`이 돌고 있으면 끝날 때까지 기다리고, 끝난 뒤에도 300 s 동안 다른 `gz sim`이 다시 뜨지 않아야 시작한다(같은 창이 판을 이어서 돌 수 있게).
  - 잠금 파일 두 개(`~/ros2camp/.heavy_run.lock`, `~/ros2camp/academy_1207_pm/gz.lock`)를 **기다리지 않는 방식**(`flock -n`)으로 둘 다 잡을 수 있을 때만 시작한다. 하나라도 남이 쥐고 있으면 놓고 60 s 뒤 다시 본다. 칸이 끝나면 놓고 120 s 쉰 뒤 다음 칸을 본다.
  - 칸 하나는 Gazebo 한 번(장면 하나)이다. 칸 도중에는 남에게 넘기지 않는다(판이 섞이지 않게).
- 메모리 안전장치: 12-07 `gz_guard.sh`(`origin/docs/home-weekend-2026-12-06`의 `results/2026-12-07/gz_guard/gz_guard.sh`)를 그대로 가져와 쓴다. Linux라 Windows 여유 메모리는 읽지 못해 건너뛴다(스크립트의 원래 동작).
  - 칸 전: `MemAvailable` ≥ 4500 MB가 아니면 60 s씩 10번까지 기다리고, 그래도 모자라면 사슬을 멈춘다.
  - 칸 중: 15 s마다 `MemAvailable` < 1500 MB이면 그 칸의 프로세스를 끈다. 이렇게 멈춘 것이 두 번이면 사슬을 멈춘다.
  - 칸 뒤: 이 사슬 표지(`GZ_CHAIN`)를 가진 프로세스만 정리한다. 남의 프로세스는 적기만 한다.
- 칸마다 `precheck.sh 88` 출력(실물 토픽이 보이면 멈춤), `free -m`, GPU 이름 · 드라이버, 렌더링 환경 변수를 칸 로그에 남긴다.

## 7. 파일

- 칸 실행: `results/2026-12-09/mppi_v2/scripts/v2_chain.sh`(칸 목록 파일을 받는다), 메모리 안전장치 `gz_guard.sh`.
- 판정: `results/2026-12-09/mppi_v2/scripts/v2_analyze.py`(4절 · 2절 쌓는 규칙을 그대로 셈)와 시험. 첫 판정 전에 커밋한다.
- 후보 파일: `tools/nav_bench/mppi_tune.py`, `sim/fleet_gz_sim/nav_overrides/mppi_v2_<단계>.yaml`.
- 결과: `results/2026-12-09/mppi_v2/README.md`(단계별 합불, 통과 후보 하나).

## 8. A3 도착 단계 설계 (돌리기 전 고정, 코드는 기본 끔)

- 자리: `pode/pode_delay_comp` DelayCompShim. 파라미터 접두 `delay_comp_arrive_`.
  - `enabled`(기본 false), `dist_m` 0.15, `min_v` 0.08, `scale_dist_m` 0.10, `rotate_min_angle` 0.7, `rotate_w` 1.0, `max_angular_accel` 3.2, `check_s` 0.5. `min_v` · `scale_dist_m` · `rotate_min_angle` · `rotate_w` · `max_angular_accel`은 RPP `FollowPathGoal` 값과 같다.
- 들어가는 조건: 켜져 있고, 받은 경로 끝점(goal)까지 xy 거리 d ≤ `dist_m`이고, 정착 중이 아닐 때. 정착이 먼저다.
- 명령(RPP식 마무리, 지연 보상으로 앞당긴 자세 기준):
  - α = 로봇 방향과 goal 쪽 방향의 차이.
  - \|α\| > `rotate_min_angle`이면 제자리 회전: v = 0, w = sign(α) · `rotate_w`.
  - 아니면 v = clamp(vx_max · d / `scale_dist_m`, `min_v`, vx_max), w = v · 2 sin(α) / d(goal을 내다보는 점으로 둔 pure pursuit), \|w\| ≤ wz_max.
  - w의 변화는 주기마다 `max_angular_accel` · dt 안으로 자른다.
  - goal xy 허용 오차 안에 들어오면 RotationShim의 goal 방향 회전이 이어받는다(바깥 RotationShim 동작, 바꾸지 않음).
- 안전: 이 명령을 `check_s` 동안 굴린 자리들을 costmap 발자국으로 검사한다(정착의 충돌 검사와 같은 함수). 막히면 이 주기에는 도착 명령을 쓰지 않고 MPPI 출력을 그대로 낸다. 안전 검사를 풀지 않는다.
- MPPI는 매 주기 그대로 부르고, 도착 명령을 쓴 주기에는 그 출력을 버린다(다시 MPPI로 돌아갈 때 제어열이 이어지게).
- 요약 줄(deactivate 때, 정착 요약 줄처럼): 도착 단계에 들어간 수, 도착 명령 주기, 제자리 회전 주기, 막혀서 MPPI로 넘긴 주기.
- 시험: 끄면 출력이 바뀌지 않는다, 0.15 m 밖이면 MPPI 출력, 안이면 도착 명령, α가 크면 제자리 회전, 막히면 MPPI 출력, 정착 중이면 정착이 먼저, 회전 가속 자르기.

## 9. 덧붙임 (돌리는 도중에 실행 방법이 바뀌면 여기에 적는다)

- (없음)
