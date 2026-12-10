# MPPI 넘김 정착 v3(`G_settle_v3`) 시뮬 칸 기준 (2026-12-04, 칸을 돌리기 전)

- 이 문서는 Gazebo 칸을 돌리기 전에 커밋한다. 결과를 본 뒤에는 3 · 4 · 5 · 9절(지표 정의, 판정, 칸, 숫자로만 적는 것)을 바꾸지 않는다. 돌리는 도중에 실행 방법이 달라지면 8절에 까닭과 함께 덧붙인다.
- **사용자 지시(12-04 14시):** 감속 정의를 명령 w 기준으로 되돌린 v3(설계 `docs/mppi_settle_design_2026-12-04.md` 5 · 14절)를 v2 기준 `docs/mppi_settle_criteria_2026-12-04.md`와 같은 문구로 판정한다. 대상만 `G_settle_v3`다. 칸 `ST_oe3` · `ST_e3box`, 비교 `G_settle_v3` · `G` · RPP를 이 PC(학원)에서 셋 다 새로 돈다.
- 브랜치 `exp/mppi-settle-v3-2026-12-04`(바탕 `exp/mppi-settle-2026-12-04` `eb6b6da3`). main에 합치지 않는다. 실물 · 배포는 이 문서의 범위 밖이다.
- `G_settle_v3`는 controller 블록 `FollowPathMPPI_G_settle`(설정 파일 `sim/fleet_gz_sim/nav_overrides/mppi_settle.yaml`, 바꾸지 않음)을 이 브랜치 v3 코드로 빌드한 설치본(`~/gg_build/settle-v3`)에서 돈 것이다. 아래 1 ~ 7절의 `G_settle_v3`는 그 뜻이다.
- v2 기준과 문구가 다른 곳은 실행 조건뿐이다(5절 아래 "이 칸의 실행 조건"). 판정 규칙 · 지표 · 칸 구성 · 판 수는 같다. 9절은 사용자 지시 5번의 숫자(판정 밖)를 돌리기 전에 정의한 것이다.

## 1. 왜 하나

- [확정] 12-03 실물에서 RotationShim이 넘길 때 아직 빠르게 돌고 있었고 관성으로 방향이 지나갔다. 넘길 때 \|odom w\| ≥ 0.4 rad/s면 지나침이 컸다(A4 · 0b-5).
- [확정] RotationShim을 뺀 `G_noshim`은 시뮬 미달이었다(`results/2026-12-03/mppi_noshim/README.md`, `origin/exp/mppi-noshim-2026-12-03`).
- 그래서 `G`에 넘김 정착만 켠 `G_settle_v3`이 `G`보다 재개입이 줄고 느려지지 않는지 본다.

## 2. 후보

| controller | 사슬 | 뜻 |
|---|---|---|
| `FollowPathMPPI_G_settle`(이 칸에서 `G_settle_v3`) | RotationShim → TimingShim → DelayCompShim(지연 보상 켬, **정착 켬, v3 명령 기준 감속**) → MPPI L1 | 시험 후보 |
| `FollowPathMPPI_G` | RotationShim → TimingShim → DelayCompShim(지연 보상 켬, 정착 끔) → MPPI L1 | 0b-7 `G`와 같은 블록. 같은 칸에서 다시 돈다 |
| `FollowPathGoal` | RPP | 같은 칸에서 다시 돈다 |

- 설정 파일은 `sim/fleet_gz_sim/nav_overrides/mppi_settle.yaml`이다. `tools/nav_bench/mppi_tune.py`가 `G G+settle`로 만든다(후보 `settle`은 G 위에 겹치는 변형이고, controller 이름은 `FollowPathMPPI_G_settle`이 된다). 기존 `mppi_0b6.yaml`은 바꾸지 않는다.
- `G_settle_v3`은 `G`에 `delay_comp_settle_enabled: true`만 더한 것이다. 정착 값은 설계 6절 기본값(문턱 0.3 rad/s, 최대 0.4 s, 감속 2.0 rad/s², 빈틈 0.075 s)을 쓴다. `G`와 다른 키가 그것 하나뿐인 것을 `tools/test/test_mppi_tune.py`로 확인한다.
- **G · RPP를 다시 도는 까닭(주 세션 결정):** 사용자 조건은 "밤 noshim 칸과 한 글자도 다르지 않으면 재사용"이다. 이 칸의 덮어쓰기 파일(`mppi_settle.yaml`)은 controller 목록과 블록이 밤 칸(`mppi_noshim.yaml`)과 다르고, 빌드도 이 브랜치의 새 DelayCompShim이다. 그래서 조건을 채우지 못한다. `G` · RPP를 `G_settle_v3`과 같은 칸에서 번갈아 돌고, 판정은 칸 안에서만 한다.

## 3. 지표 정의 (돌리기 전 고정)

자료는 bench 구간 기록(`legs/*.json`)과 칸 bag이다. 자세는 `sim/truth`(참값), 명령은 `/pode1/cmd_vel`, 계산 시간은 `<controller>/compute_ms`다. 도구는 `results/2026-12-04/mppi_settle/scripts/`의 `settle_metrics.py`(구간 지표)와 `settle_analyze.py`(칸 표 · 판정)다.

- **구간 시간 · 성공 · 접촉 · 10 s 멈춤:** 0b-7 · noshim 칸과 같은 도구 · 정의다(`tools/nav_bench/metrics.py` `leg_metrics`).
  - 성공: Nav2 SUCCEEDED이고 끝 거리 ≤ 0.10 m.
  - 접촉: 몸 최소 거리 `body_min_m` ≤ 0.005 m인 구간.
  - 10 s 넘는 멈춤: BLOCKED 사건이 있거나 goal 밖 멈춤 `stall_far_s`가 10 s를 넘는 구간.
- **명령 가르기:** `tools/nav_bench/shim_metrics.py` `label_cmds` 그대로(같은 controller의 `compute_ms`가 명령 15 ms 앞 ~ 5 ms 뒤에 있으면 `mppi`, 아니고 v == 0, w != 0이면 `rot`).
  - **정착 명령:** `mppi`로 갈린 명령 가운데 선속도가 정확히 0인 것이, `rot` 명령이나 다른 정착 명령 바로 뒤(0.15 s 안)에 이어질 때다. 정착 명령은 `rot`으로 바꿔 센다. 같은 규칙을 `G`에도 그대로 쓴다(`G`의 MPPI 명령이 정확히 0일 일은 사실상 없어 바뀌는 것이 없다 [추측], 숫자로 적는다).
- **재개입 시간(s/구간):** `shim_metrics.leg_shim`의 `mid_reint_cmd_s`(중간 경로 재개입 회전 명령 시간, 구간 첫 경로 · goal 5 cm 안 제외)와 같은 정의를, 위처럼 정착 명령을 `rot`으로 바꾼 명령열에 적용한 값이다. **정착을 기다린 시간이 재개입 시간에 들어간다**(정착이 재개입 시간을 숨기지 않게). 재개입 수는 그 조각 수다. `oe3`는 E-3로 가는 방향(`to_e3`)과 오는 방향(`to_oout`)을 따로도 적는다. `e3_box`도 두 구간을 따로 적는다.
- **기다린 시간:** 정착 명령이 이어진 토막마다 (토막 다음 첫 명령 시각 − 토막 첫 명령 시각). 구간마다 더한 s/구간, 토막 수, 토막당 평균 · 최대. 같은 칸 launch 로그의 정착 요약 줄(`delay_comp_settle <이름>:`)도 함께 적는다.
- **넘길 때 \|w\| · 넘긴 뒤 지나침:** A4 도구 `results/2026-12-02/mppi_pi4_real/analysis/handoff_classify.py`를 controller마다 쓴 구간 창으로 칸 bag에 돌린다(`results/2026-12-03/mppi_a4/sim/a4_analyze.py` `classify`와 같은 방법).
  - 넘김은 "v == 0, w != 0 명령 조각이 끝나고 v != 0 명령이 처음 나온 때"다. 정착 명령은 v == 0이므로 그 조각에 들어가고, `G_settle_v3`의 넘김은 MPPI 명령이 처음 나간 때가 된다.
  - 넘길 때 \|w\|: `w_odom_h`(넘김 시각의 odom w)의 평균 · 가운데값, \|w\| ≥ 0.4인 넘김의 비율. 명령 쪽 `w_cmd_h`도 적는다.
  - 넘긴 뒤 지나침(°): `overshoot_size`(넘김 뒤 1.5 s 안에 경로 각 e가 처음 부호의 반대쪽으로 간 최대 크기)를 도로. 평균 · 가운데값 · 최대, 그리고 A4 꼴 "지나침" 비율.
- **RPP 대비 시간:** 방향마다 성공 구간 시간 평균의 차이(후보 − RPP), Welch 표준오차, 비율(후보 / RPP).
- **주기 놓침:** 그 칸 launch 로그의 "Control loop missed its desired rate" 경고를 구간 벽시계 창으로 센다(`tools/nav_bench/tune_report.py` `cell_missed`). 실시간 비 0.9 이상 구간만 더해 구간당 수로 적는다.
- **compute:** 구간 안 `compute_ms`의 p50 · p95 · 최대, 50 ms 초과 수(PC 값, Pi 4 판정에 쓰지 않는다). RPP는 값이 없다.

## 4. 판정 (돌리기 전 고정, 허용 오차 없음)

대상은 `G_settle_v3` 하나다. 비교는 같은 칸에서 번갈아 돈 `G`와 한다.

- **통과:** 아래를 모두 채운다.
  1. `ST_oe3` 20구간과 `ST_e3box` 20구간이 모두 성공이다.
  2. 두 칸 모두 10 s 넘는 멈춤 구간이 0이다.
  3. 두 칸 모두 접촉 구간이 0이다.
  4. `ST_oe3`에서 재개입 시간(3절, 정착 시간 포함) 20구간 평균이 같은 칸 `G`의 평균보다 작다(같으면 못 채움).
  5. `ST_oe3`에서 구간 시간 평균(두 방향 20구간)이 같은 칸 `G`의 평균 이하다.
- **미달:** 하나라도 못 채운다. 어느 항목인지 적는다. 본 실패(실패 구간 · 멈춤 · 접촉 · 재개입 · 느림)는 값을 모르는 구간이 있어도 미달이다.
- **판정 못 함:** 본 실패가 없는데, 구간이 모자라거나(controller마다 방향마다 10판, 세 controller 모두, 두 칸 모두), 몸 거리 · 시간 · 재개입을 모르는 구간이 있거나, `G` 구간에 실패가 있어 4 · 5번을 견줄 수 없거나, 칸이 유효하지 않을 때(5절).
- 1번(성공 20/20)은 사용자 제안에 없던 항목이고 조이는 쪽이다(noshim 칸과 같다). 실패 구간이 있으면 5번의 평균을 견줄 수 없어서 더했다.
- 4번을 `ST_oe3`에서만 보는 것은 0b-7 3.2절 3번(재개입은 `oe3` 칸 20구간 평균, `e3_box`는 숫자로만)과 같게 한 것이다. `ST_e3box`의 재개입은 숫자로 적는다.
- 숫자로만 적고 판정에 쓰지 않는 것: 넘길 때 \|w\|, 넘긴 뒤 지나침(°)과 지나침 비율, 재개입 수 · 시간의 방향별 값(E-3 방향 따로), 기다린 시간, RPP 대비 시간, 주기 놓침, compute, `ST_e3box` 재개입, 방향별 Welch 차이(`G_settle_v3` − `G`).
- 통과는 "실물용 합격"이 아니다. 실물 판 후보로 올릴지는 사용자가 정한다.

## 5. 칸 (돌리기 전 고정)

| 칸 | 장면 | 장면 파일 | controller (각 10판, 칸 안에서 번갈아, 이 순서) | 구간 수 |
|---|---|---|---|---|
| `ST_smoke` | `oe3` 두 방향 1판 | `docs/mppi_sim_tune_2026-12-02/oe3.yaml` | `FollowPathMPPI_G_settle`, `FollowPathMPPI_G` | 4 (결과에 쓰지 않음) |
| `ST_oe3` | `oe3` 두 방향 | 같음 | `FollowPathGoal`, `FollowPathMPPI_G`, `FollowPathMPPI_G_settle` | 60 |
| `ST_e3box` | `e3_box` 두 구간 | `docs/mppi_sim_tune_2026-12-02/e3_box.yaml` | 같음 | 60 |

- 순서: 플러그인 확인 → `ST_smoke` → `ST_oe3` → `ST_e3box`. 도메인 하나에서 하나씩 돈다(도메인 · 잠금은 아래 "이 칸의 실행 조건"). 칸 사이에 75 s 쉰다.
- 그 밖의 조건은 0b-7 · noshim 칸과 같다: 응답 노드 D1(`v_delay=0.03,v_tau=0.065,w_delay=0.03,w_tau=0.072`), 각가속도 한계 20, `ODOM_HZ=30`, 라이다 잡음 0.003, `mppi_auto:=false`, headless, bag 토픽 정규식(noshim 칸과 같음).
- 연기 판 `ST_smoke`는 설정이 먹는지(아래 유효 조건)만 본다. 유효하지 않으면 다음 칸을 돌지 않는다.
- 실시간 비: 구간의 실시간 비가 0.9 미만인 판(controller, 판 번호)은 버리고, 같은 조건의 보충 칸(`<칸>_r1`)에서 모자란 판만큼 붙인다(`a4_analyze.merge_cell`과 같은 규칙). 보충 칸은 모자란 controller만, 모자란 판 수만큼 돈다. 버린 판의 수와 까닭을 적는다.
- **칸이 유효한 조건:** bag의 odom 머리 시각 간격 가운데값이 0.03~0.04 s다. `G` · `G_settle_v3`은 지연 보상 요약 줄의 `predicted` ≥ `calls`의 90 %, `unknown_cmd` ≤ `calls`의 5 %다(`results/2026-12-03/mppi_0b6/sim/g_valid.py`). `G_settle_v3`은 정착 요약 줄이 있고 `handoffs` > 0, `settles` > 0이다(정착이 정말 켜졌는지). `G`는 정착 요약 줄이 없다(정착이 꺼졌는지). 요약 줄이 있어야 할 때 없으면 "모름"이고 유효로 치지 않는다. 보충 칸에도 따로 적용한다.
- 예상 시간 [추측]: noshim `NS_oe3`(80구간)이 30 분 걸렸고, 0b-7 칸은 구간당 약 19 s였다. 60구간이면 칸마다 약 20 분, 연기 판 약 3 분, 칸 사이 쉼과 Gazebo 띄우기를 더해 모두 약 50 분이다. 보충 칸은 따로 든다.


### 이 칸의 실행 조건 (v2 기준 5절과 다른 곳)

- PC: 학원 PC(Linux, 12코어, WSL 아님). 그래서 `GALLIUM_DRIVER=d3d12`는 쓰지 않는다(`run_bench.sh`가 WSL에서만 켠다).
- 도메인 77(실물 판 도메인 6과 겹치지 않게). 잠금 `~/ros2camp/.heavy_run.lock`(`TUNE_LOCK`). 같은 PC에서 오늘 실물 판(관제 · RViz, 도메인 6)이 함께 돈다.
- 빌드 `~/gg_build/settle-v3`(이 브랜치, 돌리는 커밋을 `commits.txt`에 남긴다). 원자료 `~/gz_runs/mppi_settle_v3_2026-12-04/`.
- 실시간 비 0.9 미만 판은 버리고 보충 칸에서 붙이는 규칙은 v2 기준 5절과 같다(위 표 아래 "실시간 비").

## 6. 하지 않는 것

- 실물 판, 배포, 정착 값 다듬기(문턱 · 최대 길이 · 감속), critic 값, `e3_side` · `c_moving` · `f_cart` 장면.

## 7. 파일

- 칸 실행: `results/2026-12-04/mppi_settle/scripts/run_settle.sh`, 분석 실행: `post_settle.sh`.
- 플러그인 확인: `results/2026-12-04/mppi_settle/scripts/check_plugins.py`(noshim 브랜치의 것을 복사).
- 분석: `results/2026-12-04/mppi_settle/scripts/settle_metrics.py`, `settle_analyze.py`와 시험.
- 원자료(구간 json, bag, launch 로그)는 `~/gz_runs/mppi_settle_v3_2026-12-04/`에 두고 git에 넣지 않는다.


## 8. 덧붙임 (돌리는 도중에 실행 방법이 바뀌면 여기에 적는다)

- **14:34 첫 시작은 연기 판 도중에 멈췄다(결과 없음, 본 칸 시작 전).** v3 코드 검토(Codex)에서 충돌 검사가 예측 회전만 보아, 예측보다 크거나 반대 방향인 v3 명령의 회전을 덮지 못하는 결함이 나왔다. 검사 범위를 예측 w와 이번 명령 w 양쪽을 덮게 고쳤다(설계 5.1 · 14절). 정착 검사를 조이는 쪽이다. 고친 코드로 연기 판부터 다시 돈다. 첫 시작의 원자료는 `~/gz_runs/mppi_settle_v3_2026-12-04/aborted_1434/`에 옮겨 두고 쓰지 않는다. 판정 · 지표 · 칸은 그대로다.
- **14:41 두 번째 시작도 연기 판 도중에 멈췄다(결과 없음).** 고침 재검토(Codex)에서, 예측과 명령이 반대 방향이면 양 끝 사이를 고르게 나눠 검사하느라 지금 yaw가 검사 점에서 빠질 수 있다는 결함이 나왔다(지연 구간 0인 주기). 지금 yaw에서 음 · 양 방향으로 따로 돌려 보게 고쳤다. 조이는 쪽이다. 원자료는 `aborted_1441/`에 옮겨 두고 쓰지 않는다. 판정 · 지표 · 칸은 그대로다.
- **14:45 세 번째 시작(코드 `d6f1a0a9`)으로 판정한다.** 연기 판 유효(14:47).

## 9. 숫자로만 적는 것 (사용자 지시 5번, 판정 밖, 돌리기 전 정의)

- **시간 초과 비율:** `G_settle_v3` 정착 요약 줄의 `timeouts / settles`(칸마다, 두 칸 합). v2 README 8절과 같은 셈이다.
- **넘길 때 \|odom w\|, 넘긴 뒤 지나침(평균 · 가운데 · 최대), 재개입:** 3절 정의 그대로(`settle_analyze.py` 표).
- **실제 감속(bag의 odom):** `G_settle_v3`의 정착 토막(3절 "기다린 시간"의 토막)마다, 칸 bag의 `/pode1/odom` twist.angular.z로
  (\|w\|(토막 첫 정착 명령 시각) − \|w\|(토막 다음 첫 명령 시각)) / (두 시각의 차)를 낸다. \|w\|(t)는 t 바로 앞(같은 시각 포함) odom 표본이고, 시각은 bag 수신 시각이다(구간 기록의 명령 시각 · `handoff_classify.py`와 같은 시계).
  토막 길이가 0.1 s 미만이거나 [첫 정착 명령 시각, 다음 첫 명령 시각] 창 안에 odom 표본이 2개 미만이면 그 토막은 빼고 수를 적는다. 칸마다 평균 · 가운데값 · 토막 수.
  v2 README 8절의 "예측 w 변화율"(요약 줄의 시작 · 끝 \|w\| 평균으로 낸 값)도 같은 식으로 함께 적는다.
- **10 s 멈춤 위치:** 4절 2번에 걸린 구간마다 멈춘 자리(goal 밖 멈춤 창의 가운데 시각 참값 x, y)와 goal까지 거리를 적는다.
  그 구간이 `to_e3`(goal E-3)이고 멈춘 자리가 goal에서 0.30 m 안이면 "E-3 목표 앞"으로 따로 표시한다. goal 밖 멈춤 창이 없고 BLOCKED만 있으면 첫 BLOCKED 창(`metrics.blocked_events`와 같은 규칙) 가운데 시각의 참값을 쓴다. 도구는 `results/2026-12-04/mppi_settle/scripts/settle_extra.py`다.
