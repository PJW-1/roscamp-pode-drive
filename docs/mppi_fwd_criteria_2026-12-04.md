# MPPI 후진 금지(`G_fwd`) 시뮬 칸 기준 (2026-12-04, 칸을 돌리기 전)

- 이 문서는 Gazebo 칸을 돌리기 전에 커밋한다. **결과를 본 뒤에는 3 · 4 · 5 · 6절(지표 정의, 판정, 칸, 느슨해진 기준)을 바꾸지 않는다.** 돌리는 도중에 실행 방법이 달라지면 9절에 까닭과 함께 덧붙인다.
- 본보기: `docs/mppi_settle_criteria_2026-12-04.md`(정착 칸, 장면 · 판정 형식), `docs/mppi_0b6_time_rule_2026-12-03.md` 3.2 · 5.3절(재개입 · 10 s 멈춤 · 2 SE 규칙).
- 브랜치 `exp/mppi-fwd-2026-12-04`(바탕 `exp/mppi-settle-2026-12-04` `eb6b6da3`). main에 합치지 않는다. 실물 · 배포는 이 문서의 범위 밖이다. 기본 경로와 실물 기본 controller(RPP)는 바꾸지 않는다.

## 1. 왜 하나

- [확정] RotationShim을 뺀 `G_noshim`은 움직일 때 명령의 56~57 %가 후진이었다(시간 가중, 10 s 넘는 멈춤 뺌: `NS_oe3` 0.570, `NS_e3box` 0.557. `origin/exp/mppi-noshim-2026-12-03`의 `results/2026-12-03/mppi_noshim/sim/reverse_time_weighted.json`).
- [확정] 12-03 실물 장애물 옆 멈칫에서 후진 명령 11개 가운데 7개는 앞뒤 0.03 s 안에 `compute_ms`가 있었다 [추측 강함: MPPI 쪽 명령]. 크기가 `vx_min` −0.05 근처였다(`origin/feat/obstacle-footprint-2026-12-04`의 `results/2026-12-04/obstacle_footprint/real_bag_1203/README.md` E1 (3)).
- 그래서 `G`에서 `vx_min`만 0으로 바꾼 `G_fwd`가 `G`보다 나빠지지 않는지(성공 · 멈춤 · 접촉 · 재개입 · 시간) 본다.
- [확정] 같은 칸 noshim 결과에서 RotationShim이 있는 `G`의 후진 비율은 시간 가중(멈춤 안 뺌) 0.000(oe3) · 0.003(e3_box), 멈춤을 빼면 두 칸 모두 0.000이었다. [추측] 그래서 이 두 장면에서는 `G_fwd`와 `G`의 차이가 작을 것이고, 이 칸은 "후진을 막아도 나빠지지 않는가"를 보는 칸이다. 실물 장애물 옆 멈칫이 줄어드는지는 이 칸으로 알 수 없다.

## 2. 후보

| controller | 사슬 | 뜻 |
|---|---|---|
| `FollowPathMPPI_G_fwd` | RotationShim → TimingShim → DelayCompShim(지연 보상 켬, 정착 끔) → MPPI L1, **`vx_min` 0.0** | 시험 후보 |
| `FollowPathMPPI_G` | 같은 사슬, `vx_min` −0.05 | 0b-7 · 정착 칸 `G`와 같은 블록. 같은 칸에서 다시 돈다 |
| `FollowPathGoal` | RPP | 같은 칸에서 다시 돈다(판정에 쓰지 않음) |

- 설정 파일은 `sim/fleet_gz_sim/nav_overrides/mppi_fwd.yaml`이다. `tools/nav_bench/mppi_tune.py`가 `G G+fwd`로 만든다(후보 `fwd` = `{"vx_min": 0.0}`, G 위에 겹치는 변형). 기존 `mppi_0b6.yaml` · `mppi_settle.yaml`은 바꾸지 않는다.
- `tools/test/test_mppi_tune.py`의 시험으로 확인한다: 커밋된 파일에서 `G_fwd`와 `G`가 다른 키는 `vx_min` 하나뿐이고(−0.05 → 0.0), 파일은 도구가 만든 것과 같고, 이 파일의 `G` 블록은 `mppi_0b6.yaml` · `mppi_settle.yaml`의 `G` 블록과 같다.
- 정착 칸과 다른 PC(이 칸은 학원 PC, 리눅스; 정착 칸은 집 PC, WSL)이고 빌드도 다르다. 그래서 정착 칸의 `G` · RPP 숫자를 쓰지 않고, 판정은 이 칸 안에서만 한다.

## 3. 지표 정의 (돌리기 전 고정)

자료는 bench 구간 기록(`legs/*.json`)과 칸 bag이다. 자세는 `sim/truth`(참값), 명령은 `/pode1/cmd_vel`, 계산 시간은 `<controller>/compute_ms`다. 도구는 `results/2026-12-04/mppi_fwd/scripts/`의 `fwd_metrics.py`(후진 비율)와 `fwd_analyze.py`(칸 표 · 판정)이고, 나머지 구간 지표는 정착 칸 도구(`results/2026-12-04/mppi_settle/scripts/settle_analyze.py` · `settle_metrics.py`)를 그대로 부른다.

- **구간 시간 · 성공 · 접촉 · 10 s 멈춤:** 정착 칸 3절과 같다(`tools/nav_bench/metrics.py` `leg_metrics`).
  - 성공: Nav2 SUCCEEDED이고 끝 거리 ≤ 0.10 m.
  - 접촉: 몸 최소 거리 `body_min_m` ≤ 0.005 m인 구간.
  - 10 s 넘는 멈춤: BLOCKED 사건이 있거나 goal 밖 멈춤 `stall_far_s`가 10 s를 넘는 구간.
- **재개입 시간(s/구간):** 정착 칸 3절 정의 그대로(`settle_metrics.leg_settle`의 `reint_s`: `shim_metrics`의 `mid_reint_cmd_s`와 같은 정의, 중간 경로 뒤 RotationShim 회전 명령 시간. 명령 기록이 없으면 모름, 경로 기록이 없으면 모름). 정착이 꺼진 칸이므로 "정착 명령"은 MPPI가 RotationShim 회전 바로 뒤에 선속도 정확히 0을 낼 때만 생기고, 그 수를 숫자로 적는다(`settle_cmd_n`). 재개입 수는 그 조각 수다. 방향(`to_e3` · `to_oout`)별로도 적는다.
- **움직일 때 후진 비율:** noshim 칸 `scripts/reverse_time_weighted.py`의 "시간 가중(기준 멈춤 뺌)"과 같은 정의다.
  - 후진 명령: `linear.x` < −0.005.
  - 무게: 명령이 다음 명령까지 유지된 시간(0.2 s 상한, 구간 끝에서 자름).
  - 멈춤 뺌: 참값 위치가 한 점에서 0.05 m 안에 10 s 이상 머문 구간(겹치면 이음)과 겹친 몫을 뺀다.
  - controller마다 쓴 구간의 무게를 모두 더한 뒤 나눈다. 멈춤을 빼지 않은 시간 가중 비율과 후진 명령 수 / 명령 수도 함께 적는다.
  - noshim과 다른 점: 명령을 칸 bag 대신 구간 기록의 `cmd`(bench_node가 같은 `/pode1/cmd_vel`을 받은 것, 구간 기록 시계)에서 읽는다.
- **넘길 때 \|w\| · 넘긴 뒤 지나침:** 정착 칸 3절과 같은 도구(`a4_analyze.classify` → `handoff_classify.py`).
- **RPP 대비 시간:** 방향마다 성공 구간 시간 평균의 차이(후보 − RPP), Welch 표준오차, 비율.
- **주기 놓침 · compute:** 정착 칸 3절과 같다(PC 값, Pi 4 판정에 쓰지 않는다).

## 4. 판정 (돌리기 전 고정)

대상은 `G_fwd` 하나다. 비교는 같은 칸에서 번갈아 돈 `G`와 한다. "2 SE"는 구간 단위 Welch 표준오차의 2배다(`tools/nav_bench/tune_pick.py` `welch`).

- **통과:** 아래를 모두 채운다.
  1. `FW_oe3` 20구간과 `FW_e3box` 20구간이 모두 성공이다.
  2. 두 칸 모두 10 s 넘는 멈춤 구간이 0이다.
  3. 두 칸 모두 접촉 구간이 0이다.
  4. `FW_oe3`에서 재개입 시간 20구간 평균의 차이(`G_fwd` − `G`)가 2 SE 이하다.
  5. `FW_oe3`에서 방향마다 성공 구간 시간 평균의 차이(`G_fwd` − `G`)가 2 SE 이하다. 두 방향 모두 채워야 한다.
- 1 · 2 · 3번은 쓴 구간만이 아니라 **버린 판(실시간 비 0.9 미만)과 보충 칸에서 쓰지 않은 판까지 모든 `G_fwd` 구간**에서 본다. 그런 구간에 실패 · 10 s 멈춤 · 접촉이 하나라도 있으면 그 항목은 못 채움이다.
- **미달:** 하나라도 못 채운다. 어느 항목인지 적는다. 본 실패(실패 구간 · 멈춤 · 접촉 · 재개입 · 느림)는 값을 모르는 구간이 있어도 미달이다.
- **판정 못 함:** 본 실패가 없는데, 구간이 모자라거나(controller마다 방향마다 10판, 세 controller 모두, 두 칸 모두), 몸 거리 · 시간 · 재개입을 모르는 구간이 있거나, `G` 구간에 실패가 있어 4 · 5번을 견줄 수 없거나, 칸이 유효하지 않을 때(5절).
- 표준오차가 0이면(모든 값이 같으면) 2 SE는 0이고, 차이가 0 이하여야 채운다.
- **문턱의 출처:**
  - 정착 칸 4절에서 그대로 가져옴: 1(성공 20/20), 2(10 s 멈춤 0), 3(접촉 0), 4 · 5를 `oe3`에서만 보는 것, 판정 못 함 · 미달 규칙, 실시간 비 규칙.
  - 0b-6 3.2절 2번에서 가져옴: 5번의 방식(방향마다 Welch 2 SE 이하, 두 방향 모두). 비교 대상만 L1에서 같은 칸 `G`로 바꿨다.
  - 새로 정함: 4번(재개입 차이 2 SE 이하. 0b-6 3.2절 2번의 2 SE 방식을 재개입에 옮겼다), 1 · 2 · 3번을 버린 판까지 보는 것, 유효 조건의 "`G_fwd` 후진 명령 0"(5절), 후진 비율 정의를 구간 기록에서 읽는 것(3절).
- 숫자로만 적고 판정에 쓰지 않는 것: 후진 비율(`G` · RPP · `G_fwd`, 멈춤 뺌 · 안 뺌), 방향별 재개입, `FW_e3box`의 재개입과 시간 차이, RPP 대비 시간, 넘길 때 \|w\|, 넘긴 뒤 지나침, 주기 놓침, compute, `settle_cmd_n`.
- 통과는 "실물용 합격"이 아니다. 실물 판 후보로 올릴지는 사용자가 정한다.

## 5. 칸 (돌리기 전 고정)

| 칸 | 장면 | 장면 파일 | controller (각 10판, 칸 안에서 번갈아, 이 순서) | 구간 수 |
|---|---|---|---|---|
| `FW_smoke` | `oe3` 두 방향 1판 | `docs/mppi_sim_tune_2026-12-02/oe3.yaml` | `FollowPathMPPI_G_fwd`, `FollowPathMPPI_G` | 4 (결과에 쓰지 않음) |
| `FW_oe3` | `oe3` 두 방향 | 같음 | `FollowPathGoal`, `FollowPathMPPI_G`, `FollowPathMPPI_G_fwd` | 60 |
| `FW_e3box` | `e3_box` 두 구간 | `docs/mppi_sim_tune_2026-12-02/e3_box.yaml` | 같음 | 60 |

- 판 수와 장면은 정착 칸(`ST_oe3` · `ST_e3box`)과 같다.
- 순서: 플러그인 확인 → `FW_smoke` → `FW_oe3` → `FW_e3box`. 도메인 78(실물은 6) 하나에서 하나씩 돈다. 칸 사이에 75 s 쉰다. 잠금은 `~/ros2camp/.heavy_run.lock`(`TUNE_LOCK`)이고, 칸마다 잡고 놓는다(`tools/nav_bench/run_bench.sh`).
- 그 밖의 조건은 정착 칸과 같다: 응답 노드 D1(`v_delay=0.03,v_tau=0.065,w_delay=0.03,w_tau=0.072`), 각가속도 한계 20, `ODOM_HZ=30`, 라이다 잡음 0.003, `mppi_auto:=false`, headless(`gui:=false`), bag 토픽 정규식(정착 칸과 같음). 빌드는 이 브랜치를 이 worktree의 `install/`에 빌드한 것이다(`colcon build`, `CMAKE_BUILD_TYPE` 지정 없음).
- 연기 판 `FW_smoke`는 설정이 먹는지(아래 유효 조건)만 본다. 유효하지 않으면 다음 칸을 돌지 않는다.
- **실시간 비:** 구간의 실시간 비가 0.9 미만인 판(controller, 판 번호)은 버리고, 같은 조건의 보충 칸(`<칸>_r1`)에서 모자란 판만큼 붙인다(`a4_analyze.merge_cell`과 같은 규칙). 실행 스크립트가 본 칸 직후 구간마다 실시간 비를 기록하고(`rtf_<칸>.txt`), 모자란 controller만, 가장 많이 모자란 판 수만큼 보충 칸을 돈다. 보충은 한 번뿐이다. 보충 뒤에도 모자라면 그 칸은 판정 못 함이다. 버린 판의 수와 까닭을 적는다.
- **칸이 유효한 조건:** bag의 odom 머리 시각 간격 가운데값이 0.03~0.04 s다. `G` · `G_fwd`는 지연 보상 요약 줄의 `predicted` ≥ `calls`의 90 %, `unknown_cmd` ≤ `calls`의 5 %다(`results/2026-12-03/mppi_0b6/sim/g_valid.py`). `G` · `G_fwd` 모두 정착 요약 줄이 없다(정착이 꺼졌는지). **`G_fwd`의 후진 명령(< −0.005)이 그 칸의 모든 구간에서 0개다**(`vx_min` 0이 먹었는지. 하나라도 있으면 설정이 먹지 않은 것으로 보고 결과로 쓰지 않는다). 요약 줄이 있어야 할 때 없으면 "모름"이고 유효로 치지 않는다. 보충 칸에도 따로 적용한다.
- 예상 시간 [추측]: 이 PC에서 0b-7 `G_oe3`(60구간, L1 · G · RPP)가 18 분, `G_e3box`(40구간)가 13 분 걸렸다. 집 PC 정착 칸은 60구간에 16 · 17.5 분이었다. 연기 판 약 4 분, `FW_oe3` 약 18 분, `FW_e3box` 약 20 분, 쉼 2.5 분으로 모두 약 45 분이다. 보충 칸과 잠금 기다림은 따로 든다.

## 6. 느슨해진 기준 (이름을 적어 둔다)

- 4번: 정착 칸 4번은 "재개입 평균이 `G`보다 작다"(허용 오차 없음)였다. 이 칸은 "`G`보다 2 SE 넘게 많지 않다"다. 까닭: 정착은 재개입을 줄이려는 변경이라 줄었는지를 보았고, `G_fwd`는 후진을 없애는 변경이라 재개입이 나빠지지 않았는지를 본다.
- 5번: 정착 칸 5번은 "구간 시간 평균(두 방향 20구간)이 `G` 이하"(허용 오차 없음)였다. 이 칸은 "방향마다 `G`보다 2 SE 넘게 느리지 않다"(0b-6 3.2절 2번 방식)다. 까닭: 같은 설정끼리도 평균은 판마다 흔들려, 오차 없는 비교는 나빠지지 않은 후보도 절반쯤 떨어뜨린다.
- 그 밖(1 · 2 · 3번, 유효 조건, 실시간 비)은 정착 칸과 같거나 조인 것이다(버린 판까지 보는 것, 후진 명령 0 조건).

## 7. 하지 않는 것

- 실물 판, 배포, PreferForward 무게 바꾸기, `vx_min` 다른 값, 정착과 겹친 `G_settle+fwd`, `e3_side` · `c_moving` · `f_cart` 장면, 장애물 옆 멈칫 장면.

## 8. 파일

- 칸 실행: `results/2026-12-04/mppi_fwd/scripts/run_fwd.sh`(`DRY=1`이면 명령만 출력), 분석 실행: `post_fwd.sh`.
- 분석: `fwd_metrics.py`, `fwd_analyze.py`와 시험(`test_fwd_metrics.py`, `test_fwd_analyze.py`). 플러그인 확인 · 구간 지표는 정착 칸 `scripts/`의 것을 부른다.
- 원자료(구간 json, bag, launch 로그)는 `~/ros2camp/podedrive_ws/mppi_fwd_2026-12-04/`에 두고 git에 넣지 않는다.

## 9. 덧붙임 (돌리는 도중에 실행 방법이 바뀌면 여기에 적는다)

- 아직 없음.
