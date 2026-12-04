# MPPI 잡음 다시 뽑기(`regenerate_noises`) 재비교 칸 기준 (2026-12-05, 칸을 돌리기 전)

- **이 문서는 판 전에 커밋한다. 결과를 본 뒤에는 3 · 4 · 5 · 6절(지표 정의, 판정, 칸, 숫자로만 적는 것)을 바꾸지 않는다.** 돌리는 도중에 실행 방법이 달라지면 10절에 까닭과 함께 덧붙인다.
- 지시: 12-05 주말 작업 트랙 `regen2`(주 세션이 칸 구성과 판정 틀을 정함). 문장과 세부 정의는 12-04 regen 기준(`docs/mppi_regen_criteria_2026-12-04.md`) 3 · 4절을 바탕으로 이 문서가 정한다.
- 브랜치 `exp/mppi-regen2-2026-12-05`(바탕 `exp/mppi-regen-2026-12-04` `17e4f71a`). 플러그인 코드 · 설정 파일 · `tools/nav_bench/run_bench.sh`는 바탕과 같다. 이 브랜치가 더한 것은 이 문서와 `results/2026-12-05/mppi_regen2/scripts/`뿐이다. main에 합치지 않는다. 실물 · 배포는 범위 밖이고, 실물 기본 controller(RPP)는 바꾸지 않는다.
- 문턱의 출처는 4.3절, 느슨해진 기준은 7절(없음)에 적는다.

## 1. 왜 다시 하나

- [확정] 12-04 regen 칸(`results/2026-12-04/mppi_regen/README.md` 0.1 · 0.2절)은 `G_regen` · `G_settle_v3_regen` 둘 다 통과였다. 다만 regen 없는 쪽(`G` · `G_settle_v3`)도 80구간에서 띠 안 10 s 멈춤이 0이었다. 그래서 "regen이 E-3 목표 앞 멈춤을 없앤다"를 보여 주지 못했다.
- [확정] 같은 두 controller가 정착 v3 칸(학원 PC, controller 목록 RPP · `G` · `G_settle_v3`, 칸마다 10판, `results/2026-12-04/mppi_settle/README_v3.md` 0.3절)에서는 10 s 멈춤 4구간을 냈다. 그 가운데 띠(0.05 ~ 0.25 m) 안은 3구간이다: `G_settle_v3` `oe3` to_oout 7번 판(goal 앞 0.101 m), `G_settle_v3` `e3_box` to_e3 9번 판(0.069 m), `G` `oe3` to_oout 4번 판(0.189 m). 나머지 하나(`G_settle_v3` `oe3` to_oout 2번 판)는 goal 앞 0.598 m라 띠 밖이다.
- 12-04 regen 칸의 A 칸은 RPP 없이 칸마다 5판이었다. 정착 v3 칸과 controller 목록 · 칸 길이가 달랐다.
- [확정] Nav2 1.3.13 MPPI는 잡음 엔진에 씨앗을 주지 않는다. 그래서 xtensor 기본 엔진(`std::mt19937`)이 기본 씨앗으로 시작하고, controller_server 프로세스마다 같은 수열을 뽑는다(12-04 regen README 4.1절). `regenerate_noises: false`면 뽑기는 처음 설정과 reset 때만 일어난다.
- [추측] 그렇다면 칸 구성(controller 목록 · 순서 · 칸 길이)이 같고 앞선 reset 수가 같으면 같은 판 번호는 같은 잡음을 쓴다. 정착 칸들에서 같은 판이 되풀이해 선 것과 12-04 A 칸에서 멈춤이 사라진 것이 이 설명과 어긋나지 않는다. 확인한 적은 없다.
- 그래서 이번에는 **A 칸을 정착 v3 칸과 같은 구성(RPP · `G` · `G_settle_v3`, 이 순서, 칸마다 10판)으로** 돌린다. 멈춤이 재현되면 regen과 견줄 기준이 생기고, A1 · A2 두 칸이 같은 판에서 서는지로 결정성도 본다.

## 2. 후보와 칸 구성

| 이름(이 문서) | controller 블록 | 사슬 | 설정 파일 |
|---|---|---|---|
| `G` | `FollowPathMPPI_G` | RotationShim → TimingShim → DelayCompShim(지연 보상 켬, 정착 끔) → MPPI L1, `regenerate_noises: false` | `mppi_settle.yaml` |
| `G_settle_v3` | `FollowPathMPPI_G_settle` | 같은 사슬, 정착 켬(v3 명령 기준 감속), `regenerate_noises: false` | `mppi_settle.yaml` |
| `G_regen` | `FollowPathMPPI_G_regen` | `G`와 같고 **`regenerate_noises: true`** | `mppi_regen.yaml` |
| `G_settle_v3_regen` | `FollowPathMPPI_G_settle_regen` | `G_settle_v3`과 같고 **`regenerate_noises: true`** | `mppi_regen.yaml` |
| RPP | `FollowPathGoal` | RPP(기본 Nav2 설정의 블록. 두 덮어쓰기 파일은 `controller_plugins` 목록에만 넣고 블록을 바꾸지 않는다) | 두 파일 모두 |

- 두 설정 파일은 `sim/fleet_gz_sim/nav_overrides/` 아래에 있고 `tools/nav_bench/mppi_tune.py`가 만든다. MPPI 블록은 `regenerate_noises` 한 줄만 다르다(`tools/test/test_mppi_tune.py`, 12-04 regen 기준 2절). 이 브랜치에서 두 파일을 바꾸지 않는다.
- **A 칸(regen 끔):** controller `FollowPathGoal FollowPathMPPI_G FollowPathMPPI_G_settle`(정착 v3 칸 `run_settle.sh`의 `CTLS`와 같은 목록 · 순서), 설정 `mppi_settle.yaml`, 칸마다 10판.
- **B 칸(regen 켬):** controller `FollowPathGoal FollowPathMPPI_G_regen FollowPathMPPI_G_settle_regen`, 설정 `mppi_regen.yaml`, 칸마다 10판.
- regen 있는 MPPI와 없는 MPPI를 한 controller_server에 같이 올리지 않는다(12-04 regen 기준 2.1절: 한 프로세스의 MPPI가 잡음 엔진 하나를 같이 쓴다). 각 칸은 controller_server를 새로 띄운다.
- RPP는 두 칸에 모두 있고 판정에 쓰지 않는다. A 칸 RPP와 B 칸 RPP는 따로 숫자로만 적는다.
- 빌드: 이 브랜치를 `~/gg_build/w5_regen2/install`에 빌드한다(`colcon build --packages-up-to fleet_gz_sim pode_delay_comp pode_timing_shim`, `CMAKE_BUILD_TYPE` 지정 없음). MPPI · RotationShim은 시스템 Nav2(`/opt/ros/jazzy`)다.

## 3. 지표 정의 (돌리기 전 고정)

자료는 bench 구간 기록(`legs/*.json`)과 칸 bag이다. 자세는 `sim/truth`(참값), 명령은 `/pode1/cmd_vel`, 계산 시간은 `<controller>/compute_ms`다. 도구는 `results/2026-12-05/mppi_regen2/scripts/regen2_analyze.py`이고, 구간 지표는 정착 칸 도구(`results/2026-12-04/mppi_settle/scripts/settle_analyze.py` · `settle_metrics.py` · `settle_extra.py`)를 그대로 부른다. 12-04 regen 기준 3절과 같은 정의이고, 다른 곳만 굵게 적는다.

- **성공 · 접촉 · 10 s 멈춤 · 구간 시간:** 정착 v3 기준 3절과 같다(`tools/nav_bench/metrics.py` `leg_metrics`).
  - 성공: Nav2 SUCCEEDED이고 끝 거리 ≤ 0.10 m.
  - 접촉: 몸 최소 거리 `body_min_m` ≤ 0.005 m인 구간.
  - 10 s 멈춤 구간: BLOCKED 사건이 있거나 goal 밖 멈춤 `stall_far_s`가 10 s를 넘는 구간(`settle_analyze.stalled`).
- **멈춘 자리와 띠:** 10 s 멈춤 구간마다 `settle_extra.stall_place`로 자리를 낸다. 가장 긴 goal 밖 멈춤 창 가운데 시각의 참값이고, 그런 창이 없으면 첫 BLOCKED 창 가운데 시각의 참값이다. goal까지 거리(반올림 전)가 0.05 m < `goal_m` < 0.25 m이면 "띠 안"이다.
  - (가)와 X 쪽: 자리를 모르면(`goal_m` 없음) 띠 안으로 센다(`band_of`).
  - **(나)의 Y 쪽: 자리를 아는 띠 안 멈춤만 센다(`band_strict`).** 두 쪽 모두 "regen 효과 있음"을 말하기 어려운 쪽으로 센 것이다.
- **넘긴 뒤 지나침(°):** 정착 v3 기준 3절과 같은 도구다(`a4_analyze.classify` → `handoff_classify.py`, controller마다 쓴 구간 창으로 칸 bag에). RPP는 넘김을 가르지 않는다.
- **compute:** 구간 안 `compute_ms`의 p50 · p95 · 최대, 50 ms 초과 수.
- **controller_server CPU %:** controller와 장면마다 쓴 구간(실시간 비 0.9 이상, `cpu_s`를 아는 구간)의 Σ`cpu_s` / Σ`wall_s` × 100이다. 잰 것은 controller_server 프로세스 하나다(12-04 regen 기준 3절과 같은 뜻).
  - **이 PC(집, i7-10700K 16스레드, WSL2) 값이고 Pi 4 판정에 쓰지 않는다.** 학원 PC 값(12-04)과 직접 견주지 않는다.
- **재개입:** 정착 v3 기준 3절 정의.

## 4. 판정 (돌리기 전 고정)

대상은 `G_regen`(비교 `G`)과 `G_settle_v3_regen`(비교 `G_settle_v3`) 둘이고, **따로 판정한다**. 아래에서 X는 대상, Y는 그 비교다. 두 장면(`oe3` · `e3_box`)을 모두 본다. X · Y는 장면마다 방향마다 20판(X는 B1 + B2, Y는 A1 + A2)이므로 장면마다 40구간, 두 장면 80구간이다. "2 SE"는 Welch 표준오차의 2배다(`tools/nav_bench/tune_pick.py` `welch`).

### 4.1 (가) 해 없음: 통과 · 미달 · 판정 못 함

- **통과:** 아래를 모두 채운다(12-04 regen 기준 4절 1 ~ 5번과 같고 판 수만 이 칸에 맞춤).
  1. **띠 안 10 s 멈춤 0:** X의 10 s 멈춤 구간 가운데 띠 안(3절, 자리 모름 포함)인 것이 두 장면 합쳐 0이다.
  2. **띠 밖 10 s 멈춤이 늘지 않음:** 쓴 구간에서 X의 띠 밖 10 s 멈춤 구간 수가 Y의 수 이하다(두 장면 합). X · Y의 쓴 구간이 두 장면 모두 다 찼을 때만 견주고, 덜 찼으면 "모름"이다.
  3. **성공 40/40:** 장면마다 X의 쓴 40구간이 모두 성공이다.
  4. **접촉 0:** X에 접촉 구간이 없다.
  5. **지나침:** 장면마다 쓴 구간 넘김의 지나침 평균 차이(X − Y)가 2 SE 이하다. 두 장면 모두 채워야 한다. 표준오차가 0이면 2 SE는 0이고, 차이가 0 이하여야 채운다.
- 1 · 3 · 4번은 쓴 구간만이 아니라 **버린 판(실시간 비 0.9 미만이거나 모름)과 보충 칸에서 쓰지 않은 판까지 X의 모든 구간**에서 본다. 그런 구간에 띠 안 멈춤 · 실패 · 접촉이 하나라도 있으면 그 항목은 못 채움이다.
- **미달:** 하나라도 못 채운다. 어느 항목인지 적는다. 본 실패는 다른 값을 모르는 구간이 있어도 미달이다.
- **판정 못 함:** 본 실패가 없는데 다음 가운데 하나다.
  - 구간이 모자란다(MPPI 넷 controller마다 장면마다 방향마다 20판). RPP 구간은 이 조건에 들지 않는다.
  - 실시간 비 보충 뒤에도 모자라거나, 원자료에 구간이 빠진 판이 있다(RPP 판 포함, 실행 고장).
  - X에 몸 거리를 모르는 구간이 있다(본 구간 전체에서).
  - 장면 하나에서 X나 Y의 넘김이 2개 미만이라 5번을 견줄 수 없다.
  - X나 Y를 돈 칸 가운데 유효하지 않거나 유효성을 모르는 칸이 있다(5절).

### 4.2 (나) 효과: "regen이 띠 안 멈춤을 줄인다"

- 두 장면 합친 쓴 구간에서 표를 만든다: Y의 띠 안 10 s 멈춤 구간 수 `y`(자리 아는 것만) / Y 구간 수, X의 띠 안 10 s 멈춤 구간 수 `x`(자리 모름 포함) / X 구간 수.
- Fisher 정확 검정, 한쪽(Y 쪽 비율이 더 큼)으로 p를 낸다. 여백을 고정한 초기하분포에서 Y 칸이 `y` 이상일 확률이다(`regen2_analyze.fisher_greater`, 파이썬 표준 라이브러리 `math.comb`로 직접 계산, 시험 `test_regen2_analyze.py`).
- 적는 말은 넷 가운데 하나다(이 순서로 본다).
  1. X나 Y의 쓴 구간이 두 장면 모두 다 차지 않았다 → "판정 못 함 (구간 모자람)".
  2. `y` = 0 → "비교 쪽 멈춤 재현 안 됨 → 효과 판정 못 함".
  3. p < 0.05 → "효과 있음".
  4. 그 밖 → "효과 보이지 못함".
- (가)와 (나)는 따로 적는다. (가) 통과이면서 (나) "효과 보이지 못함"일 수 있다.
- **검출력(돌리기 전에 셈, [확정] 계산):** X · Y가 각 80구간일 때 p < 0.05가 되려면 `x` = 0이면 `y` ≥ 5(p = 0.029, `y` = 4면 0.060), `x` = 1이면 `y` ≥ 7, `x` = 2이면 `y` ≥ 8이어야 한다. 정착 v3 칸의 비율(controller마다 40구간에 띠 안 1 ~ 2구간)이 그대로면 Y는 80구간에 2 ~ 4구간쯤이다 [추측]. 그래서 결정성 가설과 무관하게 멈춤이 드물면 "효과 보이지 못함"이 나올 가능성이 크다. 이 경우 "regen이 효과 없다"로 읽지 않는다.

### 4.3 문턱의 출처

- 12-04 regen 기준 4절에서 그대로 가져옴: (가) 1 ~ 5번(띠 0.05 ~ 0.25 m, 띠 안 멈춤 0, 띠 밖 X ≤ Y, 성공 전부, 접촉 0, 지나침 2 SE), 버린 판까지 보는 것, 미달 · 판정 못 함 규칙, 자리를 모르는 멈춤을 X 쪽 띠 안으로 세는 것, 실시간 비 0.9.
- 주 세션이 정함: 칸 구성(A · B 목록, 10판, ABBA), (나)의 Fisher 한쪽 검정과 p < 0.05, (나)의 "재현 안 됨" 문구, (다)의 "되풀이" · "한 번" 정의.
- 이 문서가 새로 정함: (나)에서 Y의 자리 모르는 멈춤을 빼는 것(효과를 주장하기 어려운 쪽), (나)를 쓴 구간이 다 찼을 때만 판정하는 것, (다)에서 묶음마다 두 칸의 앞선 수가 같은지 적는 것.

### 4.4 판 번호를 읽는 법 (돌리기 전에 정함)

- A1 · A2는 같은 구성이다(같은 설정 파일, 같은 controller 목록 · 순서, 10판). bench는 판 번호마다 controller 순서를 정해진 규칙으로 바꾼다(`tools/nav_bench/metrics.py` `run_order`). 그래서 regen을 끈 MPPI는, 앞선 reset 수가 같으면 두 칸의 같은 (controller, 판 번호, 방향)에서 같은 잡음 행렬을 쓴다 [추측, 1절 소스 근거].
- reset은 작업이 끝날 때(성공 · 실패 · 취소)와 optimizer fallback 때 일어난다. 앞 구간이 실패하거나 progress 실패가 나면 그 뒤 뽑기 순서가 어긋날 수 있다. 그래서 멈춘 구간마다 그 칸의 앞 구간 실패 여부와 구간 시작 전 progress 실패 수(launch 로그 "Failed to make progress" 줄, 구간 시작 벽시계 시각 앞)를 함께 적는다. optimizer fallback은 로그로 세지 못한다.
- 같은 잡음이어도 궤적까지 같지는 않다(라이다 잡음 0.003, 스레드 시각 차이) [추측]. 그래서 "한 번"은 결정성 가설의 반증이 아니다. "되풀이"가 우연히 나는 정도는 결과 문서에서 숫자로만 적는다.
- B 칸은 주기마다 잡음을 뽑으므로 판 번호 결정성이 없다. regen 쪽은 "어느 판에서도 띠 안 멈춤 0"((가) 1번)으로 본다.
- 정착 v3 칸은 학원 PC(리눅스)에서 돌았고 이 칸은 집 PC(WSL2)에서 돈다. 잡음 수열은 PC와 상관없이 같지만 실행 시각은 다르다. 정착 v3 칸 launch 로그에는 progress 실패가 `oe3` 4줄, `e3_box` 1줄 있었다(`README_v3.md` 0.3절).

## 5. 칸 (돌리기 전 고정)

| 칸 | 장면 | 장면 파일 | 설정 | controller (칸 안에서 번갈아, 이 순서) | 판 | 구간 수 |
|---|---|---|---|---|---|---|
| `R2_smoke_B` | `oe3` 두 방향 | `docs/mppi_sim_tune_2026-12-02/oe3.yaml` | `mppi_regen.yaml` | `FollowPathGoal`, `FollowPathMPPI_G_regen`, `FollowPathMPPI_G_settle_regen` | 1 | 6 (결과에 쓰지 않음) |
| `R2_oe3_A1` | `oe3` 두 방향 | 같음 | `mppi_settle.yaml` | `FollowPathGoal`, `FollowPathMPPI_G`, `FollowPathMPPI_G_settle` | 10 | 60 |
| `R2_oe3_B1` | 같음 | 같음 | `mppi_regen.yaml` | `FollowPathGoal`, `FollowPathMPPI_G_regen`, `FollowPathMPPI_G_settle_regen` | 10 | 60 |
| `R2_oe3_B2` | 같음 | 같음 | `mppi_regen.yaml` | B1과 같음 | 10 | 60 |
| `R2_oe3_A2` | 같음 | 같음 | `mppi_settle.yaml` | A1과 같음 | 10 | 60 |
| `R2_e3box_A1` · `B1` · `B2` · `A2` | `e3_box` 두 구간 | `docs/mppi_sim_tune_2026-12-02/e3_box.yaml` | 위와 같음 | 위와 같음 | 10씩 | 60씩 |

- 순서: 플러그인 확인 → `R2_smoke_B` → `R2_oe3_A1` → `B1` → `B2` → `A2` → (`oe3` 보충) → `R2_e3box_A1` → `B1` → `B2` → `A2` → (`e3_box` 보충). 장면마다 A · B · B · A(ABBA)다. 칸 사이에 75 s 쉰다. 돌아가기는 장면 파일대로 늘 RPP(`back_controller: FollowPathGoal`)다.
- 쓸 판은 묶음(A · B)마다 칸 순서(1 → 2 → 보충)대로 앞에서부터 고른다. MPPI controller마다 장면마다 방향마다 20판이다.
- 실행 스크립트: `results/2026-12-05/mppi_regen2/scripts/run_regen2.sh`(`DRY=1`이면 명령만 출력). 도메인 81(실물은 6) 하나에서 하나씩 돈다. 잠금은 `/mnt/c/Users/pjw/ros2camp/.heavy_run.lock`(`TUNE_LOCK`)이고 칸마다 잡고 놓는다(`tools/nav_bench/run_bench.sh`).
- 그 밖의 조건은 정착 v3 · 12-04 regen 칸과 같다: 응답 노드 D1(`v_delay=0.03,v_tau=0.065,w_delay=0.03,w_tau=0.072`), 각가속도 한계 20, `ODOM_HZ=30`, 라이다 잡음 0.003, `mppi_auto:=false`, headless(`gui:=false`), bag 토픽 정규식(정착 칸과 같음), WSL에서 `GALLIUM_DRIVER=d3d12`(run_bench.sh가 넣음). bag 닫기는 12-04 regen 브랜치 run_bench.sh 그대로(기록기에 INT 먼저, 30 s 기다림)이고, `metadata.yaml`이 없으면 `ros2 bag reindex`로 metadata만 다시 만든다(`<칸>/bag_reindex.txt`).
- 원자료: `~/gz_runs/mppi_regen2_2026-12-05/`(본 칸 `sim/<칸>`, 연기 판 `smoke/R2_smoke_B`). git에 넣지 않는다. 칸마다 돌린 커밋을 `commits.txt`에 남긴다(`R2_COMMIT`, Windows git으로 구해 넘김).
- **실시간 비:** 구간의 실시간 비가 0.9 미만이거나 모르는 판(칸, controller, 판 번호)은 버린다(그 판의 구간 하나라도 해당하면 판 전체). 장면의 네 칸이 끝나면 묶음(A · B)마다 MPPI controller별로 쓸 판이 20판에 모자란지 보고, 모자라면 같은 설정의 보충 칸(`R2_<장면>_A_r1` · `R2_<장면>_B_r1`)을 모자란 MPPI controller만, 가장 많이 모자란 판 수만큼 한 번 돈다(12-04 regen 기준 5절 방식). 보충 칸 앞에도 75 s 쉰다. 보충은 한 번뿐이고, 그 뒤에도 모자라면 판정 못 함이다(다음 장면은 계속 돈다). 원자료에 구간 기록이 빠진 판이 있으면 보충하지 않고 스크립트가 멈춘다(실행 고장, 판정 못 함). RPP 판은 버려도 보충하지 않는다. 버린 판의 수와 까닭을 적는다.
- **칸이 유효한 조건:** 본 칸 · 보충 칸 · 연기 판마다 따로 본다(12-04 regen 기준 5절과 같다).
  - bag의 odom 머리 시각 간격 가운데값이 0.03 ~ 0.04 s다(`results/2026-12-03/mppi_0b6/sim/g_valid.py`).
  - 그 칸에서 돈 MPPI controller마다 지연 보상 요약 줄의 `predicted` ≥ `calls`의 90 %, `unknown_cmd` ≤ `calls`의 5 %다(`g_valid.py`).
  - `G_settle_v3` · `G_settle_v3_regen`은 정착 요약 줄이 있고 `handoffs` > 0, `settles` > 0이다. `G` · `G_regen`은 정착 요약 줄이 없다.
  - **잡음 설정이 먹었는지:** 칸이 도는 동안 실행 스크립트가 `ros2 param get --no-daemon /pode1/controller_server <블록>.regenerate_noises`로 읽은 값이, A 칸의 두 MPPI 블록은 False, B 칸의 두 MPPI 블록은 True다(`<칸>/params.txt`). 읽기는 그 칸이 시작한 뒤부터 하고, 읽는 사이 칸이 끝났으면 버린다.
  - 요약 줄이나 값이 있어야 할 때 없으면 "모름"이고 유효로 치지 않는다. RPP에는 이 조건을 적용하지 않는다.
- 연기 판 `R2_smoke_B`는 위 유효 조건만 본다. 유효하지 않으면 본 칸을 돌지 않는다. A 설정은 본 칸마다 유효 조건으로 본다.
- 예상 시간 [추측]: 정착 v3 칸(학원 PC, 60구간)은 `ST_oe3` 16 분 55 초, `ST_e3box` 17 분이었다(`results/2026-12-04/mppi_settle/sim_v3/ST_*/runs.txt`의 start · end 줄). 60구간 칸 8개 × 약 17 분, 연기 판 약 3 분, 칸 사이 쉼 75 s × 8번을 더해 약 2 시간 30 분이다. 집 PC(WSL2)는 실시간 비가 낮으면 더 걸리므로 2 시간 30 분 ~ 3 시간으로 잡는다. 보충 칸과 잠금 기다림은 따로 든다.

## 6. 숫자로만 적는 것 (판정 밖, 돌리기 전 정의)

- controller · 장면마다(RPP는 A 칸 · B 칸 따로): 성공, 10 s 멈춤(띠 안 · 밖), 접촉, compute p50 · p95 · 최대 · 50 ms 초과 수, controller_server CPU %(3절), 구간 시간 평균과 방향별 Welch 차이(X − Y), 넘길 때 \|odom w\|, 지나침 평균 · 가운데 · 최대, 재개입, 주기 놓침.
- 칸마다 controller_server CPU %(칸의 모든 쓴 구간).
- `G_settle_v3` · `G_settle_v3_regen`의 정착 요약 줄(`timeouts / settles`).
- **10 s 멈춤 표:** MPPI 넷과 RPP, 멈춘 구간마다 칸 · 판 번호 · 방향 · 멈춘 자리(x, y) · `goal_m` · 띠 안 여부 · 멈춘 시간 · 쓴 구간인지. 그리고 `results/2026-12-04/mppi_regen/scripts/e3_stall_table.py`(바꾸지 않고 부름)로 MPPI 구간의 가장 긴 0.05 m 안 머묾 창, 창 안 명령 수, 목표 방향 앞 · 옆 거리, 가장 가까운 장애물을 낸다.
- **(다) 결정성:** `G` · `G_settle_v3`의 10 s 멈춤(띠 안 · 밖 모두, 본 구간 전체)을 (장면, controller, 판 번호, 방향)으로 묶는다. 판 번호는 bench의 `repeat`(칸 안, 0부터)다.
  - 묶음마다 A1 · A2 두 칸의 같은 구간을 적는다: 멈췄는지(띠 안 · 밖), 그 칸에서 앞 구간(RPP 포함 모든 controller)에 실패가 있었는지, 구간 시작 전 그 칸의 progress 실패 수.
  - 두 칸 다 섰으면 "되풀이", 한 칸만이면 "한 번". 되풀이 · 한 번 묶음 수를 센다.
  - 두 칸의 앞선 수(앞 구간 실패 여부, progress 실패 수)가 같은지 적는다. 다르면 판 번호가 같아도 같은 잡음이 아닐 수 있다.
  - 참고로, 같은 묶음이 정착 v3 칸(1절의 네 구간, 학원 PC)에도 있었는지 결과 문서에 적는다. 판정 밖이다.
- **(나)의 표:** `x`, `y`, 구간 수, p. "효과 보이지 못함"이나 "재현 안 됨"이어도 숫자를 적는다.

## 7. 느슨해진 기준

- 없다. (가)는 12-04 regen 기준 4절 1 ~ 5번과 같은 문턱이고, 판 수가 늘어(장면마다 20구간 → 40구간) 3번은 "모두 성공"을 더 많은 구간에서 본다. (나)는 새로 더한 주장 문턱이라 (가)를 느슨하게 하지 않는다. (나)에서 Y의 자리 모르는 멈춤을 빼는 것은 효과를 주장하기 어려운 쪽이다. RPP를 칸에 넣은 것은 판정 항목을 바꾸지 않는다. 실시간 비 문턱 0.9는 그대로다.

## 8. 하지 않는 것

- 실물 판, 배포, `e3_side` 장면, once 끄기, 목표 근처 코드, goal 허용치 완화, progress checker 시간, critic 값, 다른 변형과 겹친 비교, critic별 비용 · local costmap · 최적 궤적 기록(bag 토픽은 정착 칸과 같다), 잡음 씨앗을 바꾸는 코드.

## 9. 파일

- 칸 실행: `results/2026-12-05/mppi_regen2/scripts/run_regen2.sh`(`check` · `smoke` · `oe3` · `e3box` · `all`, `DRY=1`이면 명령만). 분석 실행: `post_regen2.sh`.
- 분석: `regen2_analyze.py`와 시험 `test_regen2_analyze.py`. 멈춤 표: `results/2026-12-04/mppi_regen/scripts/e3_stall_table.py`.
- 결과: `results/2026-12-05/mppi_regen2/`(README, `sim/` 요약 csv · json). 원자료는 5절 경로.

## 10. 덧붙임 (돌리는 도중에 실행 방법이 바뀌면 여기에 적는다)

- **12-05 03시대, 판이 도는 중 · 결과 보기 전, Codex 검토(`17e4f71a..bf6d5337`) 반영.** 판은 `bf6d5337`의 실행 스크립트로 계속 돈다. 원자료는 열어 보지 않고 고쳤다. 고친 것은 분석 도구 `regen2_analyze.py`와 시험뿐이고(`3cad6e08`, 실행 스크립트 `run_regen2.sh`는 그대로), 모두 조이는 쪽이다. 3 ~ 6절 본문은 바꾸지 않았다.
  1. (다)의 "앞 구간 실패"를 Nav2 상태(SUCCEEDED 여부)가 아니라 3절의 성공 정의(`leg_metrics`의 `ok`: SUCCEEDED이고 끝 거리 ≤ 0.10 m)로 본다.
  2. (다)에서 한 칸만 섰는데 다른 칸에 같은 (controller, 판 번호, 방향) 구간 기록이 없으면 "한 번"이 아니라 "모름"으로 둔다. 모름 묶음 수도 센다.
  3. launch 로그(`launch_*.out`)가 없는 칸은 progress 실패 수를 0이 아니라 "모름"으로 두고, 그 묶음의 "앞선 수 같음"도 모름이다.
  4. 본 칸(`A1` · `A2` · `B1` · `B2`)의 `legs` 폴더가 통째로 없으면 건너뛰지 않고 원자료 누락(`incomplete no_legs_dir <칸>`, 실행 고장)으로 잡는다. `run_regen2.sh`는 두 묶음의 `--short` 출력을 먼저 다 보고, `^incomplete ` 줄이 있으면 보충을 돌지 않고 멈춘다. 그래서 5절대로 멈춤이 되고, 분석 판정은 판정 못 함이다. 보충 칸은 돌지 않았을 수 있으므로 legs가 없어도 누락으로 치지 않는다.
- **12-05 04:30, e3box 첫 칸 도중 끊김과 다시 돌기(결과 보기 전).** 주 세션(Claude Code)이 04:30에 다시 시작되면서 판을 띄운 셸이 죽어, 04:22에 시작한 `R2_e3box_A1` 칸이 도중에 끊겼다. oe3 네 칸(A1 · B1 · B2 · A2)과 oe3 실시간 비 보충 확인(`R2_oe3_A realtime ok`, `R2_oe3_B realtime ok`)은 그 전에 끝났다. 끊긴 칸 폴더는 `~/gz_runs/mppi_regen2_2026-12-05/aborted/R2_e3box_A1_killed_0430`으로 옮겨 분석(`sim/R2_*`)에 섞이지 않게 했고, 남은 잠금 폴더(주인 프로세스가 죽음)를 지운 뒤 04:32에 `run_regen2.sh e3box`로 e3box 네 칸을 처음부터 다시 돌렸다. 같은 실행 스크립트(`bf6d5337`) · 같은 칸 구성이다. 이번에는 셸이 죽어도 이어지도록 `setsid nohup`으로 띄웠다. 끊긴 칸의 원자료는 판정에 쓰지 않는다.
