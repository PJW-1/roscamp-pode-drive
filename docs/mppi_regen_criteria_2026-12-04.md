# MPPI 잡음 다시 뽑기(`regenerate_noises`) 시뮬 칸 기준 (2026-12-04 저녁, 칸을 돌리기 전)

- 이 문서는 Gazebo 칸을 돌리기 전에 커밋한다. **결과를 본 뒤에는 3 · 4 · 5 · 6절(지표 정의, 판정, 칸, 숫자로만 적는 것)을 바꾸지 않는다.** 돌리는 도중에 실행 방법이 달라지면 10절에 까닭과 함께 덧붙인다.
- 지시: 12-04 저녁 계획 2번(계획 세션이 정하고 ros2camp-f8이 전함. 사용자는 오늘 밤 답하지 않는다). 칸 `ST_oe3` · `ST_e3box`(장면과 조건을 뜻함), controller 넷 `G` · `G_regen` · `G_settle_v3` · `G_settle_v3_regen`(regen 한 줄만 다름), 방향마다 10판, ABBA. 주 항목은 0.05~0.25 m 띠의 10 s 멈춤이다.
- 바탕: `results/2026-12-04/mppi_e3_stall/README.md`(`origin/exp/mppi-e3-stall-2026-12-04` `d0bde47e`) 6절 ① · 7절 초안.
- 브랜치 `exp/mppi-regen-2026-12-04`(바탕 `origin/exp/mppi-settle-v3-2026-12-04` `48163b4e`, 플러그인 코드는 정착 v3 판정 코드 `d6f1a0a9`와 같다). main에 합치지 않는다. 실물 · 배포는 이 문서의 범위 밖이다. 실물 기본 controller(RPP)는 바꾸지 않는다.

## 1. 왜 하나

- [확정] `G` 계열의 E-3 · O_OUT 목표 앞 10 s 멈춤은 목표가 앞 0.05~0.19 m에 있고 명령이 0으로 줄어드는 꼴이다(e3_stall README 0절 1번, `mppi_fwd` README 3절 6구간).
- [확정] `regenerate_noises: false`면 잡음 행렬은 처음 설정할 때(`initialize`)와 reset 때만 새로 뽑는다(Nav2 1.3.13 `noise_generator.cpp` `initialize` · `reset` · `generateNoisedControls`). reset은 작업이 끝날 때(성공 · 실패 · 취소, `controller_server.cpp:794-797`)와 optimizer fallback 때(`optimizer.cpp:212`) 불린다.
- [추측] e3_stall README는 고정 잡음 행렬의 0 고정점을 앞 꼴 멈춤의 가장 유력한 원인으로 보았다. 모형에서는 고정 잡음 450판 중 10판이 멈췄고, 매번 뽑으면 0판이었다.
- 그래서 잡음을 주기마다 새로 뽑으면(`regenerate_noises: true`) 목표 앞 멈춤이 없어지는지, 다른 것이 나빠지지 않는지 본다. 정착 v3 위에서도 같이 본다.

## 2. 후보

| 이름(이 문서) | controller 블록 | 사슬 | 설정 파일 |
|---|---|---|---|
| `G` | `FollowPathMPPI_G` | RotationShim → TimingShim → DelayCompShim(지연 보상 켬, 정착 끔) → MPPI L1, `regenerate_noises: false` | `mppi_settle.yaml`(바꾸지 않음) |
| `G_settle_v3` | `FollowPathMPPI_G_settle` | 같은 사슬, **정착 켬(v3 명령 기준 감속)**, `regenerate_noises: false` | `mppi_settle.yaml` |
| `G_regen` | `FollowPathMPPI_G_regen` | `G`와 같고 **`regenerate_noises: true`** | `mppi_regen.yaml`(새로 만듦) |
| `G_settle_v3_regen` | `FollowPathMPPI_G_settle_regen` | `G_settle_v3`과 같고 **`regenerate_noises: true`** | `mppi_regen.yaml` |

- 두 설정 파일은 `sim/fleet_gz_sim/nav_overrides/` 아래에 있고, `tools/nav_bench/mppi_tune.py`가 만든다. `mppi_settle.yaml`은 `G G+settle`, `mppi_regen.yaml`은 `G+regen G+settle+regen`이다. 후보 `regen` = `{"regenerate_noises": true}`.
- `tools/test/test_mppi_tune.py`로 확인한다: `G_regen`과 `G`, `G_settle_v3_regen`과 `G_settle_v3`이 다른 키는 `regenerate_noises` 하나뿐이다. 커밋된 `mppi_regen.yaml`은 도구가 만든 것과 같다. `mppi_regen.yaml`에는 regen 없는 MPPI 블록이 없다.
- `G_settle_v3`은 정착 v3 칸(`docs/mppi_settle_v3_criteria_2026-12-04.md`)의 `G_settle_v3`과 같은 블록 · 같은 코드다.
- 빌드: 이 브랜치를 `~/gg_build/regen-1204/install`에 빌드한다(`colcon build`, `CMAKE_BUILD_TYPE` 지정 없음). 정착 v3 세션의 빌드(`~/gg_build/settle-v3`)는 쓰지 않는다.

### 2.1 잡음 엔진과 칸 구성 (소스로 확인)

- [확정] `generateNoisedControls`는 `xt::random::randn`의 기본 엔진을 쓴다(`noise_generator.cpp`). 기본 엔진은 `xt::random::get_default_random_engine()`의 static `std::mt19937`이고 시드를 주지 않는다(`/usr/include/xtensor/xrandom.hpp`). 그래서 한 controller_server 프로세스 안의 모든 MPPI controller가 엔진 하나를 같이 쓴다.
- [확정] controller_server는 작업이 끝날 때마다 **모든** controller를 reset한다(`controller_server.cpp:794-797`). regen 없는 controller는 reset 때 잡음을 바로 뽑고, regen controller는 reset 때 자기 잡음 스레드를 깨워 뽑는다. regen controller가 돌 때는 주기마다 그 스레드가 엔진을 쓴다(`generateNextNoises`).
- 그래서 regen controller가 한 프로세스에 같이 있으면, regen 없는 controller가 reset 때 받는 잡음 행렬이 regen controller가 돈 주기 수에 따라 달라진다. 또 두 스레드가 잠금 없이 같은 엔진을 쓸 수 있다.
- **이 칸의 구성:** regen 있는 controller와 없는 controller를 한 controller_server에 같이 올리지 않는다. A 칸은 `G` · `G_settle_v3`(`mppi_settle.yaml`), B 칸은 `G_regen` · `G_settle_v3_regen`(`mppi_regen.yaml`)만 올린다. 실물도 한 설정만 올리므로 이쪽이 실물에 가깝다.

## 3. 지표 정의 (돌리기 전 고정)

자료는 bench 구간 기록(`legs/*.json`)과 칸 bag이다. 자세는 `sim/truth`(참값), 명령은 `/pode1/cmd_vel`, 계산 시간은 `<controller>/compute_ms`다. 도구는 `results/2026-12-04/mppi_regen/scripts/regen_analyze.py`이고, 구간 지표는 정착 칸 도구(`results/2026-12-04/mppi_settle/scripts/settle_analyze.py` · `settle_metrics.py` · `settle_extra.py`)를 그대로 부른다.

- **성공 · 접촉 · 10 s 멈춤 · 구간 시간:** 정착 v3 기준 3절과 같다(`tools/nav_bench/metrics.py` `leg_metrics`).
  - 성공: Nav2 SUCCEEDED이고 끝 거리 ≤ 0.10 m.
  - 접촉: 몸 최소 거리 `body_min_m` ≤ 0.005 m인 구간.
  - 10 s 멈춤 구간: BLOCKED 사건이 있거나 goal 밖 멈춤 `stall_far_s`가 10 s를 넘는 구간(`settle_analyze.stalled`).
- **멈춘 자리와 띠:** 10 s 멈춤 구간마다 `settle_extra.stall_place`로 자리를 낸다. 가장 긴 goal 밖 멈춤 창(goal 0.05 m 밖, 0.05 m 안에 10 s) 가운데 시각의 참값이고, 그런 창이 없으면 첫 BLOCKED 창 가운데 시각의 참값이다. goal까지 거리 `goal_m`이 **0.05 m < `goal_m` < 0.25 m이면 "띠 안"**이다. 자리를 모르면(`goal_m` 없음) 띠 안으로 센다(조이는 쪽).
- **넘긴 뒤 지나침(°):** 정착 v3 기준 3절과 같은 도구다(`a4_analyze.classify` → `handoff_classify.py`, controller마다 쓴 구간 창으로 칸 bag에). 넘김마다 `overshoot_size`를 도로 바꾼 값이다.
- **compute:** 구간 안 `compute_ms`의 p50 · p95 · 최대, 50 ms 초과 수(PC 값).
- **controller_server CPU %:** bench가 구간마다 남기는 `cpu_s`(구간 시작 · 끝의 `/proc/<pid>/stat` utime + stime 차이)를 `wall_s`(벽시계 시간)로 나눈다. controller와 장면마다 쓴 구간(실시간 비 0.9 이상, `cpu_s`를 아는 구간)의 Σ`cpu_s` / Σ`wall_s` × 100이다.
  - 잰 것은 **controller_server 프로세스 하나**다. 시뮬 Nav2는 `use_composition` 기본값 false(`pode/pode_nav_config/launch/nav2.launch.py`)라 controller_server가 따로 뜨고, bench는 argv[0]이 `controller_server`로 끝나고 `/pode1`과 `BENCH_RUN`이 맞는 프로세스를 잡는다(`tools/nav_bench/bench_node.py` `find_pid`). 그 프로세스의 local costmap 갱신, 쉬고 있는 controller의 reset, B 칸에서는 쉬는 regen controller의 잡음 스레드도 들어간다. 컨테이너 전체는 아니다.
  - 학원 PC(x86, 12코어) 값이고 Pi 4 판정에 쓰지 않는다.

## 4. 판정 (돌리기 전 고정)

대상은 `G_regen`(비교 `G`)과 `G_settle_v3_regen`(비교 `G_settle_v3`) 둘이고, **따로 판정한다**. 아래에서 X는 대상, Y는 그 비교다. 두 장면(`oe3` · `e3_box`)을 모두 본다. "2 SE"는 Welch 표준오차의 2배다(`tools/nav_bench/tune_pick.py` `welch`).

- **통과:** 아래를 모두 채운다.
  1. **(주 항목) 띠 안 10 s 멈춤 0:** X의 10 s 멈춤 구간 가운데 띠 안(3절)인 것이 두 장면 합쳐 0이다. 이 항목이 계획의 "regen 쪽 0, to_e3 5번 판이 서지 않을 것"이다(아래 "5번 판을 읽는 법").
  2. **띠 밖 10 s 멈춤이 늘지 않음:** 쓴 구간에서 X의 띠 밖 10 s 멈춤 구간 수가 Y의 수 이하다(두 장면 합).
  3. **성공 20/20:** 장면마다 X의 쓴 20구간이 모두 성공이다.
  4. **접촉 0:** X에 접촉 구간이 없다.
  5. **지나침:** 장면마다 쓴 구간 넘김의 지나침 평균 차이(X − Y)가 2 SE 이하다. 두 장면 모두 채워야 한다.
- 1 · 3 · 4번은 쓴 구간만이 아니라 **버린 판(실시간 비 0.9 미만)과 보충 칸에서 쓰지 않은 판까지 X의 모든 구간**에서 본다. 그런 구간에 띠 안 멈춤 · 실패 · 접촉이 하나라도 있으면 그 항목은 못 채움이다.
- **미달:** 하나라도 못 채운다. 어느 항목인지 적는다. 본 실패(띠 안 멈춤 · 띠 밖 멈춤 증가 · 실패 · 접촉 · 지나침 증가)는 다른 값을 모르는 구간이 있어도 미달이다.
- **판정 못 함:** 본 실패가 없는데 다음 가운데 하나다.
  - 구간이 모자란다(넷 controller마다 장면마다 방향마다 10판).
  - X에 몸 거리를 모르는 구간이 있다(본 구간 전체에서).
  - 장면 하나에서 X나 Y의 넘김이 2개 미만이라 5번을 견줄 수 없다.
  - X나 Y를 돈 칸 가운데 유효하지 않은 칸이 있다(5절).
- 표준오차가 0이면 2 SE는 0이고, 차이가 0 이하여야 채운다.
- **5번 판을 읽는 법(돌리기 전에 정함):**
  - 정착 칸 셋에서 `G` to_e3 5번 판이 늘 선 것(e3_stall README 3.4절)은, 잡음 엔진의 뽑기 순서가 칸마다 같았기 때문일 수 있다. 그 순서는 controller 목록, 칸 안 순서, 그 앞의 reset 수(작업 끝 · progress 실패 · optimizer fallback)가 정한다.
  - 이 칸의 A 칸은 controller 목록(RPP 없음)과 칸 길이(5판)가 정착 칸과 다르다. 그래서 A 칸의 `G`가 판 번호 5에서 서지 않아도 regen 효과나 결정성 가설의 반증으로 읽지 않는다. 이 칸의 판은 0~4번뿐이다.
  - B 칸은 주기마다 잡음을 뽑으므로 판 번호 결정성이 없다. 그래서 regen 쪽은 "어느 판에서도 띠 안 멈춤 0"(1번)으로 본다.
  - A 칸 넷(두 장면 × A1 · A2)은 controller 목록 · 순서 · 길이가 같다. 그래서 `G` · `G_settle_v3`의 멈춤이 같은 (판 번호, 방향)에서 두 칸 이상 되풀이되는지를 숫자로 적는다(6절, 판정 밖). 앞 구간이 실패하거나 progress 실패가 나면 reset이 늘어 그 뒤 뽑기 순서가 어긋나므로, 멈춘 구간 앞의 그 칸 progress 실패 수(launch 로그 "Failed to make progress" 줄, 구간 시작 벽시계 시각 앞)와 앞 구간 실패 여부를 함께 적는다. 앞선 수가 다르면 판 번호가 같아도 같은 잡음이 아니다. optimizer fallback은 로그로 세지 못한다.
- **문턱의 출처:**
  - 계획 2번에서 그대로 가져옴: 1번(띠 · regen 쪽 0), 3번(성공 20/20), 4번(접촉 0), 5번(지나침 평균이 regen 없는 쪽 + 2 SE 안).
  - 정착 v3 · G_fwd 기준에서 가져옴: 10 s 멈춤 · 성공 · 접촉 정의, 버린 판까지 보는 것, 미달 · 판정 못 함 규칙, 실시간 비 규칙.
  - 새로 정함: 2번(띠 밖 멈춤이 늘지 않음. 계획에 없던 항목이고 조이는 쪽), 자리를 모르는 멈춤을 띠 안으로 세는 것(조이는 쪽), 5번을 장면마다 보는 것(두 장면 합보다 조이는 쪽).
- 통과는 "실물용 합격"이 아니다. 실물 판 후보로 올릴지는 사용자가 정한다. 특히 regen은 잡음 스레드가 더 돌아 CPU를 더 쓰고, 실물 Pi 4 CPU가 빠듯하다(6절 숫자로 본다).

## 5. 칸 (돌리기 전 고정)

| 칸 | 장면 | 장면 파일 | 설정 | controller (칸 안에서 번갈아, 이 순서) | 판 | 구간 수 |
|---|---|---|---|---|---|---|
| `RG_smoke_B` | `oe3` 두 방향 | `docs/mppi_sim_tune_2026-12-02/oe3.yaml` | `mppi_regen.yaml` | `G_settle_v3_regen`, `G_regen` | 1 | 4 (결과에 쓰지 않음) |
| `RG_oe3_A1` | `oe3` 두 방향 | 같음 | `mppi_settle.yaml` | `G`, `G_settle_v3` | 5 | 20 |
| `RG_oe3_B1` | 같음 | 같음 | `mppi_regen.yaml` | `G_regen`, `G_settle_v3_regen` | 5 | 20 |
| `RG_oe3_B2` | 같음 | 같음 | `mppi_regen.yaml` | 같음 | 5 | 20 |
| `RG_oe3_A2` | 같음 | 같음 | `mppi_settle.yaml` | `G`, `G_settle_v3` | 5 | 20 |
| `RG_e3box_A1` · `B1` · `B2` · `A2` | `e3_box` 두 구간 | `docs/mppi_sim_tune_2026-12-02/e3_box.yaml` | 위와 같음 | 위와 같음 | 5씩 | 20씩 |

- 순서: 플러그인 확인 → `RG_smoke_B` → `RG_oe3_A1` → `B1` → `B2` → `A2` → (`oe3` 보충) → `RG_e3box_A1` → `B1` → `B2` → `A2` → (`e3_box` 보충). 장면마다 A · B · B · A(ABBA)다. 칸 안에서도 bench가 판마다 순서를 번갈아 바꾼다(`metrics.run_order`). 돌아가기는 장면 파일대로 늘 RPP(`back_controller: FollowPathGoal`)다.
- controller마다 장면마다 방향마다 판은 A1 + A2(또는 B1 + B2)로 10판이다. 쓸 판은 칸 순서(1 → 2 → 보충)대로 앞에서부터 고른다.
- 도메인 79(실물은 6) 하나에서 하나씩 돈다. 칸 사이에 75 s 쉰다. 잠금은 `~/ros2camp/.heavy_run.lock`(`TUNE_LOCK`)이고, 칸마다 잡고 놓는다(`tools/nav_bench/run_bench.sh`). 실물 통합 시험(관제 pc.launch)이 PC에서 돌고 있으면 시작하지 않는다.
- 그 밖의 조건은 정착 v3 칸과 같다: 응답 노드 D1(`v_delay=0.03,v_tau=0.065,w_delay=0.03,w_tau=0.072`), 각가속도 한계 20, `ODOM_HZ=30`, 라이다 잡음 0.003, `mppi_auto:=false`, headless(`gui:=false`), bag 토픽 정규식(정착 칸과 같음). 학원 PC(리눅스, WSL 아님).
- 원자료: `~/gz_runs/mppi_regen_2026-12-04/`(본 칸 `sim/<칸>`, 연기 판 `smoke/RG_smoke_B`). git에 넣지 않는다.
- **실시간 비:** 구간의 실시간 비가 0.9 미만인 판(칸, controller, 판 번호)은 버린다(`a4_analyze.rtf`와 같은 셈, 그 판의 구간 하나라도 0.9 미만이면 판 전체). 장면의 네 칸이 끝나면 묶음(A · B)마다 controller별로 쓸 판이 10판에 모자란지 보고, 모자라면 같은 설정의 보충 칸(`RG_<장면>_A_r1` · `RG_<장면>_B_r1`)을 모자란 controller만, 가장 많이 모자란 판 수만큼 한 번 돈다. 보충 칸 앞에도 75 s 쉰다. 보충은 한 번뿐이고, 그 뒤에도 모자라면 판정 못 함이다(다음 장면은 계속 돈다). 실시간 비와 상관없이 원자료에 구간 기록이 빠진 판이 있으면 보충하지 않고 스크립트가 멈춘다(실행 고장, 판정 못 함). 버린 판의 수와 까닭을 적는다.
- **칸이 유효한 조건:** 본 칸 · 보충 칸 · 연기 판마다 따로 본다.
  - bag의 odom 머리 시각 간격 가운데값이 0.03~0.04 s다(`results/2026-12-03/mppi_0b6/sim/g_valid.py`).
  - 그 칸에서 돈 MPPI controller마다 지연 보상 요약 줄의 `predicted` ≥ `calls`의 90 %, `unknown_cmd` ≤ `calls`의 5 %다(`g_valid.py`).
  - `G_settle_v3` · `G_settle_v3_regen`은 정착 요약 줄(`delay_comp_settle <이름>:`)이 있고 `handoffs` > 0, `settles` > 0이다. `G` · `G_regen`은 정착 요약 줄이 없다.
  - **잡음 설정이 먹었는지:** 칸이 도는 동안 실행 스크립트가 `ros2 param get --no-daemon /pode1/controller_server <블록>.regenerate_noises`로 읽은 값이, A 칸의 두 블록은 False, B 칸의 두 블록은 True다(`<칸>/params.txt`).
  - 요약 줄이나 값이 있어야 할 때 없으면 "모름"이고 유효로 치지 않는다.
- 연기 판 `RG_smoke_B`는 위 유효 조건만 본다. 유효하지 않으면 본 칸을 돌지 않는다. A 설정은 정착 v3 칸에서 이미 돌았으므로 연기 판을 따로 두지 않고, 본 칸마다 유효 조건으로 본다.
- 예상 시간 [추측]: 이 PC에서 `FW_oe3`(60구간)이 17 분, `FW_e3box`가 18 분 걸렸다. 20구간 칸은 Gazebo 띄우기를 넣어 7~8 분, 칸 사이 쉼 75 s를 더해 칸마다 약 9 분이다. 연기 판 4 분을 더해 모두 약 80 분이다. 보충 칸과 잠금 기다림은 따로 든다.

## 6. 숫자로만 적는 것 (판정 밖, 돌리기 전 정의)

- controller · 장면마다: compute p50 · p95 · 최대 · 50 ms 초과 수, controller_server CPU %(3절), 구간 시간 평균과 방향별 Welch 차이(X − Y), 넘길 때 \|odom w\|, 지나침 평균 · 가운데 · 최대, 재개입(정착 v3 기준 3절 정의).
- 칸마다 controller_server CPU %(칸의 모든 쓴 구간).
- `G_settle_v3` · `G_settle_v3_regen`의 정착 요약 줄(`timeouts / settles`).
- **10 s 멈춤 표:** 넷 controller 모두, 멈춘 구간마다 칸 · 판 번호 · 방향 · 멈춘 자리(x, y) · `goal_m` · 띠 안 여부 · 멈춘 시간 · 쓴 구간인지. 그리고 e3_stall README의 `e3_stall_table.py`(가장 긴 0.05 m 안 머묾 창, 이 브랜치에 복사)로 창 안 명령 수(vx > 0 · vx < 0), 목표 방향 앞 · 옆 거리, 가장 가까운 장애물을 낸다.
- **A 칸 판 번호 반복:** `G` · `G_settle_v3`의 10 s 멈춤을 (판 번호, 방향)으로 묶어 몇 칸에서 났는지. 그 구간 앞의 progress 실패 수와 실패 구간 여부도 적는다(4절 "5번 판을 읽는 법"). 판 번호는 bench의 `repeat`(0부터)다.

## 7. 느슨해진 기준

- 없다. 판정 항목은 계획 2번 그대로이거나 조인 것이다(4절 "문턱의 출처"). 실시간 비 문턱 0.9는 계획 공통 규칙과 같다.

## 8. 하지 않는 것

- 실물 판, 배포, `e3_side`(옆 꼴) 장면, once 끄기(e3_stall 6절 ②), 목표 근처 코드(③), goal 허용치 완화(④), progress checker 시간(⑤), critic 값, `vx_min` 0(G_fwd)과 겹친 변형, RPP 비교 줄, critic별 비용 · local costmap · 최적 궤적 기록(e3_stall 4.3절. 이 칸은 bag 토픽을 정착 칸과 같게 둔다).

## 9. 파일

- 칸 실행: `results/2026-12-04/mppi_regen/scripts/run_regen.sh`(`DRY=1`이면 명령만 출력). 분석 실행: `post_regen.sh`.
- 분석: `regen_analyze.py`와 시험(`test_regen_analyze.py`). 멈춤 표: `e3_stall_table.py`(e3_stall 브랜치 `d0bde47e`에서 복사, 바꾸지 않음).
- 결과: `results/2026-12-04/mppi_regen/`(README, 요약 csv · json). 원자료는 5절 경로.

## 10. 덧붙임 (돌리는 도중에 실행 방법이 바뀌면 여기에 적는다)

- **19:00, 본 칸 전 · 결과 없음(연기 판만 돔).** 첫 실행(`6d211334`)은 연기 판 `RG_smoke_B`에서 멈췄다. 칸 끝에 run_bench가 Gazebo · bag 기록기에 함께 INT를 보냈는데 기록기가 10 s 안에 닫히지 않아 kill -9로 끝났고, bag에 `metadata.yaml`이 없어 `g_valid.py`가 bag을 열지 못했다(유효 조건 "모름" → 스크립트가 기준대로 멈춤). 다음을 고쳤다.
  - `tools/nav_bench/run_bench.sh`: 칸 끝에 bag 기록기를 먼저 INT로 닫고 30 s까지 기다린 뒤 나머지를 멈춘다(이 브랜치에서만).
  - `run_regen.sh`: `metadata.yaml`이 없으면 `ros2 bag reindex`로 metadata만 다시 만든다(mcap은 그대로, `<칸>/bag_reindex.txt`). 연기 판 bag도 이렇게 다시 만들었고(62.3 s 분량), 그 뒤 유효 조건은 모두 참이었다(regenerate_noises True 둘, 정착 줄 있음 · 없음, 지연 보상 요약 유효). 그래서 연기 판은 다시 돌지 않고 본 칸으로 넘어간다.
- **같은 때, Codex 검토(`48163b4e..6d211334`) 반영.** 모두 조이거나 실행 결함을 고치는 쪽이다.
  - 실시간 비를 모르는 판도 버린다(5절은 "0.9 미만"만 적었다).
  - 원자료에 구간이 빠진 판이 있으면 분석 판정도 "판정 못 함"이다(5절 문장대로). 실행 스크립트는 두 묶음의 빠진 판을 모두 본 뒤에 보충을 돈다.
  - 띠 판정은 반올림 전 거리로 한다(3절 열린 구간 그대로).
  - 장면 하나에 쓸 판이 없어도 본 구간의 띠 안 멈춤 · 실패 · 접촉을 본다.
  - `regenerate_noises` 읽기는 run_bench가 잠금을 잡고 그 칸을 시작한 뒤부터 한다(다른 controller_server의 답을 읽지 않게).
  - 1 · 4절의 소스 서술에 처음 설정 · optimizer fallback · progress 실패를 더했다.
- **19:05, `oe3` 본 칸이 도는 중 · 결과 보기 전.** Codex 재검토(`6d211334..18c76f60`) 반영. 모두 조이거나 실행 결함을 고치는 쪽이다.
  - 4절 2번(띠 밖 멈춤 X ≤ Y)은 X · Y의 쓴 구간이 두 장면 모두 다 찼을 때만 견준다. 덜 찼으면 "모름"이다(빠진 Y 구간에 멈춤이 있을 수 있음).
  - `regenerate_noises` 읽기는 읽기 직전과 직후에 칸이 아직 도는지 보고, 그 사이 칸이 끝났으면 버린다. 이 고침은 `e3_box` 칸부터 적용된다(`oe3` 칸은 이미 `18c76f60`의 실행 스크립트로 돌고 있었다. 도메인 79는 이 칸만 쓰고, 다음 칸은 이전 칸의 읽기가 끝난 뒤에 시작한다).
  - 쓸 판이 없는 장면이 있어도 요약 표를 만든다.
