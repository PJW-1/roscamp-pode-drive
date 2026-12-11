# 감속 회전 구간 shim(디벨롭 D1) 설계와 판 전 기준 (2026-12-12, 구현 · 판 전)

- 브랜치 `feat/turn-band-shim-2026-12-12`(origin/exp/mppi-a3h-2026-12-11 3052b8daf에서). 이 문서는 시험 · 구현보다 먼저 커밋한다.
- **기본 꺼짐.** 월요일(12-14) 실물에는 쓰지 않는다. 지금 실물 · 시뮬 기본 설정(`nav2_params.yaml`, A3g 블록)은 바꾸지 않는다.
- Gazebo 판은 이 일에서 돌리지 않는다. 창 3이 집 PC 잠금 차례(3번)에 돌린다(6절).

## 0. 왜

12-10 실물 기록(`origin/exp/mppi-a3-real-2026-12-10`의 `results/2026-12-10/mppi_a3_real/README_real_1210.md`, "한 바퀴 A3g만" 절, 사용자가 장애물을 옮긴 바퀴)에서 사용자가 "멈칫"이라 한 것은 멈춤이 아니라 가던 중 제자리 회전이었다(사용자 설명). 장애물을 옮긴 바퀴 구간마다 4 ~ 5번, 한 번에 1 ~ 3 s(같은 README: cart 구간 turn_s 8.7 s, 넘김 5번).
까닭: RotationShim은 켜짐/꺼짐뿐이다. 새 경로와 몸 방향이 `angular_dist_threshold`(A3g 0.5 rad ≈ 28.6°)를 넘으면 서서 돌고, 0.2 rad(`angular_disengage_threshold`) 밑에서 MPPI에 넘긴다. 장애물이 움직여 경로가 다시 그려질 때마다 이 일이 생긴다.

## 1. 설계

길과 어긋난 각 |a|(아래 정의)에 따라 세 구간으로 나눈다.

| |a| | 하는 일 |
|---|---|
| 29° 아래 | MPPI 그대로(이 shim은 안쪽 출력을 그대로 넘김) |
| 29° ~ 75° | **감속 회전 구간**: v = 0.12 − 0.09 · (|a| − 29°) / (75° − 29°) m/s(29° 0.12, 30° ≈ 0.118, 75° 0.03), w = 길 쪽으로 최대 1.0 rad/s. 돌수록 |a|가 줄어 v가 다시 오르고, 29° 밑에서 MPPI에 넘긴다 |
| 75° 넘음 | 지금처럼 제자리 회전(바깥 RotationShim이 한다) |

- **각 a의 정의:** RotationShim과 같다. 받은 경로(`setPlan`)의 첫 점에서 `forward_sampling_distance`(A3g 0.15 m) 이상 떨어진 첫 점을 고르고, 그 점을 로봇 자세의 틀(controller가 넘기는 `pose`의 frame)로 옮겨 몸 기준 atan2(y, x)를 잰다. 그런 점이 없으면 경로 끝점. 판정 도구 `tools/nav_bench/shim_metrics.py`의 `shim_angle`도 같은 정의다.
- **회전 w:** 목표 w = sign(a) · 1.0 rad/s. RotationShim처럼 받은 속도의 w에서 `max_angular_accel`(A3g 3.2 rad/s²) · 주기(1 / `controller_frequency`)만큼만 바꾼다. 그 뒤 상한 ±1.0으로 자른다(받은 |w|가 1.0을 넘으면 상한이 가속 한계보다 먼저).
- **속도 한계:** `setSpeedLimit`이 오면 안쪽에 넘기고, 구간 v도 같은 한계로 자른다(0 이하 = 한계 없음, 백분율이면 `turn_band_v_max` 기준).
- **goal 가까이:** 로봇이 경로 끝점에서 `turn_band_goal_dist_m`(0.2 m) 안이면 구간을 쓰지 않고 안쪽에 넘긴다. 도착 회전 · DelayCompShim 도착 단계(0.15 m)와 다투지 않게.
- **넘기지 못하는 경우:** 경로가 비었거나, 경로 점을 로봇 틀로 옮기지 못하면 안쪽에 넘긴다(구간을 쓰지 않음).

### 1.1 원호 검사(더하는 검사, 기존 검사는 그대로)

구간 명령 (v, w)를 내기 전에, 그 명령을 그대로 이어 갈 때 몸이 쓸고 지나갈 원호를 미리 본다.

1. 지금 자세에서 (v, w)로 굴린 자세를 `turn_band_check_s`(1.0 s, RotationShim `simulate_ahead_time`과 같은 값) 동안, 또는 길 쪽으로 돈 각이 |a|에 닿을 때까지(RotationShim 충돌 검사와 같은 끝) 본다. 가속 한계 때문에 w가 아직 길 반대쪽이면 각이 줄지 않으므로 `turn_band_check_s` 끝까지 본다. 자세 간격은 회전 0.05 rad 이하이면서 이동 0.01 m 이하(DelayCompShim `rollFree`와 같은 간격).
2. 자세마다 몸 직사각형(길이 0.12 m × 폭 0.112 m, 가운데가 회전 중심에서 x −0.018 m: x −0.078 ~ 0.042, y ±0.056)의 테두리 비용을 local costmap에서 읽는다(`FootprintCollisionChecker::footprintCostAtPose`, Nav2 검사와 같은 방식). 이 직사각형은 local costmap 다각형 발자국(x −0.076 ~ 0.040, y ±0.056)을 모두 덮는다(사방 2 mm 이하 더 큼).
3. 어느 자세라도 비용이 254(LETHAL) 이상이면 닿을 것으로 본다. 모름(255)은 costmap이 모름을 추적할 때만 닿음으로 본다(RotationShim · DelayCompShim과 같음).
4. 닿으면 속도를 줄여 다시 본다: v → v/2 → v/4 → 0(제자리 회전, 같은 w). 처음으로 닿지 않는 값을 낸다.
5. 제자리 회전까지 닿으면 구간 명령을 내지 않고 안쪽(MPPI)에 넘긴다. MPPI의 충돌 비평가와 바깥 RotationShim 검사가 그대로 일한다.

- 기존 검사는 하나도 바꾸지 않는다: MPPI CostCritic(`collision_cost` 1000000, `consider_footprint` true, `critical_cost` 300), RotationShim 충돌 검사(254), DelayCompShim 정착 · 도착 검사(254), costmap 설정.
- 알려진 한계(판 전): 원호는 지금 측정 자세에서 굴린다. 응답 지연(약 0.055 s) 동안의 이동(0.12 m/s면 7 mm 이하)은 넣지 않는다. 직사각형이 다각형보다 앞뒤로 2 mm 커서 일부만 덮는다. 원호 v는 명령값이고 실제 가속은 넣지 않는다.

### 1.2 사슬 어디에 끼우는가: 새 shim 패키지 `pode/pode_turn_band`

```
RotationShim(75°로 올림) → TurnBandShim(새) → TimingShim → DelayCompShim → MPPI
```

- **새 패키지로 한 까닭:**
  1. RotationShim은 Nav2 패키지라 고치지 않는다. 구간은 그 바로 안쪽에서 29 ~ 75°를 맡고, RotationShim 문턱을 75°(1.309 rad)로 올려 75° 넘는 것만 남긴다.
  2. TimingShim 안쪽에 넣으면 구간 명령도 `compute_ms`를 내어 판정 도구(`shim_metrics.label_cmds`)가 구간 명령을 MPPI 명령으로 잘못 가른다. TimingShim은 MPPI 계산 시간만 재야 한다.
  3. DelayCompShim은 이미 크고(776줄) 정착 · 도착 단계가 명령 토픽으로 넘김을 판단한다. 같은 코드에 넣으면 꺼짐일 때 같음을 보이기 어렵다. 새 패키지면 A3g 블록은 이 플러그인을 아예 부르지 않아 같음이 자명하다.
- **DelayCompShim 정착과의 관계:** 구간 명령(v > 0)은 정착이 보는 "RotationShim 꼴(v 0, w ≠ 0)"이 아니므로 구간에서 MPPI로 넘길 때 정착은 시작하지 않는다. 원호 검사로 제자리 회전(v 0)을 낸 뒤 넘기면 RotationShim 넘김과 똑같이 정착이 시작될 수 있다(의도대로).
- 구간 명령을 내는 주기에는 안쪽(TimingShim → DelayCompShim → MPPI)을 부르지 않는다(RotationShim과 같음).

### 1.3 파라미터 (모두 플러그인 이름 아래, 겹친 shim이 같은 namespace를 읽으므로 `turn_band_` 접두어)

| 이름 | 기본값 | 뜻 |
|---|---|---|
| `turn_band_inner_controller` | (없음, 필수) | 감쌀 controller(예: `pode_timing_shim::TimingShim`) |
| `turn_band_enabled` | **false** | 끄면 모든 호출을 안쪽에 그대로 넘긴다(출력 값 · 객체 그대로) |
| `turn_band_min_deg` | 29.0 | 구간 아래 끝(이 밑은 MPPI) |
| `turn_band_max_deg` | 75.0 | 구간 위 끝(넘으면 안쪽에 넘김 = 바깥 RotationShim이 이미 돌고 있어야 하는 각) |
| `turn_band_v_max` | 0.12 | 아래 끝 속도 m/s |
| `turn_band_v_min` | 0.03 | 위 끝 속도 m/s |
| `turn_band_w` | 1.0 | 구간 회전 rad/s |
| `turn_band_check_s` | 1.0 | 원호 검사 시간 s |
| `turn_band_goal_dist_m` | 0.2 | 경로 끝 이 거리 안에서는 구간을 쓰지 않음 |
| `turn_band_body_length` · `_width` · `_offset_x` | 0.12 · 0.112 · −0.018 | 원호 검사 몸 직사각형 |
| `forward_sampling_distance` · `max_angular_accel` | RotationShim이 선언한 값(없으면 `turn_band_` 같은 이름 0.15 · 3.2) | 각 정의 · w 변화 한계 |
| `summary_level` | info | 끝 요약 줄 수준(TimingShim · DelayCompShim과 같은 이름) |

- 수치 파라미터는 켰을 때만 선언 · 읽는다(DelayCompShim처럼: 꺼짐이면 타입이 틀린 덮어쓰기로 실패하지 않는다).
- 켜려면 블록 하나에서 네 가지를 같이 바꾼다: RotationShim `primary_controller: pode_turn_band::TurnBandShim`, `turn_band_inner_controller: pode_timing_shim::TimingShim`, `turn_band_enabled: true`, 그리고 RotationShim `angular_dist_threshold: 1.309`(75°). 시뮬 덮어쓰기 `sim/fleet_gz_sim/nav_overrides/mppi_turnband.yaml`의 `FollowPathMPPI_G_settle_A3_e_f_g_tb`(A3g 블록에 이 네 줄만 다름, 시험이 확인).
- 켜면 `turn_band_max_deg`는 RotationShim `angular_dist_threshold`와 같아야 한다(다르면 configure에서 실패). 꺼짐이면 보지 않는다.
- 끝(deactivate) 요약 줄: `turn_band <이름>: calls=… band_cycles=… slowed_cycles=… rotate_cycles=… blocked_cycles=… goal_skip_cycles=…`.

## 2. 판 전 기준 (사용자 원문, 2026-12-12)

> "가던 중 제자리 회전 횟수와 0.5 s 넘는 멈춤 횟수가 A3g보다 적음, 닿음 0, 몸 최소 거리 ≥ A3g − 0.005 m, 구간 시간 ≤ A3g."

비교 대상: 같은 장면 · 같은 칸에서 번갈아 돈 A3g(`FollowPathMPPI_G_settle_A3_e_f_g`)와 TB(`FollowPathMPPI_G_settle_A3_e_f_g_tb`) 각 5판.

### 2.1 셈 정의 (기존 도구에서 찾은 것과 새로 정한 것)

- **가던 중 제자리 회전 횟수 (기존 정의 + 출발 제외 하나 더함):** 기존 `tools/nav_bench/shim_metrics.py`(12-02 실물 정의를 옮긴 것)의 rot 조각을 센다.
  - rot 명령: 같은 controller의 `compute_ms`가 명령 15 ms 앞 ~ 5 ms 뒤 안에 없고 v == 0, w ≠ 0인 명령. 조각: rot 명령이 0.15 s 안 간격으로 이어진 것.
  - 기존 분류: 시작 때 goal 0.05 m 안 = goal(도착), 시작 전 0.3 s 안에 경로 도착이 있으면 첫 경로 = first / 중간 경로 = mid, 나머지 other. 기존 `mid_reint_n`은 mid만 센다.
  - **이 판의 셈:** mid + other 조각 수. 다만 시작 때 로봇이 그 구간 출발 자리에서 0.05 m 안이면(출발 회전) 뺀다. 까닭: 구간이 내는 제자리 회전(원호 검사 4 · 5번)은 경로 도착과 묶이지 않아 other로 가므로 mid만 세면 놓친다. 도착 회전은 goal 분류와 DelayCompShim 도착 단계(TimingShim 안쪽이라 `compute_ms`와 짝지어져 mppi로 감)로 빠진다.
  - 판정 수: 칸의 유효 5판 합. **TB 합 < A3g 합**(엄격).
- **0.5 s 넘는 멈춤 횟수 (새로 정함, 기존 지표에 없음):** 기존 `time_split`(`tools/nav_bench/metrics.py`)의 "멈춤" 분류를 그대로 쓴다: 첫 0 아닌 명령 뒤, |v| < 0.005이고 |w| < `turn_wz`(장면 0.3 rad/s)인 명령. 이런 명령이 이어진 덩어리의 길이(첫 멈춤 명령 시각부터 다음 멈춤 아닌 명령 시각, 없으면 구간 끝까지)가 0.5 s를 넘으면 한 번. 덩어리 시작 때 참값 위치가 goal에서 `arrive_m`(0.10 m) 안이면 도착 멈춤으로 보고 뺀다. 기존 `blocked`(10 s 창)와 `stop_s`(합계 시간)는 횟수를 주지 않아 새로 정했다.
  - 판정 수: 유효 5판 합. **TB 합 < A3g 합**(엄격).
- **닿음:** 기존 `collisions`(몸 다각형과 장애물 면 실제 거리 ≤ `collision_m` 0.005 m인 사건 수). TB 5판 합 = 0.
- **몸 최소 거리:** 기존 `body_min_m`(참값 자세의 몸 다각형과 장애물 · 벽 · 진열대 면 사이 최소 거리). TB 5판 최소 ≥ A3g 5판 최소 − 0.005 m.
- **구간 시간:** 기존 `time_s`(goal 보낸 때부터 결과까지 sim 초). TB 5판 평균 ≤ A3g 5판 평균.

### 2.2 판정 규칙

- 유효 판: 실시간 비 ≥ 0.9(`a4_analyze.RTF_MIN`, 모자라면 보충 칸 `<칸>_r1`에서 채움, A3h와 같은 `merge_cell`). 실시간 비를 모르는 판(`wall_s` 없음)은 유효 판으로 치지 않는다. controller마다 유효 5판이 안 되면 "판정 못 함".
- **더한 조건(조임, 원문에 없음):** TB 성공(Nav2 SUCCEEDED + goal 0.10 m 안) 5/5. 성공 못 한 판의 시간이 구간 시간 비교를 흐리지 않게.
- **장면이 현상을 재현했는가:** A3g 가던 중 제자리 회전 합이 0이면 "적음"을 채울 수 없다. 이때는 "판정 못 함(장면이 회전을 만들지 못함)"으로 내고 장면을 다시 정한다(통과로 치지 않음).
- **멈춤 비교가 불가능할 때:** A3g 0.5 s 멈춤 합이 0이면 원문 "적음"은 채울 수 없다. 이때 그 항목은 "판정 못 함(A3g 멈춤 0)"이고, TB도 0이면 받아들일지는 사용자 결정 거리로 남긴다(도구가 정하지 않음).
- 등급: 모두 채움 = **통과**, 하나라도 못 채움 = **미달**, 못 채운 것이 없고 판정 못 함이 있으면 **판정 못 함**.
- 통과해도 실물에 넣는 것은 별도 사용자 결정이다(월요일 실물에는 쓰지 않음).

## 3. 시험 (구현 전에 먼저, gtest `pode/pode_turn_band/test/test_turn_band_shim.cpp`)

1. 꺼짐: 안쪽 출력을 그대로, 받은 자세 · 속도 객체를 그대로 넘긴다. 수명 주기 · setPlan · cancel · reset · setSpeedLimit을 넘긴다.
2. 각도별 속도: 29° 아래는 안쪽, 29°(경계) 0.12, 30° ≈ 0.118, 52° 0.075, 75°(경계) 0.03, 75° 넘으면 안쪽.
3. 회전 상한: w 크기 ≤ 1.0, 방향은 길 쪽(좌우 둘 다), 받은 w에서 가속 한계만큼만 변함.
4. 원호가 254에 닿으면 감속, 감속해도 닿으면 제자리 회전(v 0), 그것도 닿으면 안쪽에 넘김.
5. goal 가까이 · 빈 경로는 안쪽에 넘김. 잘못된 파라미터는 configure에서 실패.

## 4. Gazebo 장면 (준비만, 돌리지 않음)

- 장면 `results/2026-12-12/turn_band/scenes/tb_drop.yaml`, 장면 이름 `tb_drop`: V4s와 같은 출발(O_IN 0.49, 0.625, 110°) · goal(M_E 1.645, 0.55, 0°), 가운데 통로.
- 12-10 "장애물 옮긴 바퀴"처럼: 로봇이 x 0.62를 넘으면 시연 카트(0.12 × 0.10 × 0.25 m)가 경기장 밖(0.90, 1.40)에서 2.0 m/s로 미끄러져 통로 안 (0.90, 0.645)에 놓인다(`start_x` · `once`, `tools/nav_bench/movers.py` 기존 기능). 카트 남쪽 면 0.595와 남쪽 진열대 윗면 0.404 사이 틈 0.191 m(12-10 실물 19 cm 틈과 같은 폭), 북쪽 틈 0.059 m(못 지남). 가던 경로가 카트 앞 약 0.2 m에서 남쪽으로 크게 꺾여야 한다.
- 장면은 Gazebo에서 아직 확인하지 않았다. A3g가 이 장면에서 가던 중 회전을 만들지 못하면 2.2절대로 "판정 못 함"이다.

## 5. 칸 계획

- `results/2026-12-12/turn_band/plan_tb.txt`: 칸 하나 `TB_drop`, controller `FollowPathMPPI_G_settle_A3_e_f_g FollowPathMPPI_G_settle_A3_e_f_g_tb` 번갈아(ABBA) 각 5판, 덮어쓰기 `sim/fleet_gz_sim/nav_overrides/mppi_turnband.yaml`. 돌아가기는 RPP(`back_controller: FollowPathGoal`, 재지 않음).
- 조건은 A3h 판과 같다: 좁은 틈 costmap(이 브랜치 1e758c3bc), 전역 1 cm 지도(`nav_map_variant:=a1`).

## 6. 판 명령 (창 3, 집 PC 잠금 차례 3번에)

```bash
# Git Bash(Windows): 커밋 값(WSL git은 Windows worktree를 못 읽는다)
C=$(git -C C:/Users/pjw/ros2camp/wt/turnband-1212 rev-parse --short HEAD)
# WSL: 스크립트 파일로 돌린다(MSYS_NO_PATHCONV=1 wsl -e bash <스크립트>). 스크립트 안:
S=/mnt/c/Users/pjw/ros2camp/wt/turnband-1212/results/2026-12-12/turn_band/scripts
bash $S/run_tb.sh build              # 칸 2에서 colcon build → ~/gg_build/turnband/install
bash $S/run_tb.sh check              # 설치본 플러그인 · 덮어쓰기 확인 + 칸 목록 --dry(Gazebo 없음)
TB_COMMIT=$C bash $S/run_tb.sh run   # 사슬(TB_SLOT 칸, 기본 1). 남의 Gazebo를 끊지 않음
bash $S/run_tb.sh judge              # 판정 → results/2026-12-12/turn_band/judge/summary.md
```

- 도메인 `TB_DOMAIN`(기본 92. 12-12 04:53 첫 판에서 151이 `isolation.py` 범위 43~101 밖이라 launch가 거절해 고침), 원자료 `~/gz_runs/turn_band_2026-12-12/`(git 밖).
- 예상 시간: A3h 판이 80구간을 60.6분에 돌았다(구간당 약 45 s, 돌아가기 · 칸 준비 포함). 이 칸은 10구간이라 약 8분 + Gazebo 띄우기 · 확인 약 3분 = **약 11분**(실시간 비가 떨어져 보충 칸이 생기면 더).

## 7. 바꾼 기록

- 2026-12-12 02시: 처음 씀(시험 · 구현 전).
- 2026-12-12 03시(판 전, Codex 검토 반영): 원호 검사 끝을 "길 쪽으로 돈 각"으로 고침(반대쪽 w면 check_s 끝까지), w 상한이 가속 한계보다 먼저임을 적음, 실시간 비를 모르는 판을 유효 판에서 뺌(조임), 장면 카트의 놓인 yaw를 0으로 고침(전에는 마지막 구간 방향 −90°로 놓여 남쪽 틈이 0.181 m였음, 지금 0.191 m). 판정 기준 수치는 바꾸지 않았다.
