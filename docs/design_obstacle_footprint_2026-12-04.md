# 막힘 판정을 실제 발자국으로(기본 끔): 설계 (2026-12-04)

바탕 main `b5b850d8`, 브랜치 `feat/obstacle-footprint-2026-12-04`. 첫 판(`6e02dcbe`)은 구현 전에 커밋했고,
Codex 설계 검토 지적 6건을 반영한 이 판으로 구현한다(바꾼 곳은 끝의 "검토 반영" 절).
[확정]은 코드 · 설정 · bag을 읽어 확인한 것, [추측]은 확인하지 않은 것이다.

## 0. 사용자 가설과 다른 점(코드 확인) — 먼저 읽을 것

배경 가설: (1) 전역 경로가 장애물에 바짝 붙음 → (2) 그 경로가 local costmap 위험 칸(원형 패딩)을 지나 pode_fsm 막힘 판정(LOCAL_YIELD)이 걸림
→ (3) MPPI `vx_min` −0.05로 살짝 후진. 사용자 결정은 "실제 발자국으로 막힘을 판정"이다.

### 0.1 다른 점 1: v7의 장애물 장면은 모두 nav_goal 구간이고, 그 구간에서 pode_fsm은 costmap을 보지 않는다 [확정]

- v7의 HALL 안 이동(가운데 통로 O_IN ↔ M_E, E-3 ↔ Q2, 넓은 곳 O_OUT · O_IN ↔ E-x)은 모두 `nav:` 이음이라 Nav2 goal로 간다
  (`pc/fleet_core/fleet_core/data/fleet_map_v7.yaml:108-121`). FollowPath(관제 꺾은선)는 도크 줄 · 급행 · 충전 칸 출입뿐이다(같은 파일 `:88-107`).
- pode_fsm은 nav_goal이면 `NavGoal`을 만들고(`pode/pode_fsm/pode_fsm/core.py:170`), 그 감시(`yield_nav.py:20-76`, `nav_goal.py:103-118`)는
  **움직임 정체만** 본다. costmap 판정(`obstacle` 콜백)은 `Move`(follow_path)에서만 불린다(`obstacle_watch.py:14-65`, `core.py:358`).
- nav_goal의 LOCAL_YIELD(상태 RECOVERING)는 Nav2 goal을 취소하지 않는다. 진행 없음 1 s → 기다림 2 s → 앞 반직선(`_ray`)에 양보할 **로봇**이 있을 때만
  pode_fsm이 후진을 보내고, 없으면 BLOCKED 표시만 한다(`yield_nav.py:26-60, 104-114`). BT에는 BackUp · Spin이 없다
  (`pode/pode_nav_config/bt/navigate_to_pose_w_replanning_and_recovery_goal_keep.xml:16-18`).
- `tools/nav_bench/run_bench.sh:57`은 `fsm:=false`로 띄운다. `f_cart` · `e3_box` 같은 nav_bench 장면에는 pode_fsm이 아예 없다.

### 0.2 다른 점 2: pode_fsm의 지금 판정은 원형 8.5 cm가 아니라 그보다 가늘다 [확정]

- 판정은 앞 경로 중심선 점(0.02 m 간격, 0.5 m)의 칸 비용이 99 이상인지다(`costmap.py:8, 40-46`, `obstacle_watch.py:98-107`, `params.py:24-26`).
  OccupancyGrid의 99는 Nav2 253(INSCRIBED), 100은 254(LETHAL)이다.
- local costmap 다각형(`nav2_params.yaml:323`)은 내접 반지름 0.040 m(앞 모서리 x 0.040), 외접 0.0845 m다(직접 계산).
  해상도 0.025 m라 INSCRIBED 칸은 치명 칸의 이웃 8칸(칸 거리 1, √2 ≤ 1.6)이다. 즉 지금 판정은 "중심선이 치명 칸 바로 옆 칸을 지나는가"이고,
  옆으로 닿는 거리는 대략 2.5~3.75 cm다(칸 양자화로 최대 약 5 cm). 실제 반폭 5.6 cm보다 **좁다**.
- 8.5 cm 원은 관제 쪽 값이다(`fleet_params.yaml:60` `footprint_radius_m`). global costmap은 정사각형 반변 0.06 + 패딩 0.01 = 내접 0.07 m로
  NavFn 경로를 치명 칸 중심에서 약 3칸(7.5 cm) 밖으로 둔다(`nav2_params.yaml:357-359, 383-386`). 장애물 면은 칸 안 어디든 있을 수 있어 몸과의 틈이 1 cm 아래로 줄 수 있다.

### 0.3 12-03 실물 bag(주 세션 확인, 주문 판 3 O_OUT → E-1 nav_goal 다리, 로봇 한 대)

- [확정] 관제의 `LOCAL_YIELD wait` 세 번은 pode_fsm 상태 RECOVERING이었고, 셋 다 진행 없음 1 s 뒤의 정체 대기(nav_goal 감시)였다. 각 RECOVERING 앞에서 MPPI가 먼저 섰다.
- [확정] 그 다리의 NavFn `/plan` 18개는 물체로 보이는 점 덩어리의 칸 중심에서 6.4~11.3 cm를 지났다(가설 (1)과 맞음. 덩어리가 사용자가 둔 상자인지는 [추측]).
- [추측] 두 번째 RECOVERING 동안의 후진 명령 7표본(−0.02~−0.055 m/s)은 로봇 한 대 판이라 pode_fsm 후진(로봇이 앞에 있을 때만)이 아니고
  MPPI(`vx_min` −0.05, `nav2_params.yaml:244`) 쪽으로 보인다. controller 로그가 없어 확정하지 못했다.
- 정리는 주 세션이 이 브랜치 `results/2026-12-04/obstacle_footprint/real_bag_1203/`에 커밋한다.

### 0.4 결론과 제안(제안만, 이 트랙에서 코드는 하지 않음)

- 12-03의 멈칫 · 후진은 Nav2 쪽이다: NavFn 경로가 물체에 붙고(0.3), MPPI가 서고, 후진은 MPPI `vx_min`으로 보인다 [추측: 후진 출처].
  **pode_fsm 발자국 판정으로는 nav_goal 구간이 바뀌지 않는다.** MPPI CostCritic은 이미 다각형 발자국으로 충돌을 본다
  (`nav2_params.yaml:262-270` `consider_footprint: true`). 그래서 bag의 "MPPI가 선다" 현상도 이 변경으로 줄지 않는다.
- 근본 방향 제안: (a) 전역 경로를 발자국으로 계획 — Smac Lattice 트랙(`feat/obstacle-footprint-smac-2026-12-04`), 또는 6절 물러남의 패딩,
  (b) MPPI 쪽 — `vx_min` 0(후진 없앰)과 비용 critic(local inflation 반지름 0.15 · 계수 3.0의 넓은 비용 띠, `nav2_params.yaml:342-345`, 이 띠가
  경로 추종과 다투어 서게 만드는 것으로 보임 [추측]).
- 아래는 지시대로 pode_fsm follow_path 막힘 판정에 발자국을 **더하는**(기본 끔) 설계다. 켜면 막힘은 늘기만 하고 줄지 않는다(2절). 기대 효과는
  follow_path 구간(도크 줄 · 급행 · 충전 칸)에서 옆을 스치는 물체를 놓치지 않는 정확성이고, 12-03 증상의 해결책은 아니다.

## 1. 지금 코드 정리

| 무엇 | 위치 | 내용 |
|---|---|---|
| costmap 받기 | `node.py:99, 185, 368-374` | `local_costmap/costmap`(OccupancyGrid, odom 틀) 최신 한 장과 받은 시각. local은 갱신 5 Hz · 발행 2 Hz(`nav2_params.yaml` local `update_frequency` · `publish_frequency`) |
| 판정 콜백 | `node.py:468-478` | 점을 costmap 틀로 옮겨 `obstacle_on(grid, points)`(99 이상). 격자의 나이는 보지 않는다. `no_motion`이면 늘 거짓 |
| 판정 함수 | `costmap.py:40-46` | 점마다 `cost_at`, 99 이상이면 참 |
| 앞 점 | `obstacle_watch.py:93-107` | 보낸 선(`g.sent`) 또는 관제 경로에서 지금 투영점부터 `block_lookahead_m` 0.5 m를 `block_sample_m` 0.02 m 간격으로 |
| 막힘 감시 | `obstacle_watch.py:14-65` | Move이고 1 s 넘게 섬(`block_report_s`), 또는 기다림 · 막힘 · 보고 유지 중일 때만 판정(`:30-42, 78-90`). 보이면 LOCAL_YIELD 시작 또는 BLOCKED, 1 s 안 보이면 해제 · 다시 보내기 |
| LOCAL_YIELD(Move) | `yield_moves.py:29-66, 73-95` | CancelNav → 2 s 기다림 → 1 s 트이면 다시 보냄. 안 트이면 앞에 양보할 로봇이 있을 때만 후진 0.10 m, 아니면 BLOCKED |
| 결과 처리 | `core.py:261-268` | FollowPath ABORTED 뒤 앞이 막혔으면 기다림 |
| 복구 감시 | `recovery.py:75-106` | 재시도 시간 초과 뒤 앞이 막혔으면 BLOCKED, 아니면 실패 |
| nav_goal 감시 | `yield_nav.py:20-114`, `nav_goal.py:103-118` | costmap 안 봄. 정체 → 기다림 → (로봇 앞이면) 후진 → BLOCKED. 10 s 정체면 BLOCKED |
| BLOCKED 보고 | `core.py:117-123`, `node.py:669-672` | 상태 BLOCKED와 앞 장애물 점(`nearest_ahead`, 치명 칸, 반폭 0.12 m, 0.30 m, `obstacle_report.py:32-46`) |
| 관제 반응 | `pc/fleet_core/fleet_core/traffic/zone/blocked.py:26-73` | BLOCKED 10 s(`blocked_mark_s`)면 앞 점의 로봇에게 양보 요청 또는 그 길 막힘 표시, 60 s면 실패. LOCAL_YIELD는 사건 기록만(`:249-258`) |
| 파라미터 | `params.py:20-26, 59-62`, `params_ros.py:8-25, 39` | `block_*`, `local_*`. 실물과 시뮬 같은 기본값 |
| Nav2 발자국 | `nav2_params.yaml:323-325`(local 다각형, 패딩 0), `:357-359`(global 정사각형 + 0.01) | 시뮬도 같은 파일을 쓴다(`sim/fleet_gz_sim/fleet_gz_sim/fleet_check.py:28`이 같은 값을 읽는다) |
| 헤드리스 | `sim/fake_robots` | pode_fsm의 `params` · `local_yield` · `backup` 조각만 가져다 쓰고, costmap 판정 · `node.py`는 쓰지 않는다 |

## 2. 판정 규칙(켰을 때)

- **켜면 "지금 판정(중심선 점 99 이상) OR 발자국 판정"이다.** 지금 막힘이던 경로는 켜도 막힘이다. 그래서 LOCAL_YIELD 시작, 기다림 중 다시 보내기,
  BLOCKED 해제, 결과 · 복구 뒤 판정 어디에서도 켬이 끔보다 트이는 일이 없다(무작위 격자 시험으로 묶는다).
- 자세 목록:
  1. 지금 자세(`PodeFsm.footprint_view()`가 주는 마지막 tick 자세).
  2. 지금 자리에서 지금 방향 → 경로 첫 방향까지 짧은 쪽으로 도는 중간 자세들(0.2 rad 간격. 뒤 모서리 0.0845 m가 한 간격에 17 mm 움직이고
     두 자세 사이 빈 틈의 깊이는 1 mm 안이라 2.5 cm 칸 사각형이 그 틈에만 들어갈 수 없다).
  3. 경로 자세: 앞 점(`_ahead`, 0.02 m 간격, 0.5 m, 26점 안팎)마다, 방향은 다음 **다른** 점을 향한 방향. 같은 점이 이어지거나 마지막 점이면 앞 방향을 잇고,
     처음부터 다른 점이 없으면(경로 끝에 선 로봇) 지금 방향을 쓴다. 그 가운데 간격 0.04 m 이하가 되게 솎아 남긴다(처음 · 끝은 늘).
     몸의 앞뒤 길이가 옆 끝(반폭 0.056 m)에서도 0.058 m라 0.04 m 간격이면 자세 사이가 이어진다(시험으로 묶음).
  4. 앞 점이 경로 끝까지 닿고(남은 길 ≤ 0.5 m) 끝에서 방향을 맞추는 goal(`final_goal` 참, `free_heading` 거짓)이면, 마지막 자리에서 목표 방향까지 도는 자세들.
  점과 자세는 costmap 틀로 옮긴다(방향에 틀 회전을 더한다).
- 자세마다 local costmap 다각형(`nav2_params.yaml:323`과 같은 14점, `costmap.py`의 상수. 두 값이 같은지 시험으로 묶는다)을 놓고,
  **치명 칸(비용 100)의 사각형 전체**가 다각형(계산은 그 볼록 껍질, 아래 "계산")과 겹치거나 `block_footprint_margin_m` 안이면 막힘이다.
  칸 중심만 보지 않으므로 물체가 칸 가장자리에 있어도 놓치지 않는다(대신 최대 칸 대각선 3.5 cm까지 보수적으로 본다).
  99(INSCRIBED) · inflation 칸은 발자국 쪽에서 보지 않는다(지금 판정 쪽이 본다). 미지 칸(−1)은 막힘이 아니다(지금과 같다).
- 여유 `block_footprint_margin_m` 기본 0.0 m(0 이상만 받는다).
- 격자 나이: 받은 지 2 s(`obstacle_report.MAX_AGE_S`와 같은 값)가 넘은 격자면 발자국 판정을 하지 않고 지금 판정만 쓴다(local 발행 2 Hz라 보통 0.5 s 안).
- 계산(분리축): 다각형 대신 그 **볼록 껍질**을 쓴다. 오목한 꼭짓점 넷이 껍질 변에서 2 mm 안이라 몸을 그만큼 넓게 볼 뿐이다(막힘이 느는 쪽).
  모든 자세를 덮는 칸 사각형을 한 번 훑어 치명 칸만 고르고, 칸마다 자세 순서로 (껍질 둘레 사각형과 칸 사각형이 떨어지면 건너뛰기 → 껍질 변의 바깥 법선마다
  "칸 사각형이 그 변 밖에 있는가"를 내적 하나로 검사) 하여, 어느 축에서도 떨어지지 않으면 바로 참을 돌려준다. 볼록 다각형과 축 정렬 사각형에서는 이 축들로
  겹침이 정확히 갈린다. `block_footprint_margin_m`은 각 축에서 껍질을 그만큼 밀어 보므로 모서리 쪽은 원 여유보다 조금 넓다(막힘이 느는 쪽).
  처음 구현(칸마다 다각형 변 14개와 선분 · 사각형 교차를 함수로 검사)은 PC 최악 배치 p95가 11.2 ms(거리 계산까지 하던 첫 판),
  1.3~1.9 ms(교차만, 둘레 사각형 거르기), 1.4~2.1 ms(자세 솎기 더함)로 판 전 기준 2.2(PC p95 ≤ 1.0 ms)를 넘어서 이렇게 바꿨다(REPORT에 네 판의 숫자).
- scan 원시 점("장애물 점")은 이번에 쓰지 않는다. pode_fsm에는 scan 입력이 없고, 레이저 틀(실물은 뒤로 돌려 단 rplidar) → map 변환과 scan 시각 기준
  자세 보간이 필요하다. 그래서 정밀도는 local costmap 해상도(2.5 cm)와 그 갱신 지연에 묶인다. 벽 1~3 cm를 가르려면 scan 점이 필요하다(3절).

## 3. 벽과의 관계

- local costmap은 정적 층이 없고 라이다만 찍는다(`nav2_params.yaml:327`). 벽도 라이다로 보인 치명 칸이고 장애물과 구분하지 않는다.
- 운반 로봇: follow_path 구간은 도크 줄 · 급행 · 충전 칸이다. 칸 사각형 기준이라 벽과 몸 사이가 칸 크기(2.5 cm)보다 좁으면 선 채 1 s 뒤 막힘이 될 수 있다.
  충전 칸(E-x ↔ P-x, 칸막이 사이)이 가장 좁다 [추측: 실제 틈은 재지 않음]. 켜기 전 회귀 대상이다.
- 청소 로봇(FollowWall이 벽 1~3 cm 추종): 칸 사각형 기준이면 1~3 cm 벽은 대부분 닿음으로 본다. 지금 판정은 몸 옆 1 cm 벽을 보지 않는다
  (중심에서 6.6 cm = 2.6칸). **그래서 청소 로봇에는 켜지 않는다.** 플래그는 로봇마다 pode_fsm 파라미터라 따로 줄 수 있다.

## 4. 플래그와 상태 전이

- `FsmParams.block_footprint: bool = False`, `FsmParams.block_footprint_margin_m: float = 0.0`(`pode/pode_fsm/pode_fsm/params.py`, 음수는 거절).
  ROS 파라미터 같은 이름(`params_ros.py`), launch 인자 `block_footprint`(`pode_fsm.launch.py`, 기본 `false`) · `block_footprint_margin_m`.
  실물 `start.sh`와 Gazebo launch에는 넣지 않는다(돌릴 칸이 없음, 판 전 기준 문서 3절).
- 바꾸는 곳은 `node.py`의 판정 콜백 하나와, 그 콜백이 지금 자세 · 끝 방향을 읽는 `PodeFsm.footprint_view()`다. 끄면 콜백은 `obstacle_on`을 그대로 부른다.
  상태 기계의 판단 코드(`core.py`, `obstacle_watch.py`의 감시, `yield_*.py`)는 바꾸지 않는다.
- 켰을 때 바뀌는 전이(모두 Move, follow_path 구간): 발자국이 치명 칸에 닿는 경우가 막힘에 **더해진다**.
  - 1 s 섬 + 앞 막힘 → LOCAL_YIELD 시작(`obstacle_watch.py:42-45`): 옆 · 제자리 회전 중 뒤 모서리의 치명 칸에도 시작한다.
  - LOCAL_YIELD 기다림 중 트임(`yield_moves.py:51-58`), BLOCKED 해제(`obstacle_watch.py:53-66`), 결과 뒤(`core.py:264`), 복구 끝(`recovery.py:102`):
    발자국도 비어야 트인다. 그만큼 기다림 · BLOCKED가 길어질 수 있다.
- 바뀌지 않는 것: nav_goal 감시 전체, `nearest_ahead`(BLOCKED 보고 점), `clear_answer`(CheckClear), 관제, 헤드리스.
- 별도 결정(구현하지 않음): nav_goal의 "정체 → BLOCKED"에 "Nav2 경로 앞 발자국 충돌이 있을 때만"을 더하는 안. 경로가 없거나 오래됐을 때,
  장애물이 아닌 정체에서 BLOCKED 보고를 억제할 수 있으므로 이 트랙에서는 다루지 않는다.

## 5. Pi 4 CPU 부담

- 판정은 tick(20 Hz, `node.py:626`)마다가 아니라 Move이고 (1 s 넘게 섬 / 기다림 / 막힘 / 보고 유지) 때만 불린다(`obstacle_watch.py:30-42, 78-90`).
  달리는 동안에는 부르지 않는다. LOCAL_YIELD 기다림 중에는 tick마다 한 번(`yield_moves.py:46-51`).
- PC 측정은 **선별용 추정**이다: 3 m × 3 m(120 × 120칸) 격자, 앞 0.5 m 경로로 끔 · 켬(경로 자세만 · 회전 자세까지) 판정을 2000번씩 재어
  평균 · 가운데값 · p95 · 최대를 적는다. 배치: 빈 곳, 옆 상자 하나, **최악**(경로 양옆에 몸에 닿지 않는 벽 칸 두 줄씩, 일찍 끝나지 않음).
- PC → Pi 4 배율은 검증된 값이 없다. 참고로 같은 저장소의 C++ MPPI가 PC 평균 약 0.93 ms(`docs/report_2026-11-26_pi4_compute.md:110-111`의 L0 3.21 ms × 0.29),
  Pi 4 가운데값 9.14 ms(`results/2026-12-02/mppi_pi4_real/README.md:20`)였다(평균 대 가운데값, C++ 대 Python이라 그대로 옮길 수 없다).
  pode_fsm은 실물에서 이미 평균 0.48 코어를 쓴다(같은 파일 `:54`).
- **켜기 전에 Pi 4에서 대표 부하와 최악 배치의 p95, 그리고 제어 주기(20 Hz tick) 지연을 재야 한다.** 상한과 방법은 판 전 기준 문서 2절.
- PC 결과(최종 구현, i7-10700K WSL, Python 3.12, 2000번): 끔 0.010 ms(모든 배치). 켬 경로 자세만: 빈 곳 평균 0.136 · p95 0.155,
  옆 상자 0.135 · 0.160, 최악(45도 경로 양옆 벽 104칸, 닿지 않음) 0.198 · 0.217 ms. 켬 회전 포함: 빈 곳 0.222 · 0.281, 옆 상자 0.216 · 0.254,
  최악 0.315 · 0.350 ms(최대 0.581). 판 전 기준 2.2(p95 ≤ 1.0 ms)를 채운다. Pi 숫자가 아니다.

## 6. 감당이 안 될 때 물러남

- Pi 측정이 상한을 넘거나, 회귀에서 충전 칸 · 도크 줄 헛막힘이 생기면 이 플래그를 켜지 않는다.
- 물러남(이 트랙에서 구현하지 않음): global costmap 패딩을 "AMCL 최대 오차 + 1 cm ≈ 3.5 cm"로 올려 NavFn 경로를 장애물에서 떼어 놓는다
  (`nav2_params.yaml:359` `footprint_padding` 0.01 → 0.035. global 정사각형 반변 0.060 m(`:357`) 기준 내접 반지름 0.07 → **0.095 m**).
  E-2 · E-3(충전 칸 앞, 칸막이 사이)은 0.095 m로 길이 막히는지 다시 봐야 하고, 막히면 예외가 필요하다. 방법 후보: (a) keepout처럼 그 자리만 비용을 낮추는 마스크,
  (b) E-x로 가는 마지막 조각을 FollowPath로. Smac Lattice 트랙과 겹치므로 그 결과를 본 뒤 정한다.

## 7. 시험

- `test/test_costmap_footprint.py`: 옆 0.05 m 치명 칸(끔 거짓, 켬 참), 칸 중심은 반폭 밖이지만 칸 가장자리가 안(켬 참), 옆 칸 가장자리 0.0625 m(둘 다 거짓, 여유 0.01이면 참),
  경로 위(둘 다 참), 99만 있는 칸(발자국 거짓, 켬은 합집합이라 참), 켬이 끔보다 트이지 않음(무작위 200), 끔이 `obstacle_on`과 같음(무작위 200), 미지 칸,
  마지막 자세 앞, 자세 방향 규칙(같은 점 · 끝), 제자리 회전 자세(간격 0.2 rad, 처음 · 끝), 경로 자세 솎기(간격 ≤ 0.04 m, 처음 · 끝)와 솎은 자세 사이 옆 칸,
  뒤 모서리만 지나는 칸을 회전 자세로 봄, 분리축 판정이 칸 안 21 × 21 표본 겹침을 놓치지 않음(무작위 3000), 껍질이 2 mm 안, 몸 방향, 격자 회전,
  오래된 격자, 기본값 끔 · 음수 여유 거절, ROS 파라미터 선언, `footprint_view`(끝 0.5 m 안에서만 끝 방향), 상수 다각형이 `nav2_params.yaml`과 같음.
- `test/test_launch.py`: launch 인자 기본 끔과 노드 파라미터 연결.
- 패키지 시험 전부(`pode_fsm`).

## 검토 반영(Codex 설계 검토 `b5b850d8..6e02dcbe`, 주 세션 전달)

1. 바꾸기 → 더하기: 켜면 지금 99 판정 OR 발자국(2절 첫 줄, 4절). 막힘은 늘기만 한다.
2. 경로 접선 자세만 보던 것에 지금 자세, 지금 → 경로 방향 회전 자세, 끝 → 목표 방향 회전 자세를 더하고, 같은 점이 이어질 때의 방향 규칙을 정했다(2절 자세 목록).
3. 칸 중심 → 칸 사각형 겹침(2절). 격자가 2 s보다 오래되면 지금 판정만(2절). scan 점을 쓰지 않는 까닭과 한계(2절 끝).
4. bag의 MPPI 정지는 이 변경으로 줄지 않는다는 점, 후진 출처는 [추측](0.3 · 0.4절). 2단계 BLOCKED 억제안은 구현하지 않고 별도 결정으로만(4절 끝).
5. CPU: 20배 상한을 버리고 PC는 선별용, 평균 · p95 · 최악 배치, 켜기 전 Pi 측정 필수(5절, 기준 문서 2절).
6. 물러남 패딩 뒤 내접 반지름 0.091 → 0.095 m(6절).
- 주 세션 방향에 따라 0절을 "사용자 가설과 다른 점"으로 고치고 bag 결과와 제안을 더했다. Gazebo launch 인자(`fsm_block_footprint`)는 돌릴 칸이 없어 넣지 않았다.
