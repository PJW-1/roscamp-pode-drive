# 막힘 판정을 실제 발자국으로(기본 끔): 설계 (2026-12-04)

바탕 main `b5b850d8`, 브랜치 `feat/obstacle-footprint-2026-12-04`. 이 문서는 구현 전에 커밋한다.
[확정]은 코드 · 설정을 읽어 확인한 것, [추측]은 확인하지 않은 것이다.

## 0. 먼저 알릴 것(코드 읽기 결과가 배경 가설과 다르다)

1. **v7에서 장애물 장면은 모두 nav_goal 구간이고, nav_goal 구간에서 pode_fsm은 costmap을 보지 않는다.** [확정]
   - v7의 HALL 안 이동(가운데 통로 O_IN ↔ M_E, E-3 ↔ Q2, 넓은 곳 O_OUT · O_IN ↔ E-x)은 모두 `nav:` 이음이라 Nav2 goal로 간다
     (`pc/fleet_core/fleet_core/data/fleet_map_v7.yaml:108-121`). FollowPath(관제 꺾은선)는 도크 줄 · 급행 · 충전 칸 출입뿐이다(같은 파일 `:88-107`).
   - pode_fsm은 nav_goal이면 `NavGoal`을 만들고(`pode/pode_fsm/pode_fsm/core.py:170`), 그 감시(`yield_nav.py:20-76`, `nav_goal.py:103-118`)는
     **움직임 정체만** 본다. costmap 판정(`obstacle` 콜백)은 `Move`(follow_path)에서만 불린다(`obstacle_watch.py:14-65`, `core.py:358`).
   - nav_goal의 LOCAL_YIELD는 Nav2 goal을 취소하지 않는다. 정체 1 s → 기다림 2 s → 앞(곧은 반직선 `_ray`)에 양보할 **로봇**이 있을 때만 후진,
     없으면 BLOCKED 표시만 한다(`yield_nav.py:28-35, 51-55, 104-114`). BT에는 BackUp · Spin이 없다
     (`pode/pode_nav_config/bt/navigate_to_pose_w_replanning_and_recovery_goal_keep.xml:16-18`).
   - 그래서 12-03 실물에서 본 감속 · 멈칫 · 살짝 후진(앞에 로봇이 없는 경우)은 **Nav2(MPPI · NavFn) 쪽 동작이다.** pode_fsm에 발자국 판정을 넣어도
     nav_goal 구간의 움직임은 바뀌지 않는다. 바뀌는 것은 follow_path 구간과, (2단계로 넣는다면) nav_goal 구간의 BLOCKED 보고뿐이다.
   - `tools/nav_bench/run_bench.sh:57`은 `fsm:=false`로 띄운다. `f_cart` · `e3_box` 같은 nav_bench 장면에는 pode_fsm이 아예 없다.
2. **pode_fsm의 지금 판정은 원형 8.5 cm가 아니라 그보다 가늘다.** [확정]
   - 판정은 앞 경로 중심선 점(0.02 m 간격, 0.5 m)의 칸 비용이 99 이상인지다(`costmap.py:8, 40-46`, `obstacle_watch.py:98-107`, `params.py:24-26`).
     OccupancyGrid의 99는 Nav2 253(INSCRIBED), 100은 254(LETHAL)이다.
   - local costmap의 다각형(`nav2_params.yaml:323`)은 내접 반지름 0.040 m(앞 모서리 x 0.040), 외접 0.0845 m다(직접 계산).
     해상도 0.025 m라 INSCRIBED 칸은 치명 칸의 이웃 8칸(칸 거리 1, √2 ≤ 1.6)이다. 즉 지금 판정은 "중심선이 치명 칸 바로 옆 칸을 지나는가"이고,
     옆으로 닿는 거리는 대략 2.5~3.75 cm다(칸 양자화로 최대 약 5 cm). 실제 반폭 5.6 cm보다 **좁다**.
   - 8.5 cm 원은 관제 쪽 값이다(`fleet_params.yaml:60` `footprint_radius_m`, 풀림 틈 계산). global costmap은 정사각형 0.06 + 패딩 0.01 = 내접 0.07 m로
     NavFn 경로를 장애물 칸 중심에서 약 3칸(7.5 cm) 밖으로 둔다(`nav2_params.yaml:357-359, 383-386`). 장애물 면은 칸 안 어디든 있을 수 있어
     몸과의 틈이 1 cm 아래로 줄 수 있고, 여기에 AMCL 오차가 더해진다. 가설 (1)(전역 경로가 바짝 붙음)은 이 설정과 맞는다 [추측: 실물 bag 확인 전].
3. 따라서 발자국 판정을 켜면 follow_path 구간에서 막힘 판정은 **옆으로 더 넓어진다**(앞은 거의 같다). 멈칫을 줄이는 방향이 아니라
   "옆을 스치는 물체를 놓치지 않는" 방향이다. 기대 효과는 정확성이고, 12-03 증상의 해결책은 아니다.
   증상 쪽 후보는 Nav2 설정이다: global 경로(Smac Lattice 트랙 `feat/obstacle-footprint-smac-2026-12-04`, 또는 6절 물러남의 패딩),
   local MPPI CostCritic은 이미 다각형으로 충돌을 본다(`nav2_params.yaml:262-270` `consider_footprint: true`). 그 위에 inflation(반지름 0.15, 계수 3.0,
   `:342-345`)의 넓은 비용 띠가 경로 추종과 다투어 감속 · 흔들림을 만드는 것으로 보인다 [추측].

이 문서의 나머지는 지시대로 pode_fsm 발자국 판정을 기본 끔으로 넣는 설계다. 위 사실 때문에 Gazebo 칸의 범위를 줄였다(판 전 기준 문서).

## 1. 지금 코드 정리

| 무엇 | 위치 | 내용 |
|---|---|---|
| costmap 받기 | `node.py:99, 185, 368-374` | `local_costmap/costmap`(OccupancyGrid, odom 틀, `always_send_full_costmap`) 최신 한 장을 둔다 |
| 판정 콜백 | `node.py:468-478` | 점을 costmap 틀로 옮겨 `obstacle_on(grid, points)`(99 이상). `no_motion`이면 늘 거짓 |
| 판정 함수 | `costmap.py:40-46` | 점마다 `cost_at`, 99 이상이면 참 |
| 앞 점 | `obstacle_watch.py:93-107` | 보낸 선(`g.sent`) 또는 관제 경로에서 지금 투영점부터 `block_lookahead_m` 0.5 m를 `block_sample_m` 0.02 m 간격으로 |
| 막힘 감시 | `obstacle_watch.py:14-65` | Move이고 1 s 넘게 섬(`block_report_s`), 또는 기다림 · 막힘 중일 때만 판정. 보이면 LOCAL_YIELD 시작 또는 BLOCKED, 1 s 안 보이면 해제 · 다시 보내기 |
| LOCAL_YIELD(Move) | `yield_moves.py:29-66, 73-95` | CancelNav → 2 s 기다림 → 1 s 트이면 다시 보냄. 안 트이면 앞에 양보할 로봇이 있을 때만 후진 0.10 m, 아니면 BLOCKED |
| 결과 처리 | `core.py:261-268` | FollowPath ABORTED 뒤 앞이 막혔으면 기다림 |
| 복구 감시 | `recovery.py:75-106` | 재시도 시간 초과 뒤 앞이 막혔으면 BLOCKED, 아니면 실패 |
| nav_goal 감시 | `yield_nav.py:20-114`, `nav_goal.py:103-118` | costmap 안 봄. 정체 → 기다림 → (로봇 앞이면) 후진 → BLOCKED. 10 s 정체면 BLOCKED |
| BLOCKED 보고 | `core.py:117-123`, `node.py:669-672` | 상태 BLOCKED와 앞 장애물 점(`nearest_ahead`, 치명 칸, 반폭 0.12 m, 0.30 m, `obstacle_report.py:32-46`) |
| 관제 반응 | `pc/fleet_core/fleet_core/traffic/zone/blocked.py:26-73` | BLOCKED 10 s(`blocked_mark_s`)면 앞 점의 로봇에게 양보 요청 또는 그 길 막힘 표시, 60 s면 실패. LOCAL_YIELD는 사건 기록만(`:249-258`) |
| 파라미터 | `params.py:20-26, 59-62`, `params_ros.py:8-25, 39` | `block_*`, `local_*`. 실물과 시뮬 같은 기본값 |
| Nav2 발자국 | `nav2_params.yaml:323-325`(local 다각형, 패딩 0), `:357-359`(global 정사각형 + 0.01) | 시뮬도 같은 파일을 쓴다(`sim/fleet_gz_sim/fleet_gz_sim/fleet_check.py:28`이 같은 값을 읽는다) |

## 2. 판정 규칙(켰을 때)

- 앞 점은 지금과 같다(`_ahead`: 0.02 m 간격, 0.5 m, 26점 안팎). 새 파라미터를 늘리지 않으려고 간격 · 거리를 그대로 쓴다.
- 점마다 자세를 만든다: 방향은 다음 점을 향한 방향(마지막 점은 앞 점의 방향). 점들을 costmap 틀로 옮긴 뒤 방향을 재므로 틀 회전이 들어간다.
- 자세마다 local costmap 다각형(`nav2_params.yaml:323`과 같은 14점, `costmap.py`의 상수. 두 값이 같은지 시험으로 묶는다)을 놓고,
  **치명 칸(비용 100)의 중심**이 다각형 안이거나 다각형에서 `block_footprint_margin_m` 안이면 막힘이다. INSCRIBED(99)와 inflation 칸은 보지 않는다.
  미지 칸(-1)은 막힘이 아니다(지금과 같다).
- 여유 `block_footprint_margin_m` 기본 0.0 m(0 이상만 받는다). 칸 중심을 쓰므로 실제 면과의 오차는 칸 반 대각선(1.77 cm)까지다.
  이 오차는 양쪽(놓침 · 헛막힘)으로 생긴다. 여유를 0으로 두는 까닭은 벽을 1~3 cm로 따르는 청소 로봇(3절)과, 이 판정이 "이미 1 s 넘게 선 로봇"에만
  쓰이기 때문이다(움직이는 동안의 충돌 회피는 Nav2 controller가 한다).
- 계산: 모든 자세의 외접원(0.0845 m + 여유)을 덮는 칸 사각형을 한 번 훑어 치명 칸만 모은 뒤, 칸마다 자세 순서로 (외접원 밖이면 건너뛰기 →
  로봇 틀로 옮겨 다각형 안 판정 → 여유가 있으면 변까지 거리) 검사하고 하나라도 맞으면 바로 참을 돌려준다.
- 볼 앞 거리 0.5 m · 간격 0.02 m는 지금 값 그대로다. 앞 4 cm인 몸이 2 cm 간격으로 놓이므로 자세 사이 빈틈은 없다.

## 3. 벽과의 관계

- local costmap은 정적 층이 없고 라이다만 찍는다(`nav2_params.yaml:327`). 벽도 라이다로 보인 치명 칸이고 장애물과 구분하지 않는다.
- 운반 로봇: follow_path 구간은 도크 줄 · 급행 · 충전 칸이다. 줄 사이 벽 틈은 대개 몸 밖 수 cm라 여유 0에서는 거의 걸리지 않는다 [추측].
  충전 칸(E-x ↔ P-x, 칸막이 사이)은 좁다. 이 판정은 선 지 1 s 뒤에만 쓰이고, 칸 안에서 서면 지금보다 더 쉽게 막힘이 된다(옆이 넓어지므로) — 회귀 칸으로 본다.
- 청소 로봇(FollowWall이 벽 1~3 cm 추종): 벽 칸의 중심은 실제 벽선에서 ±1.25 cm 흩어진다. 틈 1 cm면 일부 칸 중심이 몸 안 0.25 cm에 들어와
  선 채 1 s가 지나면 막힘이 된다. 틈 2 cm 이상이면 칸 양자화만으로는 걸리지 않는다(라이다 잡음은 별도). 지금 판정은 몸 옆 1 cm 벽을 보지 않는다
  (중심에서 6.6 cm = 2.6칸). **그래서 청소 로봇에는 켜지 않는 것을 기본 권고로 한다.** 플래그는 로봇마다 pode_fsm 파라미터라 따로 줄 수 있다.
  Gazebo launch 인자는 모든 로봇에 같이 주므로 청소 로봇을 섞는 칸은 판 전 기준 문서에서 따로 다룬다.

## 4. 플래그와 상태 전이

- `FsmParams.block_footprint: bool = False`, `FsmParams.block_footprint_margin_m: float = 0.0`(`pode/pode_fsm/pode_fsm/params.py`).
  ROS 파라미터 같은 이름(`params_ros.py`), launch 인자 `block_footprint`(`pode_fsm.launch.py`, 기본 `false`), Gazebo 인자 `fsm_block_footprint`
  (`sim/fleet_gz_sim/launch/gz.launch.py`, 비면 pode_fsm 기본). 실물 `start.sh`에는 넣지 않는다(실물 판은 사용자가 말할 때).
- 바꾸는 곳은 `node.py`의 판정 콜백 하나다. 끄면 `obstacle_on`을 그대로 부른다(같은 코드 경로). 상태 기계(`core.py`, `obstacle_watch.py`, `yield_*.py`)는 바꾸지 않는다.
- 켰을 때 바뀌는 전이(모두 Move, follow_path 구간):
  - 1 s 섬 + 앞 막힘 → LOCAL_YIELD 시작(`obstacle_watch.py:42-45`): 옆 1.5~5.6 cm의 치명 칸에도 시작한다(지금은 못 봄). 몸 앞 4 cm 밖 · 옆 5.6 cm 밖의
    INSCRIBED 칸만 지나는 경우는 시작하지 않는다(드묾).
  - LOCAL_YIELD 기다림 중 "트임" 판정(`yield_moves.py:51-58`)과 BLOCKED 해제(`obstacle_watch.py:53-66`): 같은 규칙으로 트임을 본다.
  - FollowPath ABORTED 뒤 기다림 여부(`core.py:264`), 복구 끝 BLOCKED 여부(`recovery.py:102`): 같은 규칙.
- 바뀌지 않는 것: nav_goal 감시 전체, `nearest_ahead`(BLOCKED 보고 점), `clear_answer`(CheckClear), 관제.

### 2단계 제안(이번에 구현하지 않음, 정할 것)

nav_goal 구간에서 "정체 → BLOCKED"(`yield_nav.py:39-40, 51-53`, `nav_goal.py:117-118`)에 "Nav2 경로(`plan_kept`) 앞에 발자국 충돌이 있을 때만"을
더하면, 넓은 곳에서 느리게 비켜 가는 로봇을 BLOCKED로 알리지 않아 관제의 막힘 표시(10 s) · 우회가 줄어든다. 움직임 자체는 바뀌지 않는다.
대신 장애물 없이 Nav2가 멈춘 경우의 보고가 사라지므로 관제 정체 감시와의 관계를 먼저 정해야 한다.

## 5. Pi 4 CPU 부담 추정

- 판정은 tick(20 Hz, `node.py:626`)마다 불리지만 `_watch_obstacle`은 Move이고 (1 s 넘게 섬 / 기다림 / 막힘 / 보고 유지) 때만 판정을 부른다
  (`obstacle_watch.py:30-42, 78-90`). 달리는 동안에는 부르지 않는다. LOCAL_YIELD 기다림 중에는 tick마다 한 번(`yield_moves.py:46-51`).
- 방법: PC(WSL)에서 3 m × 3 m(120 × 120칸) 격자, 앞 0.5 m 경로, 치명 칸 0 · 20 · 200개(빈 곳 · 상자 하나 · 벽 낀 통로)로 끔 · 켬 판정을
  각 2000번 재어 한 번 시간의 가운데값 · p95를 적는다. 최악은 "막힘 없음"(모든 자세를 다 봄)이다.
- 배율: 같은 저장소의 실측으로 Pi 4 / PC ≈ 10배(MPPI L1 PC 평균 약 0.93 ms(`docs/report_2026-11-26_pi4_compute.md:110-111`의 L0 3.21 ms × 0.29),
  Pi 4 p50 9.14 ms(`results/2026-12-02/mppi_pi4_real/README.md:20`)). C++와 Python의 배율이 다를 수 있어 상한은 20배로 잡는다.
- 상한(판 전 기준 문서에 고정): Pi 4 추정 한 번 ≤ 2 ms(20배 기준), 20 Hz로 부를 때 코어 4 % 이하. pode_fsm은 이미 실물에서 평균 0.48 코어를 쓴다
  (`results/2026-12-02/mppi_pi4_real/README.md:54`).
- 실물 측정은 사용자가 말할 때 한다: 로봇에서 같은 시간 측정 스크립트를 돌리고, 켬 · 끔으로 막힘 장면에서 `pidstat -p <pode_fsm>` 1 s 간격을 잰다.

## 6. 감당이 안 될 때 물러남

- 위 상한을 넘거나(추정 또는 실측), 회귀 칸에서 충전 칸 · 청소 로봇 헛막힘이 생기면 이 플래그를 켜지 않는다.
- 물러남(이 트랙에서 구현하지 않음): global costmap 패딩을 "AMCL 최대 오차 + 1 cm ≈ 3.5 cm"로 올려 NavFn 경로를 장애물에서 떼어 놓는다
  (`nav2_params.yaml:359` `footprint_padding`. 지금 0.06 + 0.01 → 내접 0.056 + 0.035 ≈ 0.091 m). 단 E-2 · E-3(충전 칸 앞, 칸막이 사이)은
  그 패딩으로 길이 막히므로 예외가 필요하다. 방법 후보: (a) keepout처럼 그 자리만 비용을 낮추는 마스크, (b) E-x로 가는 마지막 조각을 FollowPath로.
  어느 쪽이든 Smac Lattice 트랙과 겹치므로 그 결과를 본 뒤 정한다.

## 7. 시험 계획(고치기 전 실패 → 구현)

- `test_costmap.py`: 옆 4.5 cm 치명 칸(지금 판정 거짓, 발자국 참), 옆 7 cm(둘 다 거짓), 앞 치명 칸(둘 다 참), INSCRIBED만 있는 칸(발자국 거짓),
  틀 회전, 여유, 미지 칸, 자세 방향(꺾인 경로), 상수 다각형이 `nav2_params.yaml`과 같음.
- 끄면 같음: 무작위 격자 · 경로에서 끔 판정이 `obstacle_on`과 같음, 기본값 끔(`FsmParams`, ROS 파라미터, launch 인자), 시뮬 launch 인자가 비면 넘기지 않음.
- 패키지 시험 전부: `pode_fsm`, `fleet_gz_sim`(launch 인자를 바꾸므로).
