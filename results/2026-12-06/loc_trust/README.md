# 시작 자리 확인과 시작 자리 복구 (G11, 2026-12-06)

브랜치 `feat/loc-trust-2026-12-06`, 기준 `origin/main` b5b850d8. 새 동작은 모두 기본 꺼짐이다
(`loc_trust:=false`).

> 12-07 main 병합(`docs/merge_2026-12-07.md`)에서 `loc_trust` 기본을 **켬**으로 바꿨다(사용자 결정). 실물은 `LOC_TRUST=0 start.sh ...`로 끈다.
 이 문서의 숫자는 Gazebo가 아니라 지도에 광선을 쏘아 만든 가짜 스캔으로 잰 것이다.
Gazebo 확인은 7절의 명령으로 주 세션이 한다.

## 1. 문제

핑키를 틀린 시작 자리에 놓거나(P-1과 P-2는 26 cm 떨어져 있다) 방향을 틀리게 놓으면 AMCL은 받은 시작
자세를 그대로 믿는다. 로봇이 서 있으면 AMCL은 자세를 고치지 않으므로, 그 로봇은 틀린 자세로 IDLE이
되고 관제의 goal을 받는다. [확정] `pode_fsm/core.py` `state()`는 자세가 있고 Nav2가 준비되면 IDLE을 낸다.

## 2. 설계

### 2.1 IDLE 전에 점수 재기 (로봇 쪽, `pode_fsm/loc_trust.py`)

- `loc_trust:=true`면 pode_fsm은 처음부터 `set_start_hold(True)`로 막는다. 막는 동안 `state()`는
  `LOCALIZING`이고 move · retreat · order · (동작 없음) 도킹은 `NAV_UNAVAILABLE`로 끝낸다. [확정] `test_core.py`,
  `test_order.py`의 새 시험.
- Nav2가 준비되고 자세 · 스캔 · AMCL 지도(`map_fine`)가 다 오면 `settle_s`(2 s) 기다린 뒤 지금 AMCL 자세로
  점수를 잰다. 스캔은 받은 지 1 s 안이고 측정 시각(header.stamp)도 노드 시계로 1 s 안인 것만 쓴다
  (라이다가 멈춘 뒤 옮겨진 로봇을 옛 스캔으로 통과시키지 않게). 라이다 시계가 노드 시계와 1 s 넘게 어긋나면
  계속 LOCALIZING으로 남는다(안전한 쪽). 자세는 기존 `pose_timeout_s`(1 s) 안의 TF만 쓴다.
- 점수: 지도에서 쏜 거리(기대 거리)와 잰 거리를 빔마다 비교해, 쓴 빔 가운데 차가 `hit_m` 안인 비율.
  - 쓰는 빔: 반사가 있고(inf, nan, `range_max` 이상은 뺌), 지도 벽이 `near_min_m`(0.20 m)~`use_max_m`(1.5 m)
    안에 있는 빔. 지도가 빈 곳이나 먼 곳을 보는 빔은 뺀다.
  - 다른 로봇(관제가 주는 `/fleet/robots` 자리) 중심에서 `peer_clear_m`(0.10 m) 안에 끝점이 떨어진 빔은 뺀다.
    지도에 없는 물체라서다. 사람이나 상자는 빼지 못한다: 그때는 점수가 낮아져 멈추는 쪽(안전한 쪽)으로 틀린다.
  - 쓴 빔이 `min_beams`(30)보다 적으면 통과가 아니다.
- 점수가 `threshold`(0.60) 이상이면 믿고 막기를 푼다(IDLE이 된다). 이 부팅 동안 다시 막지 않는다.
- 못 미치면 `LOCALIZING`을 계속 보고하고 `RobotState.detail`에
  `START_POSE_SUSPECT score=0.31<0.60 at (0.12, 0.10, 90 deg)`를 싣는다. 의심 중에는 글을 바꾸지 않는다
  (관제가 사건을 한 번만 낸다). 1 s마다 지금 자세를 다시 재므로, 운영자가 RViz `2D Pose Estimate`로
  자세를 고치면 풀린다.

처음 생각한 "끝점이 벽 칸에서 d 안인 비율"(끝점 방식)은 쓰지 않았다. [확정] 같은 가짜 스캔에서 끝점
방식은 P-1에 선 로봇을 P-2로 믿어도 0.84~0.88이 나와 맞는 자리(0.96 이상)와 거의 갈리지 않았다.
벽을 따라 미끄러진 끝점도 여전히 벽 근처라서다. 기대 거리 비교는 같은 경우 0.43 이하가 된다(4절).

### 2.2 복구 (`loc_trust_recover:=true`, loc_trust를 켜면 기본 켜짐)

- 의심이 처음 나면 후보 자리(기본 v7 P-1 (0.12, 0.10, 90도), P-2 (0.38, 0.10, 90도), P-3 (0.64, 0.10, 90도))
  마다 방향 -40~+40도(5도 간격) × 위치 ±3 cm(3×3)를 재고 자리마다 가장 높은 점수를 남긴다.
- 관제가 다른 로봇이 있다고 아는 자리(그 로봇이 자리에서 `slot_busy_m` 0.13 m 안)는 고르지 않는다.
  다만 점수는 재서 2등 비교에 넣고, 차지된 자리가 1등이면 복구를 거절한다. 다른 로봇의 보고 자리가 틀려
  진짜 자리가 차지된 것으로 보일 때 같은 스캔의 틀린 자리를 고르지 않기 위해서다.
- 1등 자리 점수가 `threshold` 이상이고 2등 자리보다 `margin`(0.15) 이상 높을 때만 AMCL을 그 자세로
  다시 놓는다(`initialpose`, 공분산 x · y 0.03 m², 방향 5도²). 아니면 다시 놓지 않고 멈춘 채 경보를 둔다.
- 다시 놓은 뒤(initialpose를 보낸 시각부터) `settle_s` 기다려 다시 잰다. 보내기와 다음 재기는 같은
  잠금 안에서 차례로 한다. 통과하면 IDLE이 되고 detail에 `START_POSE_RECOVERED ...`를 3 s
  싣는다. 못 하면 의심으로 남는다. 다시 놓기는 `max_recoveries`(1)번까지다.
- "틀린 자리로 복구하지 않기"가 첫째 기준이라 다음을 지킨다: 문턱과 차이를 둘 다 넘어야 하고,
  차지된 자리는 고르지 않되 비교에서 빼지 않고, 한 번만 시도한다. 남은 자리가 모두 문턱 아래면 멈춘다.

### 2.3 관제 쪽

- 의심 로봇은 `LOCALIZING`을 보고하므로 관제는 새 일과 goal을 주지 않는다. [확정] 기존 동작이다
  (`traffic/zone/calls.py` `_robot_info`의 `_localizing`, 시험 `test_zone_wait_localizing.py`). 처음부터
  LOCALIZING인 로봇은 배치(placed)되지도 않는다(`placement.py`의 `NOT_PLACEABLE`).
- `fleet_manager_node`는 detail이 `START_POSE_`로 시작하면 바뀔 때 한 번 코어의 `on_robot_note`에 넘긴다
  (`adapters.robot_lost_note`가 `NAV_CMD_LOST`와 함께 넘긴다).
- 코어는 `START_POSE_SUSPECT`를 `ERROR` 사건 `START_POSE_SUSPECT`(`/central/events`)로,
  `START_POSE_RECOVERED`를 `WARN` 사건으로 낸다. 주행은 바꾸지 않는다.
- 로봇이 이 글을 안 보내면(loc_trust 꺼짐, 옛 로봇) 아무것도 바뀌지 않는다.

## 3. 파라미터 (pode_fsm)

| 파라미터 | 기본 | 뜻 |
|---|---|---|
| `loc_trust` | false | 켜기. launch 인자도 같은 이름 |
| `loc_trust_recover` | true | 복구(AMCL 다시 놓기). false면 알리기만. launch 인자 있음 |
| `loc_trust_slots` | `P-1:0.12,0.10,90;P-2:0.38,0.10,90;P-3:0.64,0.10,90` | 후보 자리(도). launch 인자 있음 |
| `loc_trust_threshold` | 0.60 | 믿는 점수. launch 인자 있음 |
| `loc_trust_margin` | 0.15 | 복구 1등과 2등의 차 |
| `loc_trust_hit_m` | 0.08 | 기대 거리와 잰 거리 차 허용 |
| `loc_trust_near_min_m` | 0.20 | 지도 벽이 이보다 가까운 빔은 뺌 |
| `loc_trust_use_max_m` | 1.5 | 지도 벽이 이보다 먼 빔은 뺌 |
| `loc_trust_peer_clear_m` | 0.10 | 다른 로봇 근처 끝점은 뺌 |
| `loc_trust_slot_busy_m` | 0.13 | 다른 로봇이 있는 자리는 후보에서 뺌 |
| `loc_trust_settle_s` | 2.0 | 입력이 다 온 뒤, 다시 놓은 뒤 기다림 |
| `loc_trust_recheck_s` | 1.0 | 의심 중 다시 재는 간격 |
| `loc_trust_max_recoveries` | 1 | 다시 놓기 횟수 |
| `loc_trust_scan_topic` / `_map_topic` / `_initialpose_topic` | scan / map_fine / initialpose | 이름공간 안 토픽 |

라이다 장착 위치는 TF(`base_footprint` ← 스캔 frame)에서 한 번 읽는다.

## 4. 문턱과 그 밖의 값을 고른 이유

- `hit_m` 0.08: Gazebo 라이다 잡음 0.02 m, 손으로 놓은 오차 ±2 cm · ±3도(1.5 m에서 7.9 cm 옆으로 밀림이지만
  거리 차는 그보다 작다), 실물 라이다 거리 배율 0.958(1.5 m에서 6.3 cm)을 합한 값. 0.05에서는 맞는 자리
  최솟값이 0.72까지 내려가 10도 방향 오차(최대 0.77)와 겹쳤다. [확정] 탐색 스크립트 결과(스크래치, 저장 안 함).
- `near_min_m` 0.20: P-1은 서쪽 벽이 0.11 m, 남쪽 벽이 0.1 m라 가까운 벽이 빔 수의 대부분을 차지한다.
  가까운 점은 방향이 10도 틀려도 거리가 거의 같아 점수를 맞는 쪽으로 끈다. 0, 0.2, 0.3을 비교해
  0.2가 방향 · 자리 오차를 가장 잘 갈랐다. [확정] 같은 탐색.
- `use_max_m` 1.5: 1.5와 2.5 사이 차이는 0.01~0.03이었다. 실물 배율 오차를 줄이려 짧은 쪽을 골랐다.
- `threshold` 0.60: 아래 표에서 맞는 자리 최솟값 0.67(Gazebo 지도) · 0.70(실물 지도)과 틀린 경우
  최댓값 0.62(10도) · 0.43(26 cm 자리) 사이. 26 cm 자리 바뀜에는 여유가 크고, 10도는 경계에 가깝다.
- `margin` 0.15: 모든 판에서 복구가 틀린 자리를 고르지 않았다. 차가 더 작은 대칭 경우(복도 시험)는 0이다.

## 5. 머리 없는 결과 (가짜 스캔)

재현: `python results/2026-12-06/loc_trust/headless_table.py --trials 3 [--scale 0.958]` (약 4분).
가짜 스캔: 640빔 360도, 잡음 0.02 m, 손으로 놓은 오차 ±2 cm · ±3도(무작위), 이웃 로봇(반지름 6 cm)이
있는 판과 없는 판 각 절반. 같은 지도로 광선을 쏘고 점수를 잰다. "복구"는 통과 못 한 판에서
`pick_slot`이 고른 자리이고 맞음 = 실제로 놓인 자리.

라이다 배율 1.0:

| 지도 | 경우 | 판 수 | 점수 최소 | 점수 최대 | 통과 못 함 | 복구 맞음 | 복구 거절 | 복구 틀림 |
|---|---|---|---|---|---|---|---|---|
| Gazebo v7 (arena_v7_fine) | 맞는 자리 | 18 | 0.67 | 0.99 | 0 | 0 | 0 | 0 |
| Gazebo v7 | 방향 10도 | 36 | 0.24 | 0.62 | 35 | 35 | 0 | 0 |
| Gazebo v7 | 방향 15도 | 36 | 0.18 | 0.39 | 36 | 36 | 0 | 0 |
| Gazebo v7 | 방향 20도 | 36 | 0.06 | 0.36 | 36 | 36 | 0 | 0 |
| Gazebo v7 | 방향 30도 | 36 | 0.05 | 0.25 | 36 | 36 | 0 | 0 |
| Gazebo v7 | 자리 26 cm (P-1↔P-2, P-2↔P-3) | 24 | 0.18 | 0.40 | 24 | 24 | 0 | 0 |
| Gazebo v7 | 자리 52 cm (P-1↔P-3) | 12 | 0.06 | 0.19 | 12 | 12 | 0 | 0 |
| 실물 SLAM (arena_real_slam) | 맞는 자리 | 18 | 0.70 | 1.00 | 0 | 0 | 0 | 0 |
| 실물 SLAM | 방향 10도 | 36 | 0.18 | 0.58 | 36 | 36 | 0 | 0 |
| 실물 SLAM | 방향 15도 | 36 | 0.20 | 0.38 | 36 | 36 | 0 | 0 |
| 실물 SLAM | 방향 20도 | 36 | 0.12 | 0.33 | 36 | 36 | 0 | 0 |
| 실물 SLAM | 방향 30도 | 36 | 0.05 | 0.27 | 36 | 36 | 0 | 0 |
| 실물 SLAM | 자리 26 cm | 24 | 0.19 | 0.43 | 24 | 24 | 0 | 0 |
| 실물 SLAM | 자리 52 cm | 12 | 0.05 | 0.14 | 12 | 12 | 0 | 0 |

라이다 배율 0.958(실물에서 잰 값을 흉내):

| 지도 | 경우 | 판 수 | 점수 최소 | 점수 최대 | 통과 못 함 | 복구 맞음 | 복구 거절 | 복구 틀림 |
|---|---|---|---|---|---|---|---|---|
| Gazebo v7 | 맞는 자리 | 18 | 0.53 | 0.98 | 1 | 1 | 0 | 0 |
| Gazebo v7 | 방향 10도 | 36 | 0.20 | 0.65 | 35 | 35 | 0 | 0 |
| Gazebo v7 | 방향 15 · 20 · 30도 | 108 | 0.05 | 0.44 | 108 | 108 | 0 | 0 |
| Gazebo v7 | 자리 26 cm | 24 | 0.16 | 0.38 | 24 | 24 | 0 | 0 |
| Gazebo v7 | 자리 52 cm | 12 | 0.06 | 0.17 | 12 | 12 | 0 | 0 |
| 실물 SLAM | 맞는 자리 | 18 | 0.59 | 0.98 | 1 | 1 | 0 | 0 |
| 실물 SLAM | 방향 10도 | 36 | 0.21 | 0.67 | 34 | 34 | 0 | 0 |
| 실물 SLAM | 방향 15 · 20 · 30도 | 108 | 0.05 | 0.40 | 108 | 108 | 0 | 0 |
| 실물 SLAM | 자리 26 cm | 24 | 0.18 | 0.41 | 24 | 24 | 0 | 0 |
| 실물 SLAM | 자리 52 cm | 12 | 0.04 | 0.14 | 12 | 12 | 0 | 0 |

읽는 법:

- 맞는 자리에서 거짓 경보는 배율 1.0에서 0/36, 배율 0.958에서 2/36이었다. 두 거짓 경보는 복구가 실제
  자리로 다시 놓아 IDLE이 된다(멈추지 않는다). [확정]
- 26 cm · 52 cm 자리 바뀜과 15도 이상 방향 오차는 모든 판에서 막았다. [확정]
- 10도는 손으로 놓은 ±3도 오차가 섞이면 실제 오차가 7~13도라 72판 중 1판(배율 1.0), 3판(배율 0.958)이
  통과했다. 이 정도 오차는 AMCL이 움직이며 고칠 수 있는 크기로 본다. [추측]
- 복구가 틀린 자리를 고른 판은 0이다. 차가 margin보다 작은 대칭 경우는 `test_loc_trust.py`의 복도 시험이
  거절을 확인한다. [확정]
- 한계: 가짜 스캔은 같은 지도로 만든 것이라 지도와 실제 벽의 차이(실물 SLAM 지도의 흐림, 진열대 다리)는
  들어 있지 않다. 사람 · 상자도 없다. 실물 값은 Gazebo와 실물에서 다시 재야 한다. [추측]

## 6. 시험

- `pode/pode_fsm/test/test_loc_trust.py` 79개: 지도 읽기, 맞는 자리 통과(혼자 · 이웃 있음, 두 지도),
  손으로 놓은 오차 통과, 26 cm 바뀜 막기, 방향 ±10 · 20 · 30도 막기, 복구가 바뀐 자리와 방향을 찾기,
  차지된 실제 자리 대신 틀린 자리를 고르지 않기, 대칭 복도에서 복구 거절, 상태 기계(기다림 · 통과 · 복구 ·
  복구 끔 · 운영자가 고침 · 횟수 상한).
- `test_core.py`, `test_order.py`: 막는 동안 LOCALIZING과 goal 거절.
- `test_ros_loc_trust.py` 4개(ROS): 실제 노드에 지도 · 스캔을 주면 맞는 스캔은 IDLE, 25 cm 떨어진 스캔은
  LOCALIZING만 내고 detail에 `START_POSE_SUSPECT`, 스캔이 멈추거나 측정 시각이 오래되면 IDLE이 되지 않음.
- `test_launch.py`: launch 인자 기본 꺼짐과 노드 파라미터 연결.
- `pc/fleet_core/test/test_start_pose_note.py`: 의심 글은 ERROR 사건, 복구 글은 WARN 사건.
- `pc/fleet_manager/test/test_adapters.py`: START_POSE_ 글을 코어에 넘김.
- `sim/fleet_gz_sim/test/test_launch_wiring.py`: `fsm_loc_trust` 전달, `amcl_start_offset`는 AMCL 시작
  자세만 옮김, 틀린 값은 launch를 멈춤.

## 7. Gazebo 확인 (주 세션)

새 launch 인자(`fleet_gz_sim gz.launch.py`):

- `fsm_loc_trust:=true` 모든 pode_fsm에 시작 자리 확인을 켠다. `fsm_loc_trust_recover:=false`면 알리기만.
- `amcl_start_offset:="pode1:0.26,0,0;pode2:0,0,-20"` Gazebo 모델은 시나리오 자리 그대로 두고 AMCL 시작
  자세만 (dx m, dy m, dyaw 도)만큼 옮긴다. 시나리오 `gz_v7`의 시작은 pode1=P-3, pode2=P-2, pode3=P-1이다
  [확정] `sim/fleet_gz_sim/scenarios/gz_v7.yaml`.

경우별 명령(다른 인자는 평소대로, `ROS_DOMAIN_ID`는 주 세션 값):

```bash
# A. 정상 자리: 거짓 경보가 없어야 한다
ros2 launch fleet_gz_sim gz.launch.py layout:=v7 fsm_loc_trust:=true
# B. P-1/P-2 바뀜: pode3은 P-1에 놓이고 AMCL은 P-2(+0.26 m)에서 시작
ros2 launch fleet_gz_sim gz.launch.py layout:=v7 fsm_loc_trust:=true amcl_start_offset:="pode3:0.26,0,0"
# B'. 반대쪽: pode2는 P-2에 놓이고 AMCL은 P-1(-0.26 m)
ros2 launch fleet_gz_sim gz.launch.py layout:=v7 fsm_loc_trust:=true amcl_start_offset:="pode2:-0.26,0,0"
# C. 방향 10 · 20 · 30도(한 판에 하나씩, pode1은 P-3)
ros2 launch fleet_gz_sim gz.launch.py layout:=v7 fsm_loc_trust:=true amcl_start_offset:="pode1:0,0,10"
ros2 launch fleet_gz_sim gz.launch.py layout:=v7 fsm_loc_trust:=true amcl_start_offset:="pode1:0,0,20"
ros2 launch fleet_gz_sim gz.launch.py layout:=v7 fsm_loc_trust:=true amcl_start_offset:="pode1:0,0,-30"
# D. 알리기만(멈춘 채로 남는지와 관제 경보 보기). wait_ready가 180 s 뒤 launch를 끝낸다
ros2 launch fleet_gz_sim gz.launch.py layout:=v7 fsm_loc_trust:=true fsm_loc_trust_recover:=false amcl_start_offset:="pode3:0.26,0,0"
```

볼 줄(pode_fsm 로그, `[pode1.pode_fsm]` 등):

- 켜짐: `start pose check on: stays LOCALIZING until the scan matches the map (threshold 0.60, recover True, slots P-1(0.12, 0.10), ...)`
- 통과: `start pose trusted: score 0.9x over N beams at (x, y, deg)`
- 의심: `START_POSE_SUSPECT score=0.xx<0.60 at (...); stays LOCALIZING, no goals`
- 복구: `start pose recovery: AMCL set to P-1 (0.12, 0.10, 90 deg), best P-1 (P-1=0.9x P-2=0.xx P-3=0.xx)`
  다음 `start pose trusted ...`와 `START_POSE_RECOVERED score=...`
- 복구 거절: `start pose recovery refused: ambiguous ...` 또는 `no slot above 0.60 ...`

토픽:

- `ros2 topic echo /pode3/state --field detail` 의심 중 `START_POSE_SUSPECT ...`, 복구 뒤 3 s `START_POSE_RECOVERED ...`
- `ros2 topic echo /pode3/state --field state` 의심 중 `LOCALIZING`
- `ros2 topic echo /central/events` 관제가 뜬 뒤(복구되어 모두 IDLE이 되었을 때만 관제가 뜬다)
  `code: START_POSE_RECOVERED`. D처럼 계속 의심이면 `wait_ready`가 `robots not IDLE after 180 s`로 끝나므로
  관제 경보(`START_POSE_SUSPECT`, ERROR)는 Gazebo에서 볼 수 없다. 관제 쪽은 단위 시험으로 확인했다.

판정 기준 제안: A에서 세 대 모두 `start pose trusted`(의심 0), B · B' · C에서 해당 로봇이 의심을 낸 뒤
실제 자리(P-1, P-2, 또는 P-3 방향 90도 ±5도)로 복구, 어느 판에서도 틀린 자리로 복구하지 않음.

## 8. 남은 것

- 실물 라이다는 장착 방향 · 배율이 Gazebo와 다르다. 실물에서 맞는 자리 점수를 먼저 재고 문턱을 정해야
  한다. [추측]
- 한 번 믿으면 그 부팅 동안 다시 재지 않는다. 주행 중 위치를 잃는 문제는 범위 밖이다.
- Gazebo에서는 관제가 로봇이 모두 IDLE이 된 뒤에 뜨므로 시작 확인 때 `/fleet/robots`가 없다. 그래서
  이웃 로봇 빔 빼기와 차지된 자리 빼기가 Gazebo 시작에서는 작동하지 않는다. 이웃 빼기가 없으면 맞는 자리
  점수가 Gazebo 지도에서 최대 0.08 낮아졌고(최소 0.73), 실물 지도에서는 차이가 없었다(이웃 대부분이
  `near_min_m` 안이거나 칸막이 뒤). [확정] 스크래치 탐색, 자리마다 4판.
- 복구 후보 고르기는 PC에서 약 1 s 걸렸다(pytest `--durations`, 자리 3 × 방향 17 × 위치 9). Pi4에서는
  재지 않았다. 고르는 동안 쓴 스캔은 고르기 전에만 나이를 본다: 그 1 s 사이에 로봇이 옮겨지면 옛 스캔으로
  다시 놓을 수 있다(Codex 재검토 지적). 다시 놓은 뒤 새 스캔으로 한 번 더 재서 통과해야 IDLE이 되므로
  틀린 자세로 goal을 받지는 않는다고 본다. 발행 직전 나이 검사는 Pi4에서 고르기가 1 s를 넘으면 복구를 늘
  막으므로 넣지 않았다. [추측]
- 사람이 출발 자리 앞에 서 있으면 점수가 낮아져 멈추고 경보가 난다(안전한 쪽).

## 9. 고침-검토 3회 뒤 남은 지적 (12-06 Codex 3회차, 고치지 않음)

고침-검토 3회 한도로 멈추고 사용자 결정으로 넘긴다. 주 세션이 1 · 2 · 4 · 5를 코드와 이 README에서 확인했다 [확정].

1. 대칭 자리: 재검사(`loc_trust.py:335`)는 지금 자세의 점수만 문턱과 견주고 다른 후보와의 차이를 보지 않는다. 스캔이 같은 두 자리(대칭 복도 시험 `test_loc_trust.py:166`)라면 틀린 자리로 놓인 자세도 통과한다. 첫 검사도 같다. 이 경기장의 P-1 · P-2 · P-3은 서로 바꿔 놓으면 점수가 0.43 이하라(5절) 대칭이 아니다 [확정: 머리 없는 결과]. 대칭 자리가 있는 지도에서는 이 확인을 믿지 않는다.
2. 스캔 나이: 받을 때 측정 나이(1 s)를 보고, 쓸 때는 받은 뒤 지난 시간(1 s)만 본다(`loc_trust_ros.py:84` · `124`). 그래서 실제로는 2 s 가까이 된 스캔을 쓸 수 있고, 미래 시각 stamp는 음수 나이로 받는다. 고칠 길: 쓸 때 측정 시각 기준 나이를 다시 보고 미래 stamp는 버린다.
3. [추측] 다른 로봇 위치가 없을 때(Gazebo 시작처럼 `/fleet/robots`가 아직 없음) 차지된 자리를 모른 채 복구한다(`node.py:165` · `loc_trust.py:353`). 머리 없는 판에서 틀린 자리 복구는 0이었지만, 이웃 로봇 반사가 점수를 바꾸는 경우는 재지 않았다.
4. 정상 자리 헛경보 0: 라이다 거리 배율 0.958(실물에서 잰 값)을 넣은 머리 없는 판에서 정상 자리 36번 가운데 2번 통과하지 못했다(5절 130 · 135행). 둘 다 참 자리로 복구됐지만 `START_POSE_SUSPECT` 경보는 났다. 실물 배율에서는 "헛경보 0"을 아직 채우지 못한다. Gazebo는 배율 1이라 이 경우를 보지 않는다.
5. 보류 중에 base와 horizon이 모두 빈 주문은 `NAV_UNAVAILABLE`로 거절되지 않고 성공으로 끝난다(`order_fsm.py:112` · `255`). 움직임이 없는 주문이라 로봇은 움직이지 않는다.

정할 것: 2 · 5를 고칠지(고침-검토 4회째), 4(실물 배율에서 문턱 0.60이 맞는지)는 실물에서 정상 자리 점수를 잰 뒤 정한다.

