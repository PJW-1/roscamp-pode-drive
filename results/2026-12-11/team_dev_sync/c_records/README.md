# G4 기록 분석 C1 · C2 (기록 전용, 2026-12-12)

Gazebo · 로봇 · 제품 코드는 건드리지 않고, G4 넷째 · 여섯째 시도의 판 기록과 코드만 읽어 정리했다.

- 표시: [확정] = 이 폴더의 원자료(`data/`)나 코드 `file:line`으로 확인함. [추측] = 해석, 또는 확인하지 못한 짐작.
- 원자료: WSL `~/gz_runs/s1211g4d/g4/run1`(넷째 run1 → `data/a4_run1`), `~/gz_runs/s1211g4f/g4/run1`, `run2`
  (여섯째 → `data/a6_run1`, `data/a6_run2`). csv는 그대로 복사했고, `launch.log`는 gz_bridge 만들기 줄만 뺀 사본
  `launch_no_bridge.log`이다. 판에 bag은 없다.
- 트리: 이 브랜치(`analysis/g4-block-park-gap-2026-12-12`, bf19632dd 위)의 코드. Gazebo 대역의 주차 동작은
  `fix/gz-stand-in-park-dock-2026-12-11`(1284ed4ed)의 `sim/fleet_gz_sim/fleet_gz_sim/dock_stand_in.py`를
  `git show`로 읽어 쓴다(이 브랜치에 병합하지 않음).
- launch.log는 벽시계 시각이라, `c1_window.py`가 fleet_manager 줄과 events.csv의 같은 글을 차례대로 짝지어 줄마다 가장 가까운
  짝의 차이로 Gazebo 시각을 만든다. 여섯째 두 판은 그 차이가 판 안에서 0.05 ~ 0.07 s만 바뀌지만, 넷째 run1은 17.9 s 바뀐다
  (Gazebo가 실시간보다 느렸던 판, `data/c1_w_departures.md`의 넷째 run1 planner 실패 수는 이 고침 뒤 값이다).
- 다시 돌리기(Windows python 3.12 또는 WSL python3, ROS 필요 없음):
  `python c1_window.py` → `data/c1_window.md`, `data/c1_w_departures.md`;
  `python park_gaps.py` → `data/park_gaps_table.md`, `data/park_gaps.csv`(약 2분).

## C1. 여섯째 run1에서 pode2를 막은 것

### 답

pode2를 막은 것은 다른 로봇이 아니라 **pode2 자신의 Nav2 계획 실패**다. W에 "도킹"한 pode2는 Gazebo 대역이
로봇을 옮기지 않아 W(1.887, 0.495)가 아니라 W_F 근처(실제 1.826, 0.426)에 서 있었고, 그 자리에서 M_E(1.645, 0.55)로
가는 NavFn 계획이 11 s 동안 8번 모두 실패했다. 관제가 받은 "장애물 점" (1.95, 0.39)은 로봇 바로 앞, 동쪽 벽에서
3 cm인 local costmap 칸이다(벽에서 온 칸으로 보이나 costmap 기록이 없어 [추측]).
관제는 그 점 둘레 연결 넷(W에서 나가는 길 전부)을 60 s 막아, pode2는 W로 물러선 뒤 274.5 s까지 기다렸다.
W_F 평가(`../wf_block/README.md`, W_F에 선 로봇이 다른 로봇의 Q2 길을 닫음)와는 **다른 경로**다.
둘 다 로봇이 W가 아닌 W_F 근처에 서는 데서 시작한다는 점만 같다.

### 근거

1. [확정] 195 ~ 230 s 동안 pode2 둘레 1 m 안에 다른 로봇이 없었다. pode1은 (0.33 ~ 0.77, 0.85 ~ 0.88)에서
   O로 도킹했다가(207.1 s DOCKED OUTBOUND) P-2로 갔고, pode3은 195 s에 (0.23, 0.86)에서 서쪽 넓은 곳을 따라 내려와
   199.8 s부터 E-1 위쪽에서 P-1까지(0.14 ~ 0.18, 0.13 ~ 0.44) 있었다
   (`data/c1_window.md` 자리 표, `data/a6_run1/robots.csv`). W_F나 W에 선 다른 로봇은 없었다. W에 선 로봇은 pode2 자신이다.
2. [확정] 구역: 195 s에 WORK_DOCK은 pode2(186.3 s부터 277.4 s까지), OUT_DOCK은 pode3 → 198.3 s부터 pode1
   (222.5 s에 풀림), EXPRESS는 pode1(202.3 s에 풀림), HALL은 세 대가 함께 쥐었다(`data/a6_run1/zones.csv`).
   pode2가 받은 `ZONE_GRANTED WORK_DOCK+HALL to O_IN`(201.208 s)에 걸리는 구역 다툼은 없다.
3. [확정] pode2가 따르던 것: `ORDER_SENT pode2-70: base to O_IN, horizon to O_F`(201.216 s). W에서 O_IN으로 가는
   첫 조각은 지도 이음 `W → M_E`(`leave_dock: true`, Nav2 goal, `pc/fleet_core/fleet_core/data/fleet_map_v7.yaml:144`)다.
   launch.log에서 `pode2.planner_server`가 `failed to plan from (1.84, 0.41) to (1.65, 0.55)`를 201.226 s부터
   212.178 s까지 8번 남겼다(Gazebo 시각으로 고친 값, `data/c1_window.md`). 그 사이 pode_fsm은
   `MOVING -> RECOVERING`(202.239 s), `RECOVERING -> BLOCKED`(204.289 s)로 바뀌었고, 관제는 `LOCAL_YIELD ends BLOCKED`,
   `BLOCKED_WAIT`(204.41 s), 10 s 뒤(`blocked_mark_s: 10.0`, `fleet_params.yaml:13`) `ZONE_MARKED_BLOCKED`(214.41 s)를 냈다.
   로봇은 그동안 한 번도 움직이지 않았다(robots.csv 201.2 ~ 214.4 s 모두 1.835, 0.415).
4. [확정] 실제 자리와 AMCL: recovery_probe 202.392 s에 truth (1.826, 0.426, −9.3°), AMCL (1.835, 0.415, −8.8°),
   오차 1.4 cm(`data/a6_run1/recovery_probe.csv` 1행). 대역의 스테이션 도크는 로봇을 움직이지 않고 그 자리에서 결과만 낸다
   (`git show 1284ed4ed:sim/fleet_gz_sim/fleet_gz_sim/dock_stand_in.py` 2 ~ 3행, 이 트리 `dock_stand_in.py:2`도 같다).
   그래서 "DOCKED at WORK: x −6.1 cm, y −6.9 cm"는 W에서 남서쪽으로 9 cm 떨어진 W_F 근처 자리다.
5. [확정] 그 자리는 global costmap keepout 안이다. WORK_DOCK 구역을 0.06 넓힌 keepout(x 1.72 ~ 2.04, y 0.335 ~ 0.69)에서
   Nav2 goal로 떠날 때만 열어 두는 상자는 x 1.720 ~ 1.947, y 0.435 ~ 0.593이다(`pc/fleet_core/fleet_core/fleet_map/keepout.py:37-55`,
   `c1_window.py`가 같은 함수로 계산). pode2 AMCL y 0.4146은 상자 아래 끝보다 2.0 cm 낮고, 1 cm 마스크에서 keepout 칸이다.
   W(1.887, 0.495)는 상자 안이다.
6. [확정] pode_fsm은 BLOCKED일 때 local costmap에서 로봇 앞 `obstacle_look_m` 0.30 안의 가장 가까운 막힌 칸을
   보낸다(`pode/pode_fsm/pode_fsm/node.py:441-455, 720-723`, `obstacle_report.py:33`). 그 칸에 무엇이 있었는지는 보내지 않는다.
   pode2는 동쪽 벽 마커를 보고(−8.8°) 서 있었고, 그 방향으로 0.147 m 가면 동쪽 벽 (1.980, 0.392)이다. (1.95, 0.39)는 벽에서
   0.030 m, 로봇에서 0.118 m다(`data/c1_window.md` 끝 절). 같은 때 1 m 안에 다른 로봇은 없었다(1번).
   [추측] 그래서 이 점은 벽(의 부풀린 칸)이고, BLOCKED의 원인은 이 칸이 아니라 3번의 계획 실패로 본다. 그 순간 local costmap은
   기록되지 않아 확정하지 못했다.
7. [확정] 그 점 둘레 연결을 고르는 `keys_at`(`pc/fleet_core/fleet_core/traffic/zone/block_marks.py:39-54`)이
   Q1→W, Q1→W_F, W→W_X, W→M_E를 모두 잡아, W에서 나가는 길(급행 들머리 W_X 포함)이 60 s(`blocked_retry_s: 60.0`,
   `fleet_params.yaml:70`) 닫혔다. pode2는 W로 물러서고(`RETREAT_DONE stands at W` 217.0 s, robots.csv 1.911, 0.489)
   `wait_zone=BLOCKED`로 서 있다가(`data/a6_run1/fleet_robots.csv` 217.008 s) 274.5 s에 급행으로 떠났다
   (`ORDER_SENT pode2-77: base to O_X`). 그 사이 W에서 다시 계획을 부른 기록은 없다.
   R-008 출고 304.0 s와 run2 마지막 출고 238.3 s의 차이는 대부분 이 10 s + 60 s 기다림이다[추측: 다른 몫은 가르지 않았다].
8. [확정] 같은 일이 세 판의 다른 W 떠남에서는 없었다(`data/c1_w_departures.md`). W에서 O_IN으로(Nav2 goal로) 떠난 9번 중
   계획 실패는 여섯째 run1 pode2에서만 두 번 있었다.

   | 판 | t s | 로봇 | 떠나기 전 AMCL y | planner 실패(그때 출발 자리) | 다음 |
   |---|---|---|---|---|---|
   | 넷째 run1 | 55.2 / 106.0 / 155.3 | pode2 / pode1 / pode3 | 0.4334 / 0.4264 / 0.4257 | 0 / 0 / 0 | 4.1 ~ 4.2 s 뒤 M_E 도착 |
   | 여섯째 run1 | 54.2 | pode2 | 0.4239 | 0 | 58.1 s M_E 도착 |
   | 여섯째 run1 | 128.9 | pode2 | 0.4240 | 1 (1.83, 0.41) | 133.0 s M_E 도착 |
   | 여섯째 run1 | 201.2 | pode2 | 0.4146 | 8 (1.84, 0.41) | 204.4 s BLOCKED_WAIT |
   | 여섯째 run2 | 55.1 / 105.6 / 153.5 | pode2 / pode1 / pode3 | 0.4208 / 0.4265 / 0.4171 | 0 / 0 / 0 | 4.1 ~ 5.0 s 뒤 M_E 도착 |

   128.9 s 판은 출발할 때 y 0.424에서 계획이 나와 움직이기 시작했고, 131.0 s에 y 0.4150(robots.csv)으로 내려온 순간의
   다시 계획 한 번이 실패했다가 그다음 것이 나왔다(`data/a6_run1/robots.csv` 129.2 ~ 132.2 s). 실패 두 번 모두 planner가 찍은
   출발 y가 0.41(곧 0.415 미만)이다.

### 해석과 남은 물음

- [추측] 기전: 출발 자리가 keepout 깊이 들어갈수록 NavFn이 keepout 밖으로 나갈 칸을 못 찾는다. 다만 실패(y ≤ 0.415)와
  성공(y ≥ 0.417)의 경계가 2.5 cm costmap 칸 경계(…, 0.400, 0.425, … : 원점 −0.15)나 1 cm 마스크 칸 경계와 맞지 않아,
  정적인 지도 + keepout만으로는 설명이 끝나지 않는다. 확인하지 못한 것: Nav2 KeepoutFilter가 1 cm 마스크를 2.5 cm 칸에 옮기는
  규칙, NavFn이 출발 칸을 비우는지, 그 순간 global costmap 장애물 층에 무엇이 찍혔는지. 이 PC에 Nav2 소스가 없고 판에
  costmap 기록이 없다.
- [추측] `KeepoutFilter: New filter mask arrived`가 실패 뒤 1 s마다 찍힌 것은 BT 복구가 global costmap을 지운 뒤 필터가
  마스크를 다시 받은 흔적으로 보인다. 첫 실패(201.226 s)가 첫 마스크 줄(201.307 s)보다 먼저라, 마스크 다시 받기가 원인은 아니다.
- [추측] 실물에서는 W에 도킹한 로봇이 W(1.887, 0.495) 둘레에 서므로(상자 안) 같은 실패가 그대로 나지는 않는다. 대신 Gazebo에서는
  W에 "도킹한" 로봇이 매번 상자 아래 끝 근처(y 0.415 ~ 0.438)에 서므로, 어느 판에서든 다시 날 수 있다.
- [추측] 막힘 점이 로봇 앞 벽으로 보고되면, 관제가 W에서 나가는 연결을 모두 60 s 닫아 다른 길(급행)도 같이 막힌다. 계획 실패로
  BLOCKED가 된 경우에는 앞 벽 점을 보내지 않거나, 관제가 그 점을 쓰지 않게 하는 쪽을 생각할 수 있다(결정은 사용자 몫).

## C2. 주차 P-1 · P-2 동안의 틈, 사각형 몸

### 몸 모양 (repo 기준)

- [확정] local costmap 발자국은 14점 다각형이다(`pode/pode_nav_config/params/nav2_params.yaml:323`). 감싸는 사각형은
  x −0.076 ~ +0.040(길이 **0.116**), y ±0.056(폭 **0.112**)이다. 사용자가 말한 0.12 × 0.112와 길이가 4 mm 다르다.
  표에는 repo 값(0.116 × 0.112)을 쓰고, 0.12 × 0.112도 같은 가운데로 재서 `data/park_gaps.csv`(`rect12_*`)에 남겼다.
- [확정] base_footprint(회전 중심, 바퀴 축)는 사각형 가운데가 아니다. 가운데가 base_footprint보다 0.018 m 뒤다
  (`pode/pode_peer_obstacles/pode_peer_obstacles/body.py:6-7` `CENTRE_M = -0.018`, nav2_params.yaml:321 "회전 중심이 앞쪽").
  회전 중심에서 모서리까지: 사각형 뒤 모서리 0.0944 m, 앞 모서리 0.0688 m, 다각형 가장 먼 점 0.0845 m.
- [확정] global costmap 발자국은 0.12 × 0.12 정사각형 + padding 0.01이다(`nav2_params.yaml:357-359`). NavFn은 이것을
  inscribed 반지름으로만 쓰고, 틈 재기에는 쓰지 않았다.
- 원: 대역 `body_gaps`의 반지름 0.085 원(`fleet_core/fleet_map/fleet_map.py:44 BODY_RADIUS_M`), 중심이 base_footprint다.

### 진열대 · 벽 (대역과 같은 출처)

[확정] `body_gaps`(1284ed4ed `dock_stand_in.py:93-99`)는 `site.shelves` + `site.sim_shelves`의 사각형까지
`point_rect_distance`(`fleet_core/fleet_map/geometry.py:28-31`)와 `wall_gap(site.bounds())`(`geometry.py:68-69`, bounds
[0, 0, 1.98, 0.98], `fleet_map_v7.yaml:23`)를 쓴다. P-1 · P-2 둘레에서 걸리는 것은 칸막이 [0.24, 0, 0.26, 0.10]과
[0.50, 0, 0.52, 0.10](`fleet_map_v7.yaml:32-33`), 남쪽 벽 y 0, P-1의 서쪽 벽 x 0이다. `park_gaps.py`는 같은 사각형과 bounds를 쓰고,
몸만 다각형으로 바꿔 부호 있는 틈(겹치면 음수)을 잰다.

### 자세 줄: 기록으로는 안 되어 모형으로

- [확정] robots.csv는 로봇마다 약 0.6 s 간격의 AMCL x, y뿐이고 방향이 없다. fleet_robots.csv에는 자리가 없다. 대역이 로봇을
  움직이는 동안 AMCL은 cm 단위로 뒤처진다(예: 여섯째 run1 pode3 끝 자리 truth (0.142, 0.108) [끝 오차에서 계산],
  robots.csv (0.136, 0.132)). 그래서 cm 단위 틈에는 쓸 수 없다.
- 모형(표의 모든 사각형 값은 모형이다): 1284ed4ed의 `park_plan` · `park_step` · `_track`(`dock_stand_in.py:42-90`)을 그대로 불러,
  명령이 곧 속도가 되는 이상적인 외바퀴로 0.02 s마다(대역 고리의 `time.sleep(0.02)`, `stand_in_node.py:249`) 밟는다.
  미끄럼 · 지연 · Gazebo 접촉은 없다.
- 출발 자세: [확정] 실제 출발은 E-x 남쪽 보기가 아니다. 여섯째 run1 pode3은 DOCK_FRONT(205.0 s) 앞뒤로 truth
  (0.172 ~ 0.182, 0.23 ~ 0.27, −99 ~ −111°)였다(recovery_probe 203.24 · 206.04 s). E-1까지의 Nav2 goal 허용치가 0.05 m
  (`general_goal_checker`, `nav2_params.yaml:97-101`)라 칸 축에서 5 cm쯤 벗어나 설 수 있다. 이상 출발(E-x, −90°)로 돌리면 끝 x 오차가 −0.05 cm로
  기록(P-1 2.2 ~ 3.5 cm)과 맞지 않는다. 그래서 출발을 격자로 훑었다: E-x 둘레 x ±0.06(0.005 간격), y ±0.03(0.015 간격),
  방향 ±30°(2.5° 간격). 그중 (1) 모형 끝 오차가 기록 ex_cm, ey_cm과 0.3 cm 안, (2) 모형 원 틈(대역처럼 turn · reverse · done 단계만)이
  기록 min_shelf_m, min_wall_m과 3 mm 안, (3) 출발이 DOCK_FRONT 뒤 첫 robots.csv 자리에서 3.5 cm 안인 것만 남겼다("맞는 출발").
  사각형 · 다각형 틈은 모든 단계(approach 포함)에서 잰다.

### 표 (`data/park_gaps_table.md`, 틈 m, 자세는 (x, y, 방향) 단계)

| 판 | 칸 (로봇) | 원 틈 기록(PARK_DOCK) 진열대 / 벽 | 맞는 출발 수 | 사각형 진열대 틈 (맞는 출발 범위) | 가장 좁을 때 자세 · 단계 | 사각형 벽 틈 (범위) | 가장 좁을 때 자세 · 단계 | 다각형 진열대 / 벽 (범위) | 이상 출발 사각형 진열대 / 벽 |
|---|---|---|---|---|---|---|---|---|---|
| 넷째 run1 | P-1 (pode3) | −0.003 / 0.023 | 21 | 0.010 ~ 0.015 | (0.178, 0.183, 89°) reverse | 0.017 ~ 0.018 | (0.158, 0.108, 70°) done | 0.023 ~ 0.026 / 0.024 | 0.064 / 0.026 |
| 넷째 run1 | P-2 (pode1) | 0.032 / 0.023 | 230 | 0.046 ~ 0.054 | (0.369, 0.188, 75°) turn | 0.028 ~ 0.031 | (0.374, 0.108, 94°) done | 0.056 ~ 0.063 / 0.030 ~ 0.032 | 0.054 / 0.032 |
| 여섯째 run1 | P-1 (pode3) | 0.012 / 0.023 | 122 | 0.023 ~ 0.028 | (0.163, 0.188, 95°) turn | 0.020 ~ 0.022 | (0.144, 0.108, 75°) done | 0.033 ~ 0.037 / 0.025 ~ 0.026 | 0.064 / 0.026 |
| 여섯째 run1 | P-2 (pode1) | 0.032 / 0.023 | 239 | 0.046 ~ 0.055 | (0.370, 0.188, 75°) turn | 0.029 ~ 0.032 | (0.374, 0.108, 94°) done | 0.056 ~ 0.064 / 0.030 ~ 0.032 | 0.054 / 0.032 |
| 여섯째 run2 | P-1 (pode3) | 0.000 / 0.023 | 59 | 0.012 ~ 0.017 | (0.175, 0.183, 88°) reverse | 0.017 ~ 0.018 | (0.155, 0.108, 70°) done | 0.025 ~ 0.028 / 0.024 | 0.064 / 0.026 |
| 여섯째 run2 | P-2 (pode1) | 0.031 / 0.023 | 167 | 0.045 ~ 0.053 | (0.368, 0.188, 76°) turn | 0.028 ~ 0.031 | (0.373, 0.108, 94°) done | 0.055 ~ 0.063 / 0.029 ~ 0.031 | 0.054 / 0.032 |

0.12 × 0.112 사각형(`rect12`)은 0.116 × 0.112보다 진열대 틈이 1 ~ 2 mm, 벽 틈이 2 mm 작다(P-1 넷째 0.009 ~ 0.014 / 0.015 ~ 0.016,
P-2 0.043 ~ 0.053 / 0.026 ~ 0.030, `data/park_gaps.csv`).

### 읽는 법

- [확정, 모형 안에서] 사각형으로 재도 겹침(음수)은 없다. 가장 좁은 곳은 여섯째 run2 · 넷째 run1의 P-1, 칸막이 위 끝과 1.0 ~ 1.7 cm다.
- [확정, 모형 안에서] 원과 사각형은 좁은 때가 다르다. 원(반지름 0.085, 옆으로 사각형 반폭 0.056보다 3 cm 넓음)은 후진해 칸막이 옆을 지날 때
  가장 좁고(P-1 기록 −0.003 ~ 0.012), 사각형은 후진을 시작할 때 뒤 모서리가 칸막이 위 끝(0.24, 0.10) 바로 위에 올 때 가장 좁다.
  그래서 사각형 진열대 틈이 원보다 넓게 나온다. 원 0.085는 옆으로는 보수적이고, 뒤 모서리(0.0944)는 덮지 못한다.
- [확정, 모형 안에서] P-1이 좁은 까닭은 출발이 칸 축에서 동쪽으로 4 ~ 6 cm 벗어난 채 돌고 후진하기 때문이다. 대역은 다가가는 약 5 cm 동안과
  후진 8 cm 동안에만 옆 오차를 줄이고(`_track`의 `_K_LAT` 10, 0.35 rad 상한), 따로 옆으로 비키지 않는다. 이상 출발이면 P-1 사각형 틈이
  6.4 cm다.
- [추측] 모형은 후진 끝에 방향이 북쪽에서 15 ~ 20° 기운 채(70 ~ 75°) 끝난다. `_track`이 옆 오차를 줄이려고 꺾기 때문이다. 대역은 끝 방향을
  재지 않으므로(`dock_outcome`이 방향 오차를 늘 0으로 냄, 1284ed4ed `dock_stand_in.py:112-117`) Gazebo에서 정말 그랬는지는 모른다.
  벽 틈의 가장 좁은 곳(done)은 이 기울기에 달려 있다.
- 남쪽 벽 원 틈 0.023은 세 판 모두 같다: 후진이 남은 거리 5 mm(`PARK_AT_M`)에서 멈춰 y가 늘 0.108이기 때문이다(ey_cm 0.5).

### 실물 마커 주차와 대역 주차가 다를 수 있는 곳

이 트리에서 실물 주차 동작은 팀 노드 `pode/podeamr/podeamr/aruco_parking_integrated.py`다. 지도 숫자(카메라~마커 0.15, 후진 0.08)가 이
노드 값이라고 `pc/fleet_core/test/test_dock_markers.py:12`가 적고 있다. [확정] 다만 이 노드는 `/cmd_vel` · `/odom`을 직접 쓰는 단독 노드이고
(`aruco_parking_integrated.py:331-342`) Dock 액션 서버가 아니며, `pode/pode_dock`에는 `__init__.py`만 있다. 실물 관제 설정은
`dock_front: false`(`pc/fleet_core/fleet_core/data/fleet_params_real.yaml:94`, "실물 도킹 노드를 붙이면 true")다. 곧 #61의
"E-x에서 Dock(P-x)" 흐름은 실물에서 아직 이 노드와 이어져 있지 않다. 아래 비교는 노드 코드 자체와의 비교다.

| 항목 | 대역(1284ed4ed) | 실물 노드(aruco_parking_integrated.py) | 틈에 미치는 영향 |
|---|---|---|---|
| 자세 출처 | Gazebo truth(완벽한 위치) | 마커(카메라)와 odom | [추측] 실물은 odom 미끄럼 · 마커 잡음만큼 틀린다 |
| 다가가기 | 칸 축 쪽으로 꺾으며 곧게 감(`_track`, 옆 보정 0.35 rad 상한), 따로 옆으로 비키지 않음 | ID 2는 `APPROACH`(:837-927): 카메라 화면의 마커 옆값이 5 mm(`LATERAL_TOLERANCE`, :356) 안이 되게 돌며(마커를 정면에 두기) 카메라~마커 0.15 ± 5 mm(:402 · :406)까지 감. 그 자리에서 마커 방향각 h로 칸 축 옆 거리 `side = -f·sin(h)`를 계산하고 옆 이동 거리를 `abs(side) + 0.01`로 둠(:903-904). 이 값은 늘 1 cm 이상이라 `MOVE_TOLERANCE` 3 mm(:377)를 넘어 언제나 `ROTATE_90` → `MOVE_LATERAL` → `RETURN_ROTATE`(:911-918, :1093 · :1180 · :1290)를 한 뒤 `FINAL_HEADING_ALIGN`, `ADJUST_FORWARD`(:1374, :1479) | [추측] 실물은 돌기 전에 칸 축 옆 거리를 옆 이동으로 지우려 한다. 다만 옆 이동이 계산값보다 1 cm 길어 반대쪽으로 약 1 cm 치우칠 수 있고(이 1 cm의 뜻은 코드에 적혀 있지 않음), h 추정 오차만큼 남는다. 대역의 4 ~ 6 cm 치우침보다는 작을 것으로 본다. 또 돌기 자리(카메라~마커 0.15, 중심 y 약 0.183)에서 90° 돌기를 두 번 더 하므로, 그때도 뒤 모서리(0.0944)가 그 자리에서 원을 쓴다 |
| 180° 돌기 | 끝 방향 오차 2°(`PARK_YAW_RAD`), 0.15 ~ 0.6 rad/s | odom 방향으로 1°(`FINAL_ROTATE_TOLERANCE`, :417), 0.05 ~ 0.25 rad/s(:352-353, `KP_ROTATE` 1.2), 0.3 s 멈춤 뒤 후진(:1623-1660) | [추측] odom 방향은 바퀴 미끄럼만큼 틀린다. 1°마다 0.08 m 후진 끝 옆 오차 약 1.4 mm |
| 돌기 중심 | 이상 모형은 base_footprint 고정. Gazebo는 바퀴 마찰 모형 | 실제 두 바퀴 + 보조 바퀴. 제자리 회전에서 중심이 밀릴 수 있음 | [추측] 중심이 1 cm 밀리면 뒤 모서리 원도 1 cm 옮겨 간다. P-1에서 칸 축에서 돌 때 여유는 칸막이 위 끝까지 약 5.2 ~ 5.4 cm, 서쪽 벽까지 2.6 cm(아래) |
| 후진 | `_track`이 옆 오차를 줄이며 방향도 꺾음(끝 방향 70 ~ 95°가 모형에서 나옴) | 방향만 지킴(`KP_MOVE_HEADING` 1.0, ±0.15 rad/s), 옆 보정 없음, 방향 오차 10° 넘으면 멈춤, 0.03 m/s 이하, 남은 거리 3 mm에서 끝(:1704-1783, :377) | [추측] 실물은 끝 방향이 곧고, 옆 오차는 돌기 전 상태 + 돌기 중 밀림이 그대로 남는다 |
| 빠르기 상한 | 0.05 m/s, 0.6 rad/s(`PARK_SPEED_MPS`, `PARK_TURN_RADPS`) | 0.03 m/s, 0.25 rad/s | [추측] 실물이 느려 넘침은 적고, 주차 시간은 더 길다 |
| 제어 주기 | 약 50 Hz(sleep 0.02) | 20 Hz(타이머 0.05 s, :480-483) | |
| 위치 추정 | 영향 없음(truth) | 도킹 중에는 AMCL을 쓰지 않음. E-x까지 Nav2가 0.05 m 허용치로 데려옴 | [추측] 출발이 칸 축에서 수 cm 벗어나는 것은 같다. 실물은 그것을 옆 이동으로 줄이려 한다(위 다가가기 줄) |

- [확정] 제자리 돌기에서 모서리가 쓰는 원: base_footprint 둘레 반지름 0.0944(사각형 뒤 모서리) · 0.0845(다각형) · 0.0688(앞 모서리).
  돌기 자리 y 0.183 ~ 0.188(모형은 남은 거리 5 mm에서 멈춰 0.188)에서 이 원의 아래 끝은 y 0.089 ~ 0.094로 칸막이 위 끝(0.10)보다
  낮다. 원이 칸막이 위 끝 모서리(0.24, 0.10)에 닿지 않으려면 돌기 중심이 칸 축에서 칸막이 쪽으로 d 안이어야 한다:
  (0.12 − d)² + (y − 0.10)² ≥ 0.0944²에서 y 0.188이면 d ≤ 8.6 cm, y 0.183이면 d ≤ 7.5 cm다. P-1의 서쪽 벽까지는 칸 축에서
  돌 때 0.12 − 0.0944 = 0.026이다(이상 출발 표의 벽 0.026과 같다).
- [추측] 정리하면, 모형상 대역의 P-1 주차가 좁은 것은 대역이 옆으로 비키지 않고 4 ~ 6 cm 치우친 채 돌기 때문이고, 실물 노드라면
  옆 이동으로 그 몫이 줄어들 것으로 본다(옆 이동 1 cm 덤과 h 추정 오차는 남음). 실물에서 남는 위험은 돌기 중 중심 밀림과 odom 방향
  오차, 그리고 돌기 자리에서 90° 돌기 두 번 동안의 모서리 원이다.

## 확인하지 않은 것

- C1: Nav2 KeepoutFilter · NavFn 내부 규칙(소스 없음), 그 순간의 global costmap(기록 없음). 실패 경계(y 0.415 ~ 0.417)가 왜 거기인지는
  모른다. 계획 실패가 다른 판 · 다른 로봇에서 얼마나 자주 나는지는 이 세 판 밖에서 세지 않았다. 출고 시각 차이를 몫으로 가르지 않았다.
- C2: 모든 사각형 값은 이상적인 외바퀴 모형이다. Gazebo 바퀴 미끄럼 · 명령 지연 · truth 주기는 넣지 않았다. 출발은 기록에 맞는 격자 출발들의
  범위로만 좁혔고 하나로 정하지 않았다. 표의 진열대 · 벽은 지도 사각형이고 Gazebo 모델의 실제 모양은 따로 보지 않았다. 실물 노드는 코드만
  읽었고 돌려 보지 않았다. P-3 주차는 세 판 모두 판이 끝나기 전 끝나지 않아(PARK_DOCK 줄 없음) 빼었다.
- H4 bag: `python3 park_gaps.py --bag <bag 폴더> --robot podeN --t0 a --t1 b`가 `/podeN/sim/truth`(nav_msgs/Odometry)를
  rosbag2_py로 읽어 같은 함수(`measure`)로 잰다. WSL ROS jazzy에서 `~/gz_runs/ngc1211_h4re/h4/1_on/bag`(mcap, pode1 30 ~ 40 s,
  278개)으로 읽히는 것까지만 확인했다. 그 H4 판에는 주차(DOCK_FRONT … P-x)가 없어 주차 틈은 재지 못했다. 주차가 든 판에서는
  DOCK_FRONT · DOCKED 시각을 `--t0`, `--t1`로 준다.
