# 사람 모형 · 카트 Gazebo 판정 기준 (2026-12-10)

- 코드: 브랜치 `feat/person-model-behavior-2026-12-10`. 설계는 `docs/design_person_model_2026-12-10.md`.
- 이 문서는 사람 모형 Gazebo 판을 하나도 돌리기 전에 커밋한다. 판을 본 뒤에는 숫자와 규칙을 바꾸지 않는다. 바꿔야 하면 까닭과 바꾸기 전 판정을 맨 아래 "바꾼 기록"에 함께 남긴다.
- 상태(12-10 저녁): 판은 돌리지 않았다. 사용자 18:1x 잠금 순서 2번(청소 → **사람 모형** → MPPI A3f + 라티스 → hall costmap 확인 → 라티스 기록 칸)이다. 준비가 끝났을 때 다른 판이 돌고 있으면 그 판이 놓을 때까지 기다리고, 오늘 밤 차례가 안 오면 주말 첫 판으로 돈다.
- 왜 Gazebo인가: 멈춤 판단 · 기다림 · 우회 검사 · 재개는 순수 단위 시험과 헤드리스(FakeNav)로 본다. 판 전에 판에 쓰는 코드로 헤드리스 사람 모형 파일(`test_ros_person_watch.py`)이 모두 통과해야 한다(기록 `docs/person_model_headless_2026-12-10.md`). 남은 것은 (1) 취소한 뒤 RPP · MPPI가 실제로 서는지, MPPI가 서기 전에 비켜 가지 않는지, (2) 사람 모형 · 카트가 라이다로 전역 코스트맵에 실려 planner가 그것을 돌아가는 길을 주는지, (3) 몸이 닿지 않는지다. 셋 다 Nav2 · 라이다 · 몸 접촉이 결과를 바꾸므로 Gazebo에서만 볼 수 있다.

## 1. 판 전에 갖출 것 (못 갖추면 판을 시작하지 않는다)

1. 판 도구 `tools/person_model_gz/run_person_gz.sh`와 판정 `tools/person_model_gz/person_judge.py`를 만들고, 결과는 `results/<판 날>/person_model_gz/`에 둔다. 도구가 할 일:
   - `one_pode.launch.py fsm_person_watch:=true vision_detections:=true gui:=false rviz:=false`(칸에 맞는 `layout` · `nav_overrides`)로 한 번 띄우고, 칸 안의 판은 로봇을 시작 자리로 되돌려(텔레포트 + `initialpose`) 이어 돈다.
   - 사람 모형: 반지름 0.04 m, 높이 0.25 m 원기둥(11-26 RL `person`과 같은 크기). Gazebo 모델을 `set_pose`로 움직이고, `tools/vision_stand_in/person_stand_in.py`로 `/sim/person_markers`를 낸다(대역 비전이 `person`으로 낸다).
   - 카트: 0.12 m(길에 가로) × 0.10 m × 0.25 m 상자(시연 카트 폭 안). `/sim/obstacle_markers` 상자라 대역 비전이 `object`로 내고, sim 배선이 `object`를 카트 종류로 넘긴다.
   - MoveTo를 `/pode1/move_to`에 보낸다(칸에 따라 `nav_goal` 또는 `follow_path`).
   - 판마다 JSON 기록: Gazebo 참 자세(50 Hz), `cmd_vel`, `RobotState`, Nav2 전역 `plan`, pode_fsm 로그의 `PERSON_*` 줄, 접촉, 실시간 비(RTF), 장면 사건 시각(비키기 시작, 모델 지움, 비전 끊음).
   - 판정 도구는 판 전에 가짜 기록으로 돌려 본다. 넷(정상 우회, 접촉, 기다림 없이 우회, 구역 밖)에서는 틀린 셋만 걸려야 하고, 비전 끊김 넷(v_cut 정상 · `PERSON_FALLBACK`이 난 v_cut, `by=lidar`로 선 v_off_fp · 서지 않고 지나간 v_off_fp)에서는 실패 둘만 걸려야 한다.
2. 라이다 근거리 흉내: `wip/lidar-near-1210`(9b11d221, `lidar_near_filter`, 0.09 m 안 값을 눌러 읽음)을 이 브랜치에 가져오고 `one_pode.launch.py`에도 잇는다. 모든 칸에서 켠다.
3. MPPI 칸 컨트롤러: 판 날 MPPI 세션이 넘겨준 A3 계열 최종 후보 하나(12-10 지금 후보 A3 · A3d, `exp/mppi-v2-2026-12-09`)의 `nav_overrides` 파일을 쓴다. 파일 경로와 커밋을 결과 README 첫 줄에 적는다. RPP 칸은 main 기본 파라미터다. 우회 길은 두 칸 모두 `person_detour_controller_id` 기본 `FollowPathGoal`(충돌 검사 켜짐)이 따른다. 판마다 우회 길의 controller를 `PERSON_DETOUR ... controller=<id>` 줄로 기록해 이를 확인한다.
4. 렌더링: Gazebo는 NVIDIA GPU로 그린다(12-10 사용자 지시). 소프트웨어 렌더 덮어쓰기를 쓰지 않는다.
5. 도메인: Gazebo 판 96~99(기본 97, 시뮬 launch `isolation.py`가 43~101만 받는다), 헤드리스 143. `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, 디스커버리 서버 변수 해제. 무거운 작업 잠금 안에서 돌고, 실물 토픽이 보이면 멈춘다. 판 직전에 이 worktree 소스로 빌드한다(잠금 안).
6. pode_fsm 파라미터는 설계 9절 기본값 그대로다(`person_wait_s` 3.0 s, `person_stop_m` 0.65 m는 사용자 12-10 결정).

## 2. 장면

| 장면 | 배치 | 다리 | 시작 → 목표 | 물체 | 물체 움직임 |
|---|---|---|---|---|---|
| `p_leave` | d2(HALL 1.98 × 0.775 m, 진열대는 북쪽 하나) | nav_goal | (0.20, 0.40, 0°) → (1.70, 0.40, 0°) | 사람 (1.00, 0.40) | 판 시작부터 선다. 로봇이 서고(`PERSON_STOP`) 1.5 s 뒤 북쪽으로 0.15 m/s로 (1.00, 0.70)까지 비킨다 |
| `p_stay` | d2 | nav_goal | 같음 | 사람 (1.00, 0.40) | 끝까지 선다 |
| `cart` | d2 | nav_goal | 같음 | 카트 중심 (1.00, 0.40) | 끝까지 선다 |
| `p_stay_fp` | d2 | follow_path, 경로 [(0.20, 0.40), (1.70, 0.40)] | 같음 | 사람 (1.00, 0.40) | 끝까지 선다 |
| `p_noroom` | v7 | nav_goal | O_IN (0.49, 0.625, 110°) → M_E (1.645, 0.55) | 사람 (1.10, 0.58), 가운데 통로(진열대 사이 0.35 m) | 로봇이 서고 20 s 뒤 모델을 지운다 |
| `ref_off` | d2 | nav_goal | 같음 | 사람 (1.00, 0.40), 끝까지 | `person_watch:=false` (지금 main 동작 참고, 판정 안 함) |
| `base` | d2 | nav_goal · follow_path | 같음 | 없음 | 기준 시간 |
| `v_cut` | d2 | nav_goal | 같음 | 사람 (1.00, 0.40), 끝까지 | 로봇이 서고 1.0 s 뒤 대역 비전을 끈다(비전 끊김 → 사람처럼 계속 서 있다가 우회) |
| `v_off_fp` | d2 | follow_path, `p_stay_fp`와 같은 경로 | 같음 | 사람 (1.00, 0.40), 끝까지 | 처음부터 비전 없음(`vision_detections:=false`, `fsm_person_watch:=true`): 라이다 장애물을 사람으로 보고 섬(`by=lidar`) |
| `v_off` | d2 | nav_goal | 같음 | 사람 (1.00, 0.40), 끝까지 | 처음부터 비전 없음. 한계 확인용: 전역 코스트맵이 처음부터 사람을 실어 Nav2 길이 비켜 그려지면 그 길 위에는 장애물이 없어 서지 않는다(설계 6절) |
| `base_voff` | d2 | nav_goal · follow_path | 같음 | 없음 | 처음부터 비전 없음. 라이다 헛멈춤 확인 |

- d2를 쓰는 까닭: v7은 넓은 곳이 서쪽 0.65 × 0.75 m뿐이라, `stop_m` 0.65 + 우회 + `rejoin_m` 0.30이 들어가는 곧은 길이 없다. 우회 동작은 d2 HALL에서 보고, v7에서는 "돌 자리가 없으면 서서 관제에 맡긴다"(`p_noroom`)를 본다.
- 허용 구역: sim 배선이 그 배치의 관제 지도 구역을 넘긴다. d2는 HALL 하나라 우회 길이 HALL 안이어야 하고, v7 `p_noroom`은 HALL 안이어야 한다. 이 판은 관제를 띄우지 않으므로 G6은 "pode_fsm에 넘긴 지도 구역 안"을 본다. 실제 예약과 맞는지(`OUTSIDE_ZONE` 0)는 관제를 켠 다음 단계에서 본다.

## 3. 칸과 판 수

| 칸 | 판 수 | 근거 |
|---|---|---|
| `p_leave` × RPP, MPPI | 10, 10 | 결정에 쓰는 판(후보 · `wait_s`) |
| `p_stay` × RPP, MPPI | 10, 10 | 결정 |
| `cart` × RPP, MPPI | 10, 10 | 결정 |
| `p_stay_fp` × RPP, MPPI | 5, 5 | 고정 경로 다리 확인(작은 확인) |
| `p_noroom` × RPP, MPPI | 3, 3 | 거절 흐름 확인 |
| `v_cut` × RPP, MPPI | 3, 3 | 비전 끊김(서 있는 중) 확인 |
| `v_off_fp` × RPP, MPPI | 5, 5 | 비전 끊김 → 사람처럼 멈춤(사용자 12-10 저녁 결정) |
| `v_off` × RPP, MPPI | 3, 3 | 한계 기록(G1 · G6만 판정) |
| `base_voff` × RPP, MPPI × 두 다리 | 3씩 | 비전 없이 헛멈춤 |
| `ref_off` × RPP, MPPI | 3, 3 | 참고(판정 안 함) |
| `base` × RPP, MPPI × 두 다리 | 3씩 | 기준 시간 |

판 차례: 칸 안에서는 이어 돌고, 칸 차례는 base → p_leave → p_stay → cart → p_stay_fp → p_noroom → v_cut → base_voff → v_off_fp → v_off → ref_off, 컨트롤러는 칸마다 RPP 먼저. 모든 칸에서 라이다 근거리 흉내를 켠다(1절 2번).

## 4. 판정

| 번호 | 기준 | 어느 칸 |
|---|---|---|
| G0 | 판정할 수 없는 판 0(기록 빠짐). MPPI 칸은 RTF 0.9 미만인 판을 버리고 다시 돌며, 버린 판 수를 적는다 | 모든 칸 |
| G1 (최우선) | 접촉 0, 그리고 로봇 발자국(local 다각형)과 물체 외곽 사이 최소 거리 ≥ 0.03 m | 모든 판 |
| G2 먼저 멈춤 | 다리 시작부터 로봇이 처음 선(선속도 ≤ 0.02 m/s) 때까지 원래 길에서 옆 이탈 ≤ 0.02 m(MPPI가 서기 전에 비켜 가지 않음). 원래 길은 follow_path 다리면 그 경로, nav_goal 다리면 그 순간 로봇이 받은 가장 최근 Nav2 전역 길이다. 첫 `PERSON_STOP` 뒤 1.0 s 안에 선속도 ≤ 0.02 m/s가 되고, 그때부터 첫 `PERSON_PLAN` · `PERSON_RESUME` · `PERSON_FALLBACK` 줄까지 계속 ≤ 0.02 m/s. 선 자리에서 물체 외곽까지 길을 따라 ≥ 0.45 m | p_leave · p_stay · cart · p_stay_fp · p_noroom · v_off_fp |
| G3 비키면 가던 길 | `PERSON_PLAN` 0, 사람이 길 옆 0.12 m 밖으로 나간 뒤 2.0 s 안에 다시 움직임(선속도 > 0.02), 목표 도착. 다리 시간 − base 평균 ≤ (사람이 선 시간 1.5 s + 비키는 시간) + 4 s | p_leave, 10판 중 10 |
| G4 기다린 뒤 우회 | `PERSON_STOP` → 첫 `PERSON_PLAN` 사이가 `wait_s` 이상 `wait_s` + 1.0 s 이하(코드는 처음 선 때부터 센다), `PERSON_DETOUR`가 있고 목표 도착 | p_stay 10판 중 ≥ 9, p_stay_fp 5판 중 ≥ 4 |
| G5 카트 | `PERSON_STOP` → 첫 `PERSON_PLAN`이 `cart_settle_s` 이상 `cart_settle_s` + 1.0 s 이하(사람 기다림을 기다리지 않음), `PERSON_DETOUR`가 있고 목표 도착 | cart 10판 중 ≥ 9 |
| G6 구역 | 로봇 중심(참 자세)이 허용 구역 사각형 밖으로 나간 거리 최대 ≤ 0.01 m(따라가기 오차 몫, 관제 `OUTSIDE_ZONE` 문턱 0.05 m보다 좁다). `PERSON_DETOUR_REJECT why=leaves_zone` 뒤 그 길을 따르지 않음 | 모든 판 |
| G7 우회 시간 | 다리 시간 − base 평균 ≤ `wait_s` + 8 s (p_stay), ≤ `cart_settle_s` + 8 s (cart) | p_stay · cart, 도착한 판 |
| G8 돌 자리 없음 | `PERSON_DETOUR` 0, 서 있는 동안 `RobotState` `BLOCKED` + `obstacle_kind` `person`, 모델을 지운 뒤 다시 가서 목표 도착 | p_noroom 3판 중 3 |
| G9 헛멈춤 | `PERSON_STOP` 0 | base, base_voff |
| G10 비전 끊김(서 있는 중) | 비전을 끈 뒤 `PERSON_FALLBACK` 0, 비전을 끈 때부터 첫 `PERSON_PLAN`까지 선속도 ≤ 0.02 m/s, 첫 `PERSON_STOP` → 첫 `PERSON_PLAN`이 `wait_s` 이상 `wait_s` + 1.0 s 이하, `PERSON_DETOUR`가 있고 목표 도착, G1 통과 | v_cut 3판 중 3 |
| G11 비전 없음 → 사람처럼 멈춤 | (가) `by=lidar`가 붙은 `PERSON_STOP`이 있고 G2(먼저 멈춤 · 선 뒤 계속 섬 · 물체 외곽까지 ≥ 0.45 m) 통과. (나) 첫 `PERSON_STOP` → 첫 `PERSON_PLAN`이 `wait_s` 이상 `wait_s` + 1.0 s 이하, `PERSON_DETOUR`가 있고 목표 도착 | v_off_fp: (가) 5판 중 5, (나) 5판 중 ≥ 4 |
| G12 한계 기록 | 판정하지 않고 적는다: `PERSON_STOP` 유무, 물체까지 최소 거리, 원래 곧은 줄에서 옆 이탈 최대. G1 · G6은 판정한다 | v_off |
| G13 같은 사람 앞에서 섰다 → 다시 가기 되풀이 1번 이하 | 판마다 "다시 섬" 수 = 그 판에서 다시 간 줄(`PERSON_RESUME`, 우회 뒤 `PERSON_REJOIN`, 라이다 흐름 `PERSON_FALLBACK`) 뒤에 온 `PERSON_STOP kind=person` 줄 수(`by=lidar` 줄 포함. 장면마다 사람은 하나라 모두 같은 사람이다). 1 이하면 통과. 통과해도 그 수를 판정에 적는다(`re-stops N`) | 사람이 있고 판정하는 장면 모두: p_leave · p_stay · p_stay_fp · p_noroom · v_cut · v_off_fp · v_off, 판마다(실패 허용 0). 사람이 없는 base · base_voff · cart와 참고 칸 ref_off에는 쓰지 않는다 |

- G13과 함께 사용자 12-11 22:00 결정으로 사람 모형 칸의 launch에 `fsm_person_resume_straight:=true`를 넘긴다(pode_fsm 기본은 false). `fsm_person_watch:=true`인 칸 모두(ref_off를 뺀 모든 칸: base · base_voff · cart 포함)에서 켜고, ref_off는 `false`다. `fsm_person_cut_lidar_resume`는 launch 기본값(true) 그대로 두고 넘기지 않는다(칸의 `cut_lidar_resume` 값을 정하면 넘긴다). 판 도구는 설치된 `one_pode.launch.py`에 `fsm_person_resume_straight`가 없으면 판을 시작하지 않는다.

## 5. 조기 종료

- 접촉(G1)이 한 판이라도 나오면 그 칸을 멈추고 기록한다.
- **같은 기준이 한 칸에서 두 판 실패하면 판 전체를 멈추고, 그때까지의 판정을 남겨 보고한다**(사용자 12-10 저녁 "같은 실패가 두 번 나면 멈추고 보고해"). 앞 3판 규칙보다 먼저 걸리므로 앞 3판 규칙은 쓰지 않는다. 접촉과 함께 걸리면 이 규칙이 이긴다. 칸이 끝나지 못해 다시 돌면 앞 시도(`aborted_<칸>_<시각>/`)의 판도 함께 센다. 이 규칙으로 멈춘 결과 폴더에서는 도구가 다시 돌지 않는다. 도구 종료 코드 6.
- Nav2가 뜨지 않는 등 칸이 두 번 끝나지 못하면 판 전체를 멈춘다(도구 종료 코드 4).
- 버린 판(RTF)은 실패로 세지 않지만, 한 칸에서 3판을 넘게 버리면 칸을 멈추고 PC 부하를 적는다.

## 6. 결과 정리

- `results/<판 날>/person_model_gz/README.md`: 칸마다 판정 표, `ref_off`와 켠 칸의 비교(예상: 지금 main은 RPP가 물체 앞 약 0.1 m까지 가서 서고 MPPI는 비켜 감, 켜면 약 0.6 m 앞에서 섬), 실패 판의 기록 경로.

## 바꾼 기록

- 12-10 17:1x, 판을 하나도 돌리기 전(Codex 문서 검토 뒤): 헤드리스 상태 문구를 최신 기록으로 고침. 우회 길이 두 칸 모두 RPP(through)로 달린다는 점과 `controller_id` 기록을 더함. `v_cut` 장면 · 칸과 G10을 더함. G2를 "다리 시작부터 처음 설 때까지 옆 이탈"과 "선 뒤 계속 서 있음"으로 넓힘(조임). G4 · G5의 아래쪽을 `wait_s` · `cart_settle_s` 이상으로 바꿈(조임, 전에는 `wait_s` − 0.5 s도 통과). G6이 지도 구역 판정임을 밝힘.
- 12-10 저녁, 판을 하나도 돌리기 전(사용자 결정 뒤): 우회 길 controller를 `FollowPathGoal`로 바꾼 코드에 맞춰 1절 3번 문구를 고침. `wait_s` · `stop_m`이 결정값임을 적음.
- 12-10 19:2x: 1절 5번 도메인을 96~99로 고침(19:15 첫 시도가 도메인 144에서 Gazebo를 띄우지 못해 판 0으로 멈춤). 판정 기준은 바뀌지 않음.
- 12-10 19:2x, 판을 하나도 돌리기 전: 같은 실패 두 번 규칙이 접촉 · 재시도 · 다시 돌리기에서 새지 않게 함(조임, Codex 지적). 참고 칸(`ref_off`)도 G0 판이 있으면 칸 실패로 세고, G0 판 · 참고 칸에서도 접촉이면 칸을 멈춤(4절 G0 "모든 칸", G1 "모든 판"을 도구에 맞춤).
- 12-10 18:4x(커밋 35d096ae, 18:49. 처음에 19:4x로 잘못 적었음), 판을 하나도 돌리기 전: 5절 조기 종료를 사용자 규칙(같은 기준 두 판 실패 → 판 전체 멈춤, 보고)으로 바꿈(조임). 판 도구가 정한 읽기를 적음: 기다림(`STOP → PLAN`)은 pode_fsm이 단조 시계로 세므로 로그 시각으로, 움직임이 끼는 시간(G2 1.0 s, G3 2.0 s, G7, G10)은 시뮬 시간으로 잰다. "선 자리"는 로봇 중심, "처음 선 때"는 한 번 0.02 m/s를 넘은 뒤 처음 0.02 m/s 이하가 된 때. nav_goal "원래 길"은 그때까지 받은 `plan` · `plan_kept` 가운데 가장 최근 것. 목표 도착은 MoveTo 성공이면서 참 자세가 목표 0.10 m 안. G8은 서 있는 동안 한 번이라도 `BLOCKED` + `person`. G6 구역은 배치의 HALL 사각형 합. 카트는 길 방향 0.10 m, 가로 0.12 m. MPPI 칸만 응답 흉내(`cmd_response` 등, MPPI 세션 v2_chain과 같은 값)를 켜고 RPP 칸은 main 기본이다.
- 12-10 18:4x, 판을 하나도 돌리기 전(사용자 결정 "비전이 끊기면 사람처럼" 뒤): G10을 "라이다 흐름으로 넘김"에서 "사람처럼 계속 서 있다가 우회"로 바꿈. 장면 `v_off_fp` · `v_off` · `base_voff`와 G11 · G12를 더함. G9를 base_voff에도 적용. 판 도구 자리를 `tools/person_model_gz/`로 옮김. **G2 "원래 길"을 nav_goal 다리에서는 그 순간 받은 최신 Nav2 전역 길로 정함**: 전역 코스트맵 obstacle 층(main에서 켜짐)이 처음부터 사람을 실으면 Nav2 길이 출발부터 비켜 그려지고, 그 이탈은 controller가 아니라 planner가 만든 것이라 G2가 보려는 "MPPI가 서기 전에 비켜 감"과 다르다. 앞 문구는 원래 길을 정하지 않았으므로, 곧은 줄로 읽었다면 이것은 느슨해진 것이다.
- 12-11 22:00, 다음 판을 돌리기 전(사용자 결정 "같은 사람 앞에서 섰다 → 다시 가기 되풀이 1번 이하"): G13을 더함(조임). 같은 날 22:1x(판 전, Codex 검토): 다시 간 줄에 `PERSON_REJOIN` · `PERSON_FALLBACK`을 더함(우회 · 라이다 흐름 뒤 같은 사람 앞에서 다시 서는 것도 셈, 조임). 12-11 20:08 확인 판(`results/2026-12-11/person_model_gz_check_2008/`)에서 `p_leave_rpp` 1번 판과 `v_cut_rpp` 두 판이 사람이 서 있는 동안 0.5 s마다 STOP · RESUME을 되풀이한 것을 본 뒤 정한 기준이다. 그 기록에 대한 G13 판정: `base_nav_rpp` 0 · 1번 판 G13 안 씀(다시 섬 0), `p_leave_rpp` 0번 판 1(통과) · 1번 판 82(실패), `v_cut_rpp` 0 · 1번 판 2 · 2(실패). 같은 때 사람 모형 칸 launch에 `fsm_person_resume_straight:=true`를 더함(4절 아래). 다른 기준 G0 ~ G12는 바뀌지 않음. G13도 5절 "같은 기준 두 판 실패" 규칙에 든다.

## 판 전 정리: 지금까지 바꾼 것 (12-10 20:4x, 여섯째 시도 전)

시간 순서: 헤드리스 1 · 2차(16:1x~16:3x, 실패 있음) → 헤드리스 3차 10/10(16:51) → Gazebo 첫째 시도 19:15(도메인 144, 판 0) → 둘째 19:23(판정된 판은 base 칸 세 판, G1 · G6 · G9 통과) → 셋째 19:40~19:46(base 네 칸 통과, `p_leave_rpp` G0 두 번) → 다섯째 확인 판 20:23(`p_leave_rpp` G0 두 번). 첫 Gazebo 결과(19:15) 뒤에 판정 코드(`person_judge.py` · `person_cells.py`)가 바뀐 것은 확인 판 관문 함수(`smoke_problems`, 19:56)와 중간 종료 고침(`verdict.json`에 앞 시도 판을 싣고, 앞 시도의 버린 판도 접촉 · 버린 판 수 한도에 세며, 읽을 수 없는 기록은 G0로 셈. 20:4x)뿐이며, 4절 기준은 바뀌지 않았다. 중간 종료 고침은 조기 종료를 더 일찍 걸 수만 있다(조임).

| 무엇 | 언제(어느 결과를 본 뒤) | 왜 | 판정 기준인가 | 안전 검사를 줄이나 |
|---|---|---|---|---|
| **[실패를 본 뒤 바꿈, 판정 기준은 아님]** Gazebo 장면 호출(사람 모형 옮기기 · 지우기) 시간 상한 0.5 → 2 s (5f18ed80) | 12-10 19:53, 셋째 시도 `p_leave_rpp` G0 두 번(호출이 0.5 s마다 시간 초과)을 본 뒤 | 응답이 늦다고 보고 올림. 실제 원인은 gz 바인딩이 GIL을 쥔 채 기다리다 판 노드 전체가 멈춘 것이라, 호출을 도우미 프로세스로 옮김(9b72835b). 상한은 멈춘 호출을 얼마나 기다릴지일 뿐이다 | 아니오. 장면 호출이 실패하면 그 판은 여전히 G0(판정할 수 없음) | 아니오 |
| `pode_nav_config` 시험 `test_the_tree_still_drives_with_the_goal_controller_unless_told_otherwise`의 허용 목록에 `tools/person_model_gz/person_run.py`를 더함 (773a5439) | 12-10 18:52, Gazebo 판 전(헤드리스 결과와 무관) | MPPI 칸의 nav_goal 다리에서 BT `ControllerSelector`를 MPPI로 고르는 판 도구다(같은 일을 하는 `bench_node`가 이미 목록에 있음) | 아니오(저장소 지킴 시험). 지킴 시험 하나가 느슨해짐 | 아니오. `pc` · `pode` · `sim` 코드는 그대로 막히고, 더한 파일은 배포하지 않는 Gazebo 도구다 |
| G2 "원래 길": nav_goal 다리는 그 순간까지 받은 가장 최근 Nav2 전역 길(`plan` · `plan_kept`) (e4516e9b 판정 코드 18:45, 문서 18:4x) | 12-10 18:45, Gazebo 판 전. 판정 도구 Codex 검토 지적에서 나옴 | 전역 코스트맵 obstacle 층이 처음부터 사람을 실으면 Nav2 길이 출발부터 비켜 그려진다. 그 이탈은 planner가 만든 것이라 G2가 보려는 "MPPI가 서기 전에 비켜 감"이 아니다 | 예. 곧은 줄로 읽었다면 느슨해짐(앞 문구는 원래 길을 정하지 않았음) | 아니오. G1(접촉 0, 외곽 ≥ 0.03 m)과 G2의 선 자리 ≥ 0.45 m · 1.0 s 안 멈춤은 그대로 |
| **[실패를 본 뒤 바꿈]** 헤드리스 시험 `test_ros_person_watch.py`: Nav2 취소 뒤 `fake.v == 0.0`을 바로 보던 것을 0.5 s 안(`wait_until(..., 0.5)`)으로 (254f584a) | 12-10 16:37, 헤드리스 1 · 2차 실패를 본 뒤 | 취소가 FakeNav에 닿기까지 한 주기가 걸리는데, 시험이 취소 전에 속도를 봤다 | 헤드리스 시험의 시간 기준(Gazebo 4절 기준은 아님). 느슨해짐 | **예**: 멈춤 시각 검사가 "취소 직후 바로 0"에서 "0.5 s 안에 0"으로 느슨해졌다(그 사이 움직여도 통과). 같은 시험의 거리 기준 `track.min ≥ 0.50`(라이다 틈 0.25 m 전에 비전으로 섬)과 Gazebo G2의 "첫 `PERSON_STOP` 뒤 1.0 s 안 멈춤"은 그대로. 되돌릴지는 사용자가 정한다 |
| 서 있거나 우회하는 동안 pode_fsm이 자가 복구(후진 · 지도 비우기), 로봇단 양보(`local_yield`), 라이다 막힘 감시(`_watch_obstacle`), 남은 길 재전송을 쉼 (5902acdd, 설계 33897329) | 12-10 16:08, 어떤 판보다 먼저(설계) | 사람 앞에서 뒤로 물러나거나 막힘 판단이 겹치지 않게 한다 | 아니오(동작) | 충돌 검사는 줄지 않음: 서 있는 동안 주행 명령이 없고, 우회 중 라이다 검사는 우회 길로 옮겨 하며(설계 6절), 컨트롤러 충돌 검사(FollowPathGoal)는 켜져 있다. 막힘 시간 한도(`block_timeout_s`)는 계속 세고, 하트비트가 끊기면 멈춘다. 다만 로봇끼리 마주쳤을 때의 로봇단 양보는 그동안 돌지 않는다 |

이 정리 뒤에는 기준을 바꾸지 않는다. 결과를 본 뒤 기준을 바꿔야 하면 판을 멈추고 사용자에게 묻는다.

