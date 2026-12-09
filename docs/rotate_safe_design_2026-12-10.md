# 회전 안전(A)과 모든 다리 앞길 검사(B) 설계 메모 (2026-12-10)

브랜치 `feat/rotate-safe-2026-12-10`(바탕 `feat/cleaner-simplify-2026-12-09` 끝 `eff4883f`). 새 동작은 모두 기본 끔이다. 이 메모는 구현 전에 커밋해 검토를 받는다.

## 0. 요약

- A(회전 안전): 로봇이 제자리로 돌 자리를 관제(pode_fsm)가 미리 계산한다. 도는 동안 몸이 쓸고 지나가는 영역에 로컬 costmap LETHAL 칸이 있으면, 그 자리에서 돌지 않는다. 대신 지나온 쪽(뒤)으로, 안 되면 앞쪽으로 곧게 움직여 영역이 비는 가장 가까운 자리를 찾고, 거기로 가서 돈 뒤 다리를 이어 간다. 자리가 없으면 서서 BLOCKED를 알린다.
- B(모든 다리 앞길 검사): 지금은 청소 줄(`clean_line_`)에서만 켜지는 몸 모양 앞길 정지(`ahead_stop` + `ahead_footprint`)를, 켜면 고정 경로 다리와 Nav2 goal 다리 모두에 건다. 일부러 붙는 다리(도킹 · 주차 칸)는 빼는 목록으로 뺀다.
- 두 기능 모두 로봇 자기 발자국(`footprint`)과 로컬 costmap만 쓴다. 카트 크기와 자리는 알고리즘에 넣지 않는다.
- 안전 검사는 풀지 않는다. RPP 충돌 검사, 고정 경로 충돌 검사 설정, 기존 앞길 정지는 그대로 둔다.

## 1. 문제 (12-10 새벽 정리, 결과 `results/2026-12-09/cleaner_simplify_gz/stage1c.md`)

- 청소 로봇이 카트(0.12 × 0.10 × 0.25 m, 줄 6 위 (1.413, 0.638))를 만나는 판에서, 남쪽 진열대 윗면(y 0.404)과 카트 아랫면(y 0.588) 사이 0.184 m 통로에 들어간 뒤 제자리로 돌다 카트 모서리에 닿았다.
- `boxq_2`: 통로 안 (1.500, 0.518), 방향 +2.72에서 `E-1`로 가는 고정 경로 다리를 시작하며 돌았다(접촉 −6.6 mm).
- `boxq_5`: 통로 입구 (1.314, 0.523), 방향 −0.37에서 `clean_start_9` Nav2 goal 다리를 시작하며 −2.31까지 돌았다(접촉 −3.9 mm).
- 회전 중심이 몸 앞쪽에 있어 뒤 모서리까지 0.0845 m다. 서 있을 때 중심에서 카트 모서리까지 0.075~0.076 m라, 서 있으면 닿지 않고 돌면 닿는다.

## 2. 회전이 나는 곳

| 번호 | 다리 | 자리 | 누가 돌리나 | 조건 |
|---|---|---|---|---|
| R1 | 고정 경로(FollowPath, RPP) | 다리 출발(방향 맞추기) | RPP `rotate_to_heading` | 로봇 방향과 carrot 방향의 차가 `rotate_to_heading_min_angle` 0.70 rad 초과 |
| R2 | 고정 경로 | 경로 안 꺾임 | RPP | 경로 위 자리에서 경로 방향과 carrot 방향의 차가 0.70 rad 초과. 모서리는 `turn_radius_m` 0.10으로 둥글려지고 앞보기는 0.10 m(속도 0.12 × 0.8 s를 최소 0.10으로 자름)라 둥근 90° 모서리는 chord 각이 약 0.5 rad로 해당이 없다. 둥글리지 못한 급한 꺾임과 U턴이 해당된다 |
| R3 | 고정 경로 | 도착 뒤 끝 방향 | RPP(목표 근처 `shouldRotateToGoalHeading`) | `free_heading`이 아니고 끝 방향 차가 `general_goal_checker` yaw 0.12 rad 초과 |
| R4 | Nav2 goal(NavigateToPose, FollowPathGoal RPP) | 다리 출발 | RPP | R1과 같음. 보내기 전에는 계획 경로를 모른다 |
| R5 | Nav2 goal | 계획 안 꺾임 | RPP | R2와 같음, 계획(`plan_kept` 또는 `plan`) 기준 |
| R6 | Nav2 goal | 도착 뒤 끝 방향 | RPP | R3과 같음(`general_goal_checker`) |
| - | 후진 경로(물러나기 `reverse`), BackUp | - | - | 후진 controller는 `use_rotate_to_heading: false`, 목표 확인 yaw 3.2라 돌지 않는다. 다루지 않는다 |
| - | Nav2 행동 트리 회복 | - | - | 행동은 `backup` · `wait`뿐이고 Spin이 없다. 다루지 않는다 |

- 비키기(`yield_moves`, `yield_nav`)와 자가 복구(`recovery`)는 끝나면 `_send_rest` 또는 Nav2 goal 다시 보내기로 돌아오므로 R1 · R4에서 함께 다룬다. 앞으로 보내는 FollowPath는 모두 `core._send_rest`를, Nav2 goal은 모두 `NavGoals.send`를 지난다(호출 자리: `core.py` 4곳, `nav_moves.py` 3곳, `obstacle_watch.py` · `order_fsm.py` · `recovery.py` · `yield_moves.py` · `yield_nav.py`).

## 3. 회전 영역 계산

- 발자국 극좌표 표: 회전 중심(base_footprint 원점)에서 각 방향 φ로 발자국 경계까지의 거리 ρ(φ)를 1° 간격 360칸으로 한 번 계산한다. 발자국은 원점을 품은 볼록 다각형이라, 몸 좌표 (r, φ)인 점은 r ≤ ρ(φ)일 때 몸 안이다.
- 방향을 a에서 b로 도는 동안 쓸고 지나가는 영역: 세계 방향 θ, 거리 r인 점은 [a, b] 안 어떤 yaw ψ에서 r ≤ ρ(θ − ψ)이면 닿는다. 즉 r ≤ max ρ(θ − ψ), ψ ∈ [a, b]. 도는 방향은 RPP와 같은 짧은 쪽으로 정한다. 넘침과 흔들림을 덮으려고 양 끝을 `rotate_guard_extra_rad`만큼 넓힌다.
- 칸 모델(가장 중요한 선택): LETHAL 칸마다 칸 사각형 안에서 회전 중심에 가장 가까운 점까지의 거리 r_near를 쓰고, 칸이 차지하는 각 폭만큼 θ 구간을 넓힌다. 닿음 조건은 r_near ≤ max ρ + `rotate_guard_margin_m`이다.
  - 까닭: 장애물 층은 라이다 점이 든 칸 전체를 LETHAL로 찍으므로, 칸 중심은 실제 면에서 최대 0.0177 m(2.5 cm 칸 대각선의 반) 떨어져 있다. 몸 틈이 1 cm 안팎인 이번 문제에서는 칸 중심 기준(지금 `lethal_in`)이 실제 닿는 회전을 놓친다.
  - 모의 계산(카트 네 면을 2.5 cm 격자에 격자 원점을 무작위로 300번 옮겨 찍음, 여유 0.005): 실제로 닿는 회전(`boxq_5` −0.37 → −2.31, 실제 틈 −8.7 mm, `boxq_2`를 반시계로 4.5까지 돎, −4.6 mm)을 칸 중심 기준은 3~18 % 놓쳤고, 가장 가까운 점 기준은 놓치지 않았다(100 %).
  - 대가: 벽 · 진열대에서 0.113 m 떨어진 청소 줄에서 180° 돌 때 거짓 걸림이 1 %, 0.105 m면 33 %다. 0.10 m 떨어진 주차 칸(P-1~P-3 뒤 벽)과 도킹 O(북쪽 벽 0.098 m)는 자주 걸리므로 빼는 목록(8절)에 넣는다.
- 걸린 칸이 있으면 회전 중심에서 가장 가까운 걸린 칸 중심(지도 프레임)을 돌려준다(기록과 BLOCKED 장애물 점).
- 정지 발자국 검사도 같은 함수로 한다(a = b). 곧게 움직이는 길은 0.01 m 간격 자세마다 정지 발자국 검사를 한다.

## 4. 옮길 자리 찾기

- 입력: 회전 자리 P, 들어오는 방향 u(R1 · R4는 로봇 방향, 그 밖은 자리 바로 앞 경로 방향), 도는 각 a → b.
- 후보: 먼저 지나온 쪽 P − k·d·u, 그다음 앞쪽 P + k·d·u (d = `rotate_guard_step_m` 0.005, k·d ≤ `rotate_guard_shift_max_m` 0.10).
- 후보 Q가 되려면 (가) Q에서 a → b 회전 영역이 비고, (나) P에서 Q까지 곧게 가는 길(방향 a 그대로)의 정지 발자국이 모두 비어야 한다. (나)는 k를 늘려 가며 새로 더해진 자세만 본다.
- 뒤쪽에서 (나)가 처음 막히면 그 쪽 찾기를 멈추고 앞쪽으로 넘어간다.
- 둘 다 없으면 자리 없음(`no_spot`)이다.
- R1 · R4의 출발 자리에서 R4는 계획을 모르므로 b를 모른다. R4는 한 바퀴 전체(원판)로 본다(9절 위험 참고).

## 5. 실행: 옮기기 → 돌기 → 이어 가기

- `TurnFix` 기록을 활성 다리에 단다: 단계(`go`, `turn`), 옮길 자리 Q(방향 b), 후진 여부, 자리 종류, 끝난 뒤 할 일.
- `go`: Q까지 곧은 경로를 보낸다. 뒤로면 `reverse=True`(후진 controller, 회전 없음), 앞으로면 `free_heading=True`(끝 회전 없음). 거리가 2 mm 미만이면 건너뛴다.
- `turn`: Q 한 점에 방향 b를 단 경로를 `final_goal`로 보낸다. RPP는 목표 거리 안이라 제자리로 b까지 돈다(이미 빈 것을 확인한 자리).
- 이어 가기:
  - R1(고정 경로 출발): `_send_rest`로 남은 경로를 다시 짠다. Q에서 경로로 붙는 길은 `joined_rest`가 만든다(붙는 기울기 1/3이라 RPP 제자리 회전 문턱 0.70 rad보다 작다).
  - R2(고정 경로 꺾임): 진행 위치 `g.s`를 꺾인 자리 바로 뒤로 옮긴 뒤 `_send_rest`. 그래야 Q에서 꺾인 자리로 되돌아가지 않고 나가는 쪽에 붙는다.
  - R3 · R6(끝 방향): Q가 목표에서 `rotate_guard_shift_max_m` 0.10 안이고 도착 허용 0.15 안이므로 도착으로 끝낸다(`Finish` 성공). 끝 자세가 목표에서 최대 0.10 m 덜 간다.
  - R4(Nav2 출발): 원판이 빈 자리로 옮긴 뒤(`turn` 없음) Nav2 goal을 다시 보낸다.
  - R5(Nav2 꺾임): Nav2 goal을 취소하고, 계획을 따라 Q까지 가서 돈 뒤 Nav2 goal을 다시 보낸다.
- 한 다리에서 TurnFix는 `rotate_guard_max_fixes` 3번까지다. 넘으면 서서 BLOCKED를 알린다(같은 자리를 오가는 고리 방지).
- `go` · `turn` 중에도 기존 감시(멈춤, 피드백 유실, 막힘)는 그대로 돈다. `go`가 실패(aborted)하면 서서 BLOCKED, 장애물이 사라지면(`block_clear_s`) 처음부터 다시 판단한다.

## 6. RPP 안 회전을 미리 막는 법

- RPP가 언제 돌지는 관제가 같은 규칙으로 흉내 낸다: 경로 위 자리에서 경로 방향과 앞보기 `rotate_guard_lookahead_m`(0.10, RPP 최소 앞보기와 같음) 앞 점 방향의 차가 `rotate_guard_min_rad`(0.70) 넘으면 회전 자리다. 끝 자리는 마지막 구간 방향과 목표 방향의 차가 `rotate_guard_goal_yaw_rad`(0.12) 넘으면 회전 자리다.
- 보낼 때(R1 · R3 · R2가 로컬 costmap 안일 때) 한 번, 그리고 다리를 가는 동안 매 제어 주기(20 Hz)마다 앞에 남은 가장 가까운 회전 자리 하나를, 로봇이 그 자리 `rotate_guard_look_m`(0.30) 안에 들어오면 다시 본다. 막혔으면 경로를 취소하고(FollowPath 또는 Nav2 goal) TurnFix를 시작한다. 0.12 m/s로 0.30 m는 2.5 s라 멈출 시간이 넉넉하다.
- Nav2 goal 다리의 계획은 `plan_kept`(길 유지를 끄면 `plan`) 구독에서 받는다. 지금은 MovePlan 보고에만 쓰고, 이번에 줄이지 않은 점 목록을 관제에도 넘긴다. 첫 계획이 오기 전 RPP가 돌기 시작할 수 있어 R4는 보내기 전 원판 검사로 막는다.
- 흉내가 틀려 RPP가 예상 밖에서 도는 경우는 막지 못한다. 마지막 안전망은 지금처럼 RPP 충돌 검사다(풀지 않음).

## 7. B: 모든 다리 앞길 검사

- 새 스위치 `ahead_all_legs`(기본 끔). 켜고 `ahead_stop` · `ahead_footprint`도 켜져 있으면, 목표 이름이 `ahead_stop_prefix`로 시작하지 않아도 모든 고정 경로 다리에 앞길 정지를 건다(지금 청소 줄과 같은 코드, `ahead_stop_m` 0.15, `ahead_margin_m` 0.005).
- Nav2 goal 다리: 받은 계획을 따라 같은 몸 모양 검사를 한다. 걸리면 Nav2 goal을 취소하고 서서 BLOCKED를 알리고, `block_clear_s` 동안 비면 Nav2 goal을 다시 보낸다.
- 거짓 멈춤 주의: 청소 줄은 진열대에서 0.113 m, 급행 차선은 좁다. 앞길 검사는 경로 방향 몸(회전 없음)만 보므로 옆 틈 0.113 − 0.056 = 0.057 m가 남는다. 상자 없는 판에서 거짓 BLOCKED 0을 확인한다(Gazebo 칸 ②).

## 8. 빼는 목록(일부러 붙는 다리)

- `guard_skip_ids` 기본 `W O P-1 P-2 P-3`(공백으로 나눈 목표 이름, 정확히 같을 때만). 이 목표로 가는 다리 전체에서 A와 B를 끈다.
- 까닭: W는 도킹(벽에서 0.12 m), O는 도킹(북쪽 벽에서 0.098 m), P-1~P-3은 주차 칸(뒤 벽에서 0.10 m, 칸막이에서 0.12 m). 모두 일부러 벽 가까이 붙고, O · P는 3절 칸 모델에서 자주 걸린다.
- `E-1`~`E-3`(주차 칸 앞 갈림)과 청소 다리(`clean_start_*`, `clean_line_*`, `clean_edge_*`)는 빼지 않는다. `boxq_2`가 닿은 다리의 목표가 `E-1`이다.

## 9. 파라미터 (pode_fsm, 모두 새 것)

| 이름 | 기본 | 뜻 |
|---|---|---|
| `rotate_guard` | false | A 켜기 |
| `rotate_guard_margin_m` | 0.005 | 위치 · 라이다 오차 여유. 발자국 도달 거리에 더한다 |
| `rotate_guard_extra_rad` | 0.15 | 도는 구간 양 끝을 넓히는 각 |
| `rotate_guard_min_rad` | 0.70 | 출발 · 꺾임 회전 자리 문턱(RPP `rotate_to_heading_min_angle`) |
| `rotate_guard_goal_yaw_rad` | 0.12 | 끝 회전 자리 문턱(`general_goal_checker` yaw) |
| `rotate_guard_lookahead_m` | 0.10 | RPP 앞보기 흉내 |
| `rotate_guard_look_m` | 0.30 | 앞 회전 자리를 다시 보는 거리 |
| `rotate_guard_step_m` | 0.005 | 옮길 자리 찾기 간격 |
| `rotate_guard_shift_max_m` | 0.10 | 옮길 자리 찾기 상한(앞뒤 각각). 도착 허용 0.15보다 작아야 한다 |
| `rotate_guard_max_fixes` | 3 | 한 다리에서 옮기기 상한 |
| `ahead_all_legs` | false | B 켜기(`ahead_stop` · `ahead_footprint`와 함께) |
| `guard_skip_ids` | `W O P-1 P-2 P-3` | A · B를 끄는 목표 이름 |

- 시뮬 launch: `gz.launch.py`에 `fsm_set`(예: `rotate_guard=true ahead_all_legs=true ahead_stop=true ahead_footprint=true`)과 `fsm_set_robots`(비면 모든 로봇)를 더해 `SetParameter`로 넘긴다. 실물 묶음(`tools/real_pode`)은 이번에 바꾸지 않는다(배포 금지).

## 10. 기록 줄 (판정 도구가 정규식으로 센다)

- `ROTATE_GUARD kind=blocked site=<R1..R6> leg=<목표> at=(x,y) from=<a> to=<b> hit=(x,y)`
- `ROTATE_GUARD kind=shift site=.. leg=.. d=<부호 있는 m> spot=(x,y)`
- `ROTATE_GUARD kind=no_spot site=.. leg=..`
- `ROTATE_GUARD kind=done site=.. leg=..` (돌기 끝, 이어 감)
- `AHEAD_STOP leg=<목표> hit=(x,y)` (B로 선 때, 청소 줄 포함)

## 11. 바뀌는 파일

- 새 `pode/pode_fsm/pode_fsm/sweep.py`: 극좌표 표, 회전 · 정지 발자국 검사(칸 모델), 옮길 자리 찾기, 회전 자리 찾기. ROS 없는 순수 함수.
- 새 `pode/pode_fsm/pode_fsm/rotate_guard.py`: 믹스인 `RotateGuard`(TurnFix 기록, 보내기 전 검사, 매 주기 검사, 결과 처리).
- `core.py`: `_send_rest` 앞 검사, tick 순서에 회전 감시, `nav_result`에서 TurnFix 결과.
- `nav_moves.py`, `yield_nav.py`: Nav2 goal 보내기를 `_send_goal`로 모아 R4 검사, `nav_goal_result`에서 TurnFix 결과.
- `obstacle_watch.py`: `_ahead_stop_on`에 `ahead_all_legs` · 빼는 목록, Nav2 goal 다리 앞길 검사.
- `records.py`(Move에 TurnFix 칸), `nav_goal.py`(NavGoal에 계획 · TurnFix 칸), `params.py`, `params_ros.py`.
- `node.py`: `_on_plan`에서 계획 점을 관제에 넘김, costmap 질의에 회전 검사 함수를 더함(`CostmapQuery`).
- `costmap.py`: `CostmapQuery`에 `sweep` 속성.
- `sim/fleet_gz_sim/launch/gz.launch.py`, `launch_parts.py`: `fsm_set` · `fsm_set_robots`.
- 시험: `pode/pode_fsm/test/test_sweep.py`(새), `test_rotate_guard.py`(새), 기존 시험 묶음.

## 12. 계산량 (실물 Pi 4)

- 한 번의 회전 검사: 회전 중심에서 0.0845 + 여유 + 칸 대각선 반(약 0.107 m) 안 칸만 본다. 2.5 cm 칸이면 9 × 9 = 81칸이다. 칸마다 거리 · 각 계산 하나와, 미리 만든 최댓값 표(희소 표, 720 × 10칸)에서 구간 최댓값 하나를 찾는다.
- 매 주기(20 Hz) 감시: 회전 자리 하나를 본다 = 81칸. 앞길 검사(B)는 지금 청소 줄 검사와 같은 양이다.
- 자리 찾기: 막혔을 때만 한다. 후보 최대 40개, 후보마다 회전 검사 하나와 새 정지 발자국 검사 하나(약 6,500칸 연산).
- 단위 시험에서 PC 시간을 재어 결과 문서에 적는다. Pi 4는 PC보다 약 5~10배 느리다고 보고 판단한다(실물에서 재지 않음).

## 13. 알려진 위험과 한계

- 칸 모델이 보수적이라 좁은 곳에서 거짓 걸림이 날 수 있다(3절 수치). 걸리면 옮기기를 하므로 BLOCKED보다 옮김이 먼저 늘어난다. 덮음 비율이 조금 줄 수 있다.
- RPP 회전 흉내(6절)가 틀리면 막지 못한다.
- R4 원판 검사는 회전 방향을 모르는 만큼 보수적이다. 통로 안에서 Nav2 다리를 시작하면 원판이 빌 때까지 물러난다.
- R3 · R6는 끝 자세가 목표에서 최대 0.10 m 덜 간다. 다음 다리는 그 자리에서 시작한다.
- 로컬 costmap은 3 × 3 m라 보낼 때 1.4 m 밖 회전 자리는 볼 수 없다. 다가갈 때(0.30 m) 다시 본다.
- 로봇끼리: 다른 로봇 몸은 로컬 costmap에 라이다로 찍힐 때만 본다. 이번 판에서는 카트만 다룬다.

## 14. 시험 순서

1. 단위: 극좌표 표, 회전 영역(`boxq_2` · `boxq_5` 자세와 카트 · 진열대를 격자에 찍은 입력, 3절 모의 계산과 같은 꼴), 옮길 자리 찾기(뒤 먼저, 앞, 없음), 회전 자리 찾기(출발 · 꺾임 · 끝), 빼는 목록, TurnFix 단계(가짜 결과 순서), B 다리 거르기.
2. 헤드리스: 기존 pode_fsm · fleet_core 시험 묶음이 그대로 통과하는지(기본 끔). 켠 상태로 헤드리스 시나리오 회귀(가능한 범위).
3. Gazebo: 판 전 기준 문서를 따로 커밋하고 돌린다(칸 ①~⑤).
