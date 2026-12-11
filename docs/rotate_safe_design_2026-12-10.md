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
| R4 | Nav2 goal(NavigateToPose, FollowPathGoal RPP) | 다리 출발 | RPP | 문턱이 0.25 rad다(`pode_avoidance/params/avoidance.yaml:29`가 FollowPathGoal을 덮음, 시뮬 · 실물 같음). 보내기 전에는 계획 경로를 모른다 |
| R5 | Nav2 goal | 계획 안 꺾임 | RPP | 문턱 0.25 rad, 앞보기 0.10~0.25 m, 계획(`plan_kept` 또는 `plan`) 기준 |
| R6 | Nav2 goal | 도착 뒤 끝 방향 | RPP | R3과 같음(`general_goal_checker`) |
| R7 | 모든 앞 경로 | 흉내가 못 본 회전 | RPP | 경로 이탈 · 방향 오차로 RPP가 예상 밖에서 돌기 시작한 때. 매 주기 감시(6절) |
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
- 후보: 먼저 지나온 쪽 P − k·d·u, 그다음 앞쪽 P + k·d·u (d = `rotate_guard_step_m` 0.005, k·d ≤ `rotate_guard_shift_max_m` 0.20).
- 후보 Q가 되려면 (가) Q에서 a → b 회전 영역이 비고, (나) P에서 Q까지 곧게 가는 길(방향 a 그대로)의 정지 발자국이 모두 비어야 한다. (나)는 k를 늘려 가며 새로 더해진 자세만 본다.
- 뒤쪽에서 (나)가 처음 막히면 그 쪽 찾기를 멈추고 앞쪽으로 넘어간다.
- 둘 다 없으면 자리 없음(`no_spot`)이다.
- R1 · R4의 출발 자리에서 R4는 계획을 모르므로 b를 모른다. R4는 한 바퀴 전체(원판)로 본다(13절 위험 참고).
- 찾기는 늘 실제로 선 자세에서 한다. 앞 자리(R2 · R3 · R5 · R6)가 막힌 것을 보면 먼저 경로를 취소하고 멈춘 것을 확인한 뒤(`_driving`이 거짓, 속도가 멈춤 기준 아래), 그 자세와 남은 경로로 회전 자리를 다시 계산하고 찾는다(검토 지적 3).
- 끝 자리(R3 · R6): Q는 경로 위 목표 쪽 끝에서 `min(rotate_guard_shift_max_m, arrival_tolerance_m − 0.05)` 안만 찾는다(0.05는 앞 경로 목표 확인 xy 허용).
- 곧게 가는 길의 정지 발자국은 0.01 m 간격으로 보므로, 그 사이를 덮으려고 정지 발자국 여유에 간격의 반(0.005)을 더한다(검토 지적 9).
- 곧게 가는 길 검사는 지금 앞길 검사와 같은 칸 중심 기준이고, 가는 쪽 반평면(몸 방향 기준 앞으로 가면 x > 0, 뒤로 가면 x < 0)의 칸만 본다. 서 있는 자리 옆에 이미 붙은 칸은 곧게 가면 볼록한 몸에서 빠져나가므로 보지 않는다(구현 중 단위 시험에서, 보수적 칸 모델로는 `boxq_5` 선 자리 자체가 몸과 겹친다고 나와 뒤로 한 걸음도 못 가는 문제가 나와 바꿈).
- 앞 자리(R2 · R3 · R5 · R6)의 뒤쪽 후보는 로봇이 경로를 따라 닿는 자리라 길 검사를 하지 않고, 로봇과 자리 사이(`back_max` = 자리까지 남은 길)에서만 찾는다.

## 5. 실행: 옮기기 → 돌기 → 이어 가기

- `TurnFix` 기록을 활성 다리에 단다: 단계(`stop`, `go`, `turn`), 옮길 자리 Q(방향 b), 후진 여부, 자리 종류, 끝난 뒤 할 일, 취소한 seq.
- `stop`: 달리던 경로(FollowPath 또는 Nav2 goal)를 취소하고 멈출 때까지 기다린다. 취소한 seq의 결과는 버린다(지금 `ahead_stopped`와 같은 방식).
- `go`: 실제 자세에서 Q까지 경로를 보낸다. 출발 자리(R1 · R4)는 곧은 길이고, 뒤로면 `reverse=True`(후진 controller, 회전 없음), 앞으로면 `free_heading=True`(끝 회전 없음)다. 앞 자리(R2 · R3 · R5 · R6)는 남은 경로를 Q까지 자른 길(Q가 자리 뒤면 경로 위, 앞이면 자리에서 u로 곧게 늘인 길)이다. 거리가 0.01 m 미만이면 건너뛴다.
- `turn` 전 다시 보기: `go` 성공은 목표 확인 허용(뒤 0.02, 앞 0.05 m) 안이라는 뜻일 뿐이므로, 실제 자세와 실제 방향에서 a → b 회전 영역을 다시 본다. 막혔으면 그 자세에서 찾기를 다시 한다(TurnFix 횟수에 셈)(검토 지적 2).
- `turn`: 실제 위치 한 점에 방향 b를 단 경로를 `final_goal`로 보낸다. 목표 거리 0이라 RPP는 그 자리에서 b까지 돈다.
- 이어 가기:
  - R1(고정 경로 출발): `_send_rest`로 남은 경로를 다시 짠다. 다시 보낼 실제 경로와 실제 방향으로 출발 회전 검사를 다시 하므로(모든 `_send_rest`가 검사를 지난다), 이어 갈 때 새 회전이 생기면 그것도 잡힌다(검토 지적 5).
  - R2(고정 경로 꺾임): 꺾인 자리 바로 뒤의 경로 위치를 진행 위치 하한 `g.s_floor`로 둔다. `_send_rest`의 `_track` 투영이 그 아래로 내려가지 않게 해, Q에서 꺾인 자리로 되돌아가지 않고 나가는 쪽에 붙는다(검토 지적 6).
  - R3 · R6(끝 방향): 돈 뒤 지금과 같은 도착 검사(실제 자세와 목표 거리 ≤ `arrival_tolerance_m` 0.15)를 지나야 도착으로 끝낸다. 못 지나면 서서 BLOCKED다(검토 지적 7).
  - R4(Nav2 출발): 원판이 빈 자리로 옮긴 뒤(`turn` 없음) Nav2 goal을 다시 보낸다.
  - R5(Nav2 꺾임): Nav2 goal을 취소하고, 계획을 따라 Q까지 가서 돈 뒤 Nav2 goal을 다시 보낸다.
- 한 다리에서 TurnFix는 `rotate_guard_max_fixes` 3번까지다. 넘으면 서서 BLOCKED를 알린다(같은 자리를 오가는 고리 방지).
- 명령의 주인(검토 지적 4): TurnFix가 있는 동안 남은 경로 주기 재전송(`refresh`), 앞길 정지 · 막힘 풀림 재전송(`_watch_obstacle`), Nav2 goal 정체 감시(`NavGoals.watch`)는 건너뛴다. 하트비트 끊김, 피드백 유실 감시, RPP 충돌 검사는 그대로 돈다. 비키기 · 새 goal · 취소가 오면 TurnFix를 버리고 그쪽이 주인이 된다. 그 뒤 다시 보내는 `_send_rest` · Nav2 goal이 검사를 다시 지난다.
- `go` · `turn`이 실패(aborted · rejected)하면 서서 BLOCKED를 알린다. `block_clear_s` 동안 걸린 칸이 사라지면 처음부터 다시 판단한다(`_send_rest` 또는 Nav2 goal 다시 보냄).

## 6. RPP 안 회전을 미리 막는 법

- RPP가 언제 돌지는 관제가 같은 규칙으로 흉내 낸다: 경로 위 자리에서 경로 방향과 앞보기 점(경로를 따라 가며 직선거리가 처음 L 이상인 점, RPP와 같음) 방향의 차가 문턱을 넘으면 회전 자리다. L은 RPP 범위의 두 끝 0.10과 0.25 m로 각각 보고 둘을 합친다(속도에 따라 바뀌므로). 문턱은 고정 경로 `rotate_guard_min_rad` 0.70, Nav2 goal `rotate_guard_nav_min_rad` 0.25(검토 지적 1). 출발 자리는 경로 방향 대신 실제 로봇 방향을 쓴다. 끝 자리는 마지막 구간 방향과 목표 방향의 차가 `rotate_guard_goal_yaw_rad`(0.12) 넘으면 회전 자리다.
- 흉내가 놓치는 회전(R7, 검토 지적 8): 매 주기, 로봇이 제자리로 돌고 있으면(선속도 < `stopped_speed_mps`, 각속도 ≥ `stopped_turn_rps`) 지금 방향에서 실제 자세 기준 앞보기 점 방향(L 0.10)까지 남은 회전 영역을 본다. 막혔으면 바로 취소하고 TurnFix를 시작한다. 이미 돌기 시작한 뒤라 돈 만큼은 막지 못한다.
- 보낼 때(R1 · R3 · R2가 로컬 costmap 안일 때) 한 번, 그리고 다리를 가는 동안 매 제어 주기(20 Hz)마다 앞에 남은 가장 가까운 회전 자리 하나를, 로봇이 그 자리 `rotate_guard_look_m`(0.30) 안에 들어오면 다시 본다. 막혔으면 경로를 취소하고(FollowPath 또는 Nav2 goal) TurnFix를 시작한다. 0.12 m/s로 0.30 m는 2.5 s라 멈출 시간이 넉넉하다.
- Nav2 goal 다리의 계획은 `plan_kept`(길 유지를 끄면 `plan`) 구독에서 받는다. 지금은 `move_plan_report`가 켜진 때만 구독하므로(`node.py:197`), `rotate_guard` 또는 `ahead_all_legs`가 켜지면 보고와 따로 구독한다(검토 지적 11). 계획은 받은 때 활성 Nav2 goal의 seq를 붙여 두고, seq가 바뀌면 버린다. 계획이 아직 없으면 R5 · R6 · B는 그 다리에서 검사하지 못하고(기록 `ROTATE_GUARD kind=no_plan`), R4 원판 검사와 R7 감시만 돈다. 첫 계획이 오기 전 RPP가 돌기 시작할 수 있어 R4는 보내기 전 원판 검사로 막는다.
- 로컬 costmap이 없으면(받기 전) 검사하지 못한다. 그때는 지금과 같이 움직이고 `ROTATE_GUARD kind=no_costmap`을 남긴다. 라이다가 못 본 물체(가림, 발자국 안 지움)는 이 검사로도 못 본다(검토 지적 9).
- 흉내가 틀려 RPP가 예상 밖에서 도는 경우는 막지 못한다. 마지막 안전망은 지금처럼 RPP 충돌 검사다(풀지 않음).

## 7. B: 모든 다리 앞길 검사

- 새 스위치 `ahead_all_legs`(기본 끔). 켜고 `ahead_stop` · `ahead_footprint`도 켜져 있으면, 목표 이름이 `ahead_stop_prefix`로 시작하지 않아도 빼는 목록에 없는 모든 고정 경로 다리에 앞길 정지를 건다(지금 청소 줄과 같은 코드, `ahead_stop_m` 0.15, `ahead_margin_m` 0.005).
- 지금 규칙(`ahead_stop_prefix`로 시작하는 목표)은 빼는 목록과 상관없이 그대로 켜진다. 빼는 목록은 새로 넓힌 쪽에만 걸린다(검토 지적 10).
- Nav2 goal 다리: 받은 계획을 따라 같은 몸 모양 검사를 한다. 걸리면 Nav2 goal을 취소하고 서서 BLOCKED를 알리고, `block_clear_s` 동안 비면 Nav2 goal을 다시 보낸다.
- 거짓 멈춤 주의: 청소 줄은 진열대에서 0.113 m, 급행 차선은 좁다. 앞길 검사는 경로 방향 몸(회전 없음)만 보므로 옆 틈 0.113 − 0.056 = 0.057 m가 남는다. 상자 없는 판에서 거짓 BLOCKED 0을 확인한다(Gazebo 칸 ②).

## 8. 빼는 목록(일부러 붙는 다리)

- `guard_skip_ids` 기본 `W O P-1 P-2 P-3`(공백으로 나눈 목표 이름, 정확히 같을 때만). 이 목표로 가는 다리 전체에서 A와 B의 새로 넓힌 쪽을 끈다. 기존 `ahead_stop_prefix` 검사는 끄지 않는다.
- 까닭: W는 도킹(벽에서 0.12 m), O는 도킹(북쪽 벽에서 0.098 m), P-1~P-3은 주차 칸(뒤 벽에서 0.10 m, 칸막이에서 0.12 m). 모두 일부러 벽 가까이 붙고, O · P는 3절 칸 모델에서 자주 걸린다.
- `E-1`~`E-3`(주차 칸 앞 갈림)과 청소 다리(`clean_start_*`, `clean_line_*`, `clean_edge_*`)는 빼지 않는다. `boxq_2`가 닿은 다리의 목표가 `E-1`이다.

## 9. 파라미터 (pode_fsm, 모두 새 것)

| 이름 | 기본 | 뜻 |
|---|---|---|
| `rotate_guard` | false | A 켜기 |
| `rotate_guard_margin_m` | 0.005 | 위치 · 라이다 오차 여유. 발자국 도달 거리에 더한다 |
| `rotate_guard_extra_rad` | 0.15 | 도는 구간 양 끝을 넓히는 각 |
| `rotate_guard_min_rad` | 0.70 | 고정 경로 출발 · 꺾임 회전 자리 문턱(FollowPath RPP `rotate_to_heading_min_angle`) |
| `rotate_guard_nav_min_rad` | 0.25 | Nav2 goal 출발 · 꺾임 문턱(FollowPathGoal, `avoidance.yaml`) |
| `rotate_guard_goal_yaw_rad` | 0.12 | 끝 회전 자리 문턱(`general_goal_checker` yaw) |
| `rotate_guard_lookahead_min_m`, `rotate_guard_lookahead_max_m` | 0.10, 0.25 | RPP 앞보기 흉내(두 값 모두로 본다) |
| `rotate_guard_look_m` | 0.30 | 앞 회전 자리를 다시 보는 거리 |
| `rotate_guard_step_m` | 0.005 | 옮길 자리 찾기 간격 |
| `rotate_guard_shift_max_m` | 0.20 | 옮길 자리 찾기 상한(앞뒤 각각). 끝 자리는 `arrival_tolerance_m − 0.05` = 0.10으로 더 줄인다. 단위 시험에서 `boxq_2`는 보수적 칸 모델로 칸 정렬 40가지 중 절반이 0.145~0.175 m를 물러나야 해서 0.10에서 0.20으로 올렸다 |
| `rotate_guard_max_fixes` | 3 | 한 다리에서 옮기기 상한(12-11부터 종류와 상관없이, 18절) |
| `rotate_guard_aim_rad` | 0.12 | 옮기는 길(GO)의 곧은 조각 방향이 몸 방향과 이보다 크게 다르면 먼저 제자리에서 돈다(17 · 18절, 12-11에 0.20에서 내림) |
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
- RPP 회전 흉내(6절)가 틀리면 미리 막지 못한다. R7 감시는 돌기 시작한 뒤에야 본다.
- 라이다가 못 본 물체, costmap이 아직 없을 때는 검사하지 못한다.
- R4 원판 검사는 회전 방향을 모르는 만큼 보수적이다. 통로 안에서 Nav2 다리를 시작하면 원판이 빌 때까지 물러난다.
- R3 · R6는 끝 자세가 목표에서 최대 0.10 m 덜 간다. 다음 다리는 그 자리에서 시작한다.
- 로컬 costmap은 3 × 3 m라 보낼 때 1.4 m 밖 회전 자리는 볼 수 없다. 다가갈 때(0.30 m) 다시 본다.
- 로봇끼리: 다른 로봇 몸은 로컬 costmap에 라이다로 찍힐 때만 본다. 이번 판에서는 카트만 다룬다.

## 14. 시험 순서

1. 단위: 극좌표 표, 회전 영역(`boxq_2` · `boxq_5` 자세와 카트 · 진열대를 격자에 찍은 입력, 3절 모의 계산과 같은 꼴), 옮길 자리 찾기(뒤 먼저, 앞, 없음), 회전 자리 찾기(출발 · 꺾임 · 끝), 빼는 목록, TurnFix 단계(가짜 결과 순서), B 다리 거르기.
2. 헤드리스: 기존 pode_fsm · fleet_core 시험 묶음이 그대로 통과하는지(기본 끔). 켠 상태로 헤드리스 시나리오 회귀(가능한 범위).
3. Gazebo: 판 전 기준 문서를 따로 커밋하고 돌린다(칸 ①~⑤).

## 15. 검토 반영 (Codex 12-10, 11건 모두 코드와 대조해 맞음)

1. Nav2 goal 문턱 0.25 rad: `rotate_guard_nav_min_rad` 추가(2 · 6 · 9절).
2. `go` 성공이 Q 도착을 뜻하지 않음: 돌기 전 실제 자세에서 다시 보기(5절).
3. 앞 자리를 볼 때 실제 이동 구간: 취소 · 멈춤 확인 뒤 실제 자세로 다시 계산(4절).
4. 취소 결과와 기존 재전송 · 복구 · 비키기의 주인: 5절 "명령의 주인".
5. 이어 갈 때 새 회전: 모든 `_send_rest`가 실제 경로 · 방향으로 다시 검사(5절).
6. R2 진행 위치가 되돌아감: `g.s_floor`(5절).
7. 끝 자리 도착 거리: 찾는 범위를 도착 허용 안으로 줄이고, 돈 뒤 같은 도착 검사를 지나야 끝냄(4 · 5절).
8. RPP 흉내의 빈 곳: 앞보기 두 끝, 실제 로봇 방향, R7 회전 중 감시(6절). 남는 한계는 13절.
9. 못 본 물체 · 이산화: 표는 1° 칸 안 최댓값(꼭짓점 포함), 곧은 길 표본 사이는 여유에 0.005 더함, 못 보는 경우는 13절 한계로 적음.
10. 빼는 목록이 기존 검사를 끄지 않게: 새로 넓힌 쪽에만(7 · 8절).
11. 계획 구독을 보고 설정과 따로(6절).

## 16. 코드 검토 반영(12-10, 커밋 bef828686 검토)

- 멈춤 대기(STOP): 몸이 선 때(선속도 < `stopped_speed_mps`, 각속도 < `stopped_turn_rps`)만 옮길 자리를 정한다. 취소 결과가 `retreat_stop_wait_s`(3 s) 안에 오지 않으면 결과 없이 가지만, 몸이 서지 않은 채로는 가지 않는다. 3배(9 s) 동안 서지 않으면 `why=not_stopped`로 HOLD. HOLD에서 다시 볼 때도 몸이 선 때만 본다.
- 옮기는 동안 감시: go 단계는 보낸 곧은 길의 남은 부분(`ahead_stop_m` 0.15 m까지, 0.01 m 간격)을 계획 때와 같은 몸 검사로, turn 단계는 남은 회전 영역을 매 주기 본다. 걸리면 취소하고 HOLD(`why=go_blocked` · `turn_blocked`). 옮기는 동안 기존 앞길 정지(`_watch_obstacle`)는 쉬므로 이 감시가 그 몫을 한다.
- HOLD로 바꿀 때 보낸 옮기기 경로 seq를 버린다(늦게 온 그 결과가 HOLD를 풀지 못함).
- 옮기기 중에는 `_send_goal` · `_send_rest`가 아무것도 보내지 않는다. 후진 중(`_recovery.backup_seq`가 있음)에는 새 회전 자리를 보지 않는다. 후진이 없는 단계(기다림, 후진 뒤 다시 주행)의 복구 · 양보 중에 옮기기를 시작하면 그 복구 기록은 접는다(옮기는 동안 복구 시간이 흘러 옮긴 뒤 보낸 길을 끊지 않게). 재검토 반영.
- 계획 없는 Nav2 다리의 R7: 제자리로 돌고 있으면 도는 쪽으로 각속도 x 1.5 s(0.5 ~ 3 rad)만큼 회전 영역을 본다. goal을 보낸 뒤 2 s 동안 계획이 없으면 `ROTATE_GUARD kind=no_plan site=R5 leg=..`을 한 번 남긴다.
- 받은 계획의 끝이 goal 자리에서 0.10 m 밖이면 앞 goal의 늦은 계획으로 보고 버린다.
- costmap · tf를 몰라 보지 못한 때 `ROTATE_GUARD kind=no_costmap leg=..`을 그 질의를 한 goal 이름으로 goal마다 한 번 남긴다(재검토 반영). 로그 줄은 모두 `kind=.. site=.. leg=..` 차례다(`no_spot`에는 `why=`).
- 옮기는 길 감시는 로봇이 길 끝을 지나 투영돼도 끝 자리 하나는 본다(재검토 반영).
- 고치지 않은 것: 속도(odom)가 끊겨 마지막 값이 남는 경우는 따로 보지 않는다. 기존 물러나기 · 넘겨받기의 멈춤 판정(`_motion_ended`)과 같은 가정이고, 자세가 끊기면 goal을 끝낸다(`NAV_ABORTED`).
- 고치지 않은 것: HOLD에서 `block_clear_s`마다 다시 계획하는 것은 그대로 둔다. 다시 계획이 곧 다시 검사이고(회전 영역이 비었을 때만 이어 감), 옮기기 횟수는 `rotate_guard_max_fixes`로 묶인다.

## 17. Gazebo 판 뒤 고침: GO 앞 제자리 돌기(AIM) (12-10 오후, 사용자 결정)

- 까닭: 1회차 판 `cartq_new_1`에서 회전 안전이 꺾는 점 앞으로 옮기는 GO 길을 보냈다. 이 길은 로봇 자리에서 남은 계획을 따라가는데, 첫 방향이 몸 방향과 0.96 rad 달랐다. RPP는 `rotate_to_heading_min_angle`(0.70) 아래로 줄 때까지만 제자리에서 돌고 그 뒤로는 돌며 나아가므로 호를 그렸다. 로봇은 계획 길(카트와 참 몸 틈 32 mm)보다 약 4 cm 카트 쪽으로 붙어 −1.4 mm 닿았다. GO 길 감시는 몸이 길 위에 길 방향으로 있다고 보므로 이 호를 보지 못했다(`results/2026-12-10/rotate_safe_gz/README.md` 3절).
- 고침: `_plan_ahead`가 만든 GO 길의 첫 방향과 몸 방향 차이가 `rotate_guard_aim_rad`보다 크면, 먼저 그 자리에서 회전 영역(`turn`)을 본다. 걸리면 서서 BLOCKED(`why=aim_blocked`)이다. 비면 한 자세 경로(방향 고정)로 돌고(AIM 단계), 도는 동안 남은 회전 영역을 감시한다. 다 돌면 GO 길을 보낸다. AIM은 옮기기 횟수(`rotate_guard_max_fixes`)에 세지 않는다(뒤의 GO가 센다).
- 고치지 않은 것: AIM 뒤 남는 방향 차이(목표 확인 0.12 rad 안)와 GO 길 중간 꺾임에서 RPP가 안쪽으로 붙는 것. 두 경우 모두 호가 0.96 rad 출발보다 훨씬 작다고 보았으나 재지는 않았다 [추측].
- 1회차 `tfix`의 거짓 BLOCKED(W 북쪽 길, 회전 안전이 동쪽 벽 안쪽 칸에 걸린다고 봄)은 이 고침과 다른 결함이다. 사용자 결정 전에는 고치지 않는다.

## 18. 2회차 판 뒤 고침 (12-11, 사용자 결정)

- 까닭: 2회차 `cartq_new_4`가 다시 옮기는 GO 길에서 호를 그려 카트에 닿았다. GO 길 첫 마디가 몸 방향과 약 0.2 rad 안이라 AIM(0.20)이 켜지지 않았고 바로 뒤 꺾임에서 호를 그렸다고 보았다 [추측: GO 길이 bag에 없었다]. `cartn_new_3`에서는 R5 옮기기가 한 다리에서 52번 되풀이됐다(옮기기 횟수는 GO를 보낼 때만 셌다). 결과는 `results/2026-12-10/rotate_safe_gz/README.md` 3 · 7.1 · 10절.
- 기록: 옮기기 경로(AIM · GO · TURN)를 보낼 때마다 `SendPath.guard`에 단계를 달고, 노드가 같은 자세 목록을 `nav_msgs/Path`로 `rotate_guard/path`(노드 이름공간 안, map 프레임)에 낸다. `rotate_guard`가 켜질 때만 발행자를 만든다. 로그 `ROTATE_GUARD kind=path site=.. leg=.. phase=.. seq=.. n=.. end=(x,y)`도 남긴다.
- 꺾는 점마다 끊기: 앞 자리(R2 · R3 · R5 · R6) 옮기기의 GO 길은 남은 길의 꼭짓점을 그대로 쓰고(전에는 `path_step_m` 간격으로 다시 뽑아 꺾는 점이 깎였다), 곧은 조각에서 0.01 m 안의 점은 한 조각으로 친다(Douglas-Peucker). 조각마다 실제 자리에서 조각 끝까지의 방향과 몸 방향 차이가 `rotate_guard_aim_rad`보다 크면 회전 영역을 보고(걸리면 HOLD `why=aim_blocked`) 한 자세 경로로 제자리에서 돈 뒤, 실제 자리에서 조각 끝까지 곧은 길을 보낸다. 감시(AIM은 남은 회전 영역, GO는 그 조각의 몸 모양)는 전과 같다. 조각 끝에 닿은(목표 확인 허용 안) 실제 자리에서 다음 조각을 정한다. 돈 뒤에도 선 실제 자리에서 조각 끝 방향을 다시 보고, 차이가 `max(rotate_guard_aim_rad, rotate_guard_goal_yaw_rad)`보다 크면 회전 영역을 보고 다시 돈다(한 조각에서 AIM 두 번 뒤에도 안 맞으면 HOLD `why=aim_unsettled`). 서 있는 동안 까닭이 바뀌면(예: `max_fixes`) 그 줄을 다시 남긴다. 마지막 조각 뒤는 전과 같다(옮긴 자리에서 다시 보고 돌기). 출발 자리(R1 · R4)의 곧은 옮기기는 원래 한 조각이라 그대로다.
- `rotate_guard_aim_rad` 0.20 → 0.12(목표 확인 yaw). 이보다 작은 차이는 한 자세 경로를 보내도 돌지 않고 성공한다.
- 옮기기 횟수: 옮기기를 시작할 때(`_begin_fix`) 다리의 `fixes`를 하나 늘린다. HOLD에서 다시 옮길 자리를 찾을 때도 하나로 센다. `rotate_guard_max_fixes`를 넘으면 그 자리에서 HOLD(`why=max_fixes`, BLOCKED 알림)이고, HOLD에서 다시 볼 때 회전이 비면 이어 가고 막혔으면 옮기지 않는다. 조각이 여럿인 GO는 옮기기 하나다.
- Codex P1(12-10, `_begin_fix`가 접은 복구의 시도 횟수가 남음): 접을 때 시도 횟수를 돌려준다(`_refund_attempt`). 되풀이는 옮기기 횟수가 막는다. 이 때문에 한 다리에서 후진 복구가 원래 한도보다 많아질 수 있지만, 그 수는 옮기기 횟수(3) 안이다.
- 고치지 않은 것: `tfix` 거짓 BLOCKED(사용자 결정 전). 판 도구 bag에 전역 · 지역 costmap을 넣어 다음 판에서 원인을 본다.

## 19. 3회차 판 전에 더한 것: 직사각형 몸 쓸기 검사와 실패한 옮기기 기억 (12-11 19시, 사용자 결정)

- 출처: 팀원 회피 코드 `sensor_fusion_space_avoid` v5.6.3의 아이디어만 가져왔다(코드 복사 없음). `path_metrics`(직사각형 몸과 점의 부호 있는 거리를 2° 간격으로 쓸며 잼), `rotation_clear` · `checked_candidate`(각을 흔들어 다시 잼), `rotation_failed` · `failed_turns` · `failed_paths`(실패한 움직임 기억), `[LOOP DETECTED]`(같은 자세가 기록에 2번 이상이면 맴돎).
- 까닭: 2회차 `cartq` 접촉이 몸 모서리였다. 기존 회전 검사는 발자국(뒤 모서리를 깎은 다각형, 가장 먼 반경 0.0845 m)에 0.005 m 여유를 더해 보므로, 모서리가 쓸고 가는 쪽을 더 엄하게 본다.
- 둘 다 기본 끔(`rotate_guard_swept`, `rotate_guard_fix_memory`). 3회차 칸만 `run_round3.sh`의 `CLEAN_FSM`으로 켠다. 꺼져 있으면 명령 · 로그가 전과 한 글자도 다르지 않다(`test_off_by_default_and_off_is_the_same_as_before_whatever_the_numbers`).

### 19.1 직사각형 몸 쓸기 검사

- 자리: `RotateGuard._sweep`. 기존 `turn` · `disc` 질의가 빔(None)이면 같은 costmap 질의 함수에 `rect_turn` · `rect_disc`를 한 번 더 묻는다. 기존 검사가 걸렸거나 모름(False)이면 묻지 않는다. 회전을 보는 곳(보낼 경로 회전 자리, R4 한 바퀴, R7, 옮길 자리 찾기, AIM, TURN, AIM · TURN 감시)이 모두 이 함수를 지나므로 모두에 걸린다. 걸리면 `SweptHit`(점 튜플)을 돌려준다.
- 계산(`sweep.rect_hit`): 몸은 회전 중심(`base_footprint`) 기준 x `rotate_guard_body_x_m ± length/2`(기본 −0.078 ~ 0.042), y ±width/2(±0.056). 각은 `turn_span(from, to, jitter)`(짧은 쪽, 양 끝을 2° 넓힘)를 `rect_yaws`로 2° 이하 간격, 양 끝 포함으로 나눈다. 칸은 기존 검사와 같은 로컬 costmap LETHAL 칸, 같은 좌표 변환(노드 `_sweep`)이고, 칸을 꽉 찬 정사각형으로 보아 직사각형과의 부호 있는 거리를 두 사각형 꼭짓점-도형 거리의 최솟값으로 잰다(칸 한 변 0.0125 m가 몸 짧은 변 0.112 m보다 작아, 꼭짓점 없이 겹치는 십자 모양은 생기지 않는다). 거리 < 0.03 m + `rect_slack`인 칸이 하나라도 있으면 걸림이고, 가까운 칸부터 보아 처음 걸린 칸을 돌려준다.
- 표본 사이(Codex 검토 12-11 반영): `rect_slack(r, Δ) = 2·r·sin(Δ/4)`, r은 몸 가장 먼 꼭짓점 반경(0.096 m), Δ는 이웃 표본 간격(2°이면 약 1.7 mm). 표본 사이 어느 각도 가까운 표본에서 Δ/2 안이고, 그만큼 돌면 몸의 모든 점이 그 현 길이 이하로 움직이며, 고정된 칸과의 부호 있는 거리는 몸이 움직인 거리 이상 바뀌지 않는다. 그래서 표본 거리 ≥ 0.03 + 상한이면 회전 전체에서 ≥ 0.03이다. 시험은 칸을 몸 둘레 360곳에 두고 표본 사이를 200등분해 확인한다.
- 회전 중심 가정: 직사각형 가운데를 발자국 x 범위의 가운데(−0.018)에 둔다. 저장소에 몸 직사각형의 자리를 적은 곳이 없고(URDF 몸은 메시), 같은 크기 상자를 Pode 대역으로 쓴 곳(`docs/mppi_light_2026-11-27/gz_demo.yaml`)도 자리는 적지 않았다. 이 자리에서 직사각형은 발자국을 모두 품는다(시험 `test_new_numbers_keep_the_user_values`).
- 멈춤 까닭: 기존 검사는 통과했는데 새 검사 때문에 서면 `why=swept`(AIM 앞 `aim_blocked`, TURN 앞 `turn_blocked`, 감시 `<단계>_blocked`, 자리 없음 `no_spot` 대신). 자리 없음은 새 검사를 빼고 같은 찾기를 한 번 더 해 자리가 있을 때만 `swept`다. 옮기기를 시작한 막힘(`kind=blocked`)이 새 검사 때문이면 그 뒤에 `kind=swept ... was=blocked`를 남긴다.
- 계산량(PC WSL, 0.0125 m 격자에 카트 · 진열대 테두리, 40번 평균, 다른 Gazebo 판이 도는 중 nice 19): 기존 `turn` 0.02 ms, `rect_turn` 180° 0.14 ms, 60° 0.22 ms, `rect_disc` 0.21 ms. 옮길 자리 찾기는 후보마다 한 번이라 최악 수십 ms다. Pi 4에서는 재지 않았다(3회차는 Gazebo만).

### 19.2 실패한 옮기기 기억

- 기억은 다리 기록(`Move.fix_seen` · `fix_tries`, `NavGoal`도 같음)에 있어 다리마다 빈다. 옮기기 3번 상한은 그대로다.
- 같은 자세: 자리 ±0.025 m, 방향 ±10°(`_same_pose`).
- 같은 시도 = 같은 옮겨 갈 자세. 옮길 자리를 고르면(`_plan_here` · `_plan_ahead`) [멈춘 시작 자세, 옮겨 갈 자세, 실패=거짓]을 적는다. 옮겨 갈 자세의 방향은 그 자리에서 돌기 시작할 방향이다(출발 자리 옮기기: 몸 방향, 앞 자리 옮기기: 들어오는 방향 `st.u`). 이 옮기기가 HOLD로 끝나면(`_hold_fix`) 실패다. 옮기기가 끝난 뒤 같은 다리에서 그 시작 자세로 돌아와 다시 계획하면 그 옮기기도 실패로 친다. `find_spot` 후보 가운데 실패한 옮겨 갈 자세와 같은 것은 건너뛴다(시작 자세는 따지지 않는다: 옮겨 간 자리에서 실패했으면 어디서 가도 같은 자리라고 본다). 지금 자리에서 그대로 돌 수 있어 이어 가는 것은 옮기기가 아니라 기억을 보지 않는다.
- 맴돎(Codex 검토 · 재검토 12-11 반영): 옮길 자리를 정하면(`_start_move`) 시작 자세를 `fx.move_from`에 두고, 그 옮기기의 첫 경로(AIM · GO · TURN)를 실제로 보내는 `_send_fix_path` 맨 앞(`_visit`)에서만 방문으로 적는다. 적기 전에 같은 앞선 방문이 2개 이상이면 보내지 않고 HOLD `why=loop`이고 다리에 `fix_looped`를 켠다. 경로를 보내기 전에 HOLD가 되면(AIM 앞 막힘 등) `move_from`을 버려 방문이 아니다. 옮기지 않고 끝난 막힘(서서 다시 보니 빔)도 적지 않는다. HOLD에서 다시 보내는 것은 실제 옮기기라 적는다. 기록 자리를 `_begin_fix`(옮기기를 셀 때)가 아니라 여기로 둔 까닭: `_begin_fix`는 옮기지 않고 끝나는 막힘도 세므로, 거기서 적으면 "저절로 두 번 풀린 뒤 다시 막혀도 첫 옮기기가 막히지 않아야" 한다는 조건을 어긴다.
- `fix_looped`인 다리는 `max_fixes`를 넘은 다리와 같다(`_no_more_fixes`): 새 막힘은 `_begin_fix`에서 바로 HOLD `why=loop`, HOLD에서 다시 볼 때 지금 자리에서 그대로 돌 수 있으면 옮기지 않고 이어 가고, 아니면 옮기지 않고 그대로 선다.
- 맴돎은 옮기기 상한(3)보다 먼저 걸릴 수 있다(세 번째 옮기기가 같은 자리에서 시작할 때).

### 19.3 기록만 하는 셈

- 두 새 동작 가운데 하나라도 켜지면 옮기기를 셀 때마다 `ROTATE_GUARD kind=fix_n site=.. leg=.. n=<다리 옮기기 수>`, 기억으로 후보를 건너뛰면 `kind=memory_skip`, 새 검사가 막으면 `kind=swept`를 남긴다. `rs_judge.py`의 `rotate_guard()`가 판마다 `fix_n_by_leg` · `fix_n_max` · `memory_skip` · `swept` · `why`로 적고, 칸 요약에 합한다. 판정에는 넣지 않는다(`test_record_only_counts_do_not_change_the_verdict`).
- 낮추거나 느슨하게 한 것은 없다.
