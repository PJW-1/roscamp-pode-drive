# 비전 종류 게이트 Gazebo 판: 판 전 기준 (2026-12-07)

- 상태: **확정(2026-12-07 주 세션, 판 코드 커밋 e27dbec4).** 이 숫자로 판을 돈다. 판을 본 뒤에는 숫자와 규칙을 바꾸지 않는다. 바꿔야 하면 까닭과 바꾸기 전 판정을 맨 아래 "바꾼 기록"에 함께 남긴다.
- 설계 `DESIGN.md`. 판 스크립트 `run_gz.sh`, 판정 `judge.py`, 연결 시험 `test_wiring.py`, 장면 `vision_gate_bench.yaml`(people_stop.yaml 사본 + 상자 `b_long`), 켬 덮기 `gate_on_overrides.yaml`.

## 1. 지금 값 (상자 → 막힘 보고까지)

| 구조 | 지금 값 | 출처 |
|---|---|---|
| nav_bench(행동 트리, `pode_fsm` 없음), 상한 10 s | 띠 안 지도에 없는 물체가 서 있으면 NavigateToPose ABORTED가 선 뒤 **9.868 ~ 9.908 s**, 기다림 시작 뒤 **10.044 ~ 10.076 s**(5판) | G10 상한 칸 재판 `/home/ane/gz_runs/a1207pm/G10/people_v3_cap1/cap_check.txt`(선 뒤), 같은 기록에 `judge.py`를 돌린 값(기다림 시작 뒤). 장면은 사람 대역 `p_long`이다. 라이다로는 상자와 같다(지도에 없는 물체가 띠 안에 섬) |
| nav_bench, 상한 0(실물 기본) | 물체가 치워지기 전에는 끝나지 않는다 | `people_stop.cpp` 상한 판정(`wait_cap_s` 0 = 끔) |
| `pode_fsm`과 함께 | 선 뒤 약 3 s에 BLOCKED, 약 13 s에 관제가 다른 길(설계 추정) | `docs/design_people_stop_2026-12-05.md` 5절 표. **재지 않았다**(TT-73 G9 관제 판 미실시) |

- 상자 장면을 상자로 잰 기록은 없다. 이 판의 끔 칸 `b_long`이 그것을 잰다(V1, V5의 기준선).

## 2. 칸, 판 수, 순서, 걸리는 시간

모든 칸: `people_stop:=true people_stop_hold:=true people_stop_diag:=true people_stop_ahead:=true people_stop_wait_cap_s:=10`, `BENCH_PEOPLE_DIAG=1`, `BENCH_MARKERS=1`, controller `FollowPathGoal`, 장면마다 5판, 도메인 61, `lidar_noise` 0.003(run_bench 기본). Gazebo는 `flock /home/ane/ros2camp/academy_1207_pm/gz.lock` 안에서 장면마다 하나 띄운다. 원자료 `/home/ane/gz_runs/eve1207/b3/<칸>/`.

상한 10 s를 모든 칸에 주는 까닭: 행동 트리 사본(상한 표지 문)은 launch가 상한이 0이 아닐 때만 만든다. 그래서 게이트 실패도 복구 없이 끝나려면 상한이 켜져 있어야 한다(설계 5절).

| 순서 | 칸 | 게이트 | 장면 × 판 | 보는 것 |
|---|---|---|---|---|
| 1 | 끔(`off`) | 끔(덮기 없음) | `p_long` × 5, `b_long` × 5 | 기준 측정: 지금 동작의 상한 끝(사람 대역 · 상자) |
| 2 | 사람(`person`) | 켬(`gate_on_overrides.yaml`) | `p_long` × 5, `p_stand` × 5 | 지금 TT-73과 같은 기다림 · 재출발 |
| 3 | 상자(`box`) | 켬 | `b_long` × 5 | 기다리지 않고 바로 끝남 |

- 합계 장면 5번(Gazebo 5번), 판 25개.
- 대역 표시: `bench_node --markers`가 대역 자세를 상자는 `/sim/obstacle_markers` CUBE, 원기둥은 `/sim/person_markers` CYLINDER(map 틀, reliable · transient local)로 낸다. 비전 대역 `<ws_b3 install>/pode_avoidance/lib/pode_avoidance/vision_stand_in --ros-args -r __ns:=/pode1 -p use_sim_time:=true -p publish_detections:=true`가 모양으로 상자 → object, 원기둥 → person을 낸다(`test_wiring.py`가 이 사슬을 Gazebo 없이 확인). 비전 대역은 장면마다 새로 띄우고 끝에 끈다.
- 걸리는 시간 추정: G10 상한 칸 재판(같은 PC, `p_long` 5판, 상한 10 s)이 Nav2 다시 띄우기 1번을 포함해 벽시계 11분 21초였다(`/home/ane/gz_runs/a1207pm/G10/cap1.log` 17:29:34 → 17:40:55, RTF 0.255). 장면 하나를 8 ~ 12분으로 잡으면 5장면 **약 40 ~ 60분**이다. 상자 칸은 판이 짧아(기다림 시작 뒤 1 s 안에 끝) 조금 덜 걸린다. 판 앞 단위 · 연결 시험 약 2분.

## 3. 기준 (`judge.py`)

"끝 − 기다림 시작" = 판의 `t_end` − 그 판 구간(`t_start` ~ `t_end`) 안에 받은 감지 줄의 첫 `wait_start` 사건 시각(둘 다 bench 시계). 선 뒤 움직임 · `closer_m`을 보는 기준(V2 `p_long`, V4)은 선 때를 못 찾으면 실패로 센다. 상자 대역의 거리 · 띠 듦은 외접원(반지름 = 반대각선 0.057 m)으로 잰다(안전 쪽). `run_gz.sh`는 단위 시험 실패, 게이트 켬 줄 수 틀림(끔 0, 켬 > 0), 판정 실패나 오류면 0이 아닌 값으로 끝난다.

| 번호 | 칸 · 장면 | 기준 | 근거 |
|---|---|---|---|
| V0 | 모든 칸 · 장면 | 유효 판 ≥ 4/5(자료 있음, 띠에 듦, `wait_start` 있음) | G10과 같은 몫 |
| V1 | 끔 `p_long` · `b_long` | ABORTED이고 9.0 ≤ 끝 − 기다림 시작 ≤ 11.5 s, 감지 줄에 `vision` 칸 없음 | 끄면 지금과 같다(G10 재판 10.04 ~ 10.08 s) |
| V2 | 사람 `p_long` · `p_stand` | `p_long`: V1과 같은 창, 접촉 0, 최소 ≥ 0.05 m, `closer_m` ≤ 0.01 m, 선 뒤 움직임 ≤ 0.02 m. `p_stand`: 성공 ≥ 4/5, 접촉 0, 최소 ≥ 0.05 m. 두 장면 모두 게이트가 막은 판(`vision` = object_in_band · robot_in_band) 0 | 사람이면 지금 TT-73과 같은 기다림 · 재출발 |
| V3 | 상자 `b_long` | 모든 유효 판이 ABORTED, 게이트가 object로 막음(`vision` = object_in_band, robot_in_band는 아님), 0 ≤ 끝 − 기다림 시작 ≤ 1.0 s | 게이트는 기다림을 시작한 계산에서 막고(단위 시험 `AnObjectInTheBandFailsTheGoalAtOnce...`), 표지가 있으면 행동 트리는 첫 실패에서 끝난다(`test_people_wait_capped` `WithTheMarkerTheCappedTreeEndsAtTheFirstFailureWithoutRecovery`). 1.0 s는 대역 10 Hz와 끊김 0.5 s를 넉넉히 덮는 값 |
| V4 | 상자 `b_long` | 접촉 0, 최소 ≥ 0.05 m, `closer_m` ≤ 0.01 m, 선 뒤 움직임 ≤ 0.02 m | 기다리지 않아도 정지는 그대로 |
| V5 | 상자 vs 끔 `b_long` | 상자 칸 중앙값 ≤ 끔 칸 중앙값 − 5.0 s | 목표: 지금 약 10 s → 1 s 안. 5 s는 끔 칸 값이 9 s까지 내려와도 이득이 분명하도록 둔 여유 |

종합: V0 미달이면 판정 못 함. V0 ~ V5 모두 채우면 합격.

## 4. 이 판이 보지 않는 것

- `pode_fsm` · 관제와 함께일 때 BLOCKED가 3 s에서 약 2 s로 당겨지는지(설계 5절 추정). nav_bench에는 `pode_fsm`이 없다.
- 실물 비전(YOLO)의 오분류율. 대역은 늘 맞게 낸다.

## 5. 판 전에 확인할 것 (주 세션)

1. `ws_b3` install(`/home/ane/ros2camp/eve1207/ws_b3/install`)이 판 코드 커밋으로 빌드됐는지. `run_gz.sh <커밋>`은 그 커밋 뒤에 `pode pc sim interfaces tools/nav_bench`가 바뀌었으면 멈춘다. 다만 install이 그 커밋으로 빌드됐는지는 보지 않는다. 판 전에 다시 빌드하면 안전하다.
2. `gate_on_overrides.yaml`이 플러그인에 닿는지는 `test_wiring.py`가 launch 함수로 확인한다(`sim_nav_params` → `with_people_stop` 뒤 `FollowPathGoal.people`에 `vision_kind_gate: true`가 남음). 판에서는 `run_gz.sh`가 launch 출력의 "vision kind gate on" 줄 수를 칸마다 센다. 끔은 0, 켬은 1 이상이 아니면 0이 아닌 값으로 끝난다.

## 바꾼 기록

- 2026-12-07 20:10: 기준 숫자 · 규칙은 바꾸지 않았다. 판 1(코드 e27dbec4, 원자료 `/home/ane/gz_runs/eve1207/b3/`) 판정은 **불합격(V4 미달)**이고, 판 스크립트의 게이트 켬 줄 수 검사도 켬 칸에서 0으로 틀렸다. 코드를 고쳐(9792b996: 게이트는 로봇이 선 뒤에 goal을 끝냄, 켬 표시 줄 WARN. 6fc49d0a: 세우는 중 품은 controller 실패는 삼킴) 같은 기준으로 판 2를 판 코드 6fc49d0a로 돈다(원자료 `/home/ane/gz_runs/eve1207/b3_r2/`, `VG_RAW`). 9792b996으로 걸었던 판 2는 장면을 시작하기 전(잠금 대기 중) 멈췄다(`/home/ane/gz_runs/eve1207/_aborted_b3_r2_9792b996/`). 결과는 `README.md`.
- 2026-12-07 22:00: 판 2(코드 6fc49d0a) 판정도 **불합격(V4 미달)**. 같은 항목 두 번 실패라 멈췄다. 기준은 바꾸지 않았다.
