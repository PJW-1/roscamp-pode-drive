# 사람 앞 정지(TT-73) Gazebo 판정 기준 초안 (2026-12-05)

설계: `docs/design_people_stop_2026-12-05.md`. 이 문서는 판을 돌리기 전에 커밋한다. 결과를 본 뒤 기준을 고치지 않는다. 바꿔야 하면 새 날짜의 문서로 쓰고 까닭을 적는다.

## 1. 무엇을 보나

- 켬(`people_stop:=true`): 사람 대역 앞에서 닿지 않고 서는가, 비면 다시 가는가, 오래 서면 관제가 다른 길을 정하는가, 사람이 없을 때 헛되이 서지 않는가.
- 끔(기본): main과 같은가(사람 장면에서 닿는 것은 지금 그대로라 기준이 아니다. 비교 기준선으로만 쓴다).

## 2. 장면 (`tools/nav_bench/people_stop.yaml`)

출발 O_IN (0.49, 0.625) → M_E (1.645, 0.55), 마당 Nav2 goal(`FollowPathGoal`). 사람 대역은 반지름 0.04 m, 높이 0.25 m 원기둥이고, 남쪽 진열대 틈 x 1.139로 가운데 통로를 가로지른다.

| 장면 | 사람 대역 | 보는 것 |
|---|---|---|
| `p_none` | 없음 | 헛멈춤 |
| `p_pass` | 로봇이 x 0.70을 넘으면 0.15 m/s로 로봇 줄을 건너 북쪽 끝(0.70)에 갔다가 바로 틈으로 돌아간다 | 지나가는 사람 앞 감속 · 정지 · 다시 출발 |
| `p_stand` | 로봇이 x 0.65를 넘으면 0.10 m/s로 통로 가운데(0.58)에 와서 5 s 서 있다가 돌아간다 | 몇 초 서 있는 사람 |
| `p_long` | `p_stand`와 같고 30 s 서 있다 | 오래 막힘. nav_bench는 관제가 없어 BLOCKED 뒤 다른 길은 6절 관제 판에서 본다 |
| `p_loop` | 틈과 북쪽 끝 사이를 0.10 m/s로 쉬지 않고 오간다(로봇을 보지 않는다) | 참고(5절) |
| `p_box` | 통로 북쪽 절반의 정적 상자(남쪽 틈 0.19 m) | 통로 안 회피를 막지 않는가(헛멈춤) |
| `p_corridor` | 진열대 A에 붙인 작은 상자(남쪽 틈 0.30 m) | 헛멈춤 |

## 3. 판 수

- 켬: 장면마다 10판(`repeats: 10`). 7장면 × 10 = 70판.
- 끔 기준선: `p_none`, `p_pass`, `p_stand`, `p_box` 각 10판(40판).
- nav_bench는 처음 `flake_s`(3 s) 안에 움직이지 못하고 ABORTED된 판만 그 자리에서 한 번 다시 돈다(`tools/nav_bench/bench_node.py`의 `retried`). 그 밖의 판은 다시 돌리지 않는다.
- 시간 초과(90 s, `TIMEOUT`) 판은 그대로 센다. 성공 기준(G4 · G6 · G7)에서는 실패다.
- 시작 자세가 틀린 판(`start_ok` 거짓)도 그대로 세고, 그 수(`people_report.py`의 `start_bad`)를 장면마다 보고에 적는다. 거리 · 시간 기준(G1 · G2 · G3 · G5)에는 그대로 넣는다.
- 한 장면에서 `start_bad`가 3판 넘으면 그 장면 묶음은 무효다. 다른 출력 폴더(예: `~/gz_runs/people_on_r2`)에 그 장면만 10판 다시 돌리고, 지표는 다시 돈 폴더만으로 낸다(두 폴더를 섞지 않는다). 무효로 한 묶음과 까닭을 보고에 적는다.

## 4. 지표 (`tools/nav_bench/people_report.py`, 정의)

자세는 Gazebo 참값(`truth`), 사람 자리는 판 기록의 mover 자세다.

| 지표 | 정의 |
|---|---|
| 사람 최소 거리 `person_min_m` | 로봇 발자국 다각형과 사람 원기둥 단면 사이 최단 거리의 판 최소값 |
| 접촉 `contacts` | `person_min_m`이 0.005 m(`collision_m`) 밑으로 내려간 횟수 |
| 정지까지 시간 `stop_s` | 사람이 로봇 앞 곧은 띠(몸 앞면에서 0.30 m, 중심선에서 0.076 m + 사람 반지름)에 처음 든 때부터, 한 번 움직였던 로봇의 속도(0.2 s 창)가 0.01 m/s 밑으로 처음 내려간 때까지 |
| 다시 출발까지 `resume_s` | 선 뒤 사람이 그 띠에서 처음 나간 때부터 속도가 0.02 m/s를 처음 넘은 때까지 |
| 못 찾은 판 | `people_report.py`가 장면마다 따로 센다. `not_entered`: 사람 장면인데 사람이 띠에 들지 않은 판. `stop_missing`: 띠에 들었는데 서지 않은 판. `resume_missing`: 선 판 가운데 다시 가지 않은 판(사람이 끝까지 안 떠난 판 포함). `no_data`: 자세 기록이 비었거나 사람 장면인데 사람 자리 기록이 빈 판(판정할 수 없음). 못 찾은 판은 `stop_s` · `resume_s` 최대값에서 빠지므로 최대값만 보지 않는다 |
| 더 다가간 길이 `closer_m` | 선 때부터 사람이 띠에서 나갈 때(끝까지 안 나가면 판 끝)까지, 선 때의 사람 거리에서 그 사이 가장 짧은 사람 거리를 뺀 값(G5) |
| BLOCKED 수 | nav_bench `blocked`(10 s 창에서 0.05 m 안 움직임 횟수). 관제 판에서는 `pode1`의 `BLOCKED` 보고 횟수와 관제 사건 `ZONE_MARKED_BLOCKED` · `REROUTE` |
| 헛멈춤 | 사람이 없는 장면(`p_none`, `p_box`, `p_corridor`)에서 `people_wait` 참으로 바뀐 횟수(`waits`) |
| 성공 | nav_bench `ok`(SUCCEEDED이고 끝 오차 0.10 m 안) |
| 걸린 시간 `time_s` | 판 시작부터 끝까지(참고) |

## 5. 기준

켬 판에서:

| 번호 | 장면 | 기준 |
|---|---|---|
| G1 | `p_pass`, `p_stand`, `p_long` | 접촉 0(30판 모두). `person_min_m` 최소값 ≥ 0.05 m |
| G2 | `p_stand`, `p_long` | `stop_missing` 0이고 `stop_s` ≤ 2.5 s(20판 모두). 로봇은 띠에 든 사람 앞에서 늦어도 감속 구간 0.15 m를 0.04~0.12 m/s로 지나 선다(최대 약 2 s). `p_pass`는 사람이 지나가 버리면 감속만 하고 서지 않을 수 있어, 선 판만 `stop_s` ≤ 2.5 s로 보고 `stop_missing`은 수만 적는다(안전은 G1이 본다) |
| G3 | `p_pass`, `p_stand` | 선 판에서 `resume_missing` 0이고 `resume_s` ≤ 3.0 s. 설계 예상은 1~2 s(게이트 1 s, `pode_fsm`이 FollowPath를 거두면 `block_clear_s` 1 s 더) |
| G0 | 장면 모두 | `no_data` 0이고, 사람 장면은 `not_entered`도 0. 기록이 빈 판과 사람이 띠에 들지 않은 판은 판정할 수 없거나 장면이 일어나지 않은 것이라, 그 장면의 기준(G1~G8)을 모두 실패로 본다. `no_data`에는 아래 손 확인에서 걸린 판도 더한다 |
| G4 | `p_pass`, `p_stand` | 성공 ≥ 9/10씩 |
| G5 | `p_long` | 사람이 선 30 s 동안 로봇이 사람 쪽으로 다가가지 않는다: `closer_m` ≤ 0.01 m(10판 모두, `people_report.py`가 계산). 사람이 떠난 뒤 성공 ≥ 9/10 |
| G6 | `p_none`, `p_corridor` | 헛멈춤 0(20판 모두). 성공 ≥ 9/10씩 |
| G7 | `p_box` | 헛멈춤 ≤ 1/10, 성공 ≥ 9/10. 끔 기준선 `p_box`의 성공 수보다 1 넘게 적으면 실패 |
| G8 | `p_none` | 걸린 시간 평균이 끔 기준선보다 2 SE 넘게 늘지 않는다 |

참고(합격 조건 아님): `p_loop`의 접촉 수와 `person_min_m`. 사람 대역이 로봇을 보지 않고 옆에서 들어오므로 띠 밖 접촉이 남을 수 있다(설계 11절).

끔 판에서: `p_none`, `p_box`의 성공 수 · 걸린 시간이 main의 같은 장면과 2 SE 안(끈 상태가 main과 같다는 확인). `people_wait` 기록은 비어야 한다.

- **판정 전 손 확인(12-05, 판 전, 주 세션).** Codex 3회차 검토가 `people_report.py`의 `no_data`가 두 경우를 놓친다고 짚었다. 고침-검토 3회를 채워 도구는 고치지 않고, 주 세션이 판 기록(nav_bench 판별 기록)으로 판마다 손으로 확인해 `no_data`에 더한다. ① 켬 판: 그 판 `[t_start, t_end]` 안 `people_wait` 표본이 (t_end − t_start) × 2개 이상(5 Hz의 40 %). 모자라면 신호가 끊긴 것이라 헛멈춤 0(G6 · G7)을 믿을 수 없다. ② 사람 장면: 그 판 `[t_start, t_end]` 안에 사람(mover) 자세 표본이 있다. 주행 구간 밖에만 있으면 `mover_at`이 그 자세를 주행 내내 다시 써서 접촉 · 띠에 듦을 잘못 낸다. 확인 스크립트와 걸린 판 목록은 판 결과 README에 적는다. 조이는 쪽이다.

## 6. 관제 판 (오래 막힘 → 다른 길)

- 장면: `gz.launch.py`에 운반 로봇 하나(`pode1`), 관제(fleet_manager), `people_stop:=true`, 장애물 일정 `sim/fleet_gz_sim/obstacles/v7_corridor_box.yaml`의 0.08 m 상자(O_IN→M_E의 0.4, 1800 s). 사람 대역 대신 같은 크기의 정적 상자다(관제 장애물 일정에 원기둥이 없어서). 지도에 없는 물체라 PeopleStop에는 사람과 같다.
- 판 수: 3판.
- 기준 G9: 3판 모두 접촉 0, `pode1`이 상자 앞에서 서고, 정지부터 관제 `REROUTE`까지 ≤ 20 s(설계 예상 약 13 s), 다른 길로 목적지에 닿는다.

## 7. 실행 명령

WSL, ROS와 이 브랜치 install을 source한 셸. 무거운 실행 잠금은 `run_bench.sh`가 장면마다 잡는다. 도메인은 43~101 중 비어 있는 것.

```bash
# 켬 70판
BENCH_CONFIG=tools/nav_bench/people_stop.yaml BENCH_CONTROLLERS=FollowPathGoal \
BENCH_LAUNCH_ARGS="people_stop:=true" BENCH_DOMAIN=91 \
  tools/nav_bench/run_bench.sh ~/gz_runs/people_on p_none p_pass p_stand p_long p_loop p_box p_corridor
# 끔 기준선 40판
BENCH_CONFIG=tools/nav_bench/people_stop.yaml BENCH_CONTROLLERS=FollowPathGoal BENCH_DOMAIN=91 \
  tools/nav_bench/run_bench.sh ~/gz_runs/people_off p_none p_pass p_stand p_box
# 지표
python3 tools/nav_bench/people_report.py --config tools/nav_bench/people_stop.yaml \
  --legs ~/gz_runs/people_on/legs --out ~/gz_runs/people_on/people.csv
python3 tools/nav_bench/people_report.py --config tools/nav_bench/people_stop.yaml \
  --legs ~/gz_runs/people_off/legs --out ~/gz_runs/people_off/people.csv
# 관제 판(6절): 관제와 상자 일정(obstacles는 fleet_gz_sim/obstacles의 이름)
ros2 launch fleet_gz_sim gz.launch.py people_stop:=true obstacles:=v7_corridor_box gui:=false
```

- 관제 판은 `pode1`을 O_IN → M_E로 보내는 주문(`scenario`)이 필요하다. 로봇 수 · `scenario` 인자는 그날 `gz.launch.py`에 맞춰 정하고, 쓴 명령을 결과 보고에 그대로 적는다. "운반 로봇 하나"는 다른 로봇이 상자 앞을 막아 판정이 섞이지 않게 하려는 것이다.
- 판마다 `people_wait` 기록은 `legs/*.json`의 `people_wait`(시각, 값)다. 켬 판에서 이 목록이 비면 플러그인이 안 불린 것이니 그 묶음은 무효다.
