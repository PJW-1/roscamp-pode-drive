# Lattice 1차 준비: 헤드리스 계획기 판 기준 (판 전 커밋, 2026-12-09)

- 목적: v7 HALL 다리에서 NavFn(지금 기본)과 Smac State Lattice를 같은 지도 · costmap으로 비교한다. 1차 준비라 기본값은 바꾸지 않는다. 이 판은 Pi 4 측정(실물 세션, 사용자)에 넘길 갈래를 고르는 데만 쓴다.
- 왜 이 단계인지: 경로 길이 · 실패 · 계획 시간은 지도와 costmap, 계획기만으로 정해지고 주행 · 센서 · 몸 접촉과 무관하므로 헤드리스(map_server + keepout 두 서버 + planner_server)로 본다.

## 판 구성

- 지도: 실물 기본과 같은 `tools/real_pode/maps/arena_v7_a.yaml`(2.5 cm)와 keepout 마스크 `arena_v7_keepout.yaml`.
- costmap: `pode_nav_config/params/nav2_params.yaml` + `keepout.yaml` 그대로. 라이다가 없어 global_costmap에서 obstacle_layer만 뺀다(static + keepout + inflation).
- 갈래 셋:

  | 갈래 | 계획기 | 전역 몸 모양 | padding |
  |---|---|---|---|
  | `navfn` | NavFn(지금 기본) | 사각형(지금 기본) | 0.01(파일 값) |
  | `lattice_pad0` | SmacPlannerLattice | local과 같은 14점 다각형 | 0 |
  | `lattice_pad001` | SmacPlannerLattice | local과 같은 14점 다각형 | 0.01 |

  Lattice는 Nav2 기본값에 `lattice_filepath`, `allow_reverse_expansion: false`, NavFn에서 옮긴 `tolerance: 0.05` · `allow_unknown: true`만 준다.
- 다리: 관제 지도 v7 `nav:` 이음 25개(사슬은 이웃끼리, 양쪽 방향, `W->M_E`만 한 방향). 시작 · 도착 자세 방향은 노드 `yaw_deg`, 없으면 다리 방향.
- 칸 = 갈래 x 다리, 칸마다 ComputePathToPose 20회(`use_start: true`). 계획기는 입력이 같으면 경로가 같으므로 반복은 계획 시간 분포를 보려는 것이다. 결정 판 기준(칸마다 10판)보다 많다.
- 도메인: `simenv.sh 75`(localhost). 판 앞에 `/pode*` 토픽이 보이면 멈춘다(`run.sh`).

## 세는 것

- 실패 호출: `error_code != 0`, 경로 점 2개 미만, 15 s 안에 답 없음 중 하나.
- 실패 다리: 그 다리에서 실패 호출이 하나라도 있으면.
- 계획 시간: 서버가 돌려준 `planning_time`(ms). 성공 호출만 p50 · p95 · 최대를 낸다. 첫 다리 첫 호출(데움 없음)도 그대로 센다.
- 길이: 경로 점 사이 거리 합(m)의 다리별 중앙값. 제자리 회전은 0으로 들어간다.

## 조기 종료

- 한 다리의 첫 두 호출이 같은 코드 · 같은 내용으로 실패하면 그 다리 반복을 멈추고 실패 다리로 기록한다(같은 실패 두 번이면 멈춤).
- planner_server가 60 s 안에 active가 안 되면 그 갈래를 멈추고 기록한다. 같은 갈래를 두 번 띄워 두 번 다 안 되면 더 띄우지 않는다.

## Pi 4 측정으로 넘길 조건(참고 기준, 기본값 결정 아님)

Lattice 갈래마다 아래 둘을 모두 맞으면 Pi 4 측정 후보로 둔다. 하나라도 어긋나면 그 갈래는 후보에서 빼고 까닭을 적는다.

1. NavFn이 성공한 다리에서 실패 다리 0.
2. PC(i7-10750H) 전체 p95 ≤ 250 ms. Pi 4가 PC보다 4 ~ 5배 느리다고 보면 1 s 안쪽이라, 행동 트리 재계획 주기(1 Hz, `RateController hz="1.0"`) 안에 든다.

길이는 판정에 쓰지 않고 표로만 낸다(Lattice는 도착 방향을 맞추고 다각형 몸으로 충돌을 보므로 NavFn과 길이 뜻이 조금 다르다).
