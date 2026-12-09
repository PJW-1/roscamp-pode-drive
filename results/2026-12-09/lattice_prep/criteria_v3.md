# Lattice 2차 후보 고르기: 헤드리스 판 (판 전 커밋, 2026-12-09 오후)

## 무엇을 하나 (사용자 지시 12-09)

Pi 4 측정 전에 2차 후보를 헤드리스로 고른다. 0.5로도 남는 우회(`O_OUT->O_IN`, `M_E->Q2`)를 없애는 두 손잡이(조각 반지름, 해석적 확장)를 처음부터 그 설정으로 띄운 판으로 비교한다.

- 왜 이 단계인지: 경로 길이 · 실패 · 계획 시간은 지도, costmap, 계획기 설정만으로 정해지고 주행 · 센서 · 몸 접촉과 무관하므로 헤드리스로 본다. 주행 품질(곡선, 목표 근처 움직임)은 이 판으로 알 수 없어 2차 Gazebo에서 본다.
- 첫 판 기준(`criteria.md`)과 다시 판 기준(`criteria_v2.md`)은 바꾸지 않는다. 아래에 적지 않은 것은 `criteria.md`와 같다.

## 갈래 (9)

| 갈래 | 계획기 | 전역 몸 모양 · padding | 조각 파일 | 해석적 확장 |
|---|---|---|---|---|
| `navfn` | NavFn | 사각형 · 0.01(실물 지금 설정) | - | - |
| `lattice_pad0` / `lattice_pad001` | Lattice(지금: rotation 0.5) | 다각형 · 0 / 0.01 | 반지름 0.15 | 켬(Nav2 기본 3.0 m) |
| `lattice_r005_pad0` / `lattice_r005_pad001` | Lattice | 다각형 · 0 / 0.01 | 반지름 0.05 | 켬 |
| `lattice_noae_pad0` / `lattice_noae_pad001` | Lattice | 다각형 · 0 / 0.01 | 반지름 0.15 | 끔 |
| `lattice_r005_noae_pad0` / `lattice_r005_noae_pad001` | Lattice | 다각형 · 0 / 0.01 | 반지름 0.05 | 끔 |

- NavFn은 비교 기준 하나만 둔다(실물 지금 설정). padding 0과 0.01을 나누는 것은 Lattice 갈래다.
- 반지름 0.15 조각: `pode/pode_nav_config/params/lattice/diff_r015_res0025.json`(sha256 앞 16자 `b1e3c910cb53a445`).
- 반지름 0.05 조각: `diag_r005/diff_r005_res0025.json`(sha256 앞 16자 `36015c79d4246e44`). 같은 생성 도구(Nav2 jazzy c704655), diff, 2.5 cm, 16방향, 생성 설정은 `diag_r005/diff_r005_res0025_config.json`.
- 해석적 확장 끄기: Smac에는 끄는 값이 따로 없다. `analytic_expansion_max_length: 0.0`으로 둔다. Smac은 목표까지 거리가 이 값보다 크면 해석적 확장을 시도하지 않는다(jazzy `analytic_expansion.cpp:195`).
- 나머지 Lattice 값은 지금과 같다(rotation_penalty 0.5, tolerance 0.05, allow_unknown true, 후진 없음, 나머지 Nav2 기본).
- 갈래의 파라미터는 `bench_params.py <갈래>`가 만든다.

## 판

- 25 다리 x 20회(사용자 지시). 다리 · 세는 것은 `criteria.md`와 같다.
- 갈래마다 처음부터 그 설정으로 bench를 띄운다. 실행 중에 값을 바꾸지 않는다. bench의 bond_timeout은 기본 4.0 s 그대로다.
- 조기 종료: 같은 다리에서 같은 실패 두 번이면 그 다리를 멈춘다(`plan_time.py`, `criteria.md`와 같음). planner_server가 60 s 안에 active가 안 되면 그 갈래는 "결과 없음"으로 적고 다음 갈래로 간다.
- 무거운 작업 잠금 안에서 돌린다: `flock ~/ros2camp/.heavy_run.lock` (사용자 결정 12-09 15:20).
- 명령: `source ~/ros2camp/academy_1207_pm/simenv.sh 75; OUT=~/gz_runs/lattice-prep-1209-v3 VARIANTS="<9 갈래>" flock ~/ros2camp/.heavy_run.lock bash run.sh 20`
- 원자료: `~/gz_runs/lattice-prep-1209-v3/`, 저장소 사본 `raw_v3/`.
- 판정에 쓰지 않는 기록: 갈래마다 PC 부하(`<갈래>.load`), planner_server 메모리(`<갈래>.rss`).

## 표

갈래마다 실패 다리, p50 · p95 · 최대 ms, 길이 합, NavFn보다 0.1 m 넘게 긴 다리 수(`summarize.py`). NavFn이나 그 갈래에서 길이가 없는 다리가 있으면 긴 다리 수는 "-"로 둔다.

규칙 0, "길이 합 있음", 긴 다리 수 "-"는 판 결과를 보기 전에 Codex 검토(12-09 16:3x)를 받아 더한 것이다(더 엄격하게만 바꿈).

## 고르는 규칙 (`pick_candidate.py`)

0. 기준 NavFn이 끝까지 돌지 못했거나, 실패 다리가 있거나, 길이 합이 없으면 고르지 않고 보고한다.
1. 자격: 끝까지 돈 갈래(끝 코드 0), 실패 다리 0, 길이 합 있음, PC 전체 p95 ≤ 250 ms(첫 판의 Pi 4 후보 조건과 같다).
2. 자격 있는 Lattice 갈래 중 길이 합이 NavFn 길이 합에 가장 가까운 것을 고른다. 가장 가까운 것과 차이가 0.1 m 안인 갈래는 같은 묶음으로 본다.
3. 같은 묶음 안에서는 p95가 낮은 것을 고른다. p95도 같으면 위 표 순서(지금 설정이 앞)를 따른다.
4. 자격 있는 갈래가 없으면 고르지 않고 보고한다. 그때 Pi 4 측정 순서는 지금 설정만 둔다.

## 고른 뒤

- Pi 4 측정 순서(문서 4절)의 갈래는 NavFn, 지금 설정(고른 것과 같은 padding), 고른 설정이다. 고른 것이 지금 설정이면 NavFn과 그것 둘이다.
- 고른 설정이 반지름 0.05 조각이나 해석적 확장 끄기를 쓰면, 로봇 시작 명령으로 고를 수 있게 기본 끔 선택지를 더한다(조각 파일은 패키지로 옮김). 기본 계획기(NavFn)와 지금 Lattice 기본값은 바꾸지 않는다. 배포하지 않는다.
- 결과는 `README.md`에 적는다. 기본값 결정이 아니다.
