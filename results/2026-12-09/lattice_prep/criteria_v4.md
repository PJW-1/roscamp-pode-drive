# Lattice 3차 후보: 헤드리스 다시 재기 (판 전 커밋, 2026-12-10 낮)

## 무엇을 하나 (사용자 지시 12-10)

2차 Gazebo에서 `lattice_noae_pad0`(반지름 0.15 m 조각)이 O_OUT→O_IN에서 남쪽 고리를 돌아 불합격했다(`../lattice_gz/README.md`). 헤드리스에서 이 다리를 고쳤던 **최소 회전 반지름 0.05 m 움직임 조각**을 새로 만들어 패키지에 넣고, 같은 판을 다시 재어 2차 후보와 나란히 적는다.

- 왜 이 단계인지: 경로 길이 · 실패 · 계획 시간은 지도, costmap, 계획기 설정만으로 정해지므로 헤드리스로 본다. 주행(고리를 실제로 도는지, 목표 근처 움직임)은 이 판 뒤 3차 Gazebo에서 본다.
- 앞 기준들(`criteria.md` · `criteria_v2.md` · `criteria_v3.md`)은 바꾸지 않는다. 아래에 적지 않은 것은 `criteria_v3.md`와 같다.

## 조각 파일

- `pode/pode_nav_config/params/lattice/diff_r005_res0025.json`(12-10 새로 만듦). 생성 도구는 반지름 0.15 m 파일과 같다(navigation2 jazzy `c704655` `generate_motion_primitives.py`). 설정 `diff_r005_res0025_config.json`은 0.15 m 설정에서 `turning_radius`만 0.05다(diff, 2.5 cm, 16방향, stopping_threshold 5).
- 만든 결과: 조각 112개. 12-09 진단 사본(`diag_r005/diff_r005_res0025.json`, 판 `raw_v3`에서 씀)과 조각 · 메타데이터가 같고, 생성 날짜 한 줄만 다르다(`test_tools.py`가 확인). 그래서 이 판의 새 갈래는 `raw_v3`의 `lattice_r005_noae_pad0`와 같은 설정을 패키지 파일로 다시 잰 것이다.

## 갈래 (3)

| 갈래 | 계획기 | 전역 몸 모양 · padding | 조각 | 해석적 확장 | 뜻 |
|---|---|---|---|---|---|
| `navfn` | NavFn | 사각형 · 0.01 | - | - | 실물 지금 설정, 비교 기준 |
| `lattice_noae_pad0` | Lattice | 다각형 · 0 | 반지름 0.15 | 끔 | 2차 후보(2차 Gazebo 불합격) |
| `lattice_r005_noae_pad0` | Lattice | 다각형 · 0 | **반지름 0.05** | 끔 | 3차 후보 |

- Lattice 두 갈래 모두 `rotation_penalty` 0.5, tolerance 0.05, allow_unknown true, 후진 없음, 해석적 확장 끔(`analytic_expansion_max_length` 0)이다(사용자 지시: 셋 다 그대로).
- 파라미터는 `bench_params.py <갈래>`가 만든다. 12-10부터 `lattice_r005_*`는 패키지 파일을 가리킨다.

## 판

- 25 다리 x 20회, 갈래마다 처음부터 그 설정으로 bench를 띄운다(`criteria_v3.md`와 같음). 조기 종료도 같다(같은 다리에서 같은 실패 두 번이면 그 다리를 멈춤, planner_server가 60 s 안에 active가 안 되면 그 갈래는 "결과 없음").
- 명령: `source ~/ros2camp/academy_1207_pm/simenv.sh 75; OUT=~/gz_runs/lattice-prep-1210-v4 VARIANTS="navfn lattice_noae_pad0 lattice_r005_noae_pad0" flock ~/ros2camp/.heavy_run.lock bash run.sh 20`
- 원자료: `~/gz_runs/lattice-prep-1210-v4/`, 저장소 사본 `raw_v4/`. 표는 `summarize.py`로 만든다.

## 표

갈래마다 실패 다리, p50 · p95 · 최대 ms, 길이 합, NavFn보다 0.1 m 넘게 긴 다리 수. 다리별로 O_OUT→O_IN과 M_E→Q2 길이를 따로 적는다. 12-09 `raw_v3`의 같은 갈래 값도 옆에 적는다(기록만).

## 다음 단계로 가는 규칙 (사용자 지시)

- `lattice_r005_noae_pad0`가 끝까지 돌았고(끝 코드 0) **실패 다리가 0**이면 3차 Gazebo로 간다(기준은 따로 판 전에 커밋).
- 실패 다리가 하나라도 있거나 끝까지 돌지 못하면 Gazebo로 가지 않고, 실패 내용을 적어 보고한다.
- 길이 · 계획 시간은 이 규칙에 쓰지 않는다. 적기만 한다.
