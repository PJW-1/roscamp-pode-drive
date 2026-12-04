# Smac State Lattice 후보 (2026-12-04, 기본 꺼짐)

장애물 옆 멈칫의 근본 방향으로 준비한 전역 계획 후보다. 지금 기본 전역 계획은 NavFn(2.5 cm 격자, 점으로 계획하고 발자국은 inscribed 반지름으로만 씀)이고, 이 폴더는 그 기본을 바꾸지 않는다.

## 켜는 길

- 실물 · PC: `nav2.launch.py smac_lattice:=true`. `pode_nav_params.with_smac_lattice`가 `smac_lattice.yaml`로 planner `GridBased` 블록을 통째로 바꾸고, global costmap 발자국을 local costmap과 같은 몸 다각형(padding 0)으로 덮는다. planner 이름은 `GridBased` 그대로라 행동 트리 · 길 유지 노드는 바꿀 것이 없다.
- 시뮬: `one_pode.launch.py nav_smac_lattice:=true`, `gz.launch.py nav_smac_lattice:=true`(로봇마다).
- 발자국 여유(비교용, 기본 비어 있음): `nav2.launch.py smac_lattice:=true smac_footprint_padding:=0.02`(시뮬 `one_pode.launch.py nav_smac_padding:=0.02`)이면 global costmap `footprint_padding`만 바뀐다. local costmap · RPP는 그대로다. 기준 `docs/smac_padding_criteria_2026-12-04.md`. `gz.launch.py`에는 아직 없다.
- 로봇에 `ros-jazzy-nav2-smac-planner`가 깔려 있어야 한다. 이 PC(WSL)에는 1.3.13이 깔려 있다.

## 파일

| 파일 | 내용 |
|---|---|
| `smac_lattice.yaml` | Smac Lattice 설정 후보(키마다 까닭 주석)와 global costmap 발자국 |
| `diff_2p5cm_r0p10.json` | 후보 동작 조각: 차동 구동(`diff`, 앞으로 가는 호 · 직선 + 한 칸씩 제자리 회전), 격자 0.025 m(global costmap과 같음), 최소 회전 반지름 0.10 m(pode_fsm `turn_radius_m`과 같음), 방향 16개, 96개 |
| `diff_2p5cm_r0p15.json`, `diff_2p5cm_r0p20.json` | 비교용(반지름 0.15 · 0.20 m, 88 · 96개) |
| `*.config.json` | 위 파일을 만든 생성기 입력(시험이 출력의 `lattice_metadata`와 같은지 본다) |

## 동작 조각을 만든 방법

- 생성기: Nav2 저장소 `ros-navigation/navigation2`의 `jazzy` 브랜치 `nav2_smac_planner/lattice_primitives/`(그 폴더 마지막 커밋 `be370db6`, 2023-11-08). deb 패키지에는 생성기가 없어 소스 파일을 받아 썼고, 저장소에는 넣지 않았다(외부 코드).
- 이 PC에는 `rtree` 파이썬 모듈과 pip가 없어, 생성기가 쓰는 `rtree.index.Index`의 `insert` · `intersection` 두 함수만 같은 결과를 내는 선형 탐색으로 바꿔 끼웠다(생성기 파일은 고치지 않음).
- 그 조합이 맞는지: 같은 생성기로 Nav2 deb에 든 예시 `sample_primitives/5cm_resolution/0.5m_turning_radius/diff/output.json`과 같은 입력(diff, 0.5 m, 0.05 m, 16, 5)을 만들어 견주었다. 112개 조각의 시작 · 끝 방향과 모든 자세가 같았다(자세 차이 최대 0.0).
- 명령(생성기 폴더에서): `python3 generate_motion_primitives.py --config diff_2p5cm_r0p10.config.json --output diff_2p5cm_r0p10.json --visualizations vis/`

## 알려진 한계

- Jazzy 1.3.13의 Lattice에는 goal 방향을 무시하는 설정(`goal_heading_mode`)이 없다. goal 방향을 맞춰 계획하므로 제자리 회전 벌점이 크면 크게 돌아 들어간다. 그래서 `rotation_penalty`를 0.5로 두었다(까닭은 `smac_lattice.yaml` 주석과 `results/2026-12-04/smac_lattice/README.md`).
- 생성기의 `diff` 제자리 회전은 한 번에 방향 한 칸(16방향 기준 약 22.5~26.6도)이다.
- 시간 · 품질 판정은 `docs/smac_lattice_criteria_2026-12-04.md`, Pi 4 측정 순서는 `docs/smac_pi4_measure_2026-12-04.md`.
