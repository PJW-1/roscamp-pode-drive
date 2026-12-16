# 시뮬 AMCL을 실물 값으로 (12-13)

사용자 12-13 15:25 지시(확정 · 병합 조건부 미리 승인). 브랜치 `fix/sim-amcl-real-2026-12-13`.

## 무엇을 바꿨나

- 시뮬 Nav2 설정(`launch_parts.sim_nav_params`)이 AMCL 블록을 실물 `pode/pode_nav_config/params/nav2_params.yaml` 그대로 쓴다.
  그 전에는 시뮬 전용 `SIM_AMCL`이 여섯 키를 늘 덮었다.

  | 키 | 옛 시뮬 값(`legacy`) | 이제(실물 값) |
  |---|---|---|
  | z_hit | 0.95 | 0.5 |
  | z_rand | 0.05 | 0.5 |
  | max_beams | 120 | 60 |
  | laser_max_range | 12.0 | 100.0 |
  | update_min_d | 0.05 | 0.15 |
  | update_min_a | 0.05 | 0.1 |

- 시뮬에만 남긴 키는 없다. `laser_max_range`도 실물 값으로 둔다: Nav2 AMCL은 scan의 `range_max`와 이 값 가운데 작은 것을 쓰고, 시뮬 라이다 `<max>`가 12.0이라 실제 한계는 옛 판과 같은 12 m다.
- `gz.launch.py` · `one_pode.launch.py`에 인자 `sim_amcl`을 더했다. `real`이 기본이고 비어도 `real`이다. `legacy`는 옛 여섯 값으로, 옛 판을 다시 잴 때만 쓴다. 그 밖의 값이면 Gazebo를 띄우기 전에 멈춘다.
- `nav_overrides`의 AMCL 값은 전처럼 두 경우 모두에서 이긴다.
- 까닭: 창 3 보기 판(`exp/turn-band-watch-1213`, `results/2026-12-13/turn_band_watch/`)에서 옛 값은 지도 밖 카트 옆에서 AMCL 방향이 22 ~ 50° 틀어졌고, 실물 값으로 돌린 네 판은 3.4° 이하였다.

## 커밋

| 트리 | 커밋 |
|---|---|
| main 쪽 | `8beece459`(고침) · `7262c27a6`(인자 설명 문구, Codex 1회차 지적) · 이 README와 STATUS 커밋 |
| `release/demo-1214b` 쪽 | `da809e796` · `7c9fd2652`(위 두 커밋의 `cherry-pick -x`, 충돌 없음) |

## 시험

깨끗한 WSL 사본(`git clone --shared`)에서 `nice -n 15`, `colcon build --parallel-workers 2`, `MAKEFLAGS=-j2`로 빌드했다. 창 1 Gazebo 판이 칸 1을 쥐고 있었기 때문이다. 스크립트는 `amcl_test.sh`와 `amcl_both.sh`다.

| 트리 | 빌드 | `fleet_gz_sim` | `pode_nav_config` |
|---|---|---|---|
| main 쪽 `7262c27a6` | rc 0, 24 패키지, 2분 45초 | 713 passed, 건너뜀 0 | 193 passed |
| release 쪽 `7c9fd2652` | rc 0, 25 패키지, 3분 4초 | 745 passed, 건너뜀 0 | 201 passed |

- `fleet_gz_sim` 수는 고침 전보다 14개 많다(main 쪽 12-12 699 → 713, release 쪽 12-13 헤드리스 731 → 745). 새 시험은 다음과 같다.
  - legacy 여섯 값 고정, 실물 `laser_max_range`가 시뮬 라이다를 덮는지 확인
  - 인자 읽기 5개 · 오타 4개
  - `gz.launch.py` 세 대 배선 1개, `one_pode.launch.py` 배선 3개
- 바뀐 시험(느슨해진 것 없음):
  - 옛 "시뮬 AMCL이 스캔을 더 믿는다" 시험은 legacy 값 고정 시험으로 바꿨다.
  - 기본 설정 시험은 "AMCL 밖이 같다"에서 "AMCL까지 실물과 같다(MPPI 목록 한 줄만 다름)"로 조였다.
  - 덮어쓰기 시험은 실물 값과 같았던 z_hit 0.5를 0.7로 바꿔, 실물 값 위와 legacy 위 두 경우를 본다.
- 원기록: `amcl_main.out` · `amcl_rel.out`, `*_tail.txt`, `*_build_summary.txt`.

## 로봇 · 실물 관제 코드가 그대로인지

`git diff --stat 360fcf30c..7262c27a6`과 `git diff --stat d71384f17..7c9fd2652`는 둘 다 `sim/fleet_gz_sim`의 여섯 파일만 보인다(`launch_parts.py`, `launch/gz.launch.py`, `launch/one_pode.launch.py`, 시험 셋). `pode/` · `pc/` · 실물 설정 파일은 바뀌지 않았다. main 쪽에는 `docs/STATUS.md`와 이 폴더(README, 시험 스크립트 `amcl_test.sh` · `amcl_both.sh`, 시험 출력과 요약 여덟)가 더해진다.

## Codex 검토

- 1회차(`origin/main..8beece459`)에서 [확정] 두 가지가 나왔다.
  - 시험 설명이 `sim_nav_params()` 기본값과 launch 기본값(고정 경로 충돌 검사 끔, 원래부터 그랬고 AMCL과 무관)을 섞었다.
  - 빈 `sim_amcl`을 `real`로 읽는다는 것이 인자 설명에 없었다.
  - 동작은 저장소 관례대로(비면 기본값) 두고, 설명만 `7262c27a6`에서 고쳤다. `laser_max_range`를 남기지 않은 판단은 Nav2 Jazzy 구현과 맞는다는 답이었다.
- 2회차(`8beece459..7262c27a6`): 결함 없음.

## 옛 값으로 돈 판

12-13 15시 전 시뮬 판은 모두 옛 값으로 돌았다. 지도 밖 물체가 있던 판 목록은 `docs/STATUS.md`의 "12-13 시뮬 AMCL 바꿈"에 있다. 다시 돌리지는 않는다.

- 창 1 띠 반폭 0.115 보기 판 1판(12-13 15:16 ~ 15:20)도 옛 값이었다.
- 창 1은 두 커밋을 `feat/clean-avoid-1213`에 얹고(`483ed4d3d` · `47a59f90c`) 판정 8판을 15:29:18에 시작했다.
