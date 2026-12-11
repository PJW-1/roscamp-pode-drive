# 배포용 원호 묶음 `feat/fw-corner-arc-1214` 확인 (12-12 02:4x ~ 02:55, 집 PC 칸 2)

사용자 12-12 02:40 지시 C를 따른 기록이다.
- 묶음은 main(`a3b81e005`) 위에 이 브랜치 `667bdcef3`의 제품 코드 · 시험만 옮긴 커밋 하나(`dfccbabc1`)이고, 판 스크립트는 넣지 않았다.
- 이 폴더는 그 묶음을 빌드해 돌린 헤드리스 기록이다. 판 도구는 묶음에 넣지 않으려고 이 실험 브랜치에 둔다.

## 무엇을 옮겼고 무엇을 뺐나

- 옮김: 관제 설정 `clean_edge_corner_radius_m`(`params.py` · `fleet_params.yaml`), `coverage.py`의 벽-벽 안쪽 모서리 원호,
  `traffic/zone/base.py` · `cleaning.py`의 반지름 전달, 시험(`test_coverage_edge.py` · `test_params_validate.py` · `test_zone_clean_edge.py`).
- 뺌: 판 스크립트 전부, 목표 틈 설정 `clean_edge_gap_m`(`a473aa866`).
  - main에는 목표 틈 설정이 없다. 그래서 가장자리 목표 틈은 3 cm로 고정이다(`coverage.EDGE_GAP_M`).
  - 창 2가 목표 틈도 넣어 달라고 했으나 넣지 않았다(창 1 판단).
  - 넣지 않은 까닭: 로봇 쪽 짝(FollowWall `target_gap` 0.04, 후보 `gap4`)이 main에 없는 `follow_wall_options` 장치(`start.sh`
    `CLEANER_AMCL` · `CLEANER_GAP4`, sim launch)에 얹혀 있어서, 넣으려면 배포 스크립트까지 들여와야 한다.
- 시험을 맞춤: 원래 시험은 틈 4 cm에서 모서리 점 (1.884, 0.096)을 보았다. 묶음에서는 틈 3 cm의 (1.894, 0.086)으로 바꿨다.
  - 시험 하나를 더했다: 기본 0이면 계획이 원호를 모르는 `coverage.make_plan(site)`와 같다.

## 시험

- 원호 관련 세 파일: 491 passed.
- `fleet_core` 전체: 2269 passed, 5 xfailed. WSL에서 Windows worktree를 바로 돌렸다.

## 헤드리스(칸 2, nice 19, 코어 0 ~ 3, 도메인 38)

- 조건: 가짜 로봇 pode3 혼자, 주문 없음, `clean_edge_every` 1, `clean_max_laps` 1.
- 빌드: `~/gg_build/arc1214`, `built_commit` = `dfccbabc1`, dirty 없음.
- 도구: `scripts/headless_arc.sh`. 12-11 `headless_gap4.sh --corner`에서 설정 둘만 바꿨다.
  - main에는 목표 틈 줄이 없어서, 틈을 바꾸는 sed와 그 확인을 "목표 틈 줄이 없다"는 확인으로 바꿨다.
- 판정 셈: 그 브랜치의 `results/2026-12-10/fw_gap4/scripts/headless_check.py`를 그대로 썼다(틈 3 cm를 넣음).

| 칸 | 설정 | 가장자리 다리 | CLEAN_LAPS_END | 벽까지 최소(기대 0.086) | 모서리 점 (1.894, 0.086) | 원호 점 | 판정 |
|---|---|---|---|---|---|---|---|
| A_arc0.12 | 틈 3 cm, 원호 0.12 | 4/4, skipped [] | 있음 | 0.0860 m | 보내지 않음 | 20 | 합격 |
| O_arc0 | 틈 3 cm, 원호 0(기본) | 4/4, skipped [] | 있음 | 0.0860 m | 보냄 | 0 | 합격 |

- 지시에 적힌 헤드리스 값과의 관계: "N2 0.0960 m, O 0.0860 m"는 12-11 판의 값이다.
  - N2 = 틈 4 cm + 원호 0.12였다. 묶음에는 목표 틈 설정이 없어서 0.0960 m는 다시 잴 수 없다.
  - 그 대신 원호 0.12를 틈 3 cm에서 쟀다: 벽까지 최소는 0.0860 m이고, 원호 점이 들어가고 모서리 점은 빠졌다.
  - O(0.0860 m)는 다시 쟀고 같았다.

## 주의(Gazebo와 같은 설정이 아님)

- Gazebo 합격(12-11 23:24 ~ 23:50, `../2026-12-11/fw_gap4_corner/README.md` 4절)은 N2 칸이다. 설정은 다음과 같았다.
  - 관제: 틈 0.04 + 원호 0.12.
  - 로봇: `cleaner_follow_wall_options:=amcl gap4`. 청소 로봇 AMCL 후보(transform_tolerance 0.3, update_min_d 0.05)와 target_gap 0.04를 썼다.
- O 칸도 `amcl lidar` 후보를 켠 판이었다.
- 묶음의 "원호 0.12 + 틈 3 cm + 후보 없음"은 Gazebo로 보지 않은 조합이다. 월요일 실물 절(창 2 `docs/monday_1214`)에 그렇게 적는다.
