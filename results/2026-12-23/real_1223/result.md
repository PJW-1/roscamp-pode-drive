# 2026-12-23 실물 시험 결과

순서와 항목 번호는 [README.md](README.md)를 따른다. 시험 뒤에 값을 채운다. 빈칸은 아직 하지 않은 것이다.

## 0. 준비 확인 (15:13 ~ 15:20, 읽기와 PC 빌드만)

| 본 것 | 결과 |
|---|---|
| 이 가지의 커밋 | `3b26b881d` |
| 세 로봇 ssh | 됨(pode1 · pode2 · pode3) |
| 세 로봇의 `nav2_smac_planner` | 모두 있음(1.3.12). 설치가 필요 없다 |
| 세 로봇의 `vision_msgs` | 모두 있음 |
| 로봇에 깔린 묶음 | pode1 · pode2 `bd7af28ba`, pode3 `6859c295d`. 셋 다 옛것이라 2단계 배포가 필요하다 |
| 저장 공간 | pode1 · pode2 31 GB, pode3 8.3 GB 남음 |
| PC 관제 빌드(`run.sh pc-build`) | 실패 0, 이 커밋과 같음(15:18). 앞 빌드는 `~/ros2camp/build_real1217_old_28b4a4515`로 옮겨 두었다 |
| 1단계 코드(`~/person_check`) | `adf5ff342`로 빌드 끝. `vision.sh check pode1` 통과 |
| 도는 프로그램 | 15:18에 팀 통합 시험이 로봇 세 대와 카메라를 쓰는 중. 끝난 뒤에 1단계를 한다 |

로봇에는 아무것도 배포 · 설치 · 실행하지 않았다.

## 1. 1단계: 사람 인식 · 속도 (①, 로봇 한 대 세워 둠)

기준은 `results/2026-12-22/person_speed/README.md` 2절. 로봇은 사용자 뜻에 따라 pode1 대신 pode2로 한다(`step1.sh pode2`).

| 기준 | 값 | 판정 |
|---|---|---|
| 검출 · 추적 약 10 Hz | | |
| `camera_lost` · `scan_lost` 묶음 5 % 아래 | | |
| 아무도 없음: `person` 추적 없음 | | |
| 서 있음: `person` 묶음 80 % 이상, 같은 번호, 속도 가운데값 0.1 m/s 아래 | | |
| 지나감: 두 번 모두 `person` 추적, 속도 가운데값 0.25 ~ 0.6 m/s, 방향 맞음 | | |

## 2. 2단계: 준비와 배포

| 할 일 | 결과 |
|---|---|
| 출고 마커(북쪽 벽 ID 1, 서쪽 벽에서 25 cm. 서쪽 벽 ID 3은 뗌) | |
| `run.sh deploy`(세 대 빌드 · md5) | |
| `run.sh person`(로봇마다) | |
| `up` 뒤 운반 로봇의 `cost_travel_multiplier` 4.0 | |

## 3. 주행 판 (3 ~ 5단계)

판마다 "봤음 · 문제 있음 · 나오지 않음"으로 적는다.

| 항목 | 3단계(두 대, 물체 없음) | 4단계(두 대, 물체 셋) | 5단계(세 대) |
|---|---|---|---|
| 판 이름 | | | |
| ② `NAV_PLANNER=smac2d` | | | |
| ③ `NAV_PROGRESS_S=3.0` | | | |
| ④ `KEEPOUT_ESCAPE` | | | |
| ⑤ `AMCL_REFRESH` | | | |
| ⑥ `AMCL_ALPHA=0.05` | | | |
| ⑦ `POSE_HOLD` | | | |
| ⑧ `VISION_LINK` | | | |
| ⑨ `CLEANER_NAV` | | | |
| ⑩ `CLEAN_AVOID_*` | 물체 없음 | | |
| ⑪ `CLEAN_REJOIN_CHECK` | 물체 없음 | | |
| ⑫ `CLEAN_PRIVATE_LEAVE` | | | |
| ⑬ `EARLY_YIELD` | | | |
| ⑭ `CLEAN_SHARE` | | | |
| ⑮ `CLEAN_NO_PREWAIT` | | | |
| ⑯ `CLEAN_YIELD_FAST` | | | |
| ⑰ `CLEAN_CLOSE_ON_POSE` | | | |
| ⑱ `CLEAN_HOME_MEET` | | | |
| ⑲ `CLEAN_CONFLICT_SKIP_START` | | | |
| ⑳ `CLEAN_HOLD_ETA` | | | |
| P-3 주차(출고 마커를 옮긴 뒤) | | | |
| 접촉 | | | |
