# 비전 대역 빈 판단 결과 헤드리스 판 기준 (판 전에 커밋)

판 전에 이 기준과 `headless.py` · `run.sh`를 커밋한다. 결과를 본 뒤 바꾸지 않는다. 숫자는 `headless.py` 맨 위 상수와 같다.

- 왜 헤드리스인지: 보는 것은 대역 노드 하나의 발행 주기(자세가 없을 때도 내는지)뿐이라 Nav2 · 라이다 · 몸 접촉이 결과를 바꾸지 않는다.
- 판 무게: 작은 고침 확인 → 5판.
- 조기 종료: 같은 실패 항목이 두 판에서 나면 멈추고 기록한다.

## 판 하나의 모양

- 도메인 74, localhost(`simenv.sh 74`). 실물 토픽(`/pode1~3/`)이 보이면 시작하지 않는다.
- 대역: `vision_stand_in --ros-args -r __ns:=/pode1 -p publish_detections:=true`(벽시계, 10 Hz).
- 가짜 입력(`headless.py`): 상자 표시 하나(map (0.9, 0.5), 0.12 m), 자세 `/pode1/sim/truth`(0.4, 0.5, 앞 +x, 30 Hz)를 판 시작 뒤 아래 구간에만 낸다.

| 구간(s) | 0 ~ 3 | 3 ~ 8 | 8 ~ 11 | 11 ~ 16 |
|---|---|---|---|---|
| 자세 | 없음(오기 전) | 냄 | 끊음 | 냄 |

## 판정 항목(모두 맞아야 통과)

| 항목 | 통과 조건 | 근거 |
|---|---|---|
| `max_gap_s` | 판 시작 뒤 첫 `vision/detections`부터 판 끝(16 s)까지 받은 이웃 두 메시지 간격 ≤ 0.3 s, 마지막 메시지에서 판 끝까지도 ≤ 0.3 s | 12-07 기준(`../../2026-12-07/vision_stand_in_detections/criteria.md`)의 간격 0.3 s, 정의도 같다(첫 detection부터) |
| `hz` | 받은 빈도 ≥ 8 Hz | 12-07 기준과 같다 |
| `no_pose_empty` | 자세 없는 구간(끊긴 뒤 0.15 s부터)에 받은 메시지는 모두 빈 목록, 그런 메시지가 하나 이상 | 고침 내용. 0.15 s는 끊기기 직전 받은 자세로 한 번 더 낼 수 있는 여유 |
| `pose_object_ratio` | 자세 있는 구간(시작 뒤 0.3 s부터)에 받은 메시지 중 `object` 하나인 것 비율 ≥ 0.95 | 자세가 있을 때 동작이 그대로인지. 12-07 비율 기준과 같은 0.95 |
| `bad_header` | `frame_id != base_footprint`이거나 `stamp`가 0인 메시지 0개 | 빈 메시지도 header는 평소대로 |

- 전체 판정: 5판 모두 통과면 통과.
- 명령: `bash run.sh 5`(원자료 `/home/ane/gz_runs/b2-empty-1209/run_<i>/`: `verdict.txt`, `verdict.json`, `recs.json`, `stand_in.log`). 판정 함수 시험: `python3 -m pytest -q test_headless.py`.
