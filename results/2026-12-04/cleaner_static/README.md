# TT-75 청소 로봇 정적 장애물: 헤드리스 회귀와 Gazebo 판 준비 (2026-12-04)

설계 `docs/design_cleaner_static_obstacle_2026-12-03.md`, 판정 기준 `docs/cleaner_static_obstacle_criteria_2026-12-03.md`.
Gazebo 판은 아직 돌리지 않았다. 이 폴더의 결과는 머리 없는 세계(가짜 로봇)의 결과다.

## 1. H1 끔 = main

- 명령: scratchpad `hcmp.py`(`tools/cleaner_defer_sweep.run_one`)로 조건 `default` · `d2_default` · `alone` · `d2_alone`, seed 1~20을 main `ae89155d` 작업 폴더(`n4-mainref`)와 이 브랜치에서 각각 돌리고 결과 JSON을 `cmp`로 견줬다.
- [확정] 80판 모두 같았다(`headless compared 40, differ 0`, `alone compared 40, differ 0`). 관제 `clean_static_obstacle` 기본 끔이다.

## 2. H2 · H3 · H4 켬 (`headless/h2_h4.json`, `scripts/headless_on.py`)

| 판 | 합격 | 비고 |
|---|---|---|
| H2 통로(1.413, 0.638) seed 1~10 | 10/10 | 줄 6 미룸, 나머지 줄 끝냄, 상자 알림 ≥ 1, 헛 알림 0, `CLEAN_STUCK` 0 |
| H2 넓은 곳(0.375, 0.488) seed 1~10 | 0/10 | 헛 알림 0만 어긋남. 헛 알림은 모두 점이 없는 알림이다(`false_no_point` 2~7, `false_far` 0). 줄 조건 · 상자 알림 · STUCK은 모두 맞음 |
| H3 치움 seed 1~10 × 2 | 20/20 | 14줄 모두 끝냄, STUCK 0 |
| H4 Slip seed 1~5 | 5/5 | `CLEAN_NO_PROGRESS` 1번, 그 다리 세지 않음, 그 뒤 `CLEAN_SENT` 없음 |

- 넓은 곳 헛 알림 [확정]: 줄 0 끝에서 북쪽을 본 채 줄 1 시작점에 선 가짜 로봇이, 돌기 전에 상자 앞에서 막힌다. 가짜 로봇은 몸 방향 앞 띠만 보아(`sim/fake_robots/fake_robots/world/obstacle_view.py:17-31`) 장애물 점을 싣지 않는다. 관제는 그 알림을 "no point reported"로 낸다. 기준 2절 정의(점이 상자에서 0.10 m 안이 아니면 헛 알림)로는 헛 알림이라 불합격으로 적는다.
- [추측] Gazebo의 `pode_fsm`은 감지기 점(경로 띠 기준)을 먼저 실어 이 꼴이 덜 나겠지만, 감지기가 "있음"이 아닌 채 costmap으로 막히면 같은 일이 날 수 있다. G3 판에서 본다.

## 3. Gazebo 판 준비 (`scripts/`)

- `scenes.py` 장면 · 판 이름, `board_mover.py` 물체 놓기 · 치우기 · 판 끝, `run_boards.sh` 판 돌리기(버림 · 다시 돌기 포함), `analyze.py` 판정, `test_analyze.py` 가짜 입력 시험, `v7_cleaner_alone.yaml` 청소 혼자 시나리오.
- 실행 명령과 예상 시간은 트랙 보고(REPORT2)와 아래에 있다.
- `run_boards.sh`는 판마다 `analyze.py --check`로 버릴지 보고, 분석 오류(끝 코드 0 · 3 말고)면 다음 판으로 가지 않고 멈춘다. 끝에서(멈췄을 때도) 돈 판을 모두 판정해 `analysis.jsonl` · `judge.txt`를 남긴다. 끝 코드는 0 모두 합격, 1 분석 오류, 4 불합격 · 판정 못 함 · 버림, 3 세 번 버린 이름이 있음이다.
- `analyze.py`는 기록이 빠진 항목(참 자세 · `static_watch` · `robot_state` 표본 없음, 기준 2절 "빠진 기록")을 0으로 세지 않고 "판정 못 함"(`verdict: undetermined`)으로 낸다. 판정 못 함은 합격이 아니다.

```bash
# WSL, 이 브랜치 빌드 뒤
bash /mnt/c/Users/pjw/ros2camp/wt/n4-static/results/2026-12-04/cleaner_static/scripts/run_boards.sh all
# 판정만 다시(같은 결과를 run_boards.sh가 끝에 남긴다)
python3 /mnt/c/Users/pjw/ros2camp/wt/n4-static/results/2026-12-04/cleaner_static/scripts/analyze.py $(ls -d ~/gz_runs/n4_static/*_[0-9]) --json ~/gz_runs/n4_static/analysis.jsonl
```
