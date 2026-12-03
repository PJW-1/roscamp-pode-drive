# TT-75 청소 로봇 정적 장애물: 헤드리스 회귀와 Gazebo 판 준비 (2026-12-04)

설계 `docs/design_cleaner_static_obstacle_2026-12-03.md`, 판정 기준 `docs/cleaner_static_obstacle_criteria_2026-12-03.md`.
1~3절은 머리 없는 세계(가짜 로봇)의 결과, 4절은 Gazebo G5 결과다.

## 0. 요약 (12-04 새벽)

- **Gazebo G5(상자 없음, 가장자리 켬, 끼임 판정 켬인 기본 구성) 3판 모두 불합격.** 장애물 감지 쪽은 세 판 모두 거짓 감지 0 · 막힘 보고 0 · 접촉 0이었다. 실패는 끼임 판정에서 났다: 끼임 의심이 판마다 1~2번 거짓으로 섰고, g5_1에서는 가장자리 다리가 `NO_PROGRESS`로 끝나 로봇이 운영자를 기다리며 섰다.
- 기준 4절 5번(앞 단계가 실패하면 다음 Gazebo 판을 돌리지 않음)을 지키지 못한 점이 있다: 판을 멈추는 감시가 g5_3 판정 뒤에야 움직여, 다음 판 g1_1이 시작된 직후(02:15:13)에 내렸다. g1_1 원자료는 결과에 쓰지 않았고, 그 뒤 판(G1~G4, G7, G8, G6)은 돌리지 않았다.
- 내일(12-04) 실물 상자 판에는 **지금 브랜치 그대로는 올리지 않는 것을 제안한다.** 끼임 판정을 끈 "감지만" 구성(FollowWall `static_watch.progress: false`)은 아직 Gazebo에서 돌려 보지 않았다. G5의 거짓 감지 0은 끼임 판정을 켠 구성에서 감지 쪽만 본 숫자라 그 구성의 근거가 되지 않는다. 실물 `STATIC_WATCH=1`과 시뮬 launch에는 그 구성을 고르는 길도 아직 없고(코드 필요), 상자 판(G1~G4)도 Gazebo에서 돌지 않았다.
- 구현 검토는 Codex와 세 회차를 돌았고, 남은 결함은 설계 9.2절(사용자 결정)에 있다.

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

## 4. Gazebo G5 결과 (12-04 01:49~02:14, 집 PC, 도메인 72)

- 빌드: 로봇 · 관제 코드는 `0bfdf343`과 같다(`~/gg_build/n4_static`, 그 뒤 `1587db63`은 판 스크립트에 d3d12 렌더와 무거운 실행 잠금만 더함). 판 원자료의 코드 기록 파일은 WSL git이 Windows 작업 폴더를 읽지 못해 "code unknown"으로 남았다.
- 실시간 비: 세 판 모두 1.00(버린 판 없음). 판 원자료(bag 포함)는 WSL `~/gz_runs/n4_static/g5_*`, 작은 기록은 `gazebo/`(판정 `analysis_g5.jsonl`, 실시간 비 `rtf_runs.txt`, 판마다 `clean_events.txt` · `board_mover.jsonl` · `run_meta.txt` · `fleet_check.json`).

| 판 | 끝 | 거짓 감지 | 막힘 보고 | 끼임 의심 | `CLEAN_NO_PROGRESS` | 가장자리 다리 | 줄 | 접촉 | 판정(못 채운 항목) |
|---|---|---|---|---|---|---|---|---|---|
| g5_1 | 시뮬 900 s 상한 | 0 | 0 | 2 | 1(edge 0, (0.72, 0.10)) | 0/4 | 14/14 | 0 | 불합격(진행 없음 0, 끼임 의심 0, 가장자리 4/4) |
| g5_2 | `CLEAN_LAPS_END` 224 s | 0 | 0 | 2 | 0 | 4/4 | 14/14 | 0 | 불합격(끼임 의심 0) |
| g5_3 | `CLEAN_LAPS_END` 186 s | 0 | 0 | 1 | 0 | 4/4 | 14/14 | 0 | 불합격(끼임 의심 0) |

- [확정] g5_1에서 static_watch의 진행 없음 신호는 0번이었다. [추측] 그래서 `CLEAN_NO_PROGRESS`는 끼임 의심 중이나 그 뒤 1.0 s 안에 온 FollowPath 성공을 `NO_PROGRESS`로 바꾸는 규칙(설계 3.3절)에서 나왔다고 본다. 성공을 받자마자 바꾼 경로(`pode_fsm/core.py`의 결과 처리)인지 성공을 미룬 뒤 바꾼 경로인지는 결과 · 의심 시각으로 가르지 않았다.
- [추측] 곧은 벽을 1~3 cm로 나란히 따라가면 앞으로 가도 가까운 scan이 거의 바뀌지 않아, "odom 이동 대비 scan 변화"로 진행을 보는 판정이 가장자리 다리에서 거짓 의심을 낸다. 12-03 R2 끼임도 가장자리 다리에서 났으므로, 끼임 판정은 다른 신호(먼 벽 · 진열대까지 쓰는 scan 맞춤 등)로 다시 정해야 한다(사용자 결정).
- g1_1은 기준 4절 5번(앞 단계 실패면 다음 판을 돌리지 않음)에 따라 뜨자마자 내렸다(원자료 `~/gz_runs/n4_static/_g1_1_aborted_stage_stop`, 결과에 쓰지 않음).
