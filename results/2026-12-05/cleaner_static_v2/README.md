# TT-75 v2 청소 로봇 정적 장애물: 관제 쪽 헤드리스 결과 (2026-12-05)

설계 `docs/design_cleaner_static_v2_2026-12-05.md`. 코드 `1bfe78c7`(이 브랜치 `feat/cleaner-static-v2-fleet-2026-12-05`, 바탕 `77f5ffc6`). 판정 기준은 주 세션이 Gazebo 기준 문서에 정한다. 이 문서는 숫자만 낸다.

## 1. 끈 상태 회귀

| 비교 | 명령 | 결과 |
|---|---|---|
| H1 둘 다 끔 = main `b5b850d8` | `scripts/h1_runs.py`(`tools/cleaner_defer_sweep.run_one`, 조건 `default` · `d2_default` · `alone` · `d2_alone`, seed 1~20)를 main 작업 폴더(`wt/w5-fleet-main`)와 이 브랜치에서 돌리고 `scripts/h1_compare.py`로 견줌 | [확정] 80판 모두 같음(`total compared 80, differ 0`, 조건마다 20/0). 두 jsonl은 바이트까지 같음(`cmp`) |
| H1b `clean_static_obstacle`만 켬 = 바탕 `77f5ffc6`(12-03 동작) | 12-04 `results/2026-12-04/cleaner_static/scripts/headless_on.py`(H2 · H3 · H4, 45판)를 바탕 작업 폴더(`wt/w5-fleet-base`)와 이 브랜치에서 돌리고 결과 JSON을 `cmp` | [확정] 같음(`H1b static-only: IDENTICAL`). 두 쪽 모두 H2 10/20(넓은 곳 10판은 12-04와 같은 점 없는 알림 때문), H3 20/20, H4 5/5 |

## 2. 켬 판 (`scripts/headless_v2.py`, 원자료 `headless/v2_runs.json`, 표 `scripts/table.py`)

- 머리 없는 세계, 청소 혼자, `clean_max_laps: 1`, 첫 `CLEAN_LAP_DONE`에서 끝, 상한 900 s. seed 1~10.
- 장면: 반지름 0.04 m 원. `line` = 통로 (1.413, 0.638), `wide` = 넓은 곳 (0.375, 0.488)(12-04와 같은 자리).
- 판: H0 상자 없음, H2 상자가 끝까지 있음, H3 같은 seed H2 판의 첫 `CLEAN_OBSTACLE` + 5 s에 치움.
- 구성: v1 = 12-03 동작(`clean_static_obstacle`, 기다림 10 s), v2 = 새 동작(`clean_obstacle_skip_rest`도 켬, 기다림 5 s).
- 칸: 중앙값 (최소~최대). `covered`는 `CLEAN_LAP_DONE`의 덮은 비율(청소 격자 빈칸 기준), `left_cells`는 바퀴 끝 `obstacles left N cells`, `skip_cells`는 처음 건너뛸 때 알린 칸 합, `near_defers`는 기억한 점 둘레라 통째로 미룬 알림 수, `false_*`는 상자에서 0.10 m 밖이거나(`far`) 점이 없는(`no_point`) `CLEAN_OBSTACLE` 수다.

| 판 | 구성 | 장면 | 바퀴 끝 | 바퀴 시간 s | covered | left_cells | skips | skip_cells | 다시 시도 회 | retry failed | near_defers | DEFERRED | SKIPPED | 상자 알림 | 점 없는 알림 | 먼 점 알림 | STUCK |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| H0 | v1 | - | 10/10 | 106.95 (98.8~134.6) | 0.986 | - | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
| H0 | v2 | - | 10/10 | 106.95 (98.8~134.6) | 0.986 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
| H2 | v1 | line | 10/10 | 157.35 (146.9~180.7) | 0.867 | - | 0 | 0 | 0 | 0 | 4 | 6 | 2 | 8 | 0 | 0 | 0 |
| H2 | v2 | line | 10/10 | 119.75 (112.4~146.6) | 0.940 (0.940~0.942) | 116 (112~116) | 2 | 147 (147~148) | 1 | 1 | 1 | 1 | 0 | 3 (3~4) | 1 (0~1) | 0 | 0 |
| H2 | v1 | wide | 10/10 | 191.6 (174.4~283.8) | 0.773 | - | 0 | 0 | 0 | 0 | 6 (2~8) | 9 (9~11) | 3 | 10 (6~12) | 2 (2~7) | 0 | 0 |
| H2 | v2 | wide | 10/10 | 146.35 (133.1~176.1) | 0.909 (0.785~0.910) | 213 (209~333) | 3 (2~3) | 281.5 (212~333) | 1 | 2 (2~3) | 0 (0~4) | 0 (0~4) | 0 | 2 (1~8) | 3.5 (0~5) | 0 | 0 |
| H3 | v1 | line | 10/10 | 123.7 (112.7~150.3) | 0.986 | - | 0 | 0 | 0 | 0 | 1 | 2 | 0 | 2 | 0 | 0 | 0 |
| H3 | v2 | line | 10/10 | 124.15 (114.6~154.8) | 0.986 | 0 | 1 | 116 | 1 | 0 | 1 | 1 | 0 | 2 | 0 | 0 | 0 |
| H3 | v1 | wide | 10/10 | 124.4 (115.6~153.8) | 0.986 | - | 0 | 0 | 0 | 0 | 0 (0~2) | 1 (1~3) | 0 | 0 (0~3) | 1 (0~1) | 0 | 0 |
| H3 | v2 | wide | 10/10 | 122.35 (110.5~153.3) | 0.986 | 0 | 1 | 111 (106~111) | 1 | 0 | 0 (0~2) | 0 (0~2) | 0 | 0 (0~3) | 1 (0~1) | 0 | 0 |

### 2.1 읽기

- [확정] 상자가 남는 판(H2)에서 v2는 v1보다 덮은 비율이 높고 바퀴가 짧다: 통로 0.940 대 0.867(중앙값, 37.6 s 짧음), 넓은 곳 0.909 대 0.773(45.3 s 짧음). v2는 줄을 통째로 포기하지 않는다(SKIPPED 0, v1은 2~3).
- [확정] 다시 시도는 모든 켬 판에서 바퀴에 한 번이다(`CLEAN_OBSTACLE_RETRY` 1). 통로 H2 seed 1 바퀴 끝: `13/16 lines, ..., covered 0.942 ..., obstacles left 112 cells uncovered: line 14 (retry of line 6)`. 줄 6 · 7의 남은 부분을 다시 시도했고, 줄 7의 남은 부분(줄 15)은 덮었으며 상자가 있는 줄 6의 남은 부분만 남았다.
- [확정] 치운 판(H3)에서 v2는 남은 칸 0, 덮은 비율 0.986으로 상자 없는 판(H0)과 같다(20/20). 바퀴 시간도 v1과 같은 수준이다(중앙값 124.15 대 123.7 s, 122.35 대 124.4 s).
- [확정] 넓은 곳 v2 seed 7은 덮은 비율 0.785, 남은 칸 333이다. 줄 1 · 2 · 3이 모두 점 없는 알림(`false_no_point` 4)으로 건너뛰어졌고 다시 시도도 모두 막혔다. 12-04 README 2절의 꼴과 같다: 가짜 로봇이 돌기 전에 상자 앞에서 막혀 점을 싣지 않으므로 관제가 점을 기억하지 못하고, 줄 시작점(진행점 0)에서 막힌 줄은 줄 전체가 남은 부분이 된다. [추측] Gazebo에서는 감지기 점(경로 띠 기준)이 실려 덜 날 것이다.
- `STUCK` 0, 먼 점 알림 0은 모든 판에서 같다.

## 3. Gazebo 기준 문서에 넣을 항목 제안 (주 세션이 정함)

숫자는 위 헤드리스 결과에서 나온 제안이다. 판 전에 확정한다.

1. 통로 상자(끝까지 있음): 상자 줄에 `CLEAN_OBSTACLE ... skips the rest`가 있고 그 줄은 `CLEAN_LINE_DEFERRED` · `CLEAN_LINE_SKIPPED`가 아님. 바퀴에 `CLEAN_OBSTACLE_RETRY` 정확히 1. 다시 시도 줄에 `retry failed` 1. 바퀴 끝 `obstacles left` 칸 ≤ 150(헤드리스 112~116에 여유), 덮은 비율 ≥ 0.92(헤드리스 0.940).
2. 통로 상자를 첫 `CLEAN_OBSTACLE` + 5 s에 치움: `retry failed` 0, `obstacles left 0 cells`, 덮은 비율이 같은 seed 상자 없는 판보다 0.01 넘게 낮지 않음(헤드리스 차 0).
3. 기다림: BLOCKED 첫 보고에서 `CLEAN_OBSTACLE`까지 `clean_obstacle_wait_s`(5 s) 이상, 6 s 이하(관제 셈은 BLOCKED 첫 보고부터, 보고 주기 여유 1 s).
4. 모든 켬 판: 먼 점 알림 0, `CLEAN_STUCK` 0, 접촉 0, 바퀴를 끝냄(`CLEAN_LAP_DONE`/`CLEAN_LAPS_END`).
5. 운반 로봇이 청소 로봇 앞에 서는 판(있으면): `CLEAN_OBSTACLE` 0, `blocked for 2 s by <운반 로봇>` 미룸(동료 로봇 빼기).
6. 가장자리 상자(가장자리 한 바퀴 켬): 그 다리 `CLEAN_LINE_DEFERRED` 1, 물러남(`CLEAN_EDGE_BACK`), 다시 막히면 `retry failed, gives up this lap`, 그 다리에 `CLEAN_OBSTACLE` 2개를 넘지 않음.
7. 점 없는 알림 수는 판정에서 빼고 따로 적는다(헤드리스는 가짜 로봇 한계로 0~5). Gazebo에서 0이 아니면 그 알림의 진행점 0(줄 전체가 남음) 여부를 함께 적는다.

## 4. 다시 돌리는 명령 (WSL)

```bash
S=/mnt/c/Users/pjw/ros2camp/wt/w5-fleet/results/2026-12-05/cleaner_static_v2/scripts
python3 $S/h1_runs.py <main 작업 폴더> main.jsonl --jobs 4
python3 $S/h1_runs.py /mnt/c/Users/pjw/ros2camp/wt/w5-fleet branch.jsonl --jobs 4
python3 $S/h1_compare.py main.jsonl branch.jsonl
python3 $S/headless_v2.py /mnt/c/Users/pjw/ros2camp/wt/w5-fleet v2_runs.json   # 100판, 4 프로세스, 약 20 s
python3 $S/table.py v2_runs.json
```
