# 실물 "운반 + 청소" 시험 체크리스트: 청소 로봇 집 가기 · STUCK 기록 (2026-12-03)

Gazebo main 기준 판(`docs/gz_cleaner_baseline_criteria_2026-12-03.md`)과 같은 값을 실물에서도 남긴다. 코드 기본값은 바꾸지 않는다.

## 1. 남길 값

| 값 | 어디서 | 지금 실물 기록으로 나오나 |
|---|---|---|
| 청소 로봇 `CLEAN_HOME` · `CLEAN_STUCK` 수와 까닭 문자열 | PC 관제 기록 `fleet_<TAG>.jsonl`의 `EventOut` | 나온다. 12-03 청소 혼자 판 기록(`results/2026-12-03/cleaner_solo/runs/fleet_1203_clean_r1.jsonl`)에 사건이 남고, `tools/replay.py`로 재생하면 기록과 같다 |
| 그 순간 운반 로봇의 실제 경로 띠 · 곧은 선 띠 길이, 받은 경로 길이 | 같은 관제 기록을 `results/2026-12-03/gz_cleaner_baseline/band_lengths.py`로 재생 | **지금은 안 나온다**(2절) |
| 운반 로봇 막힘 시작 수 | 관제 기록의 운반 로봇 막힘 사건(`BLOCKED`, `BLOCKED_WAIT`, `BLOCK_CONFIRMED`, `ZONE_MARKED_BLOCKED`), 같은 로봇의 앞 막힘 사건이 10 s 안에 없던 것 | 나온다(관제 기록) |

## 2. 경로 길이가 지금 안 나오는 까닭

- 관제가 운반 로봇 경로를 아는 길은 로봇이 보내는 `move_plan` 하나다. 관제 기록에는 그것이 `on_move_plan` 입력으로 남고, `band_lengths.py`는 그 입력이 있어야 실제 경로 띠를 그린다.
- 로봇이 `move_plan`을 보내는 코드(`pode_fsm` `move_plan_report`, 기본 켬)는 `2347527c`(12-02)에서 들어왔고, main에는 H4 병합(`8220a53f`)으로 들어갔다.
- 지금 로봇 코드는 그 앞판이다: pode1 main `3fa33596`(12-03 낮 배포), pode2 `b74b9911`(`docs/STATUS.md` "12-03 배포 상태"). 둘 다 `2347527c`를 담지 않는다(`git merge-base --is-ancestor`로 확인). 그래서 지금 실물 관제 기록에는 `on_move_plan`이 없다(12-03 판 기록에 0줄).
- 이 상태로 운반 + 청소를 돌리면 관제는 `clean_band_from_plan`이 켜져 있어도 받은 경로가 없어 띠를 곧은 선으로 그린다. 실제 경로 띠는 쓰이지 않지만, H4의 두 검사((가) 비키러 가는 끝 자리가 띠 안이면 포기, (나) 바뀐 길에서 다시 만남)는 그 곧은 선 띠로 계속 돈다(`docs/STATUS.md`, `0fe2d70a`).
- 로봇 쪽 bag(`tools/real_pode/bag_record.sh`)에는 `plan` · `plan_kept`가 남지만, 관제가 받은 경로가 아니므로 그 순간 관제가 쓴 띠 길이를 대신하지 못한다.

## 3. 더 해야 할 것 (기록만, 코드 기본값은 그대로)

1. **운반 로봇 둘(과 청소 로봇)을 H4 병합 `8220a53f` 이후 main 판으로 배포한다.** 그래야 `move_plan`이 관제 기록에 남는다. 배포는 사용자가 정한다.
2. 관제는 지금처럼 `record:=…/fleet_<TAG>.jsonl`로 기록을 남긴다(`pc.launch.py`의 `--record`).
3. 판 뒤 PC에서 확인한다:
   - `python3 tools/replay.py fleet_<TAG>.jsonl`이 `same as recorded`인지 본다.
   - `grep -c '"in": "on_move_plan"' fleet_<TAG>.jsonl`이 0보다 큰지 본다. 0이면 로봇이 경로를 보내지 않은 판이다.
   - `python3 results/2026-12-03/gz_cleaner_baseline/band_lengths.py fleet_<TAG>.jsonl --json bands_<TAG>.json`으로 사건별 길이를 낸다.
4. 로봇 bag에 `/<ns>/move_plan`을 더하면 관제 기록과 맞대 볼 수 있다(꼭 필요하지는 않다: 관제 기록에 같은 내용이 있다).

## 4. 판마다 적을 칸

| 판 | 로봇 코드(운반 · 청소) | `on_move_plan` 줄 수 | 재생 같음 | CLEAN_HOME | CLEAN_STUCK | 사건별 실제 경로 띠 · 곧은 선 띠 · 받은 경로 m | 운반 막힘 시작 |
|---|---|---|---|---|---|---|---|
| | | | | | | | |
