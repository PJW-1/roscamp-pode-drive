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

## 5. 어색한 장면 메모

판 중에 눈으로 본 어색한 장면을 시각(벽시계)과 로봇 이름으로 적는다. 판 뒤 관제 기록 · 로봇 로그와 맞춰 본다.

| 판 | 벽시계 | 로봇 | 장면 | 판 뒤 맞춘 기록 |
|---|---|---|---|---|
| | | | | |

### 5.1 "MOVING인데 안 움직임"

- 장면: 관제 화면이나 `state`는 `MOVING`(목표 있음)인데 로봇이 제자리에 서 있다. 바퀴도 돌지 않는다.
- 2026-12-03 Gazebo 기준 판 run_5에서 한 번 났다. 청소 로봇이 비킬 목표를 받고 14.6 s 동안 `cmd_vel`을 내지 않았고, 다음 목표가 오자 움직였다(`docs/report_2026-12-03_gz_run5_cause.md` 2절). 취소 직후 보낸 새 `FollowPath`가 Nav2 대기 칸에 남는 명령 유실로 보고, 고치는 일은 6주차에 한다(`docs/design_followpath_cancel_race_2026-12-03.md`).
- 보면 적는다: 벽시계, 로봇, 선 자리, 몇 초 서 있었는지, 다음 목표가 왔을 때 움직였는지.
- 판 뒤 관제 기록에서 같은 때의 사건을 찾는다. 5 s 뒤 `NO_START`, 12 s 뒤 `GOAL_STALLED` · `GOAL_RETRY`가 나온다.

  ```bash
  grep -n -E '"code": "(NO_START|GOAL_STALLED|GOAL_RETRY)"' fleet_<TAG>.jsonl
  ```

- 판 뒤 로봇마다 Nav2 로그에서 명령 유실 흔적을 찾는다. 로봇 Nav2 로그 수준은 기본 `warn`이지만, 이 줄은 ERROR라서 남는다. `start.sh`의 기록은 `~/nav2fleet_real/logs/launch_*.log`에 있다.

  ```bash
  # 로봇에서(판마다 새 launch_*.log가 생긴다)
  grep -H -n "Forgot to handle a preemption" ~/nav2fleet_real/logs/launch_*.log
  # PC에서 세 대를 한 번에(<pode1 주소> 등은 그날 라우터 주소)
  for h in <pode1 주소> <pode2 주소> <pode3 주소>; do echo "== $h"; ssh pinky@$h 'grep -H -n "Forgot to handle a preemption" ~/nav2fleet_real/logs/launch_*.log'; done
  ```

  - 찾은 줄의 시각(괄호 안 유닉스 초)이 관제 기록의 `NO_START` · `GOAL_STALLED` 몇 s 뒤, 다음 이동 명령 때인지 본다. 그렇다면 같은 명령 유실이다.
  - 줄이 없다고 명령 유실이 아니라고 할 수는 없다. 이 줄은 대기 칸에 goal이 남은 순간이 아니라, 그 뒤 새 goal이 와서 대기 칸을 정리할 때 찍힌다. 그 로봇에게 다음 이동 명령이 가지 않은 채 판이 끝났으면 명령 유실이어도 줄이 없다.
  - 그래서 줄이 없으면 로봇 bag에서 그 동안 `cmd_vel`이 나왔는지 함께 본다. `MOVING`인데 `cmd_vel`이 하나도 없었으면 명령 유실일 수 있다. `cmd_vel`이 나오는데 안 움직였으면 다른 원인(costmap, 막힘, 위치 추정)으로 보고 `scan` · `amcl_pose`를 본다.
  - 지금 로봇 bag(`tools/real_pode/bag_record.sh`)에는 `cmd_vel` · `state`가 들어 있다.

