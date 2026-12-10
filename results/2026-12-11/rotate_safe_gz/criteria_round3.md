# 회전 안전 3회차 Gazebo 판 전 기준 (2026-12-11, 집 PC)

판을 돌리기 전에 이 문서를 커밋한다. 결과를 본 뒤에는 바꾸지 않는다. 1회차 기준(`../../2026-12-10/rotate_safe_gz/criteria.md`), 2회차 기준(`criteria_round2.md`)과 그 결과(`../../2026-12-10/rotate_safe_gz/README.md`)는 그대로 둔다. 12-10 판정도 다시 내지 않는다.

## 1. 왜 다시 도나

- 2회차 칸 ① `cartq_new`가 다시 불합격했다. `cartq_new_4`가 회전 안전의 옮기는 길(GO)에서 제자리로 돌지 않고 앞으로 가며 돌다 카트 남서 모서리에 −1.6 mm 닿았다(12-10 결과 3절). GO 길 첫 마디가 몸 방향과 약 0.2 rad 안이라 AIM(0.20 rad 문턱)이 켜지지 않았고, 바로 뒤 꺾임에서 호를 그렸다고 보았다 [추측: GO 길이 bag에 없었다].
- `cartn_new_3`에서 R5 옮기기가 한 다리에서 52번 되풀이됐다(12-10 결과 7.1절). 옮기기 횟수는 GO 길을 보낼 때만 셌기 때문이다. 이번 판 전에 단위 시험으로 같은 꼴(GO 없이 끝나는 옮기기)을 재현했다 [확정: `test_relocations_of_any_kind_are_capped_per_leg`, 고치기 전 실패].
- 사용자 결정(12-11): 아래 2절 1 ~ 4를 고치고, 청소 카트 칸 셋을 다시 돈다.

## 2. 이번 고침과 기록 (사용자 결정 12-11)

1. GO 길 기록과 고침(결정 1).
   - 기록: pode_fsm이 회전 안전 옮기기 경로(AIM · GO · TURN)를 보낼 때마다 같은 자세 목록을 `nav_msgs/Path`로 `/<로봇>/rotate_guard/path`(map 프레임)에 낸다. `rotate_guard`가 켜질 때만 만든다. 같은 때 launch.log에 `ROTATE_GUARD kind=path site=.. leg=.. phase=<aim|go|turn> seq=.. n=<자세 수> end=(x,y)`를 남긴다.
   - 고침: 앞 자리(R2 · R3 · R5 · R6) 옮기기의 GO 길을 꺾는 점마다 끊는다. 계획의 꼭짓점을 그대로 쓰고(전에는 0.05 m 간격으로 다시 뽑아 꺾는 점이 깎였다), 곧은 조각에서 0.01 m 안의 계획 점은 한 조각으로 친다. 조각마다 실제 자리에서 조각 끝까지의 방향이 몸 방향과 `rotate_guard_aim_rad`보다 크게 다르면 먼저 그 자리에서 회전 영역을 보고(걸리면 서서 BLOCKED, `why=aim_blocked`) 제자리로 돈다(AIM). 도는 동안 남은 회전 영역 감시, 곧은 조각을 가는 동안 몸 모양 길 감시는 전과 같다. 돈 뒤에는 선 실제 자리에서 조각 끝 방향을 다시 보고, 그 차이가 `max(rotate_guard_aim_rad, 목표 확인 yaw 0.12)`보다 크면 회전 영역을 보고 다시 돈다(검토 반영 fbef0cfa3). 한 조각에서 두 번 돌고도 안 맞으면 서서 BLOCKED(`why=aim_unsettled`)다(재검토 반영).
   - `rotate_guard_aim_rad` 기본값을 0.20에서 0.12(목표 확인 yaw)로 내렸다. 더 자주 돈다(검사를 줄이지 않는 쪽).
   - 시간 상한은 조각마다 전과 같은 식이다(AIM: 각 / 0.5 + 6 s, GO: 길이 / 0.03 + 8 s). 옮기기 전체 시간은 조각 수만큼 길어질 수 있다.
2. `tfix` 거짓 BLOCKED(결정 2): 고치지 않는다. 판 도구 bag에 `/<로봇>/local_costmap/costmap` · `/<로봇>/global_costmap/costmap`을 넣었다. 운반 칸(`tfix` · `tnav`)은 사용자 결정 전에는 돌지 않는다. 이번 큐(`run_round3.sh`)에 없다.
3. 옮기기 횟수(결정 3): 한 다리에서 옮기기는 종류와 상관없이 `rotate_guard_max_fixes`(3)번까지다. 옮기기를 시작할 때(`_begin_fix`) 하나씩 센다. 서서 BLOCKED로 기다리다 다시 옮길 자리를 찾는 것도 하나로 센다. 넘으면 그 자리에서 서서 BLOCKED(`kind=no_spot ... why=max_fixes`)를 알린다. 이미 다른 까닭으로 서 있다가 상한을 넘어도 `why=max_fixes` 줄을 한 번 남긴다(fbef0cfa3). 조각이 여럿인 GO는 옮기기 하나다. 옮기기를 시작하며 접은 복구(기다림 · 다시 주행 단계)의 시도 횟수는 돌려준다(Codex P1). 되풀이는 옮기기 횟수가 막는다.
4. 카트 놓인 시각(결정 4): 이번 판부터 `rs_judge.py`가 "놓기 시도 뒤 첫 모델 기록"을 놓인 시각으로 쓴다(`RS_PLACED=first_model`, `run_round3.sh`가 정함). 12-10 판정은 전 규칙(첫 `ok: true` 응답)대로 둔다. 판정 기록 `facts.cart.placed_rule`에 쓴 규칙이 남는다.

새 동작은 모두 회전 안전(`rotate_guard`, 기본 끔) 안에 있다. 시험 칸에서만 켠다.

## 3. 빌드와 칸

- 빌드 `new1211`: 이 문서 커밋(f76e43177)과 그 뒤 검토 반영 커밋(fbef0cfa3, 판정 기준은 바꾸지 않음)을 담은 브랜치 끝 커밋의 코드. 판 전에 이 문단을 고쳤고, 판을 돈 커밋은 `run_meta.txt` · `QUEUE_DONE`에 남는다. `run_round3.sh <커밋>`이 무거운 작업 잠금(`flock ~/ros2camp/.heavy_run.lock`) 안에서 `~/gg_build/rs1210/new1211`에 빌드하고 칸을 차례로 돈다. 판 폴더는 `~/gz_runs/rs1211/`다. 판 도구는 `../../2026-12-10/rotate_safe_gz/scripts/`(이 문서와 같은 커밋)를 쓴다.
- 칸(장면 · 카트 · 덮어쓰기는 2회차와 같다. 청소 new 값):

| 차례 | 칸 | 장면 | 판 수 |
|---|---|---|---|
| 1 | `cartq_new` | 청소 혼자, 카트 (1.413, 0.638) | 5 |
| 2 | `cartw_new` | 청소 혼자, 카트 (0.375, 0.4875) 서쪽 홀 가운데 | 5 |
| 3 | `cartn_new` | 청소 혼자, 카트 (0.86, 0.1375) 남쪽 진열대(서)와 0.1765 m 틈 | 5 |

- 청소 new: 관제 `clean_box_skip=true clean_box_nav=true clean_box_retry=true clean_box_stuck_max=3 clean_box_nav_quit=true`, launch `cleaner_ahead_stop:=true cleaner_ahead_footprint:=true`, pode_fsm `fsm_set:="rotate_guard=true ahead_all_legs=true"`. 그 밖 pode_fsm 값은 기본값(위 2절의 `rotate_guard_aim_rad` 0.12 포함)이다.
- 운반 칸(`tfix` · `tnav`)과 lap 칸은 돌지 않는다.
- bag 토픽(로봇마다): `state`, `sim/truth`, `cmd_vel`, `odom`, `plan`, 그리고 새로 `rotate_guard/path`, `local_costmap/costmap`, `global_costmap/costmap`. 그 밖 `/central/events`.

## 4. 판정과 칸 합격

- 판 하나의 판정은 1회차 `criteria.md` 4절과 같다(V, R1 ~ R5, `rs_judge.py`, 문턱 숫자 그대로). 다른 것은 카트 놓인 시각 규칙 하나(2절 4)다.
- 칸 합격도 1회차 5절과 같다: 유효 판이 3개 이상이고 모두 합격. 같은 항목이 두 판 깨져 일찍 멈춘 칸은 불합격이다. 유효 판이 3개 미만이면 "판정 못 함"이다.
- 멈춤 · 무효 규칙은 1회차 6절 · 2회차 5절과 같다(무효 판은 두 번까지 다시, 칸의 무효 판이 3개 이상이면 큐 멈춤, `STOP_<칸>` 일찍 멈춤, 칸 하나가 막혀도 큐는 다음 칸을 돈다).
- 적기만 하는 것은 1회차 7절과 같고, 다음을 더 적는다.
  - `kind=path` 줄 수(`phase=`별): AIM 수, GO 조각 수, TURN 수. 2회차에서 적지 못한 AIM 수를 이번에는 센다.
  - `kind=no_spot ... why=max_fixes` 수와 다리별 옮기기 수(`kind=blocked` 줄을 다리별로).
  - 접촉 판이 나오면 그때의 `/<로봇>/rotate_guard/path`(보낸 길)와 `cmd_vel`을 시뮬 시각으로 맞춰 본다. GO 조각 안에서 제자리 회전 없이 방향이 바뀌었는지가 2회차 원인 [추측]을 가르는 기준이다.

## 5. 이 회차에서 판 뒤 할 일

- 결과는 `results/2026-12-11/rotate_safe_gz/README.md`에 적는다. 판 원자료는 WSL `~/gz_runs/rs1211/`에 두고, 판정 기록(`analysis_*.jsonl`, `judge_*.txt`)과 그림만 저장소에 넣는다.
- 같은 칸이 같은 종류로 두 번 깨지면 더 고치지 않고 멈춰 보고한다.
