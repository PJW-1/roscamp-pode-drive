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

### 2.1 판 전에 더한 것 (사용자 결정 12-11 19시, 이 문서를 판 전에 다시 커밋)

출처: 팀원 회피 코드 `sensor_fusion_space_avoid` v5.6.3. 가져온 것은 아이디어뿐이다(`path_metrics`: 직사각형 몸과 점의 부호 있는 거리를 2° 간격으로 쓸며 잼, `rotation_clear` · `checked_candidate`: 각을 흔들어 다시 잼, `rotation_failed` · `failed_turns` · `failed_paths`: 실패한 움직임 기억, `[LOOP DETECTED]`: 같은 자세가 기록에 2번 이상이면 맴돎). 코드는 복사하지 않았다.

5. 직사각형 몸 쓸기 검사(`rotate_guard_swept`, 기본 끔). 기존 회전 검사(발자국 방향별 도달 거리 + `rotate_guard_margin_m` 0.005, 회전 양 끝 0.15 rad 넓힘)는 그대로 두고 그 위에 더한다. 두 검사가 모두 통과해야 돈다.
   - 대상: 기존 검사가 보는 모든 제자리 회전 질의. 보낼 경로의 회전 자리(R1 ~ R3, R5 ~ R7), 출발 자리 한 바퀴(R4), 옮길 자리 찾기, 꺾는 점의 AIM, 끝 TURN, AIM · TURN 동안의 남은 회전 감시가 모두 `_sweep("turn" | "disc")` 한 곳을 지나므로 그 자리에서 더한다.
   - 몸: 길이 0.12 × 폭 0.112 m 직사각형(`rotate_guard_body_length_m` · `rotate_guard_body_width_m`). 회전 중심은 `base_footprint`(발자국 `FOOTPRINT`와 같은 기준)이고, 직사각형 가운데를 발자국 x 범위(−0.076 ~ 0.040)의 가운데 x = −0.018에 둔다(`rotate_guard_body_x_m`). 그래서 직사각형은 x −0.078 ~ 0.042, y ±0.056이고 발자국을 모두 품는다. 저장소에서 찾은 근거는 `FOOTPRINT`(params.py)와 같은 크기 상자를 Pode 대역으로 쓴 `docs/mppi_light_2026-11-27/gz_demo.yaml`(0.12 × 0.112)이다. URDF(`pinky_description`)의 몸은 메시라 직접 맞추지 못했다 [추측: 발자국과 같은 자리].
   - 각: 짧은 쪽으로 도는 회전을 도는 방향 기준 −2°부터 목표각 +2°까지(`rotate_guard_swept_jitter_rad` 2°), 양 끝 포함 2° 이하 간격(`rotate_guard_swept_step_rad` 2°)으로 나눈 모든 자세를 본다. 한 바퀴(R4)는 0 ~ 360°를 같은 간격으로 본다.
   - 거리: 같은 로컬 costmap의 LETHAL 칸(기존 검사와 같은 칸 · 같은 좌표 변환)을 꽉 찬 정사각형으로 보고, 각 자세의 직사각형과 그 칸 사이 부호 있는 거리(두 사각형 꼭짓점-도형 거리의 최솟값, 겹치면 음수)가 `rotate_guard_swept_clear_m` 0.03 m 미만이면 걸림. 0.03은 라이다 근거리 실측에서 1 cm 틈이 2.9 cm로 읽힌 것에서 왔다.
   - 기존 검사가 통과했는데 새 검사가 막으면 `ROTATE_GUARD kind=swept site=.. leg=.. ... was=<원래 까닭>`을 남긴다. 그 때문에 서서 BLOCKED이면 멈춤 까닭은 `why=swept`다(AIM · TURN 앞 검사, 도는 동안 감시, 자리 없음). 자리 없음은 새 검사를 빼고 다시 찾아 자리가 있을 때만 `why=swept`, 아니면 전처럼 `why=no_spot`이다.
   - 표본 사이(Codex 검토 반영): 이웃 표본 간격이 Δ(≤ 2°)이면 표본 사이 어느 각도 가까운 표본에서 Δ/2 안이고, 그만큼 돌 때 몸의 모든 점은 2·r·sin(Δ/4)(r = 가장 먼 꼭짓점 반경 0.096 m, Δ = 2°이면 약 1.7 mm) 이하로 움직인다. 이 상한을 문턱에 더해, 표본에서 잰 거리 ≥ 0.03 m + 상한일 때만 통과한다. 그래서 표본 사이까지 회전 전체에서 3 cm다. R4 한 바퀴도 같다. 촘촘한 각(표본 사이 200등분)으로 잰 최소 거리가 표본 최소 거리 − 상한 이상인지 시험으로 확인했다(`test_between_samples_the_gap_never_drops_below_the_sampled_gap_minus_the_slack`).
6. 실패한 옮기기 기억(`rotate_guard_fix_memory`, 기본 끔). 다리마다 비운다(기억은 다리 기록 `Move` · `NavGoal`에 있다). 다리마다 옮기기 3번 상한은 그대로다.
   - 같은 자세: 자리 ±0.025 m(`rotate_guard_memory_xy_m`)이고 방향 ±10°(`rotate_guard_memory_yaw_rad`).
   - "같은 시도"는 옮겨 갈 자세로 본다. 옮길 자리를 고르면 [시작 자세, 옮겨 갈 자세(자리 + 그 자리에서 돌기 시작할 방향: 출발 자리 옮기기는 몸 방향, 앞 자리 옮기기는 들어오는 방향)]를 적는다. 그 옮기기가 서서 BLOCKED로 끝나면(GO · AIM · TURN 실패, 막힘, 시간 초과, `aim_unsettled`, `far_from_target` 등) 실패로 친다. 옮기기는 끝났지만 그 뒤 같은 다리에서 그 시작 자세로 되돌아와 다시 옮기기를 계획하면 그 옮기기도 실패로 친다. 옮길 자리를 찾을 때 실패한 옮겨 갈 자세와 같은 후보는 건너뛴다(시작 자세가 달라도 건너뛴다). 건너뛴 후보가 그 자체로는 돌 수 있는 자리였으면 `kind=memory_skip`을 찾기 한 번에 한 줄 남긴다.
   - 맴돎(Codex 검토 · 재검토 반영): 옮기기의 첫 경로(AIM 회전이든 GO든 TURN이든)를 실제로 보내는 바로 그때만 그 옮기기의 시작 자세(옮길 자리를 정한 멈춘 자세)를 방문으로 기록하고, 그때 같은 앞선 방문이 2개 이상이면(같은 자리에서 이미 두 번 옮김) 보내지 않고 서서 BLOCKED(`why=loop`). 경로를 보내지 못하고 끝난 옮기기(AIM 앞 회전 검사 막힘, 서서 다시 보니 그대로 돌 수 있음)는 방문이 아니다(실패한 옮겨 갈 자세로는 기억한다). 서서 BLOCKED로 기다리다 다시 보내는 것도 실제 옮기기라 기록한다.
   - 맴돎으로 선 다리는 그 다리가 끝날 때까지 새 옮기기를 보내지 않는다(`max_fixes`를 넘은 다리와 같은 취급: 새 막힘은 바로 서서 BLOCKED `why=loop`, 서서 다시 볼 때 지금 자리에서 그대로 돌 수 있으면 옮기지 않고 이어 감).
7. 기록만 하는 셈 둘(판정에 넣지 않음). 두 새 동작 가운데 하나라도 켜지면 pode_fsm이 다음 줄을 남기고, `rs_judge.py`가 판마다 `rotate_guard`에 적는다(칸 요약에도 합).
   - 옮기기 되풀이 수: 옮기기를 하나 셀 때마다 `ROTATE_GUARD kind=fix_n site=.. leg=.. n=<그 다리 옮기기 수>` → `fix_n_by_leg`([로봇, 다리, 수]), `fix_n_max`. 기억 때문에 건너뛴 시도 `kind=memory_skip` → `memory_skip`.
   - 새 검사 때문에 막힌 수: `kind=swept` → `swept`. 멈춘 까닭별 수(`why=`) → `why`.
   - 판정 결과는 이 줄들이 있든 없든 같다(시험 `test_record_only_counts_do_not_change_the_verdict`).

낮추거나 느슨하게 한 것은 없다. 기존 회전 검사 · 여유(0.005) · 넓힘 각(0.15) · 옮기기 상한(3) · `rotate_guard_aim_rad`(0.12) · 판정 문턱은 그대로다. 두 새 동작은 더 엄하게 보는 쪽이다(더 자주 서서 BLOCKED가 될 수 있어 R3 거짓 BLOCKED · R4 끝남에는 불리할 수 있다). 꺼져 있으면 지금 동작과 명령 · 로그가 한 글자도 다르지 않다(시험 `test_off_by_default_and_off_is_the_same_as_before_whatever_the_numbers`: 기본값과 "끔 + 새 수치를 모두 다른 값"이 같은 명령열).

새 동작은 모두 회전 안전(`rotate_guard`, 기본 끔) 안에 있다. 시험 칸에서만 켠다.

## 3. 빌드와 칸

- 빌드 `new1211`: 이 문서 커밋(f76e43177)과 그 뒤 검토 반영 커밋(fbef0cfa3, 판정 기준은 바꾸지 않음)을 담은 브랜치 끝 커밋의 코드. 판 전에 이 문단을 고쳤고, 판을 돈 커밋은 `run_meta.txt` · `QUEUE_DONE`에 남는다. `run_round3.sh <커밋>`이 무거운 작업 잠금(`flock ~/ros2camp/.heavy_run.lock`) 안에서 `~/gg_build/rs1210/new1211`에 빌드하고 칸을 차례로 돈다. 판 폴더는 `~/gz_runs/rs1211/`다. 판 도구는 `../../2026-12-10/rotate_safe_gz/scripts/`(이 문서와 같은 커밋)를 쓴다.
- 칸(장면 · 카트 · 덮어쓰기는 2회차와 같다. 청소 new 값):

| 차례 | 칸 | 장면 | 판 수 |
|---|---|---|---|
| 1 | `cartq_new` | 청소 혼자, 카트 (1.413, 0.638) | 5 |
| 2 | `cartw_new` | 청소 혼자, 카트 (0.375, 0.4875) 서쪽 홀 가운데 | 5 |
| 3 | `cartn_new` | 청소 혼자, 카트 (0.86, 0.1375) 남쪽 진열대(서)와 0.1765 m 틈 | 5 |

- 청소 new: 관제 `clean_box_skip=true clean_box_nav=true clean_box_retry=true clean_box_stuck_max=3 clean_box_nav_quit=true`, launch `cleaner_ahead_stop:=true cleaner_ahead_footprint:=true`, pode_fsm `fsm_set:="rotate_guard=true ahead_all_legs=true rotate_guard_swept=true rotate_guard_fix_memory=true"`(뒤의 둘은 2.1절, 12-11 19시에 더함). 그 밖 pode_fsm 값은 기본값(위 2절의 `rotate_guard_aim_rad` 0.12, 2.1절의 0.03 m · 2° · 0.12 × 0.112 m · x −0.018 · ±0.025 m · ±10° 포함)이다.
- 빌드 커밋은 2.1절을 담은 커밋 이후여야 한다(그 전 빌드에는 두 파라미터가 선언돼 있지 않다).
- 운반 칸(`tfix` · `tnav`)과 lap 칸은 돌지 않는다.
- bag 토픽(로봇마다): `state`, `sim/truth`, `cmd_vel`, `odom`, `plan`, 그리고 새로 `rotate_guard/path`, `local_costmap/costmap`, `global_costmap/costmap`. 그 밖 `/central/events`.

## 4. 판정과 칸 합격

- 판 하나의 판정은 1회차 `criteria.md` 4절과 같다(V, R1 ~ R5, `rs_judge.py`, 문턱 숫자 그대로). 다른 것은 카트 놓인 시각 규칙 하나(2절 4)다.
- 칸 합격도 1회차 5절과 같다: 유효 판이 3개 이상이고 모두 합격. 같은 항목이 두 판 깨져 일찍 멈춘 칸은 불합격이다. 유효 판이 3개 미만이면 "판정 못 함"이다.
- 멈춤 · 무효 규칙은 1회차 6절 · 2회차 5절과 같다(무효 판은 두 번까지 다시, 칸의 무효 판이 3개 이상이면 큐 멈춤, `STOP_<칸>` 일찍 멈춤, 칸 하나가 막혀도 큐는 다음 칸을 돈다).
- 적기만 하는 것은 1회차 7절과 같고, 다음을 더 적는다.
  - `kind=path` 줄 수(`phase=`별): AIM 수, GO 조각 수, TURN 수. 2회차에서 적지 못한 AIM 수를 이번에는 센다.
  - `kind=no_spot ... why=max_fixes` 수와 다리별 옮기기 수(`kind=blocked` 줄을 다리별로).
  - 2.1절 7의 셈: 다리별 옮기기 수(`fix_n_by_leg` · `fix_n_max`), 기억 때문에 건너뛴 시도(`memory_skip`), 새 검사만 막은 수(`swept`), 멈춘 까닭별 수(`why`: `swept` · `loop` 포함).
  - 접촉 판이 나오면 그때의 `/<로봇>/rotate_guard/path`(보낸 길)와 `cmd_vel`을 시뮬 시각으로 맞춰 본다. GO 조각 안에서 제자리 회전 없이 방향이 바뀌었는지가 2회차 원인 [추측]을 가르는 기준이다.

## 5. 이 회차에서 판 뒤 할 일

- 결과는 `results/2026-12-11/rotate_safe_gz/README.md`에 적는다. 판 원자료는 WSL `~/gz_runs/rs1211/`에 두고, 판정 기록(`analysis_*.jsonl`, `judge_*.txt`)과 그림만 저장소에 넣는다.
- 같은 칸이 같은 종류로 두 번 깨지면 더 고치지 않고 멈춰 보고한다.
