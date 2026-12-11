# 회전 안전 3회차 (2026-12-11, 집 PC)

- 판 전 기준: `criteria_round3.md`(판 전 커밋). 판 스크립트: `run_round3.sh <빌드 커밋>`(WSL 안에서, 판 폴더 `~/gz_runs/rs1211`, 기록 `run_all.log`). 판 도구는 `../../2026-12-10/rotate_safe_gz/scripts/`.
- 이번 고침(사용자 결정 12-11): 옮기는 GO 길을 꺾는 점마다 끊어 제자리 돌기 → 곧은 조각으로 보냄, 옮기기 경로를 `/<로봇>/rotate_guard/path`로 bag에 기록, global · local costmap도 bag에 기록, 다리마다 옮기기 3번(`rotate_guard_max_fixes`), 넘으면 BLOCKED(`why=max_fixes`), 판정 도구 카트 놓인 시각 `first_model`. 운반 칸(tfix · tnav)은 이 큐에 없다. 자세한 것은 `criteria_round3.md` 2절과 `docs/rotate_safe_design_2026-12-10.md` 18절.
- 느슨해진 것(결정 3을 읽은 방식): 옮기기를 시작할 때 접은 복구의 시도 횟수를 돌려준다. 한 다리의 복구 시도가 예전보다 많을 수 있으나 옮기기 3번이 상한이다(Codex 앞선 지적 P1도 이것으로 풂). 엄해진 것: `rotate_guard_aim_rad` 0.20 → 0.12, `aim_unsettled` · `max_fixes` 멈춤.
- 확인(12-11, 브랜치 끝 `1c04cbd1d`): pode_fsm 836 passed · 6 skipped, 판 도구 153 passed(WSL). Codex 검토 한 번과 고친 뒤 재검토 두 번, 마지막 고침(AIM 수를 조각마다 다시 셈, 한 줄)은 직접 확인.
- 판 전에 더한 것(사용자 결정 12-11 19시, 출처: 팀원 회피 코드 `sensor_fusion_space_avoid` v5.6.3의 아이디어 `path_metrics` · `rotation_clear` · `checked_candidate` · `failed_turns` · `failed_paths` · `[LOOP DETECTED]`, 코드 복사 없음). 둘 다 기본 끔이고 `run_round3.sh`의 `CLEAN_FSM`에서만 켠다. 자세한 것은 `criteria_round3.md` 2.1절과 설계 19절.
  - 직사각형 몸 쓸기 검사(`rotate_guard_swept`): 모든 제자리 회전에서 기존 검사에 더해, 도는 방향 기준 −2° ~ 목표 +2°를 2° 이하 간격으로 0.12 × 0.112 m 직사각형(가운데 x −0.018, 회전 중심 `base_footprint`)과 LETHAL 칸 사이 부호 있는 거리 ≥ 0.03 m를 요구한다. 새 검사 때문에 서면 `why=swept`.
  - 실패한 옮기기 기억(`rotate_guard_fix_memory`): 실패한 옮겨 갈 자세(±0.025 m, ±10°)는 다시 고르지 않고, 같은 자리에서 이미 두 번 옮겼는데 또 옮기려 하면 `why=loop`로 BLOCKED(그 다리는 더 옮기지 않음). 다리마다 비움. 옮기기 3번 상한은 그대로.
  - 기록만(판정에 넣지 않음): `kind=fix_n`(다리별 옮기기 수) · `kind=memory_skip` · `kind=swept` 줄, `rs_judge.py`의 `rotate_guard.fix_n_by_leg` · `fix_n_max` · `memory_skip` · `swept` · `why`.
  - 느슨해진 것 없음. 꺼져 있으면 명령 · 로그가 전과 같다(시험으로 확인).
  - 확인(12-11 밤, WSL, 도메인 37): 새 시험은 고치기 전 코드에서 실패(pode_fsm은 import 오류, 판 도구 2개는 KeyError). 고친 뒤 pode_fsm 851 passed · 6 skipped, 판 도구 155 passed.
  - Codex 검토(665af22bb..8d441f96d) 확정 지적 셋 고침(엄해지는 쪽만): (1) 표본 사이 오차 상한 2·r·sin(Δ/4)(약 1.7 mm)을 문턱에 더해 회전 전체에서 3 cm. (2) `why=loop`로 선 다리는 끝날 때까지 더 옮기지 않음(`max_fixes`와 같은 취급). (3) 맴돎 기록은 실제로 옮기기를 시작할 때만(옮기지 않고 풀린 막힘은 세지 않음). 재검토(8d441f96d..f32e52ed9) 지적 하나 고침: 방문 기록과 맴돎 판정을 옮기기의 첫 경로(AIM · GO · TURN)를 실제로 보내는 자리로 옮김(AIM 앞에서 막혀 보내지 못한 옮기기는 방문이 아님).

## 지금 상태(12-11 03:41)

**Gazebo 판(cartq · cartw · cartn 각 5판, 잠금 순서 6번)은 돌지 않았다.** 집 PC Gazebo 잠금 순서(사용자 12-11)는 "좁은 틈 costmap이 main에 들어가기 전에는 Gazebo 판을 시작하지 않는다"이다. 창 3의 좁은 틈 costmap 회귀(잠금 1번)가 12-11 03:37에 H4 셋째 판의 판 전 항목 "pode_fsm 죽음 0"으로 불합격 처리되어(실행기가 판을 끝낼 때 보낸 SIGINT로 끝 코드 −2가 남은 것으로 보이나 판 전 기준대로 불합격) main에 병합되지 않았다. 그래서 이 판은 사용자 결정 전까지 돌지 않는다.

돌릴 때: costmap이 main에 들어가면 그 main을 이 브랜치에 merge하고 push한 뒤, WSL에서 이 작업 트리 루트로 가서(`cd /mnt/c/Users/pjw/ros2camp/wt/rotsafe-1210`) `bash results/2026-12-11/rotate_safe_gz/run_round3.sh <merge 뒤 커밋>`. 스크립트 자체는 이 작업 트리에 있고, 빌드할 커밋은 `/mnt/c/Users/pjw/ros2camp/pode-drive`(WSL git이 읽을 수 있는 본 저장소)에서 찾으므로 Windows worktree 문제는 없다.

## 3회차 판 결과(12-11 22:16 ~ 22:48, 칸 1, 도메인 74) — 같은 실패 두 번으로 멈춤

- 빌드: `8ea8c7d27`(costmap 병합 `665af22bb` 위, 좁은 틈 costmap `feat/narrow-gap-costmap-2026-12-11` 0daa81e52 = main `64e16a2cf`와 코드 같음).
  미리 빌드 `~/gg_build/rs1210/new1211`(칸 2, 21:01 ~ 21:06, 22개 패키지). 판 스크립트 `run_round3.sh 8ea8c7d27`, 22:16:02 시작.
- 돈 판: `cartq_new_1`(22:16:06 ~ 22:32), `cartq_new_2`(22:32:13 ~ 22:48:51). RTF 0.9988 · 0.9998, 무효 0. cartw · cartn은 돌지 않았다.
- 멈춘 까닭: `cartq_new`가 같은 항목(R3 · R4) 두 판 실패로 칸 규칙대로 일찍 멈췄다(`runs3/STOP_cartq_new`). 이어 큐 전체도 멈췄다
  (`runs3/STOP_ALL`). 판 전 기준(`criteria_round3.md` 67행)은 "칸 하나가 막혀도 큐는 다음 칸을 돈다"이지만, 사용자 규칙(12-11 19시 ·
  22:00 "같은 실패가 두 번 나면 그 일은 멈추고 보고")을 앞세웠다. cartw · cartn은 카트 자리만 다르고 청소 출발 자리는 같아
  (`scripts/scenes.py` 149 · 153 · 158행) 같은 맴돎을 되풀이할 것으로 보았다 [추측]. 판은 끊지 않았다(2판째가 끝난 뒤 큐가 멈춤).

| 판 | 판정 | 끝난 까닭 | R1 최소 틈 | BLOCKED(카트 앞 · 거짓) | 덮은 비율(참) | `why=swept` | `fix_n_max` | `memory_skip` |
|---|---|---|---|---|---|---|---|---|
| `cartq_new_1` | 불합격(R3 · R4) | `limit`(900 s) | 51.2 mm | 196(3 · 193) | 0.778 | 196 | 5 | 0 |
| `cartq_new_2` | 불합격(R3 · R4) | `limit`(900 s) | 50.0 mm | 99(3 · 96) | 0.718 | 50 | 6 | 1 |

- 두 판 합계(`runs3/judge_cartq_new.txt` summary): `ROTATE_GUARD` blocked 271 · swept 514 · fix_n 730 · shift 25 · path 31 · done 43 ·
  no_spot 257 · memory_skip 1 · no_plan 47. 멈춘 까닭(`why=`): 1판 swept 196 · max_fixes 2 · no_spot 1, 2판 swept 50 · max_fixes 7 · go_blocked 1.
  닿음 0(R1 합격), 끼임 0(R5 합격), 카트 앞 BLOCKED 있음(R2 합격).
- [확정, 기록] 무엇이 일어났나: 청소 로봇 pode3가 한 바퀴 출발 다리 `clean_start`의 출발 자리(R4 = nav_start)에서 맴돌았다.
  1판은 (1.229, 0.268) 한 자리에서 `ROTATE_GUARD` 줄 776개, 2판은 (1.228, 0.245 ~ 0.253)에서 같은 꼴(`runs3/cartq_new_*/rotate_guard_lines.txt`).
  한 차례의 꼴: `kind=blocked site=R4 leg=clean_start ... to=disc hit=(1.213,0.376)` → `kind=swept ... was=blocked` → `fix_n n=1` →
  `kind=swept ... hit=none was=no_spot` → `kind=no_spot why=swept` → `fix_n n=2` · `n=3` → 서서 BLOCKED → 관제가 같은 다리를 다시
  보냄 → 같은 꼴(약 4.2 s마다, 1판은 `launch.log` 시각으로 22:18:24 ~ 22:31:56, 판 끝까지). 한 바퀴를 마치지 못해 900 s 상한으로 끝났다(R4). 이 BLOCKED는 카트 앞이
  아니라 R3 거짓 BLOCKED로 셌다.
- [확정, 코드 · 셈] 왜 막혔나: Nav2 goal을 보낼 때마다 출발 자리에서 한 바퀴 검사(R4 = nav_start)를 하고(`rotate_guard.py` 272 ~ 284행),
  쓸기 검사도 이때 한 바퀴 전체(`rect_disc`)를 본다(`pode/pode_fsm/pode_fsm/rotate_guard.py` 131 ~ 141행). 몸 직사각형 0.12 × 0.112 m, 가운데 x −0.018(params 69 ~ 71행)에서 회전 중심부터
  가장 먼 모서리까지 √(0.078² + 0.056²) ≈ 0.096 m, 여유 0.03 m(params 66행)를 더하면 0.126 m다. 막은 칸 (1.213, 0.376)은 중심에서
  0.109 m라 이 안에 든다. 같은 셈으로 모서리와 그 칸 사이는 약 1.3 cm다(칸 크기 · 위치 추정 오차는 빼지 않음).
- [추측] 옮겨 갈 자리도 쓸기 검사 때문에 없었다(`no_spot why=swept`: 쓸기 검사를 빼면 자리가 있었다는 뜻, 판 전 기준 2.1절 5).
  자리를 찾는 범위 안에서 한 바퀴 전체를 3 cm 여유로 돌 수 있는 자리가 없었던 것으로 본다.
- [확정, 기록] 관제는 같은 다리를 계속 다시 보냈다(1판 거짓 BLOCKED 193번). 옮기기 기억(`why=loop`)은 경로를 보낸 옮기기만 방문으로
  세므로(판 전 기준 2.1절 6) 경로 없이 선 이 맴돎은 막지 못했다.
- 2.1절 7의 셈(기록만): 다리별 옮기기 수 최대 5 · 6(`fix_n`은 서서 다시 보기를 포함한 모든 옮기기 차례를 센다, `rotate_guard.py` 310행).
  6이 상한 3보다 큰 까닭(상한을 넘은 차례도 한 줄씩 남는 것으로 보임)은 확인하지 않았다 [추측].
- 2회차와 다른 점: 2회차 `cartq_new`는 5판 모두 `laps_end`로 끝났고 불합격 까닭은 닿음 1판(−1.6 mm)과 R3 1판(판정 도구 문제,
  `../../2026-12-10/rotate_safe_gz/README.md` 7.2절)이었다. 이번에는 닿음이 없어졌지만
  (최소 틈 50 mm 이상) 출발 자리에서 돌지 못해 한 바퀴를 못 돈다.

- 이 기록의 검토: Codex가 사용량 한도(00:15에 풀림)로 실패해 직접 검토했다(수치 · 코드 행 · 시각을 판 폴더와 코드에서 다시 확인, 고친 것 넷).

### 사용자 결정 거리(이 판으로 생긴 것)

1. 출발 자리(R4, 돌 방향 모름)의 쓸기 검사를 어떻게 할지: (가) 그대로(이 자리에서 못 돎) (나) 한 바퀴 전체 대신 다음 다리 방향까지
   짧은 쪽 회전만 보기(Nav2가 반대쪽으로 돌면 보지 않은 쪽을 쓸게 되므로 느슨해질 수 있음) (다) 여유 0.03 m를 R4에서만 줄이기(느슨해짐) (라) R4는 쓸기 검사를 빼기(느슨해짐).
2. 관제가 같은 청소 다리를 끝없이 다시 보내는 것: 같은 다리에서 `why=swept` BLOCKED가 몇 번 이어지면 그 다리를 건너뛸지.
3. 3회차를 다시 돌지(1 · 2를 정한 뒤 cartq · cartw · cartn 각 5판, 잠금 순서는 사용자가 정함).

## 12-12 02:40 사용자 결정 반영 (판 없음)

1. 출발 자리(R4) 쓸기 검사: **(가) 그대로.** 쓸기 검사를 느슨하게 하는 (나) · (다) · (라)는 하지 않는다. 바꾼 검사 값 없음.
2. 같은 청소 다리 다시 보내기: **고침(기본 꺼짐, 3회차 칸에서만 켬).** 관제 `clean_swept_skip_after`(기본 0, `run_round3.sh`의 `FLEET`만 3).
   - 같은 청소 다리에서 쓸기 검사 BLOCKED가 3번 이어지면 그 다리를 건너뛰고 다음 다리로 간다. 사건 `CLEAN_LEG_SKIP`에 다리와 횟수를 남긴다.
   - 건너뛰는 다리는 같은 다리를 다시 보내는 나가기(`out`)와 집으로 가는 Nav2 다리(`back_nav`)뿐이다. 3회차의 맴돎은 `back_nav`(목표 `clean_start`)였다.
     당시 기록(`~/gz_runs/rs1211/cartq_new_1/fleet_record.jsonl`)에 `back_nav to clean_start`를 보낸 `CLEAN_SENT`가 남아 있고, 앞 절의
     "한 바퀴 출발 다리"는 목표 이름(`clean_start`)을 그렇게 부른 것이다.
   - 쓸기 검사 멈춤인지는 로봇이 `RobotState.detail`의 `ROTATE_SWEPT leg=<다리>`로 알린다. 계약은 바꾸지 않았다: detail은 이미 명령 유실 사유 글을 싣는 칸이다.
   - 자세한 동작은 `criteria_round3.md` 2.2절에 적었다.
   - 시험을 먼저 썼고, 고치기 전에 실패하는 것을 보았다: 관제 `test_zone_clean_swept_skip.py` · `test_params_validate.py`, 로봇 `test_rotate_guard_swept.py` 4개.
   - 구현 뒤 자체 점검에서 찾은 결함: 관제 노드가 ERROR가 아닌 보고의 detail을 버려(`adapters.robot_error_detail`) 실제 노드에서는 건너뛰기가 켜질 수 없었다.
     노드 배선 시험 · 어댑터 시험을 먼저 써서 2개 실패를 본 뒤 `adapters.robot_report_detail`로 고쳤다(BLOCKED 등은 `ROTATE_SWEPT`로 시작하는 글만 넘김).
   - Codex 검토(12-12 03:41)에서 나온 결함 셋을 시험부터 써서 고쳤다: 로봇 쓸기 사유 글이 살아 있는 명령 유실 사유 글을 덮어씀,
     막힘이 풀린 뒤에도 쓸기 사유 글이 3 s 남아 다른 까닭의 다음 막힘이 쓸기 검사 멈춤으로 셈될 수 있음, goal 실패 · 거절이 끼어도
     이어진 수가 남음. 노드가 상태 기계 한 걸음마다(`_run` 끝, 재검토 2회차 지적으로 발행 때에서 옮김) BLOCKED가 아니면 쓸기 사유 글을 지우는 한 줄(`swept_while_blocked`)은 순수 함수 시험만 있고 ROS 노드 시험은 없다.
   - 경계 시험 `test_fms_boundary.py`의 교통 쪽 허용 어휘(`TRAFFIC_VOCABULARY`)에 `ROTATE_SWEPT`를 더했다. 청소 코드가 사유 글을 `common/commands.py`에서
     가져오기 때문이다. 허용 목록을 넓힌 것이고 주문 쪽 이름은 여전히 막힌다.
   - 시험(WSL, 12-12): 관제 fleet_core 2405 passed · 5 xfailed(경계 시험 1개 실패를 고친 뒤 그 파일 포함 4파일 534 passed), fleet_manager 414 passed,
     로봇 pode_fsm 860 passed · 6 skipped(원래 건너뛰던 lane-map 시험).
3. 3회차 다시 돌기: **월요일 전에는 돌지 않는다. 월요일 실물에 3회차를 넣지 않는다.**
   - 이 브랜치(`feat/rotate-safe-2026-12-10`)는 main에도 배포 묶음에도 들어가지 않는다.
4. 디벨롭 때 볼 안(설계 메모만): `design_turn_direction_2026-12-12.md`. 회전 방향을 우리가 정해 Nav2가 반대쪽으로 돌 수 없게 하고, 그 방향만 쓸기 검사하는 안이다.
