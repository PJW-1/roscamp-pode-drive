# 청소 로봇 정적 장애물 v3 재판: 판 전 계획 (Jira TT-75, G9 재판, 2026-12-07 오후, 학원 PC)

이 문서는 판을 하나도 돌리기 전에 커밋한다. 판을 본 뒤에는 판 목록 · 기준 · 판정 도구를 바꾸지 않는다.

## 1. 사용자 지시(12-07 오후, 원문)

- 다음 줄 · 다음 가장자리로 가는 이동 길에도 기억한 상자와의 몸 틈 검사를 넣는다.
- V8b 판정 도구가 로봇의 끼임 알림을 읽도록 고친다.
- V3 · V7 · V8b를 다시 판정하고, V1 · V2 · V5는 회귀 확인으로 1판씩 돈다.
- 기준은 브랜치에 이미 있는 판정 기준 그대로다(바꾸지 않음).

## 2. 기준

- 판정 기준: `docs/cleaner_static_v3_gz_criteria_2026-12-06.md`(기준 커밋 `4c239c78`) 그대로. 이 문서와 그 바탕 두 문서(12-05 기준 · 12-05 재판 기준)는 고치지 않는다.
- 판마다 판정은 `results/2026-12-06/cleaner_static_v3_gz/scripts/analyze.py`(아래 3절의 도구 커밋)로 낸다. 버린 판 규칙(실시간 비 < 0.9, 물체 자세 기록 없음 · 0.01 m 넘게 다름, V8b 끼임 없음 → 같은 이름으로 다시, 이름마다 두 번까지)은 기준 그대로다.
- 판 수만 사용자 지시대로 줄었다(4절). 판 수가 기준 2절(13판)과 다르므로 이번 결과는 "G9 합격"(기준 3절, 필수 13판 모두 합격)이 아니라 장면별 합 · 불로 적는다.

## 3. 판정 도구 고침(사용자 지시, 판 전 별도 커밋)

- 도구 커밋: `19accb90`(`fix(cleaner_static_v3_gz): V8b 판정 도구가 로봇 끼임 알림(CLEAN_NO_PROGRESS)도 읽게`).
- 바뀐 것: V8b 항목 `no_progress_within_5s`가 끼임 시작(`stuck_onset`, 정의 그대로)부터 아래 둘 중 **이른 것**까지를 잰다. 문턱 5 s(`NO_PROGRESS_WITHIN`)는 그대로.
  1. static_watch `no_progress` 참 표본(올라간 때) — 원래 도구가 보던 것.
  2. 로봇이 `NO_PROGRESS`로 goal을 끝내 관제가 낸 `CLEAN_NO_PROGRESS` 사건(pode3) — 새로 읽는 것. 새 사실 `clean_no_progress_after_onset`, `stuck_alert_after_onset`(둘 중 이른 것).
- **느슨해진 점:** static_watch `no_progress` 표본이 없어도 `CLEAN_NO_PROGRESS`가 끼임 뒤 5 s 안이면 이 항목이 참이다. 12-05 재판 기준 15행은 `static_watch.no_progress` 참을 요구했다. 사용자 지시로 바꾼다. 까닭: 12-07 새벽 v8b_1은 로봇이 끼임 0.444 s 뒤 `NO_PROGRESS`로 멈췄는데(`CLEAN_NO_PROGRESS` 128.1 s), suspect 뒤 성공 처리 길(`pode/pode_fsm/pode_fsm/core.py:291-294`)로 끝나 static_watch `no_progress` 참 표본이 한 번도 나가지 않아 불합격이었다(12-06 README 4.3절).
- V8b의 다른 항목(`clean_no_progress_1`, `edge1_not_done`, `no_sent_after_no_progress`)과 다른 장면의 판정은 바꾸지 않았다.
- 12-07 새벽 v8b_1 자료로 고친 도구를 돌리지 못했다: 원자료(bag)는 집 PC WSL `~/gz_runs/cleaner_v3_gz/v8b_1/`에만 있고 이 PC에 없다. 저장소 사본(`results/2026-12-06/cleaner_static_v3_gz/run_1207/v8b_1/events.tsv`, `analysis.jsonl`)으로 셈하면 끼임 127.656 s → `CLEAN_NO_PROGRESS` 128.1 s = 0.444 s라 [추측] 고친 도구는 이 항목을 참으로 낸다(도구로 확인한 것이 아니다).

## 4. 판 목록과 순서

`run_boards.sh`에 판 이름을 하나씩 준다(이름 · 장면 · 관제 값은 `scenes.py` 그대로).

| 차례 | 판 | 장면 | 까닭 |
|---|---|---|---|
| 1 | `v5_1` | V5 상자 없음 | 회귀 1판, 앞 단계 관문(불합격이면 나머지를 띄우지 않음, 원래 규칙) |
| 2 ~ 4 | `v3_1` ~ `v3_3` | V3 넓은 곳 상자 | 다시 판정, 원래 판 수 3 |
| 5 ~ 7 | `v7_1` ~ `v7_3` | V7 가장자리 상자 | 다시 판정, 원래 판 수 3 |
| 8 | `v2_1` | V2 통로 상자, 치움 | 회귀 1판(원래 2) |
| 9 | `v1_1` | V1 통로 상자, 둠 | 회귀 1판(원래 3) |
| 10 | `v8b_1` | V8b 원기둥 끼임 | 다시 판정, 원래 판 수 1 |

- 같은 장면에서 판정 도구가 틀렸다고 낸 항목 묶음이 두 판 같으면 그 장면의 남은 판은 띄우지 않고 기록한다(학원 공통 규칙).
- 실시간 비 < 0.9 판은 무효(버린 판)로 같은 이름으로 다시 돈다. 무효 판은 "같은 실패"로 세지 않는다.

## 5. 판 코드와 빌드

- 판 코드: 브랜치 `a1207/g9`(바탕 `7d3554d1` = `origin/feat/cleaner-static-v3-2026-12-06`)의 이 문서 커밋. 관제 고침 커밋 `bb54c2cc`(이동 길 몸 틈 검사)와 `cec61b45`(Codex 검토 반영: 시작점 모서리 곡선, 가장자리 한 번만 다시 봄, 목표 칸 중심).
- 관제 고침은 `clean_static_obstacle` · `clean_obstacle_skip_rest` · `clean_obstacle_body_check`를 모두 켰을 때만 움직인다. `clean_static_obstacle` 기본값이 false라 기본 동작은 그대로다. 판의 관제 값은 원래와 같다(`scenes.MANAGER`: static_obstacle true, skip_rest true, wait 5 s, max_laps 1; body_check 기본 켬).
- 빌드: `/home/ane/ros2camp/academy_1207_pm/ws_g9`(build_v3.sh와 같은 꾸러미 `--packages-up-to fleet_gz_sim pode_follow_wall pode_fsm`, 같은 건너뛰기, `--symlink-install`, `MAKEFLAGS=-j2`).
- 도메인 71(Gazebo), 판 폴더 `/home/ane/gz_runs/a1207pm/g9/`.

## 6. 판 스크립트 옮김(집 PC WSL → 학원 PC 네이티브)

- `run_boards.sh`: `DOMAIN=85`를 `RUN_BOARDS_DOMAIN`으로 덮을 수 있게만 바꿨다(기본 85 그대로). 빌드 · 판 폴더는 원래 있던 `BUILD_DIR` · `RUNS_DIR`, 무거운 실행 잠금은 `RUN_BOARDS_LOCK=`(끔)으로 넘긴다. WSL용 `GALLIUM_DRIVER=d3d12`는 WSL에서만 켜지므로 이 PC에서는 넣지 않는다(소프트웨어 렌더링 변수 없음). 코드 해시는 네이티브 `git`으로 읽는다(`CODE_SHA` 불필요).
- 새 감싸기 `results/2026-12-07/cleaner_static_v3_rerun/scripts/run_g9_native.sh`: 판마다 `precheck.sh 71`, `free -m`(available < 3000 MB면 기다림), `nvidia-smi`, 렌더링 환경 변수를 `wrapper.log`에 적고, `flock academy_1207_pm/gz.lock`으로 `run_boards.sh <판>`을 부른다. 판마다 판정 도구로 틀린 항목을 보고 4절의 "같은 실패 두 번"을 가린다. 끝에 모든 판을 같은 도구로 한 번에 판정해 `analysis.jsonl` · `judge.txt`를 남긴다.
- 판 명령(`ros2 launch fleet_gz_sim gz.launch.py ...` 인자), bag 토픽, board_mover, 버린 판 · 관문 · PARAMSTOP 규칙, 판정 도구, 기준은 바꾸지 않았다.

## 바꾼 기록

- 2026-12-07 18:07, 판 다시 시작 전: 첫 묶음(판 코드 `bb864c96`)의 `v5_1` 합격 · `v3_1` 불합격(접촉 -6.3 mm) 뒤 `v3_2` 도중 멈췄다. 까닭: v3_1 접촉이 관제 고침의 예외(줄 첫 구간 몸 틈 안의 점이면 시작점 모서리 곡선을 보지 않음)에서 나왔다(다시 시도 줄 14 곡선이 점 (0.41, 0.46)에서 0.047 m). 관제 고침 `c37b2f0f`로 예외를 빼고(Codex 2회차 지적과 같음), 판 폴더를 `/home/ane/gz_runs/a1207pm/g9_superseded_1807/`로 옮긴 뒤 4절의 10판을 처음부터 다시 돈다. 판정 기준 · 판정 도구(`19accb90`) · 판 목록은 바꾸지 않았다. 첫 묶음 판은 판정에 넣지 않고 결과 README에 따로 적는다.
- 같은 때 판 스크립트: 첫 묶음 v3_1에서 board_mover가 첫 `CLEAN_LAP_START`를 놓쳐 상자를 못 놓은 버린 판이 3번 중 2번 나와, 학원 PC 판에서는 mover를 launch 5 s 전에 띄운다(`519abef3`, 장면 · 놓는 때 · 판정은 그대로).
