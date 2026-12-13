# 월요일(12-14) 최종 한 장 (사용자 12-13 18:30 지시 D, 창 2)

> **결론:** 월요일은 `release/demo-1214b` 코드 `4dd5aec36`을 프로필 `demo_1214.conf`(`clean_avoid` 켬 · 가장자리 끔 · `dock_exit_replan` 켬 · A3g)로 배포한다. 합칠 때마다 R0 · R1 · R2는 모두 통과했다. **마지막 H4(Gazebo)는 끝나지 않았다:** 1판 합격, 2판 불합격(두 운반 로봇이 도킹 실패 세 번으로 격리), 3 ~ 7판은 메모리 부족 정지 뒤 다시 띄우지 않아 못 돌렸다(3.2절). 그래서 "월요일 설정 전부를 건 H4 7판 합격"은 보이지 못했고, 4절 위험 8 · 9를 안고 간다.

자세한 단계 · 명령은 [`README.md`](README.md)(순서 표, 0단계 배포, 운영 규칙 5절, 장애물 지도 5.1), 주행은 [`nav_1214b.md`](nav_1214b.md), 청소는 [`cleaner_1214b.md`](cleaner_1214b.md)에 있다. 이 장은 그 셋을 고르지 않고 한눈에 보는 요약이다.

## 1. 배포할 것

| 항목 | 값 |
|---|---|
| 브랜치 | `release/demo-1214b`(개인 origin `PJW-1/roscamp-pode-drive`) |
| 코드 커밋 | **`4dd5aec36`**(12-14 00:4x). 브랜치 끝은 `results/` 기록 커밋이 더해지며 바뀐다(12-14 00:44 `7c4bb9a9d`) |
| 학원 PC 확인 | `git merge-base --is-ancestor 4dd5aec36 HEAD && git diff --stat 4dd5aec36 HEAD -- . ':!results' ':!docs'`가 끝 코드 0이고 아무것도 찍지 않음(README 0단계) |
| 시연 프로필 | `tools/real_pode/transport_cleaner/demo_1214.conf`(`PROFILE=`로 준다) |
| 합치기 기록 | release 트리 `results/2026-12-13/release_merge/README.md` 1 ~ 7절 |
| 로봇 쪽 변경 | 12-13 저녁 코드 `7911073e2` → `4dd5aec36` 사이에 `pode/` · `deploy.sh` · `start.sh` · `make_params.py` diff 0(바뀐 것은 관제 `pc/`, 키트 `tools/real_pode/transport_cleaner/` 5개, 시뮬 시험, 기록). 로봇 배포 절차는 `nav_1214b.md` 그대로. PC는 다시 빌드한다 |

## 2. 켜는 기능 (`demo_1214.conf`와 키트 기본)

| 기능 | 월요일 값 | 근거 · 상태 |
|---|---|---|
| 운반 로봇 Nav2 goal controller | `NAV_CTL=a3g`(A3g) | 2단계에서 다시 확인. 대안 `rpp` |
| 계획기 | NavFn(`NAV_PLANNER` 비움) | Smac 2D는 5단계 건너뜀(창 3 판 결과를 보고 사용자가 정함) |
| 도킹 | `DOCK_MODE=wait`(PC 대역), `DOCK_FRONT=false` | 실물 마커 도킹 노드(팀 `pode_dock`)가 아직 없다. 주차는 E-x에서 P-x로 후진 |
| W 출구 고침 | `DOCK_EXIT_REPLAN=true` | Gazebo 2판 합격, 다만 갇힘이 안 생겨 고침이 한 번도 작동하지 않았다 |
| 청소 줄 위 물건 멈춤 | `CLEAN_AVOID=true`(기본 띠 0.185 m, 건너뛰기) | 사용자 12-13 23:45 결정. 창 1 A3 5판에서 이 기능 항목은 모두 합격 |
| 청소 가장자리 바퀴 | `CLEAN_EDGE_EVERY=0`, `CLEAN_CORNER_R=0` | 창 1 동쪽 벽 고침(틈 0.045, 사용자가 고른 방법)은 12-14 Gazebo 불합격: e0 5판 중 1 · 2 · 3 · 5 합격, 4판이 133.42 ~ 135.25 s 동쪽 벽 안 최대 2.2 mm(남동 모서리 원호를 빠져나와 북쪽으로 갈 때 RPP가 벽 쪽으로 넘침). 합격 판도 최소 틈 1 ~ 4 mm. 가장자리 켠 H4 1판은 합격(주문 8, 닿음 0). 판 전 기준 "모든 판 합격"이라 월요일은 끔 |
| 청소 로봇 길 유지 | 끔(`robots.sh`가 청소 로봇에만 `PLAN_KEEP` 끔, `CLEANER_PLAN_KEEP=1`이면 켬) | 운반 로봇은 켬 |
| 팔 | `FAKE_ARMS` 비움(가짜 팔). 4단계 실물 팔: `FAKE_ARMS=none` | |
| TB 비교 칸 | `NAV_CTL=tb`일 때만(2b단계) | 기본은 A3g |
| 시뮬 전용(실물에 영향 없음) | Gazebo goal controller 인자, 실물 폭 바퀴, 시뮬 AMCL 실물 값 | 마지막 H4가 이 설정으로 돈다 |

## 3. 판 결과

### 3.1 합칠 때마다 돈 확인(R1 빌드 · R0 프로필 · R2 관련 시험)

| 합친 것 | 결과 |
|---|---|
| Gazebo goal controller 인자 · 실물 폭 바퀴 | R0 · R1 · R2 합격 |
| TB 키트(창 3) | 첫 판 R2 불합격(RL 시험 4건) → 고친 판 R0 · R1 · R2 합격 |
| 돌아가기 고침(창 1 B3) | Gazebo 8판 중 2판만 합격 → 넣지 않음 |
| `clean_avoid` 기본 띠(창 1) + 키트 `CLEAN_AVOID` | R1 26 패키지, R0 합격, R2 `fleet_core` 2489 · `fleet_manager` 434 · `fake_robots` 전체 1355 통과 |

### 3.2 마지막 H4(월요일 설정 전부, Gazebo) — 끝나지 않음

판 전 기준은 `test/final-h4-1213`의 `results/2026-12-13/final_h4/README.md` 2절, 결과는 같은 README 4절(`b31de58ff`). 빌드 `4dd5aec36`, 도메인 88, `clean_avoid` 켬, 실물 폭 바퀴, A3g, 시뮬 AMCL 실물 값.

| 판 | 결과 | 요점 |
|---|---|---|
| 첫 시도 1 · 2판(01:54 ~ 02:05) | 멈춤(도구 결함) | goal controller 탐침이 KeyError로 두 번 죽음 → 지시대로 멈추고 고침(`6aa0514ab` · `912ed1afd`, Codex 2회). 1판의 IDLE 불합격도 도구 쪽(판이 청소 로봇 바퀴 끝 순간 끝나 마지막 IDLE 줄을 놓침) |
| 1판 장애물 없음 | **합격** | 출고 8/8, 접촉 0, 모두 IDLE, pode_fsm 죽음 0, CLEAN_STUCK 0, DOCK_FRONT 0, D2 · D3, 청소 O_IN 앞 106.7 s(≤ 191.6), 탐침 ok. 기록만: 벽 · 진열대 최소 틈 −2.3 mm, 판 전체 최소 틈 0.091 m |
| 2판 장애물 없음 | **불합격** | pode2(W) · pode1(O) `DOCK_FAILED` 세 번 → 61 · 69 s `ROBOT_ISOLATED` → 주문이 멈춤. 그 직전 44.96 s에 운반 로봇끼리 0.093 m. 원인 확인 못 함 |
| 3 ~ 7판(장애물 없음 1, s2 카트 2, 마커 도킹 미리 보기 2) | **못 돌림** | 2판이 상한까지 서 있는 동안 Gazebo가 12 GB로 커져 Claude Code가 메모리 부족으로 묶음 셸을 껐고, 안내("요청받기 전에는 다시 시작하지 말 것")에 따라 다시 띄우지 않았다 |

## 4. 남은 위험

1. `clean_avoid`가 물건을 보지 못하는 때가 있다: 청소 로봇 비용 지도가 3 s보다 늦을 때, 다른 로봇이 0.30 m 안일 때, 비키는 다리(`CLEAN_YIELD`)일 때. 청소 다리는 충돌 검사가 꺼져 있어 그때는 닿을 수 있다. 물건을 둔 동안 사람 한 명이 지켜본다(README 5절).
2. 바퀴 끝에 건너뛴 줄을 다시 시도하는 다리(`CLEAN_AVOID_RETRY`)가 창 1 B3 s1b 3판(Gazebo)에서 상자 안으로 9.4 mm 들어갔고 관제 멈춤은 0.7 s 뒤였다. 월요일 건너뛰기 모드에도 있는 흐름이다(A3 s1b 1 · 2판은 닿지 않음). 원인은 줄 시작에서 크게 꺾을 때 로봇이 모서리를 자르는 것(창 1 분석, 고침은 사용자 결정 거리). 잘라 들어오는 것을 보고 세우면 늦으므로, 건너뛰기(`CLEAN_AVOID_GAP`)를 보인 뒤 청소 로봇이 그 통로를 떠나면 물건을 치운다(README 5.1, `cleaner_1214b.md` 6.5).
2-1. 실물에서 `clean_avoid`를 켠 판은 아직 없다. Gazebo 판도 청소 로봇 혼자였다(카트와 운반 로봇이 함께 도는 마지막 H4 카트 판은 돌지 못했다, 위험 9).
3. W 출구 고침(`dock_exit_replan`)은 Gazebo에서 작동한 적이 없다(작동 경로는 단위 시험으로만 확인). 켜 둔 동안 고정 길 위에 물건을 두지 않는다.
4. 장애물 자리: s2 카트 자리(줄 L6)가 권장이지만, 출고가 막혀 운반 로봇이 O_IN ↔ M_E 우회로를 타면 남쪽에 남는 통로 폭이 0.184 m뿐이다. s3 판자 자리는 주차 칸 고정 길과 0.05 m라 쓰지 않는다(README 5.1). s1b 상자 자리는 위 2번 닿음이 난 자리라 월요일에는 권하지 않는다. s2 카트 자리도 줄 6 시작까지 0.19 m로 같은 꼴이다(줄이 짧아 자리를 바꿔 피할 수 없다).
5. 경로 보고(MovePlan)가 관제에 안 들어와도 사건 없이 곧은 선 띠로 돌아간다. 0단계 1.3절 확인으로만 안다.
6. 가장자리 바퀴를 끈 동안 벽 둘레는 닦지 않는다. 시연 영상에서 벽 쪽이 덜 닦인 것은 정상이다. 고침은 다시 사용자 결정 거리다(창 1 `feat/clean-edge-gap-1214` README).
7. TB 키트 빌드 예외(`TB_BUILD_LINE`)는 옵션 뒤를 보지 않는다(합치기 기록 4절, 좁히기는 창 3).
8. **마지막 H4 2판의 도킹 실패:** 월요일 설정 그대로인 Gazebo 판에서 두 운반 로봇이 W · O 도킹을 세 번씩 실패해 격리됐다. 원인을 모른다. 실물 3단계(도킹 W · O)에서 `DOCK_FAILED` · `ROBOT_ISOLATED`가 나면 README 운영 규칙대로 그 로봇을 치우고, 두 로봇이 W 근처에서 서로 가까이(0.1 m 안) 붙는지 본다.
9. **마지막 H4 미완:** 카트(s2) 판과 마커 도킹 미리 보기 판은 이 빌드로 한 번도 돌지 않았다. 장애물을 둔 시연(7단계)과 운반 로봇이 함께 도는 장면은 Gazebo 근거가 창 1 판(청소 로봇만)뿐이다.

## 5. 월요일 순서 (0 ~ 8단계)

| 순서 | 할 일 | 꼭 | 볼 곳 |
|---|---|---|---|
| 0 | 배포(PC 빌드, 로봇 세 대 배포 · 빌드 · md5) + 경로 보고(MovePlan) 확인 | 꼭 | README 1절, 1.3 |
| 1 | RPP 한 바퀴 | 꼭 | `nav_1214b.md` 1 |
| 2 | A3g 다시 확인 | 꼭 | `nav_1214b.md` 2 |
| 2b | TB 비교 칸(`NAV_CTL=tb`) | 순서대로 | `nav_1214b.md` 2b |
| 3 | 도킹 W · O + P-1(천천히) · P-2 주차 | 꼭 | README 3절 |
| 4 | 실물 팔과 운반 왕복 | 꼭 | README 4절 |
| 5 | 건너뜀(Smac 2D, 사용자 결정 전) | — | `nav_1214b.md` 5 |
| 6 | 청소 한 바퀴(`clean_avoid` 켬, 가장자리 끔) + 줄 6 위 물건 하나 판 | 꼭 | `cleaner_1214b.md` 6 |
| 7 | 시연 한 판(운반 + 청소 동시, 영상, 장애물은 5.1 자리) | 꼭 | README 5절 |
| 8 | 남으면: A3h1 기록, 꺼진 로봇 치우기 연습, 재시작 복구 | 남으면 | `nav.md` 8, `cleaner.md` 8 |

## 6. 창 2 작업 기록 (12-13 18:30 ~ 12-14, 학원에서 이어 하기용)

### 6.1 브랜치 · 끝 SHA (모두 개인 origin `PJW-1/roscamp-pode-drive`, 팀 레포에는 올리지 않음)

| 브랜치 | 끝 | 무엇 |
|---|---|---|
| `release/demo-1214b` | `7c4bb9a9d` (코드 `4dd5aec36`) | 월요일 배포 트리. 합치기 기록 `results/2026-12-13/release_merge/README.md` 1 ~ 7절, 합치기 도구 `scripts/merge_check.sh` · `r2_only.sh` |
| `merge/release-1214b-ca` | `7c4bb9a9d` | `clean_avoid` 합치기 작업 브랜치(release와 같음, 지워도 됨) |
| `test/release-demo-1214b-kit` | `d7f806eff` | R0 프로필 검사(`r0_profile.sh` · `r0_params_check.py` WANT · MUST_CHANGE, 시험 35개) |
| `test/final-h4-1213` | `49b45c454` | 마지막 H4 도구(`results/2026-12-13/final_h4/`: `fh4_batch.sh` · `run_fh4.sh` · `fh4_judge.py` · `ctl_probe.py`, 시험 26개)와 결과(README 4절). 판 폴더는 WSL `~/gz_runs/r1214/final_h4_4dd5aec36`(첫 시도) · `..._b`(둘째 시도) |
| `docs/monday-readme-1214` | (이 문서 커밋) | 월요일 문서: `README.md` · `nav_1214b.md` · `cleaner_1214b.md` · `obstacle_map/` · 이 장 |
| (로컬만) `merge/release-1214b-edge` | `62376ff99` | 가장자리 틈 0.045 합치기 준비(키트 `CLEAN_EDGE_GAP` 키, 시험 98개). 창 1 고침 불합격으로 push 안 함 |
| (로컬만) `test/release-demo-1214b-kit-edge` | `1d60ccef6` | 위에 맞춘 R0 기준(edge 1 · corner 0.12 · gap 0.045). push 안 함 |

참고(창 1 브랜치): `feat/clean-avoid-only-1213` `6dc164f8e`(A3 기록), `feat/clean-avoid-path-1213` `3d943903a`(B3 불합격 · 다시 시도 닿음 3.3절), `feat/clean-edge-gap-1214` `4f4e7e9ff`(가장자리 틈 고침, 불합격).

### 6.2 한 일과 숫자

1. **`clean_avoid` 합치기(사용자 12-13 23:45 지시 1):** 창 1 `feat/clean-avoid-only-1213`의 기능 커밋 셋(4a90b4b4e · f47c62b61 · f21c6daad)만 cherry-pick(소리 없는 멈춤 (가)는 뺌) → 키트 `CLEAN_AVOID` 키 · `demo_1214.conf` `CLEAN_AVOID=true`.
   - merge_check(`4dd5aec36`): R1 빌드 26 패키지 통과(3분 17초). R0 프로필 PASS(바뀌는 값 dock_front [T,F] · dock_exit_replan [F,T] · clean_max_laps [0,1] · clean_avoid [F,T], 키트 시험 rc 0). R2 `fleet_core` 2489 통과 · 5 xfailed, `fleet_manager` 434 통과, `fake_robots` 전체 1355 통과 · 1 skipped · 30 xfailed. 키트 `test_fleet.sh` 76 통과.
   - 건너뛴 시험 1개는 로그에 이름이 없어 확인하지 못했다.
   - Codex: 키트 [확정] 3건 고침 → 재검토 결함 없음. 합치기 기록 7절 [확정] 2건 고침.
2. **가장자리 바퀴(지시 2):** `CLEAN_EDGE_EVERY=0` · `CLEAN_CORNER_R=0` 유지. 창 1 고침(틈 0.045)에 맞춘 키트 · R0 기준을 미리 만들었으나(6.1 로컬 둘), 창 1 Gazebo e0 4판 벽 닿음으로 불합격 → 넣지 않음.
   - 고치지 않은 Codex 지적 4건(키트가 `.045` · `4.5e-2` · `0x1` · 탭 표기를 거절, 원본 gap≠0인데 edge=0): 거절 쪽이라 동작을 깨지 않는다. 다시 쓸 때 볼 것.
3. **마지막 H4 도킹 미리 보기 판(지시 3):** `fh4_judge.py --scene dock`(6 · 7판, D1 DOCK_FRONT 뒤 DOCKED, D2 · D3, `dock_exit_check`). Codex 2회, 두 번째 결함 없음. 한계(Codex): 관제가 기록한 명령만 본다. 로봇이 실제로 받아 수행했는지는 증명하지 않는다.
4. **장애물 지도(지시 4):** `obstacle_map/`(PNG · 표 · 그림 스크립트), README 5.1. 12-14에 s1b 자리를 "월요일에는 권하지 않음"으로 바꿨다(창 1 B3 s1b 3판 닿음).
5. **MovePlan 확인(지시 5):** README 1.3절. 관제 기록에서 로봇마다 `on_move_plan` 수를 센다. 지난 Gazebo 기록으로 명령을 돌려 운반 로봇 17 · 22, 청소 로봇 0을 확인했다.
6. **문서 Codex:** 월요일 문서 [확정] 6건 + 다시 시도 권고 1건 고침(문서라 재검토 없음).
7. **마지막 H4(18:30 지시 C):** 3.2절. 첫 시도는 탐침 KeyError 두 번으로 멈추고 도구를 고침(`6aa0514ab` · `912ed1afd`, 시험 26개, Codex 2회 중 2회차 결함 없음). 둘째 시도 1판 합격 · 2판 불합격 · 3 ~ 7판 못 돌림.
   - **느슨해진 잣대(판정기):** `all_robots_idle_end`에서 청소 로봇만, 마지막 `robots.csv` 줄이 IDLE이 아니어도 그 줄 뒤 5 s 안의 `CLEAN_LAPS_END`가 그 로봇의 마지막 사건이고 판 끝 5 s 안이면 IDLE로 본다. 까닭: 판이 그 사건 순간 끝나 IDLE 줄을 기록할 틈이 없다(첫 시도 1판 360.056 s MOVING · 360.212 s 끝 사건).
8. **창 1 · 창 3 소식 반영:** B3 불합격(넣지 않음), 바퀴 끝 다시 시도 닿음 → s1b 자리 권하지 않음 · 건너뛰기(`CLEAN_AVOID_GAP`) 뒤 통로를 떠나면 물건 치우기(README 5.1, `cleaner_1214b.md` 6.5 합침), 가장자리 틈 고침 불합격(월요일 끔 그대로), 로봇 쪽 변경 0 확인.

### 6.3 사고 · 고친 것

- merge_check를 Codex 고침 전 커밋(983a0d9c5)으로 시작했다가 pgid로 껐다. 한 번은 PY 목록에 `.sh`(pytest가 못 돌림)를 넣어 다시 껐다.
- 첫 `dock_exit_check`는 첫 명령만 봤다 → 모든 새 주문을 보게 고침(Codex).
- 월요일 문서에 처음 쓴 "줄 시작에서 0.25 m 안"(계산 틀림), "건너뛰기(`CLEAN_SKIPPED`)"(사건 이름 틀림: 첫 바퀴는 `CLEAN_AVOID_GAP`)는 고쳤다.
- 시각을 "01시"로 잘못 적은 두 곳(초안 · 메모)을 `date`로 고쳤다.
- 마지막 H4 탐침(`ctl_probe.py`)은 판 중에 한 번도 돌려 보지 않은 채 묶음에 넣었다가 첫 두 판에서 죽었다. 지난 판 사본으로 한 배관 확인은 판정기만 봤다.
- 둘째 시도 2판이 격리 뒤 상한(1800 s)까지 서 있는 동안 Gazebo가 12 GB로 커져 Claude Code가 묶음 셸을 껐다. 2판을 TERM으로 끝냈더니 묶음도 기록 없이 끝났다(표준 출력 셸이 없어서로 봄). 다시 띄우지 않았다.
- 감시 명령의 `cut`이 줄을 모아 두어 1판 판정 줄을 늦게 봤고, 멈춘 감시가 남긴 `tail` 둘을 손으로 껐다.

### 6.4 정할 것(사용자)

1. 바퀴 끝 다시 시도 다리가 줄 시작에서 모서리를 자르는 문제의 고칠 방법(창 1 `feat/clean-avoid-path-1213` README 3.3절 후보 셋). 그 전까지는 건너뛰기 뒤 물건을 치우는 운영 규칙으로 간다.
2. 가장자리 틈 고침 다음 방법(창 1). 로컬 키트 준비(6.1)는 방법이 정해지면 다시 맞춘다.
3. `dock_exit_replan`: Gazebo에서 작동 0회인 채 켜 둔다(사용자 12-13 결정). 실물에서 W 출구 갇힘이 나면 기록을 본다.
4. release 변경을 개인 `main`에 넣을지(지금은 넣지 않음).
5. 실물 마커 도킹 노드(팀 `pode_dock`)가 오면 6 · 7판 설정(`DOCK_FRONT=true` · `DOCK_MODE=node`)으로 바꿀지.
6. 마지막 H4 3 ~ 7판을 이어 돌릴지(6.5의 3), 2판 도킹 실패 원인을 먼저 볼지. 장애물 없는 장면은 2판으로 이미 불합격이다.

### 6.5 이어 할 명령 (학원 PC)

월요일 배포만 할 때는 README 0단계(1.1 PC 빌드 · 1.2 로봇)로 충분하다. 아래 1) ~ 3)은 개발 도구이고 **집 PC 경로가 박혀 있다:** `r0_profile.sh` 15행 · `full_tests_rel.sh` 23행(`source /mnt/c/Users/pjw/ros2camp/wt/w6_env.sh`, ROS와 의존 꾸러미 환경), `merge_check.sh` 15행 `KIT` · 19행 `REPO`, `fh4_batch.sh`의 `KIT` · `W6_ENV`(환경 변수로 바꿀 수 있음). 학원 PC에서는 그 PC의 환경 파일을 같은 경로에 두거나 위 줄들을 고친 뒤 쓴다.

```bash
# 0) 배포 트리(README 1.1): 코드가 4dd5aec36인지
cd ~/ros2camp/pode-drive && git fetch origin
git worktree add ~/ros2camp/wt/release-1214b origin/release/demo-1214b
cd ~/ros2camp/wt/release-1214b && git merge-base --is-ancestor 4dd5aec36 HEAD && git diff --stat 4dd5aec36 HEAD -- . ':!results' ':!docs'   # 아무것도 안 찍혀야 한다

# 1) R0 프로필(빌드 뒤): 키트 브랜치를 따로 꺼내 돌린다
git worktree add ~/ros2camp/wt/relkit-1214 origin/test/release-demo-1214b-kit
bash ~/ros2camp/wt/relkit-1214/results/2026-12-12/release_demo_1214/scripts/r0_profile.sh ~/ros2camp/wt/release-1214b /tmp/r0   # 끝 줄 "R0 PASS"

# 2) 새 커밋을 release에 합칠 때: merge_check. 집 PC 경로가 박혀 있다: 15행 KIT(→ 위 relkit-1214의 scripts),
#    19행 REPO(→ ~/ros2camp/pode-drive/.git). 학원 PC에서는 두 줄을 바꿔 쓴다. 빌드는 ~/gg_build/r1214/release/src를 지우고 다시 만든다
PY="fleet_core:pc/fleet_core:test fleet_manager:pc/fleet_manager:test fake_robots:sim/fake_robots:test" GT="" \
  bash results/2026-12-13/release_merge/scripts/merge_check.sh <커밋> <tag>      # 12-13 ca 판은 fake_robots를 test/test_world_clean_avoid.py만 돌렸다
#    결과: ~/gg_build/r1214/merge_<tag>/summary.txt 끝 줄 "merge_check <tag> <커밋> R1 PASS R0 PASS R2 PASS"

# 3) 마지막 H4 다시 돌리기(Gazebo, 약 2 ~ 3시간): 2)로 같은 커밋을 빌드한 뒤
git worktree add ~/ros2camp/wt/final-h4 origin/test/final-h4-1213
KIT=~/ros2camp/wt/relkit-1214/results/2026-12-12/release_demo_1214/scripts W6_ENV=<ROS · 의존 꾸러미 환경 파일> \
  FH4_CLEAN_AVOID=on nohup bash ~/ros2camp/wt/final-h4/results/2026-12-13/final_h4/fh4_batch.sh 4dd5aec36 > ~/fh4.out 2>&1 &
#    판 기준은 그 README 2절, 결과 기록은 4절. 집 PC의 3 ~ 7판만 이어 돌릴 때는
#    FH4_ROOT=~/gz_runs/r1214/final_h4_4dd5aec36_b ... fh4_batch.sh 4dd5aec36 3 7   (그 판 폴더는 집 PC WSL에만 있다. 다른 PC에서는 1판부터 7판을 새로 돈다)
#    판 하나가 시나리오 상한(1800 s)까지 서 있으면 Gazebo 메모리를 먼저 본다(시뮬 1000 s에 12 GB)
#    KIT · W6_ENV 기본값은 집 PC 경로(/mnt/c/Users/pjw/...)다. 판 폴더는 ~/gz_runs/r1214/final_h4_<커밋>
```
