# 12-14 통합 판 (창 2): W 진입 2 cm · 출고 구역 축소 · 청소 예측 · 동적 keepout

작성: 12-14 06:5x ~ (시각은 `date`와 판 로그에서 읽음). 브랜치 `test/integ-1214`(개인 origin만, 팀 레포 · 실물 · 배포 없음).
월요일 시연 배포(release/demo-1214b, 코드 4dd5aec36)는 건드리지 않았다. 이 문서는 학원에서 이어 가기 위한 기록이다.

## 0. 한눈에

| 항목 | 상태 |
|---|---|
| W 진입 원호 · Q1 2 cm 서쪽(벽 닿음 고침) | 브랜치 `fix/w-entry-west-1214`, 통합 판 W 동쪽 벽 틈 3.2 ~ 5.6 cm(닿음 0) |
| 출고 구역(OUT_DOCK) 축소 | 같은 브랜치 86efed35f. 효과는 동적 keepout 결함에 가려 1차 판에서 못 봄 → 8절 |
| 청소 예측(`clean_conflict: predict`) | `feat/clean-predict-1214`. 1차 3판 중 합격 1 · 접촉 1 · 교착 1 → 원인 고침(dba1b390c) → 2차 판 8절 |
| 동적 keepout(`keepout_dynamic`) | `feat/keepout-dynamic-1214`. 도킹으로 쥔 OUT_DOCK을 Q2까지 놓지 않는 결함 찾아 고침(8절) |
| 갇혔을 때 W 옆 틈 탈출(사용자 06:4x "시험해봐") | `feat/clean-escape-1214`, 8절 |
| 정할 것 | 9절 |

(8절 표와 9절은 판이 끝난 뒤 채움. 이 줄이 남아 있으면 판이 끝나기 전에 쓴 판이다.)

## 1. 지시와 범위

- 04:3x "W 진입 1.5 ~ 2 cm만 당겨" → `fix/w-entry-west-1214` e89954f4f · ba8e8928a.
- 05:0x "출고(OUT_DOCK) 칸이 쓸데없이 넓어 기다리던 로봇이 느리게 들어간다, 줄여" → 같은 브랜치 86efed35f · e007524d4 · 8e95427ae.
- 05:0x "1, 2 둘 다 진행" → 구역 잠금 완화 두 트랙: 청소 로봇 움직임 예측(`feat/clean-predict-1214`), 관제가 로봇마다 내는 동적 keepout 마스크(`feat/keepout-dynamic-1214`). 둘 다 기본 꺼짐.
- 05:1x "진행하고 시뮬 돌려서 테스트 쭉 해서 결과 보고 및 기록 디테일하게 push, 장애물 없음 4판 + 카트 하나 4판".
- 06:1x "보여줘봐, 내가 보고 판단할게" → 화면 판(Gazebo 창 + fleet rviz) 1판.
- 06:2x 사용자 질문 "W 쪽으로 우회해서 빠져나갈 수 있지 않냐 / Q2 로봇이 Nav2로 W에 들어가도 되지 않냐" → 답(4.3절), 06:4x "시험해봐".
- 06:4x "전체 결과 및 보고 디테일하고 빠짐없이 push, 학원에서 이어 가게, 끝나면 컴퓨터 종료".

규칙(12-12 21:40 사용자): main 병합은 C · D만, 실물과 배포 금지, 팀 레포에 아무것도 올리지 않음. 이 작업의 모든 브랜치는 개인 origin `PJW-1/roscamp-pode-drive`에만 있다.

## 2. 바뀐 것

### 2.1 W 진입 2 cm 서쪽 (`fix/w-entry-west-1214`)
- e89954f4f: W 진입 원호(`q_step` · `work_in`)와 Q1을 2 cm 서쪽으로. 원인은 12-13 H4 2판: 첫 W 진입에서 pode1 옆면이 동쪽 벽(x 1.98)에 닿아 바퀴가 헛돌고 오도메트리 방향이 57° 틀어짐.
- ba8e8928a: 시험 고정값(남은 시간, 경로 위 거리).
- 느슨하게 한 잣대: `0 < w[0] - W_IN_X <= 0.05`(전 0.03), `dist(q1, q2) > node_clear_m`(전 +0.015), Q2 놓기 검사를 0.185 고정으로.

### 2.2 출고 구역 축소 (같은 브랜치 86efed35f · e007524d4 · 8e95427ae)
```yaml
OUT_DOCK: {kind: dock, rects: [[0.0, 0.785, 0.42, 0.98]]}   # 전 [0.0, 0.765, 0.50, 0.98]
O_IN:  {x: 0.41, y: 0.64, kind: wait, yaw_deg: 92.37}       # 전 (0.49, 0.625, 110)
O_X:   {x: 0.66, y: 0.882, kind: wait, yaw_deg: 180}        # 전 0.71
O_OUT: {x: 0.18, y: 0.64, kind: fork}                       # 전 y 0.62
HALL 서쪽 띠: [0.0, 0.754, 0.42, 0.785], [0.42, 0.754, 0.598, 0.794], [0.42, 0.794, 0.50, 0.98]
```
- 남쪽 끝 0.785: O에서 HALL까지 0.10 이상(`test_v7_dock_releases_neighbours_after_docking`). O_X 0.66: 진열대 A 서쪽 끝(0.654) 위라 모서리 경고 없음. EXPRESS를 0.42까지 늘리면 out_in 길이 EXPRESS를 지나야 해서 그대로 둠.
- 지도 검사 경고 4 → 2(남은 것: O_IN → O_F가 EXPRESS 옆 0.081 m, W_X → O_X가 HALL 옆 0.075 m).
- 다시 만든 것: sim keepout pgm, arena_v7.sdf 바닥 그림, 키트 keepout pgm(SHA 8e59cd42…), coverage_v7.yaml(서쪽 줄 y 0.5125/0.5875/0.6875), 고정 plan json.
- 느슨하게 한 잣대: test_zone_cleaning의 O_IN 해제 확인 빠짐(E-2만 확인), test_coverage 막힘 반경 0.185 → 0.255(안 막힘 0.18 → 0.25는 더 엄격), plan_split 점 이동, out_in 틈 고정값 0.293 → 0.260, test_world_cleaner 장애물 자리 이동. 모두 지도 모양이 바뀐 만큼만 옮겼다.
- Codex [P1] "out_in 점 (0.407, 0.715)가 keepout 밖": 전에도 8 cm가 HALL에 드러나 있었고 지금 8.5 cm라 새 위험 아님, 고치지 않음.

### 2.3 청소 예측 (`feat/clean-predict-1214`, 기본 `clean_conflict: hold`)
- 647a31840: predict는 청소 줄을 "운반 로봇이 6 s(`clean_predict_s`) 안에 지날 띠"로만 막는다. 남이 쥔 공유 지점과 기다리는 지점만으로는 막지 않고 쥐지 않고 지난다. 서 있는 로봇만 0.18 m 안에서 막는다. 겹치는 줄은 건너뛰고 다음 줄을 보낸다. 비킬 때는 옆쪽을 먼저 본다.
- dba1b390c(1차 판 결함 고침, 5절): 끝이 운반 로봇의 남은 길 위인 줄은 그 로봇이 쥔 base로 판단(hold와 같음), 비켜 주는 상대 로봇은 달려도 0.18 m 안으로 지나지 않음.
- f6147be8a: 줄 고르기 단계 시험.

### 2.4 동적 keepout (`feat/keepout-dynamic-1214`, 기본 `keepout_dynamic: false`)
- e6f1b47cb · 1fa3abf60 · bbfb031bd: 관제가 로봇마다 쥔 구역을 연 keepout 마스크를 `/<robot>/keepout_filter_mask`로 낸다(transient local). Nav2 goal 선이 비어 있고 아무도 곧 쓰지 않는 dock 구역 옆을 지나면 그 구역을 "지나가기(crossing)"로 함께 쥔다. launch 인자 `keepout_from_fleet:=true`면 로봇은 마스크 서버 없이 관제 마스크를 받는다. gz.launch는 두 값이 다르면 멈춘다.
- 고침 155909c47(5.3절): 지나가기로 쥔 구역만 그 Nav2 goal 구간 동안 쥔다.

### 2.5 W 옆 틈 빠져나가기 (`feat/clean-escape-1214`, 시뮬 전용, 기본 꺼짐): 사용자 06:4x "시험해봐"
- c1e030210 · 94c10633b(서브에이전트 Opus가 만들고 Codex 2회 검토, 내가 코드 · 시험을 다시 읽고 돌려 확인).
- `clean_escape_path`(기본 `[]` = 끔): 청소 로봇이 집으로 가는 다리를 못 보낼 때(CLEAN_STUCK 직전), 첫 점 0.30 m 안이면 청소 격자로 첫 점까지 간 뒤 이 꺾은선으로 빠져나간다. v7 값 `[[1.675, 0.3375], [1.677, 0.47], [1.60, 0.5375], [1.45, 0.5375]]` = Q1 · Q2 옆 구석 → W 옆 틈(남쪽 진열대 동쪽 끝 1.574 ~ WORK_DOCK 1.78) → 가운데 통로. 진열대까지 0.1014 m, WORK_DOCK까지 0.1030 m(몸 반지름 0.085 + 1.6 ~ 1.8 cm).
- 가는 조건: (a) 길 둘레 dock 구역을 쥐거나 기다리거나 그 안에 선 로봇이 없다(갇힌 운반 로봇이 Q1을 기다리는 것은 빼되, 도크 안에 서 있으면 막음), (b) 어느 로봇에게도 지금보다(또는 0.18 m 안으로) 다가가지 않는다, (c) 갈 곳이 있는 로봇의 6 s 띠와 만나지 않는다(갇힌 로봇은 뺌), (d) 공유 구역 지점만 지나고 남이 쥔 지점은 쥐지 않는다. 다리 끝까지 쥔 지점(Q1)을 놓지 않는다. 멈추면 선 자리부터 남은 길을 잇는다. 사건 `CLEAN_ESCAPE`.
- `clean_predict_dead_end`(기본 true): false면 5.1 막다른 구석 규칙을 끈다(옛 함정을 Gazebo에서 일부러 만들 때).
- 남은 정책(Codex 2회차 [확정 P1]): 멈춘 빠져나가기를 잇는 것이 거절되고 집 다리는 보낼 수 있으면 집 다리가 대신 가서 틈 안에서 Q1을 놓을 수 있다 → 9절.

## 3. 단위 시험

| 범위 | 결과 |
|---|---|
| 통합 005e37dcf: fleet_core 전체 | 2534 passed, 5 xfailed |
| 통합 005e37dcf: fleet_manager test_keepout_masks | 6 passed |
| 통합 005e37dcf: sim/fleet_gz_sim 전체 | 769 passed |
| 통합 005e37dcf: pode_nav_config test_nav2_launch | 108 passed |
| 통합 005e37dcf: sim/fake_robots 전체 | 1355 passed, 1 skipped, 30 xfailed |
| predict 고침 dba1b390c: fleet_core 전체(cp 브랜치) | 2522 passed, 5 xfailed |
| 통합 342beb351: 청소 관련 시험(predict · cleaning · conflict · yield · coverage) | 242 passed |
| 동적 keepout 고침 155909c47: fleet_core 전체(kd 브랜치) | 2507 passed, 5 xfailed |
| 통합 28452525e(keepout 고침 병합): fleet_core 전체 | 2542 passed, 5 xfailed |
| 빠져나가기 94c10633b: fleet_core 전체(esc 브랜치, 서브에이전트 실행) · 새 시험 파일 | 2543 passed, 5 xfailed · 18 passed(로직 전 6 failed) |
| 통합 232a9b83a(빠져나가기 병합): escape · predict · keepout · params 시험 / fleet_core 전체 | 532 passed / 2561 passed, 5 xfailed |
| tools 시험(앞 구간) | 키트 SHA 1건 고침. 남은 10건(deploy · policy git)은 WSL에서 worktree git을 못 읽는 환경 실패, 변경과 무관 |

## 4. Gazebo 판 방법

- 판정기: H4 판정기 그대로(`results/2026-12-13/final_h4/fh4_judge.py`, final-h4 worktree). 항목: 출고 8/8, 접촉 0(참 자세에 놓은 Nav2 발자국 세 쌍), pode_fsm 죽음 0, CLEAN_STUCK 0, 청소 O_IN ≤ 191.6 s, 모든 로봇 IDLE, DOCK_FRONT 0, D2 · D3. 카트 판(s2)은 닿기 전 멈춤 · keepout 몸 0 · 바퀴 끝을 더 본다.
- 설정: 월요일 사본(release R0: dock_front false, dock_exit_replan true, clean_max_laps 1, clean_avoid true)에 판마다 두 스위치만 더함. params 대조가 판마다 diff를 확인한다.
- 실행기: `scripts/`(이 폴더)에 사본. `run_fh4x.sh`(H4 run_fh4.sh + FH4_EXTRA launch 인자 `keepout_from_fleet:=true`), `integ_batch.sh`(장애물 없음 1 ~ 4판, 카트 s2 5 ~ 8판, 무효면 세 번까지), `integ_r0.sh`(사본과 기대 diff), `integ_after.sh`(묶음 잇기), `watch_integ.sh`(화면 판).
- 분석: `ho.py`(출고 넘겨주기), `rel.py`(도크 구역 놓은 자리), `pair.py`(로봇 쌍 중심 거리), `trim_bag.py`, `batch_table.sh` · `integ_an.sh`(판 요약). W 벽 틈 `a9.py`, 청소 로봇 서 있음 `a10.py`, 진열대 모서리 `a12.py`.
- 빌드: `~/gg_build/r1214/integ`(005e37dcf), `integ2`(predict 고침 + keepout 고침, 8절), `integ3`(탈출, 8절). underlay는 `~/gg_build/r1214/release`.
- 판 뿌리: `~/gz_runs/r1214/integ_1214a`(predict 1차), `integ_1214b_hold`, `integ_1214c_predict`, 화면 판 `integ_watch_1214_0614`.

## 5. 찾은 결함과 고침

### 5.1 predict: Q1 · Q2 옆 막다른 구석에 갇힘 (1차 3판 교착, 화면 판 재현)
- 장소: 청소 줄 9 · 10 · 11이 있는 구석(x 1.64 ~ 1.86, y 0.11 ~ 0.31). 나가는 길은 아래 통로(서쪽) 하나뿐이고, 그 길이 운반 로봇이 W로 들어오는 길이다. 청소 격자에서 북쪽은 막혀 있다(y 0.388 ~ 0.463 전부 막힘).
- 3판: 187.5 s 청소 로봇이 줄 10(1.8625 → 1.6625, y 0.2875)을 보내며 Q1을 쥠. pode1은 178.4 s에 "HALL to Q2"를 받고 1 m 뒤에서 오는 중이라 6 s 띠(0.72 m)에 닿지 않았다. 189.2 s 만남 → 비킬 곳 없음(CLEAN_HOME) → 집 가는 길 막힘(CLEAN_STUCK 194.4 s) → pode1은 Q2에서 Q1을 기다림(198.2 s부터, 60 s 경고 258.3 s). 06:02 묶음을 멈출 때까지 풀리지 않음. 출고 5/8.
- 단위 재현(probe): 청소 로봇 (1.6625, 0.2875), pode1이 Q2에서 Q1 → W를 기다리면 비킬 점 후보가 모두 띠 안이거나 pode1에서 0.079 m 옆을 지난다. hold와 predict 모두 비킬 다리 · 후진 다리 없음.
- 화면 판(06:18, 고치기 전 빌드): 116.9 s CLEAN_HOME, 122.5 s CLEAN_STUCK, pode1 129.4 s부터 Q1 기다림, 끝까지 안 풀림(도킹 6번, 출고 3건). 584 s 메모리 가드(남은 메모리 1976 MB)로 닫힘.
- 고침 dba1b390c: 끝이 운반 로봇의 남은 길(띠 반폭 + 몸 반지름) 위인 청소 줄 · 우회 다리는 그 로봇이 쥔 base가 0.18 m 안을 지나면 보내지 않는다(hold의 `_base_near`). 끝이 길 밖인 줄은 6 s 띠만 본다.
- 버린 안: 줄 끝에서 비킬 자리가 있는지 A*로 미리 찾기. 줄마다 6 ~ 580 ms라 매 tick에 쓰기에는 느리고, 운반 로봇이 멀 때는 비킬 자리가 있다고 나와 함정을 못 막았다.

### 5.2 predict: 비켜 주다 달려오는 로봇 앞을 가로질러 닿음 (1차 2판)
- 2판: 청소 로봇이 줄 10 끝 (1.695, 0.292)에 158 ~ 180 s 서 있다가(CLEAN_HOME 162.6 s, CLEAN_STUCK 168.8 s) 180.3 s 집으로 가는 다리를 받음. pode1은 Q2로 달려오는 중(180.2 s (1.571, 0.113)). 182.2 s 두 중심 0.123 m(pode1 (1.639, 0.131), pode3 (1.585, 0.242)) → 접촉.
- 원인: predict는 "서 있는" 로봇만 0.18 m로 막고, 비켜 주는 상대(leaving)는 "띠를 벗어나는가"만 봤다. hold에는 모든 로봇에 0.18 m 검사가 있다.
- 고침 dba1b390c: 비켜 주는 상대가 달려도 그 지금 자리 0.18 m 안으로 지나는 다리는 보내지 않는다("passes near"). 대가: 이미 0.18 m 안에 붙어 있으면 어떤 탈출 다리도 거절되어 기다린다(hold도 같음, Codex [P1], 9절 정할 것).

### 5.3 동적 keepout: 도킹으로 쥔 출고 구역을 Q2까지 놓지 않음
- 증상: hold 3판 출고 넘겨주기(앞 로봇 떠남 → 기다리던 로봇 허락) 평균 +21.0 s, 기준 판 +6.5 s. 예: 65.0 s pode1이 O를 떠나며 "OUT_DOCK+HALL to Q2", 72 s에는 이미 (0.28, 0.49)인데 OUT_DOCK은 84.7 s(pode1이 Q2에 닿은 뒤)에야 pode2에게 감.
- 원인: `progress.py _still_needed`의 keepout_dynamic 줄이 "쥔 dock 구역 가운데 Nav2 goal 선이 옆을 지나는 것"을 모두 붙잡았다. O_OUT → Q2 선은 OUT_DOCK 바로 아래에서 시작해 이 검사에 걸린다. 원래 뜻은 지나가기로 쥔 구역만.
- 숫자(`rel.py`, OUT_DOCK을 놓은 순간 앞 로봇 x 평균(최대)): 기준 04:35 0.203(0.261), 기준 04:38 카트 0.208(0.241), 통합 hold 3판 1.065(1.721), 통합 predict 1판 1.043(1.659). WORK_DOCK은 차이 없음(놓을 때 구역에서 0.198 ~ 0.205 m).
- 고침(kd 브랜치): 로봇에 `crossing`(지나가기로 쥔 구역)을 적고, 놓기 규칙은 그 구역에만 쓴다. 시험 `test_a_dock_zone_held_to_dock_is_released_as_today_not_kept_for_the_next_nav_goal`(끄면 · 켜면 모두 x < 1.0에서 놓음, 고치기 전 켜면 1.696에서 놓아 실패).
- 고친 빌드(integ2 = 28452525e)의 predict 1판: OUT_DOCK을 놓은 순간 앞 로봇 x 평균 0.216(최대 0.287), 넘겨주기 +6.0 s(허락) · +12.9 s(도킹) → 기준 판 수준으로 돌아옴. 나머지 판은 8절.
- 지나가기 허락 자체는 hold 8판에서 한 번(8판 315.1 s, 끼인 pode1의 길 바꾸기 "HALL to O_IN (crossing OUT_DOCK)"), 나머지 판은 0번이었다. v7 운반 경로에서 이 규칙이 걸리는 Nav2 goal 구간(M_E → Q2 등)을 거의 쓰지 않는다.

### 5.4 hold: 아래 통로 한 줄 길에서 CLEAN_STUCK (hold 8판 중 5판, 스스로 풀림)
- 아래 통로는 한 줄로만 지난다(청소 격자 중심 범위 y 0.138 ~ 0.288 = 0.15 m < 몸 지름 0.17 m). 청소 로봇이 줄 11 · 12(y 0.1375)를 하는 중에 운반 로봇이 통로 끝에서 들어오면 비킬 곳이 없다("cannot yield: no place out of its way") → 집(P-1)으로 가는 길도 그 로봇 뒤라 막힘 → CLEAN_STUCK.
- 자리와 서 있던 시간(`stuckall.py`): 1판 (1.024, 0.129) 23.3 s, 2판 (1.333, 0.151) 27.0 s, 5판 (1.267, 0.142) 6.6 s, 6판 (1.546, 0.125) 10.2 s, 8판 163.8 s · 325.3 s 두 번(robots.csv 없음, 청소 로봇 상태로는 (1.136, 0.256) · (1.306, 0.248)에 섬). 모두 운반 로봇이 지나간 뒤 스스로 풀렸다.
- 기준 판(배포 빌드 · W 고침만, 끝까지 간 4판: final_h4_4dd5aec36 1판, _b 1판, wentry_watch_0435, wentry_cart_0438)은 0건. 통합 hold에서 바뀐 것은 출고 구역 축소(청소 서쪽 줄 · O_IN 자리), W 2 cm, 동적 keepout(그리고 5.3 결함으로 늦어진 출고 넘겨주기)이다. 판 수가 적어 어느 것이 원인인지 단정하지 못한다. predict 2차 판(5.3 고친 빌드)의 결과는 8절.

### 5.5 운반 로봇이 W 옆 틈(남쪽 진열대 동쪽 끝)에 끼어 격리됨 (hold 카트 판 2개)
- hold 8판: 232.3 s pode1이 O에서 떠나며 "OUT_DOCK+HALL to Q2"(O_OUT → Q2는 Nav2 goal 한 구간). 청소 로봇이 아래 통로 (1.136, 0.256)에 서 있어(CLEAN_STUCK 163.8 s 뒤) Nav2 전역 경로가 가운데 통로로 돌아 W 옆 틈(경로 점 (1.722, 0.477))을 지나 Q2로 가게 짜였다(`planpeek.py`: 244.8 · 248.4 · 251.8 · 255.0 s 경로 모두 틈을 지남). pode1은 가운데 통로에서 틈으로 비스듬히 들어가다 진열대 동쪽 모서리(1.574, 0.404)에 붙었다(참 자세 254.4 s (1.613, 0.449), 모서리에서 중심 0.060 m, 판정기 벽 · 진열대 틈 최소 2.4 mm). 257.9 s BLOCKED, 그 뒤 길 바꾸기 다섯 번(Q2 · M_E · O_IN · E-2 · Q2) 모두 NO_START, 386.7 s `ROBOT_ISOLATED NAV_ABORTED`. 판 끝(727 s, 청소 바퀴 끝 + 140 s)까지 그 자리. 출고 8/8은 다른 로봇이 마침. summary.json · robots.csv가 없어 dock 항목은 판정 못 함.
- hold 5판 1차(무효, 아래 6절): pode2가 같은 경로(경로 점 (1.722, 0.477), 193.5 ~ 211.2 s)로 가다 (1.394, 0.465) 근처에서 막혀 286.9 s 격리.
- 이 길은 이번에 생긴 것이 아니다. 지도의 우회로 `M_E -> Q2`(가운데 통로, fleet_map_v7.yaml:147 · :155)와 같은 틈이고, 고정 keepout 마스크에서도 WORK_DOCK에 6 cm 덧댄 x 1.72까지 열려 있다. 동적 keepout은 쥔 구역만 더 연다(이때 pode1은 HALL만 쥠). 기준 판 final_h4_4dd5aec36_b 1판에서도 pode1이 222 ~ 235 s에 같은 틈 경로로 Q2에 갔고 그때는 지나갔다(경로 점 (1.722, 0.477), 235.4 s 출발점 (1.67, 0.52)).
- 차이: 기준 판은 M_E 쪽(x 1.67)에서 틈에 곧게 들어갔고, 끼인 판은 가운데 통로 서쪽에서 비스듬히 들어가 모서리에 걸렸다(1.53 → 1.61). 월요일 실물에도 같은 마스크(tools/real_pode/maps/arena_v7_keepout.pgm)라 같은 길이 골라질 수 있다 → 9절 정할 것.

### 5.6 청소 로봇이 카트에 닿음 (hold 5판 1차, 무효 판, 알려진 결함)
- 카트 s2 (1.413, 0.638) 줄 6. 138.8 s 줄 6에서 멈춤(정지 거리 0.161 m, 합격) → 둘러 가기 거절(띠가 진열대 A keepout에 닿음) → 바퀴 끝에 다시 시도(retry_sends 14) → 340.6 s 카트와 −4.1 mm(참 자세: pode3 342.2 s (1.311, 0.644)에서 카트 중심 0.102 m, 동쪽으로). 12-13 창 1 보고의 "다시 시도 다리가 물건 모서리를 자름"(월요일 배포에도 있음)과 같은 결함. 판이 무효(MEMSTOP)라 판정 항목에는 들지 않았다.

## 6. 사고

1. **돌던 스크립트를 고침(2건)**: 06:14 hold 묶음이 돌던 중 `run_fh4x.sh`(멈춤 파일 기다림 두 줄)와 `integ_batch.sh`(시작 번호)를 고쳤다. bash는 돌던 스크립트를 파일에서 읽어 나가므로 자리가 어긋나, hold 2판 판 스크립트가 문법 오류(끝 코드 2)로 판정 전에 끝났고, 묶음은 4판 뒤 카트 판을 건너뛰고 "batch end"를 찍었다. 2판은 손으로 판정했고(6번), 카트 5 ~ 8판은 `integ_after.sh`가 이어 돌렸다. 교훈: 돌고 있는 스크립트는 사본을 만들어 고친다.
2. **남은 bag 기록기**: 2판 판 스크립트가 중간에 끝나 bag 기록기(pid 14930)가 남아, 같은 도메인 89의 화면 판까지 기록했다. 06:2x에 껐다. 2판 bag을 판 끝(summary.json, 365.7 s)까지 잘라(`trim_bag.py`, 223322 중 148693 메시지) 다시 판정: 접촉 없음. 자르기 전 "접촉"은 화면 판 시작 때 두 로봇 자리(0.168 m)였다. 손 판정 결과는 `h4_trim/2_on`.
3. **1차 3판을 신호로 끝냄**: 06:02 1차 묶음 반복을 멈추려고 묶음 bash를 죽였더니 wsl 세션이 닫히며 돌던 3판(교착 중)까지 HUP으로 끝났다. 손 판정 끝 코드 5(결과 csv 없음, 무효). 기록상 출고 5/8, CLEAN_STUCK 1, 접촉 0.
4. **시험 파일을 비움**: 시험을 붙이는 python 한 줄에서 `newline="\\n"` 오류로 `test_zone_clean_predict.py`가 0바이트가 됨. 커밋 전이라 `git checkout`으로 되돌리고 다시 붙임.
5. **hold 5판 1차 MEMSTOP**: 판이 956 s까지 늘어지는 동안(pode2 격리 · 청소 로봇 바퀴 못 끝냄) 내가 같은 WSL에서 fleet_core 전체 시험 두 벌(kd · 통합)을, 서브에이전트가 한 벌을 돌려 남은 메모리가 1.5 GB 아래로 내려가 가드가 판을 멈춤(무효, 같은 번호 2차로 다시). 교훈: Gazebo 판과 전체 시험을 같은 WSL에서 여러 벌 겹치지 않는다.
6. **hold 7판 1차 무효**: 카트 자세 기록이 판 끝 5 s 전에 끊김(판정기 "cart not held to the end"). 같은 번호 2차 합격.
7. **화면 판 메모리 가드**: GUI + rviz 판은 남은 메모리 2 GB 아래로 내려가 584 s에 닫힘(교착 재현은 그 전에 확인).

## 7. Codex 검토

| 대상 | 지적과 처리 |
|---|---|
| OUT_DOCK 축소 86efed35f | [P1] out_in 점 keepout 밖: 전에도 드러나 있어 고치지 않음. [P1] sim 시험 2건 고침(e007524d4). [P2] nav_bench 주석만. 후속 e007524d4 결함 없음 |
| predict 647a31840 | [P1] 남이 쥔 공유 지점을 쥐지 않고 지남 → 로봇 쪽 peer 층에 기댐, 실물 README:80에서는 peer 층 꺼짐 → 실물 전 조건(9절). [P1] 집으로 피하는 다리가 stands near에 먼저 걸리는 교착: hold도 같은 순서. [P2] 피난 대기 끝에 출구를 안 봄: 옛 동작과 같음 |
| 동적 keepout ba8e8928a..bbfb031bd | [확정 P1] W → M_E 출구 구멍(`dock_openings`)은 쥐지 않은 로봇에게도 열림: 정적 마스크에도 있던 구멍. [확정 P1] 마스크 적용이 이동 명령보다 먼저라는 보장 없음: 늦으면 그 순간 열린 구역을 못 쓰는 정도. [추측 P1] 주문 취소 때 crossing 쥠이 먼저 풀릴 수 있음. [확정 P1] 실물 launch(pc.launch.py · real_pode.launch.py) 연결 없음: 일부러 실물 안 건드림. [확정 P1] Nav2 단독 실행에 `keepout_from_fleet` · `keepout_dynamic` 맞춤 검사 없음 → 실물 연결 때 할 일(9절) |
| predict 고침 dba1b390c (2회차) | [확정 P1] 이미 0.18 m 안이면 영구 대기 가능 → hold와 같음, 정책 결정(9절)과 탈출 트랙. [확정 P1] E-3까지만 쥔 순간은 못 막음 → v7에서는 출발 때 HALL을 Q2까지 한 번에 받아 실제로는 드묾, 한계로 적음. [확정 P2] 시험이 판정 함수만 부름 → f6147be8a 줄 고르기 시험 |
| f6147be8a (3회차, 상한) | [확정] 줄 고르기에서 먼저 걸러져 보내기 단계 판정은 고정 못 함. 두 단계가 같은 함수를 불러 동작 영향 없음, 커밋 제목의 "send path"는 부정확. 3회 상한이라 더 고치지 않음 |
| 동적 keepout 고침 155909c47 | 결함 없음, 기존 시험 잣대 안 느슨해짐 |
| 빠져나가기 c1e030210(서브에이전트 1회차) | [확정] 5건: 도크 안에 선 갇힌 로봇 예외 · 멈춘 빠져나가기 뒤 집 다리가 먼저 가 Q1을 놓음 → 94c10633b에서 시험 먼저 고침. W_F 노드 빠짐(의도, 도크 자리 검사가 잡음) · (b) 0.18 상한(지시대로) · 시뮬 전용을 실행 때 막지 않음(기본 꺼짐 · 실물 파일에 없음)은 고치지 않음 |
| 빠져나가기 94c10633b(2회차) | [확정 P1] 잇기가 거절되고 집 다리가 보내지면 틈 안에서 Q1을 놓을 수 있음 → 정책, 9절 |

## 8. 판 결과

(판이 끝난 뒤 채움)

## 9. 정할 것

(판이 끝난 뒤 채움)

## 10. 학원에서 이어 가기

### 10.1 브랜치 (모두 개인 origin `PJW-1/roscamp-pode-drive`에 push, main · 팀 레포 · release 안 건드림)

| 브랜치 | 끝 | 바탕 | 내용 |
|---|---|---|---|
| `fix/w-entry-west-1214` | 8e95427ae | release/demo-1214b 7c4bb9a9d | W 진입 원호 · Q1 2 cm 서쪽, 출고 구역 축소(2.1 · 2.2절) |
| `feat/keepout-dynamic-1214` | 155909c47 | ba8e8928a(W 고침 위) | 동적 keepout + 지나가기만 붙잡기 고침(2.4 · 5.3절) |
| `feat/clean-predict-1214` | f6147be8a | 86efed35f(출고 축소 위) | 청소 predict + 막다른 구석 · 비켜 주기 고침(2.3 · 5.1 · 5.2절) |
| `feat/clean-escape-1214` | 94c10633b | f6147be8a | W 옆 틈 빠져나가기(시뮬 전용) + `clean_predict_dead_end`(2.5절) |
| `test/integ-1214` | 이 문서를 넣은 커밋 | 7c4bb9a9d | 위 넷을 모두 병합한 시험 브랜치(판 결과 · 이 문서) |

### 10.2 다시 돌리는 법 (집 PC WSL 기준, 학원 PC는 경로만 바꾸면 됨)
- 빌드: `scripts/integ_build.sh`(release 빌드 위에 fleet_core · fleet_manager · pode_nav_config · fleet_gz_sim만 overlay). 예: `git archive -o /tmp/i.tar <커밋>` 뒤 `O=~/gg_build/r1214/integ3 bash integ_build.sh /tmp/i.tar <커밋> fleet_core fleet_manager pode_nav_config fleet_gz_sim`.
- 판 묶음: `TAG=<뿌리> CC=hold|predict CA_INSTALL=<overlay>/src/install bash integ_r0.sh && bash integ_batch.sh`(8판), 빠져나가기는 `esc_after.sh`의 세 줄(`esc_r0.sh` + `esc_batch.sh`, 4판).
- 판정기: final-h4 worktree의 `results/2026-12-13/final_h4/fh4_judge.py`(브랜치 test/final-h4-1213, 끝 49b45c454, push됨). `run_fh4x.sh`의 `HERE`가 그 경로를 가리킨다.
- 분석: `batch_table.sh <TAG>`(판마다 한 줄), `stuckall.py <판>...`(CLEAN_STUCK · CLEAN_ESCAPE 자리), `planpeek.py <판> <robot> <t0> <t1>`(전역 경로가 W 옆 틈을 지나는지), `rel.py`(도크 구역 놓은 자리), `ho.py`(출고 넘겨주기), `cartnear.py <판> <x> <y>`(어느 로봇이 그 점에 가장 가까이 갔나).
- 판 폴더(집 PC WSL `~/gz_runs/r1214/`): integ_1214a · integ_1214b_hold · integ_1214c_predict · integ_1214d_escape, 기준 final_h4_4dd5aec36(_b) · final_h4_wentry_*. 판 폴더는 커서 저장소에 넣지 않았다(bag 포함). 이 문서의 숫자는 그 폴더에서 읽었다.

### 10.3 다음에 할 일 (순서 권고)
1. 9절 정할 것 1번(W 옆 틈을 운반 로봇에게 막을지)부터. 월요일 실물과도 관계있다.
2. 아래 통로 한 줄 CLEAN_STUCK(5.4절)의 원인 가르기: 같은 통합 빌드로 출고 축소만 되돌린 판 / 동적 keepout만 끈 판을 4판씩.
3. predict를 계속 쓸지는 8절 predict 2차 결과와 9절 판단으로.
4. 실물 연결 전 할 일: 동적 keepout의 실물 launch 연결(pc.launch.py · real_pode.launch.py)과 Nav2 단독 실행 일치 검사(7절 Codex), peer 층이 실물에서 꺼져 있는 점(predict는 peer 층에 기댐).
