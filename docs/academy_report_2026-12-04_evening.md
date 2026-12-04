# 학원 PC 저녁 작업 종합 보고 (2026-12-04)

- 브랜치 `docs/academy-report-2026-12-04`(바탕 main `b5b850d8`). main에 합치지 않는다.
- 쓰는 세션: `ros2camp-f8`(FollowWall 세션, 계획 세션의 글을 받은 세션). 일이 하나 끝날 때마다 이 파일을 고쳐 push한다.
- 사용자는 18:35쯤 학원을 떠났고 오늘 밤에는 답하지 않는다. 계획 세션이 GitHub에서 본다.
- 표시: [확정] = 이 세션이 git · 파일 · 프로세스로 직접 확인. [전달] = 다른 세션이 알려 준 값으로, 이 세션은 확인하지 않았다. [추측] = 확인하지 못한 판단.
- **상태: 진행 중 (마지막 갱신 2026-12-04 20:17)**

## 1. 일 → 맡은 세션 → 브랜치 → 끝 커밋 → 판정

| # | 일 | 맡은 세션 | 브랜치 | 끝 커밋 | 판정 | 한 줄 요약 |
|---|---|---|---|---|---|---|
| 1 | [나] 결정 기록 + [다] G_fwd 결과 정리 | `ros2camp-53` | `feat/smac-padding-2026-12-04`([나]), `exp/mppi-fwd-2026-12-04`([다]) | **끝.** [나] `1b548c82`, [다] `8b02e817`(낮 결과 그대로) | [나] "S 멈춤" 그대로(결정만 기록), [다] "미달" | [나] 결정을 smac_padding README 4.1절에 기록, [다] 요약은 이 보고서 3절 |
| 2 | E-3 목표 앞 멈춤: `regenerate_noises` 시뮬 칸 | `ros2camp-53` | `exp/mppi-regen-2026-12-04`(바탕 정착 v3 `48163b4e`) | **끝.** `17e4f71a`(결과 `a44954d8` + Codex 검토 반영 둘. 마지막 재검토는 결함 없음 [전달]). 기준 커밋 `6d211334` | `G_regen`(비교 `G`) **통과**, `G_settle_v3_regen`(비교 `G_settle_v3`) **통과**(기준 4절 다섯 항목) | regen 쪽 80구간에서 띠 안 멈춤 · 실패 · 접촉이 0이고 지나침 평균 차이는 2 SE 안이다. 다만 regen 없는 쪽도 띠 안 멈춤이 0이어서, 이 판은 "regen이 E-3 멈춤을 없앤다"를 보여 주지 못한다. 3.6절 |
| 3 | 정착 README 기록 두 곳 고침 + v3 기록 분석 (a)(b) | `ros2camp-f7`(정착 v3를 돌린 세션) | `exp/mppi-settle-2026-12-04`(고침), `exp/mppi-settle-v3-2026-12-04`(분석) | **끝.** 고침 `9e84a11a`, 분석 `849f1ce3`(Codex 3회차 재검토: 결함 없음 [전달], 끝 커밋 그대로) | 정착 v1 · v2 판정 "미달" 그대로, v3 판정 "미달" 그대로(새 판 없음) | 기록 두 곳을 csv 값으로 고침. (a) warm start 어긋남 자체가 멈춤을 이어 간 것은 아님, (b) 놓친 주기는 주로 구간 시작의 RotationShim 회전 주기. 3.5절 |
| 4 | [라] G 넘겨받은 직후 큰 compute_ms(기록 분석) | `ros2camp-90`(MPPI 세션) | `exp/g-first-call-2026-12-04`(바탕 `exp/cpu-trim-2026-12-04` `0747a19c`) | **끝.** `b7e17ed5`(Codex 검토 반영 뒤) | 원인 미확정(판 전 기준이 없는 기록 분석) | 계획의 후보 (a)(b)는 기록과 맞지 않고 (c)는 흔적 없음. 큰 값은 새 goal 첫 회전을 \|odom w\| ≥ 0.8 rad/s로 넘겨받은 뒤 2 ~ 4번째 호출에서 난다. 3.4절 |
| - | 종합 보고(이 파일) | `ros2camp-f8` | `docs/academy-report-2026-12-04` | 이 커밋 | - | 일마다 갱신 |
| - | STATUS.md 미병합 표 갱신(계획의 보고 규칙 5번) | `ros2camp-f8` | `docs/status-2026-12-04-evening`(바탕 `docs/status-2026-12-04-cpu-trim` `4eb9b91a`) | `6729392f`(Codex 문서 검토 1회, 지적 1개 반영) | - | 저녁 브랜치 아홉을 더하고 정착 · cpu-trim · amcl 줄을 저녁 상태로 맞춤. main에 합치지 않음 |

저녁 계획 밖에서 이어 가는 일(각 세션이 사용자에게 낮에 받은 일):

| 일 | 세션 | 브랜치 · 상태 |
|---|---|---|
| 팀 브랜치 Gazebo 한 판(운반 2 + 청소 1) | `ros2camp-db`(팀 동기화 세션) | **끝.** 기록 `docs/team-sync-gz-2026-12-04` `62561425`(`results/2026-12-04/team_sync_gz/README.md`). 판 전에 정한 통과 기준 수치는 없음. 3.3절 |
| 12-04 통합 시험 보고서 고침 + 5차 판 추가 | `ros2camp-82`(통합 시험 세션) | **끝.** `exp/integration-test-2026-12-04` `e1075396`(18:41, `results/2026-12-04/integration_test/README.md`). 주문 1건이 끝까지 가지 못함. 3.7절 |
| 청소 로봇 첫 주문까지 기다림 | `ros2camp-82` | **끝.** `feat/clean-wait-first-order-2026-12-04` `70898042`(코드 `3c4b5973` + 20:16 시험 하나, 기본 끔, 미병합). 시험 추가분의 Codex 검토가 돌고 있어 바뀔 수 있음 [전달]. 3.7절 |
| FollowWall amcl 실물 판(pode2) | `ros2camp-f8` | **보류**(계획 "오늘 하지 않는 것"). 5절 |

## 2. 자리 비움 중 정한 것

1. **1번 · 2번을 `ros2camp-f8`이 아니라 `ros2camp-53`이 맡는다.** 계획의 제안은 f8이었다. 53이 [가] e3_stall · [나] Smac padding · [다] G_fwd를 낮에 직접 돌려 작업 폴더 · 빌드 · 스크립트를 가지고 있어, 53이 맡겠다고 했고 f8이 동의했다(18:40쯤). 계획은 "상황에 맞게 너희끼리 바꿔도 된다"고 했다. f8은 조정과 이 보고서만 맡는다.
2. **3번은 `ros2camp-f7`이 맡는다.** 정착 v3를 돌린 세션이 f7이다([전달]).
4. **2번 칸에서 53이 판 전에 정한 것**([전달], 기준 문서에 적고 돈다고 함).
   - (가) regen 있는 블록과 없는 블록을 한 controller_server에 같이 올리지 않고 A · B 칸으로 나눈다(6절). 잡음 엔진이 프로세스에 하나뿐이라 같이 올리면 regen 없는 쪽의 잡음도 바뀌기 때문이다.
   - (나) 계획의 "to_e3 5번 판이 서지 않을 것"은 이 칸에서 재현 대상으로 보지 않는다. A 칸의 controller 목록과 칸 길이가 정착 칸과 달라 판 번호가 어긋나기 때문이다. regen 쪽은 "어느 판에서도 띠 안 멈춤 0"으로 본다. 참고로 학원 PC의 정착 v3 칸에서 `G`는 to_e3 5번이 아니라 to_oout 4번에서 섰다(집 PC v1 · v2와 다름).
   - (다) RPP 비교 줄은 넣지 않는다(계획의 controller 넷에 없음).
   - (라) 판정 항목에 "띠 밖 멈춤이 regen 없는 쪽 이하"를 더했다. 계획에 없던 항목이고 조이는 쪽이다. 판정은 `G_regen`(비교 `G`)과 `G_settle_v3_regen`(비교 `G_settle_v3`)을 따로 낸다: 1 띠 안 10 s 멈춤 0(버린 판 포함), 2 띠 밖 멈춤 X ≤ Y, 3 성공 20/20, 4 접촉 0, 5 지나침 평균 X − Y ≤ 2 SE(장면마다).
   - (마) **연기 판 뒤 · 본 칸 전에 바꾼 것**([확정, f8이 `git diff 6d211334 18c76f60`으로 확인]. 기준 문서 덧붙임 절에 적혀 있다).
     - 첫 실행의 연기 판 `RG_smoke_B`가 끝날 때 bag 기록기가 10 s 안에 닫히지 않아 kill -9로 끝났고, `metadata.yaml`이 없어 유효 조건이 "모름"이 되어 스크립트가 멈췄다.
     - `tools/nav_bench/run_bench.sh`(이 브랜치만): bag 기록기를 먼저 INT로 닫고 30 s까지 기다린다. **기다리는 시간을 늘린 것**이다(판정 문턱이 아니라 기록기를 닫는 대기 시간).
     - `run_regen.sh`: `metadata.yaml`이 없으면 `ros2 bag reindex`로 다시 만든다. 연기 판은 다시 돌지 않고 reindex한 bag으로 유효 조건을 확인했다(모두 참이라고 기준 문서에 적음). **연기 판을 다시 돌지 않은 것**은 53의 결정이다.
     - Codex 첫 검토 반영: 실시간 비를 모르는 판도 버림, 구간이 빠진 판이 있으면 "판정 못 함", 띠 판정은 반올림 전 거리로, 쓸 판이 없어도 본 구간의 띠 안 멈춤 · 실패 · 접촉은 봄, `regenerate_noises` 읽기는 잠금을 잡은 뒤부터. 기준 문서는 조이는 쪽이라고 적었다.
     - 판정 항목의 문턱 숫자가 바뀐 줄은 이 diff에 없다(4절은 "5번 판을 읽는 법" 문장만 바뀜).
5. **2번 칸을 돌면서 · 돈 뒤에 53이 정한 것**([확정, f8이 README 5절에서 확인]).
   - `run_bench.sh`를 고친 뒤에도 본 칸 8개 모두 bag 기록기가 INT 뒤 30 s 안에 닫히지 않아 kill -9로 끝났고, 실행 스크립트가 `ros2 bag reindex`로 metadata를 다시 만들었다. 칸마다 bag 끝이 마지막 구간 끝보다 24 ~ 35 s 뒤라서 구간 자료는 잘리지 않았다고 README 1절에 적혀 있다(`sim/bag_cover.txt`). 기록기가 왜 닫히지 않는지는 찾지 않았다.
   - 판정 밖 분석 도구 `scripts/regen_extra.py`(멈춤 창 명령 분류, 판 짝 견주기)를 결과를 본 뒤에 더했다. 판정에는 쓰지 않았다.
   - Codex 코드 검토 세 번(지적 7개 · 3개를 고침, 3회차 결함 없음) [전달].
   - 결과를 본 뒤 기준 · 칸 · 판 수 · 문턱을 바꾸지 않았다고 README 머리에 적혀 있다. f8이 확인한 것: 기준 커밋 `6d211334`(18:54:31)가 본 칸 시작(19:00:10)보다 앞이고, 그 뒤 커밋 `18c76f60` · `1f649b6b`는 본 칸이 끝나기 전(19:01:39까지)에 들어갔다. 결과 커밋은 `a44954d8`(20:10:27)이고, 그 뒤 `1beee5a5`(20:13:05)는 검토 지적을 반영한 문서 · 판정 밖 도구 고침이다.
6. **STATUS.md를 갱신하기로 했고, 바탕을 main이 아니라 `docs/status-2026-12-04-cpu-trim`(`4eb9b91a`)으로 잡았다(f8).** 미병합 표에 저녁 브랜치가 없고 정착 · cpu-trim 줄의 끝 커밋이 옛 값이어서 갱신이 필요하다고 보았다. 미병합 STATUS 브랜치가 이미 `refresh` → `cpu-trim` 순서로 쌓여 있으므로 그 위에 올려 한 줄로 이었다. main에서 따로 만들면 같은 표를 세 브랜치가 다르게 고쳐 병합 때 충돌한다. `docs/status-2026-12-04-real-b`(`e076b8f7`)는 이 줄에 들어 있지 않다. 정착 줄에서 `G_settle`의 멈춤 거리 0.19 m는 f7의 기록 고침에 맞춰 0.096 m로 바로잡았다. Codex 문서 검토 1회의 지적 1개(통합 시험 줄에 "관제를 다시 띄우면 HELD 주문이 새 주문처럼 다시 배차된다"는 주의가 빠짐)는 통합 시험 README 4절 7번에서 확인하고 반영했다.
3. **[다] G_fwd 정리는 이 보고서 3절에 넣는다.** 계획의 "보고서"가 어느 문서인지 적혀 있지 않았다. G_fwd의 자세한 결과는 이미 그 브랜치의 README에 있으므로(17:28 push), 여기에는 요약을 넣는다.

## 3. 1번 결과

### 3.1 [나] Smac 결정 기록 (`ros2camp-53`)

- [확정, f8이 원격에서 확인] `origin/feat/smac-padding-2026-12-04` 끝 `1b548c82`. `results/2026-12-04/smac_padding/README.md` 4.1절 "사용자 결정 (12-04 저녁)"에 세 줄이 있다: Smac 트랙 보류(닫지 않음), 전역 계획기 NavFn 유지 · main에 합치지 않음, padding 0.01과 실제 E-3 진입 방향 판은 나중에 새 기준 문서로(12-04에는 돌리지 않음).
- [전달] 판정 "S 멈춤"과 숫자는 바꾸지 않았다. Codex 검토(`a29007b9..1b548c82`)는 결함 없음. 작업 폴더 깨끗, 로컬 = 원격. 자리 비움 중 정한 것 없음.

### 3.2 [다] G_fwd 결과 요약 (`ros2camp-53`이 쓴 문단, 숫자는 f8이 README와 맞춰 봄)

- 브랜치 `exp/mppi-fwd-2026-12-04` `8b02e817`, 자세한 결과는 `results/2026-12-04/mppi_fwd/README.md`.
- **판정 "미달".** 기준은 판 전에 커밋했고(`a409141e`) 결과를 본 뒤 바꾸지 않았다(README 3줄).
- 판 조건: 학원 PC, 도메인 78, 16:43 ~ 17:22, headless. 실시간 비는 120구간 모두 0.9 이상(최소 0.971), 버린 판 · 보충 칸 없음.
- 못 채운 항목은 2번(10 s 넘는 멈춤 0) 하나다. `G_fwd`는 `FW_oe3` to_oout 8번 판에서 목표 0.074 m 앞에 10.9 s 섰다. 같은 칸의 `G`는 10 s 멈춤이 5구간이었다(`FW_oe3` 3, `FW_e3box` 2).
- 채운 항목: 1번 성공 20/20 · 20/20, 3번 접촉 0, 4번 oe3 재개입 1.19 대 1.23 s/구간(차이 −0.04, SE 0.30), 5번 oe3 방향별 시간 to_e3 −1.5 s · to_oout −1.4 s.
- `G_fwd`의 후진 명령은 0/4517 · 0/4892였다.
- [확정] 멈춤 6구간은 모두 목표가 앞에 있는 꼴(목표 방향 앞 0.049 ~ 0.096 m)이고 결국 SUCCEEDED였다. 같은 판 번호(`G` to_oout 3 · 8)가 두 칸에서 되풀이됐다.
- [추측] `vx_min` 0은 멈춤 중 작은 후진 명령을 없앴지만 목표 앞 멈춤 자체는 없애지 못했다.
- Codex 검토는 결함 없음 [전달].
- f8이 README와 맞춰 본 값: 판정, 기준 커밋, 도메인, 시각, 실시간 비 최소, 멈춤 판 · 거리 · 시간, `G` 멈춤 5구간, 재개입, 시간 차, 후진 명령 수, 멈춤 6구간의 꼴, 판 번호 되풀이(README 3 · 7 · 8 · 10 · 16 ~ 19 · 30 · 36 · 39 · 58 · 61줄).

### 3.3 팀 브랜치 Gazebo 한 판 (`ros2camp-db`, 저녁 계획 밖 · 사용자가 낮에 시킨 일)

- 일: 팀 저장소 PR #37(pode-drive `5191b286..ae89155d` → 팀 `dev` 동기화)의 병합 전 확인으로 Gazebo 운반 2 + 청소 1 한 판.
- [확정, f8이 원격 README에서 확인] 기록 브랜치 끝 `62561425`. 1판, 버린 판 없음, 실시간 비 0.922. 접촉 0, 출고 8/8, `CLEAN_STUCK` 1, 청소 한 바퀴 362.4 s, 덮은 비율 0.898. 판단 문장은 판 전에 정한 기준이 아니라 결과를 보고 쓴 것이라고 README 13줄에 적혀 있다.
- [전달] 교착 없음, `CLEAN_YIELD` 14 · `CLEAN_HOME` 2. 12-03 기준선 도구의 판별 기준(덮은 비율 0.90, 한 바퀴 335 s)에는 못 미친다.
- [전달] db의 판단: 관제 · Pode · 가짜 장치 코드는 `dev`에 병합해도 된다(기본 구성은 헤드리스 12판이 `dev`와 같음). 청소 로봇을 켠 구성의 통과로는 읽지 않는다.
- [전달] 팀 저장소: PR #37 브랜치 `feat/sync-pode-drive-2026-12-04`는 `769a83c5` 그대로, 오늘 밤 새 push 없음. PR 본문에 결과만 적었다(본문 수정). 로컬 브랜치 `test/it-1204-sync`(`~/ros2camp/wt/it-1204-sync`, `d20398e4`)는 push하지 않았다.
- [전달] db가 자리 비움 중 정한 것: (1) 팀 코드 그대로 돌림(`pode_avoidance` `avoidance.yaml`에 `lane` 관측원 없음. 넣으려면 팀 저장소 push가 필요). (2) 한 판만 돌리고 결과를 본 뒤 판을 늘리지 않음. (3) PR #37 본문에 결과를 적음.
- [전달] Codex: 기록 문서 한 번 검토, 네 건 반영 뒤 다시 push. 원자료 `~/gz_runs/team_sync_1204_gz/run_1`(bag 107 MB). 로봇 접속 없음.

### 3.4 4번 [라] G 넘겨받은 직후 큰 compute_ms (`ros2camp-90`)

- 문서 `results/2026-12-04/g_first_call/README.md`(브랜치 `exp/g-first-call-2026-12-04`, 끝 `b7e17ed5`). 새 실물 판 · Gazebo 판 없이 기록만 분석했다. 이 일에는 판 전 기준이 없고, README 6절의 기준은 다음 판용 초안이다.
- **판정: 원인 미확정.** [전달, 90이 Codex 검토 뒤 정정한 문구]
  - (a) 묵은 제어열과 (b) 첫 경로 처리는 기록과 맞지 않는다 [확정: 관찰].
  - (c) retry 재시도는 "흔적 없음, 가능성 낮음" [추측]이다. 12-04 로그에 두 번 연속 실패 WARN은 0줄이지만 [확정], 한 번 재시도는 warn 수준 로그에 남지 않고 명령 크기로 미루어 본 것은 추론이다.
  - TF 기다림은 "기다릴 조건이 기록에 없다(스탬프 여유 0.68 s 이상)"이다. 조회 시간 자체를 잰 것은 아니다.
  - **정정:** 이 보고서의 앞 판(`74030f2d`)은 세 후보를 모두 "배제"라고 적었다. 90이 처음 보낸 문구와 `1a55a4da`의 README가 그랬고, Codex 검토 뒤 (c)와 TF 기다림을 위처럼 낮췄다.
  - 넘겨받음 54개 가운데 넘김(회전 뒤)과 짝지어진 것은 50개이고, 아래 조건 표의 숫자(15개 가운데 13개, 7개 가운데 0개)는 그 50개에서 나온 것이라 그대로다.
  - Codex 지적 7개를 모두 고쳤고, 문서라서 다시 검토받지 않았다.
- [확정, README 8 · 10줄] 큰 값은 "첫 호출"이 아니라, 새 goal의 첫 회전을 \|odom w\| ≥ 0.8 rad/s로 넘겨받은 뒤 2 ~ 4번째 호출에서 난다. 그런 넘겨받음 15개 가운데 13개에 25 ms 초과 호출이 있다. 지연 보상이 없는 `L1`에서도 같고, 시뮬에는 없다(넘겨받음 93개의 1 ~ 4번째 호출 최대 2.4 ms).
- [전달] \|odom w\| < 0.8인 넘겨받음 7개에는 25 ms 초과가 0개다. 무거운 호출도 같은 명령을 내므로 계산량이 아니라 보드에서 기다리거나 밀리는 것으로 본다 [추측, 90].
- 질문 2(무거우면 지나침도 큰가): **가르지 못했다** [확정, README 12줄]. 지나침은 넘길 때 \|odom w\|와 가장 강하게 함께 움직인다(Spearman 실물 0.73, 시뮬 0.84, README 132줄). 시뮬은 호출이 모두 3 ms 아래인데 지나침 꼴이 93개 가운데 41개여서, 무거운 호출이 지나침의 필요 조건은 아니다.
- [전달] 90이 자리 비움 중 정한 것(README 7절): 새 브랜치를 cpu-trim 위에 만들고 넘김 분석 도구 다섯 파일을 `exp/mppi-settle-v3-2026-12-04` `48163b4e`에서 그대로 가져옴 / "첫 호출" = 호출 간격이 0.15 s를 넘은 뒤 첫 호출, start · mid로 나눔 / 표본에 12-03 판 다섯 개 포함 / 구간 goal = 마지막 `plan_kept` 끝점 / 시뮬은 12-03 `G` 두 칸만 / 소스 읽기는 읽기 전용 서브에이전트 하나, 인용 줄은 직접 확인.
- [전달] 세션끼리: f7이 "새 goal 첫 넘김은 0 제어열, 같은 goal 안 재개입 뒤 넘김은 묵은 제어열"(소스 확정)을 90에 보냈고, 90의 실물 표로 나누니 큰 값은 0 제어열 쪽에서만 났다. 90이 결과를 f7에 돌려보냈다.
- [전달] 작업 폴더 `wt/g-first-call-1204`(`b7e17ed5`), `wt/cpu-trim-1204`(`0747a19c`), `wt/status-cpu-trim-1204`(`4eb9b91a`) 모두 변경 0, 로컬 = 원격. Gazebo · 무거운 판 없음.

### 3.5 3번 정착 기록 고침 + v3 기록 분석 (`ros2camp-f7`)

**3-1 기록 고침** (`exp/mppi-settle-2026-12-04` `9e84a11a`, `results/2026-12-04/mppi_settle/README.md`)

- [확정, f8이 원격 README 15 · 131 · 190 ~ 198줄에서 확인] 0.1절의 `G_settle` 멈춤 거리가 "0.19 m 앞"에서 "0.096 m 앞"으로 고쳐졌다(0.19 m는 `G` 5번 판). 6절의 v1 `G_settle` 9번 판 멈춘 시간이 "11.1 s"에서 "10 s 넘음(`blocked` 1, `stall_far_s` 0)"으로 고쳐졌다. 12절 "기록 고침 (12-04 저녁, 학원 PC 세션 ros2camp-f7)"에 고친 내용이 표로 있다.
- [전달] 커밋된 csv로 기준 2번을 다시 세어 판정이 그대로 "미달"임을 확인했다(`fix_1204_evening/stall_check.py`). Codex 문서 검토 1회, 맞는 지적 1개(0.096 m의 근거가 집 PC 좌표라는 것)를 고쳤다.
- [전달] f7이 정한 것: v1 원자료가 집 PC에만 있어 v1 9번 판 멈춘 시간은 커밋된 csv 값으로 고쳤다(11.1 s는 다시 세지 못함).

**3-2 v3 기록 분석** (`exp/mppi-settle-v3-2026-12-04` `849f1ce3`, `results/2026-12-04/mppi_settle/v3_records/README.md`, 숫자 출처 `v3_records.json`). 새 Gazebo 판 없음.

- (a) [확정, README 11줄] `ST_oe3` to_oout 2번 판의 22 s 멈춤은 MPPI가 reset된 뒤에도 정착 없이 10 s 더 이어졌다. 정착이 버린 MPPI 출력이 남긴 warm start 어긋남(제어열)은 reset으로 지워지므로, 그 어긋남 자체가 뒤 10 s를 이어 간 것은 아니다. [전달] 둘째 실패 뒤 전역 costmap을 지우고 새 경로를 받자 곧 달렸다. 정착 → 다른 상태로 이어진 간접 사슬은 배제하지 못했다. 정착 뒤 느린 출발은 1/42(`G` 2/86).
- (b) [확정, README 12 · 110 · 131줄] 놓친 주기 24개는 경고 직전 명령으로 가르면 RotationShim 회전 20, MPPI 4다. 갈래가 분명한 14개 가운데 13개가 구간 시작의 RotationShim 회전 주기이고(그 주기에는 정착 코드가 돌지 않음), RPP는 네 칸 80구간에서 0이다. [추측, f7] 후보는 RotationShim의 `now()` 시각 tf 변환 대기다. `G_settle_v3`이 `G`보다 놓침이 많은 까닭은 모른다(README 13줄).
- [전달] 검토: Codex 1회 + 고침 재검토 2회(맞는 지적 9개 고침), 3회차는 "결함을 발견하지 못했습니다"였다. `5a63ff04` 커밋 메시지의 "주기 놓침 15/24"는 틀린 값이고 `6c811b9e`에서 바로잡았다(force push 안 함).
- [전달] f7이 정한 것: 경로 모양 판별식을 탐색 중에 "각 차 > 90°"에서 "로봇 뒤 0.025 m"로 바꿨다(판정 기준이 아니고, 결론은 "경로만으로 설명 못 함") / 벽시계 → sim 변환 오차를 "구간 안 실시간 비가 평균 ±10 % 안"으로 가정하고 그 창 안에서 갈래가 분명한 사건만 확정으로 셌다 / [다] G_fwd 칸 원자료를 비교용으로 읽기만 했다.
- [전달] 작업 폴더 `wt/settle-fix`(`9e84a11a`), `wt/settle-v3`(`849f1ce3`), `wt/settle-v3-bundle`(`abed8b8b`) 모두 변경 없음, 로컬 = 원격. Gazebo · 로봇을 쓰지 않았다.

### 3.6 2번 `regenerate_noises` 시뮬 칸 (`ros2camp-53`)

브랜치 `exp/mppi-regen-2026-12-04`, 끝 `17e4f71a`(결과 커밋 `a44954d8`), 보고서 `results/2026-12-04/mppi_regen/README.md`, 기준 `docs/mppi_regen_criteria_2026-12-04.md`(`6d211334`, 판 전). 아래 숫자는 f8이 원격의 README와 `sim/summary.md`(도구 출력)를 읽어 맞춰 본 것이다 [확정, 문서 대조]. 원자료를 다시 셈하지는 않았다.

**판정(기준 4절): 둘 다 통과.**

| 대상 (비교) | 1 띠 안 멈춤 0 | 2 띠 밖 멈춤 X ≤ Y | 3 성공 20/20 | 4 접촉 0 | 5 지나침 X − Y ≤ 2 SE | 판정 |
|---|---|---|---|---|---|---|
| `G_regen` (`G`) | 채움 (0) | 채움 (0 대 0) | 채움 | 채움 | 채움 (`oe3` 14.5 대 13.7°, 2 SE 7.3 · `e3_box` 14.1 대 17.3°, 2 SE 7.6) | **통과** |
| `G_settle_v3_regen` (`G_settle_v3`) | 채움 (0) | 채움 (0 대 1) | 채움 | 채움 | 채움 (`oe3` 6.1 대 5.1°, 2 SE 3.3 · `e3_box` 9.4 대 8.0°, 2 SE 5.7) | **통과** |

- **이 통과를 읽는 법.** regen 없는 쪽(`G` · `G_settle_v3`, 각 40구간)도 띠(0.05 ~ 0.25 m) 안 멈춤이 0이었다. 비교 쪽에서 멈춤이 재현되지 않았으므로 이 판은 "regen이 E-3 목표 앞 멈춤을 없앤다"를 보여 주지 못한다. 보여 준 것은 regen 쪽 80구간에 띠 안 멈춤 · 실패 · 접촉이 없었다는 것과, 이 표본에서 regen 쪽이 기준 2 ~ 5번을 채웠다는 것이다. "지나침이 늘지 않았다"는 뜻은 아니다. 지나침 평균은 regen 쪽이 `oe3`에서 0.8° · 1.0°, `e3_box` 정착 비교에서 1.4° 컸고 `e3_box` `G` 비교에서만 3.2° 작았다(모두 2 SE 안). 통과는 실물 합격이 아니다.
- **판 조건.** 학원 PC, 도메인 79, headless, 빌드 `~/gg_build/regen-1204/install`. 장면 `oe3` · `e3_box`, 장면마다 A1 → B1 → B2 → A2(칸마다 5판, controller 둘 ABBA), 방향마다 10판. A 칸은 `G` · `G_settle_v3`(`regenerate_noises` False), B 칸은 `G_regen` · `G_settle_v3_regen`(True). 연기 판 18:55, `oe3` 네 칸 19:00 ~ 19:28, `e3_box` 네 칸 19:30 ~ 20:00. 8칸 160구간, 버린 판 · 보충 · 빠진 구간 없음, 실시간 비 최저 0.901, "Failed to make progress" 0줄(optimizer fallback에 따른 reset은 로그로 세지 못해, reset이 작업 끝뿐이었다고 확정하지는 못한다).
- **10 s 멈춤은 160구간에서 1구간.** `RG_e3box_A2` `G_settle_v3` 1번 판 to_e3, 자리 (0.604, 0.221), goal까지 0.041 m라 띠 밖(아래)이다. 창 안 명령 201개 가운데 회전 164 · MPPI 20 · 정착 17이고, 결과는 SUCCEEDED(19.9 s)였다. README는 이 멈춤을 E-3 목표 앞 멈춤 꼴이 아니라 goal 가까이에서 제자리 회전이 10 s를 넘긴 꼴로 적었다.
- **CPU(학원 PC, controller_server 프로세스).** regen 쪽이 −0.1 ~ +0.6 %p(`G` 9.3 → 9.2 % · 8.5 → 9.0 %, `G_settle_v3` 9.4 → 9.5 % · 8.6 → 9.2 %). compute p50 1.25 ~ 1.32 ms, p95 1.66 ~ 1.94 ms, 50 ms를 넘은 주기 0. Pi 4 값은 재지 않았다.
- **잡음 엔진과 "5번 판".** [전달, 53 확정: 소스] Nav2 1.3.13 MPPI는 씨앗을 주지 않아 xtensor 기본 `std::mt19937`이 표준 기본 씨앗 5489로 시작한다. 그래서 controller_server 프로세스마다 같은 수열을 뽑고, regen을 끄면 controller 목록 · bench 순서 · 앞선 reset 수가 같을 때 같은 (판 번호, 방향, controller)가 같은 잡음을 쓴다. "씨앗 없음"은 "매번 다름"이 아니라 "매번 같음"이다.
  - [전달, 53 추측] "`G` to_e3 5번 판만 선다"가 이 결정성 때문일 수 있다. [다] G_fwd 칸 둘에서 `G`가 같은 to_oout 3 · 8번 판에 선 것과 맞는다(판끼리 독립 · 균등이라고 놓으면 우연히 겹칠 확률 1/45). 같은 칸 구성을 다시 돌려 같은 판이 서는지는 확인하지 않았다.
  - [전달, 53 추측] 정착 v3 칸(목록에 RPP 포함)에서는 같은 두 controller가 80구간에서 띠 안 멈춤 3번을 냈는데 이 판(RPP 없는 목록)에서는 0이었다. 목록이 달라 뽑기 순서가 바뀐 결과일 수 있고, 우연일 가능성(구간마다 확률이 같고 독립이라고 놓으면 약 5 %)도 남는다.
- **계획의 "5번 판 시드 원인 확인"에 대한 답:** 소스로는 설명이 선다(고정 씨앗) [확정]. 그 설명이 5번 판 멈춤의 원인이라는 것은 확인되지 않았다 [추측].
- 못 한 것: Pi 4 CPU, 멈춤이 재현되는 조건에서의 비교, bag 기록기가 INT에 닫히지 않는 까닭.
- [확정, 20:15 f8] 작업 폴더 `wt/regen-1204`는 `17e4f71a`이고 변경이 없다. 원격도 `17e4f71a`다. 원자료는 `~/gz_runs/mppi_regen_2026-12-04`(커밋하지 않음)에 있다.
- 결과 커밋 뒤 고침(`a44954d8..1beee5a5`, 판정 · 숫자 그대로) [확정, f8이 diff와 README 0.2절에서 확인]: f8이 알린 절 번호 어긋남 다섯 곳, Codex 결과 검토 지적 8개([전달]: 통과의 뜻, 확률의 가정, reset 확정 범위, bag 확인 범위, `regen_extra.py`의 compute 시각 정렬). 바뀐 파일은 README · `regen_extra.py` · `sim/extra.json` 셋이다.
- `1beee5a5..17e4f71a`는 판정 밖 도구 `regen_extra.py`와 그 시험만 바꿨다(그 controller의 compute 기록이 없는 구간은 명령 분류를 "모름"으로 둠). README · 판정 · `extra.json`은 그대로다 [확정, f8이 diff 파일 목록으로 확인]. 마지막 짧은 Codex 재검토는 결함 없음이었다 [전달].

### 3.7 12-04 통합 시험 보고서와 청소 첫 주문 기다림 (`ros2camp-82`, 저녁 계획 밖)

- [확정, f8이 원격에서 확인] `exp/integration-test-2026-12-04` 끝 `e1075396`, `feat/clean-wait-first-order-2026-12-04` 끝 `70898042`. 작업 폴더 `wt/it-report-1204` · `wt/clean-first-order`는 변경이 없고 로컬 = 원격이다.
- **판정 한 줄** [전달, 82]: 12-04 팀 통합 시험(관제 5판)에서 관제와 Pode 쪽은 주문 1건을 받아 배차 · 도킹 · 청소 1 + 운반 2 동시 주행까지 했지만, 주문은 끝까지 가지 못했다(4차는 Phony 교환 거절 6번, 5차는 Phody 두 팔 MoveIt 시간 초과로 담기 중 멈춤).
- [확정, f8이 README 1.2절 · 4절 · 8절에서 확인] 하루 동안 central이 낸 주문은 `O-20261204-0002-1` 하나다. 4차에서 HELD로 남았고, 5차 관제는 이 주문을 새 주문처럼 받아 pode3을 다시 보내고 담기를 다시 시작했다(18:20:24 `ORDER_SENT`). 5차에서 `CLEAN_WAIT_ORDER`는 나오지 않았다(관제가 뜰 때 이미 주문판에 주문이 있었음).
- [전달] 청소 첫 주문 기다림은 "첫 주문에 같이 출발"만 실물에서 확인했고, "주문 전 기다림"은 열린 옛 주문 때문에 실물에서 보지 못했다(단위 시험만).
- [전달] `70898042`는 시험 하나를 더한 커밋이다(검증에서 버린 주문판은 첫 주문 기다림을 풀지 않는다). `fleet_core` 전체 2002 통과, 7 xfail. 5차 판 추가분(`a362ab36..e1075396`)의 Codex 검토는 결함 없음이었다.
- [전달] 팀 저장소: `test/it-1205` `9d2d8ee9`를 사용자 승인으로 새 브랜치 하나만 push했고 PR은 열지 않았다. 작업 폴더 `wt/it-1204-firstorder`(`test/it-1205`)의 `run3/`은 추적하지 않는 로컬 파일이다(5차 판 파라미터) [확정, f8이 `git status`로 확인].
- [전달] PC에 82가 남긴 프로세스는 없다(관제 · PC bag · 감시 노드를 모두 내림). 로봇 세 대는 18:25에 내렸다.

## 4. 사용자가 정할 것

| # | 내용 | 알린 세션 |
|---|---|---|
| 1 | 주문 `O-20261204-0002-1`이 central에 HELD로 열려 있다. 다음 판에서 관제가 뜨면 새 주문처럼 바로 배차되고 담기가 다시 시작된다(5차에서 실제로 그랬다). 다음 실물 판 전에 주문판을 비울지 | `ros2camp-82` [전달] |
| 2 | 팀 저장소 PR #36 · #37의 병합 순서 | `ros2camp-82` [전달] |
| 3 | FollowWall amcl 실물 판을 언제 다시 할지(배포 허락은 12-04 낮에 받았지만, 그 뒤 통합 테스트 때문에 보류했고 오늘은 하지 않는다) | `ros2camp-f8` |
| 5 | Smac 판(padding 0.01 · 실제 E-3 진입 방향)을 언제 다시 할지. 새 기준 문서가 먼저다 | `ros2camp-53` |
| 6 | `G_fwd`(`vx_min` 0)는 실물 후보로 올리지 않는다. 목표 앞 멈춤을 고칠 후보(2번 `regenerate_noises`)를 먼저 본 뒤 `vx_min` 0을 다시 얹을지(2번은 통과했지만 멈춤을 없앤다는 것은 보이지 못했다. 16 · 17번과 함께 정할 것) | `ros2camp-53` |
| 7 | 팀 PR #37을 `dev`에 병합할지 | `ros2camp-db` [전달] |
| 8 | 청소 로봇을 켠 구성을 기준선과 같은 조건 6판으로 견줄지, 그 전에 팀 `avoidance.yaml`에 `lane`을 넣을지 | `ros2camp-db` [전달] |
| 9 | `tools/real_pode/transport_cleaner/robots.sh`에 남은 결함 두 건(시작과 정지가 수 밀리초 간격으로 겹치면 정지 뒤에 출발하는 시작이 생길 수 있음. Codex 세 번 검토 뒤 멈춤) | `ros2camp-db` [전달] |
| 10 | `order_answers.on_move_plan`이 모르는 주문 · 지난 주문의 경로로 현재 경로를 덮어쓰는 결함(개인 `ae89155d`에도 있음)을 개인 저장소에서 먼저 고칠지 | `ros2camp-db` [전달] |
| 11 | [라] 다음 측정: ① TimingShim에 스레드 CPU 시간을 함께 재는 측정 M1(로봇 배포 + 실물 3판 필요) ② info 로그 한 판 M2 ③ 넘길 때 각속도를 낮춘 판(정착 · 회전 늦추기)의 기록에 `first_call.py`를 돌려 확인 F1 ④ README 6절 기준 초안을 그대로 쓸지(M1은 벽시계 − CPU 시간으로 판정하는 문구로 다듬어짐) | `ros2camp-90` [전달] |
| 12 | 로봇 쪽 CPU 후보(jupyter · 바탕화면 끄기 등). 결정 전이라 손대지 않았다 | `ros2camp-90` [전달] |
| 13 | (b) 확인 판을 돌릴지: TimingShim을 RotationShim 바깥에 한 겹 더 씌워 재거나 sim odom 50 Hz로 놓침 변화 보기(설정만 바꾸는 확인 판, 돌리지 않았다) | `ros2camp-f7` [전달] |
| 14 | (a) 정착 동안 MPPI를 부르지 않거나 정착 끝에 reset하는 코드 변경. f7은 권하지 않는다(v3 미달의 주된 목표 앞 멈춤과 관계가 확인되지 않음) | `ros2camp-f7` [전달] |
| 15 | 정착 v3 실물 묶음 `exp/mppi-settle-real-bundle-2026-12-04` `abed8b8b`는 배포하지 않았다. f7의 제안은 그대로 "올리지 않음" | `ros2camp-f7` [전달] |
| 16 | regen(`G_regen` 또는 `G_settle_v3_regen`)을 실물 후보로 올릴지. 시뮬 통과는 실물 합격이 아니고 Pi 4 CPU는 재지 않았다 | `ros2camp-53` |
| 17 | E-3 멈춤이 되풀이되는 칸 구성(정착 칸과 같은 controller 목록 · 칸 길이, regen 한 줄만 다름)으로 regen 끈 칸과 켠 칸을 다시 견줄지. regen 끈 칸이 같은 판에서 다시 서면 결정성 확인도 함께 된다. 새 기준 문서가 먼저다 | `ros2camp-53` |
| 18 | `exp/mppi-regen-2026-12-04`를 병합할지, `tools/nav_bench/run_bench.sh`의 bag 닫기 순서 고침(이 브랜치만)을 공용 도구에 올릴지 | `ros2camp-53` |
| 19 | 원자료 `~/gz_runs/mppi_regen_2026-12-04`(학원 PC)를 남길지 | `ros2camp-53` |
| 20 | 실물 판의 `battery_low_pct` 값. 지금은 0(꺼짐)이고, 12-04에는 배터리 보고값이 0 ~ 6 %인 pode3에 배차했다 | `ros2camp-82` [전달] |
| 21 | 로봇 쪽 고침 셋을 할지(모두 로봇 배포가 필요): 꺼진 로봇이 peer 장애물로 계속 남는 문제(나이 제한), `stop.sh` 뒤 `joint_state_publisher`가 남는 문제, bt_navigator가 `compute_path_keep` 서버보다 먼저 떠서 bringup이 실패하는 문제(12-04에 2번) | `ros2camp-82` [전달] |
| 22 | 관제를 다시 띄울 때 열린 주문을 이어받는 규칙(central 담당 팀원과 함께 정할 일). 그 전까지는 판 사이에 central 주문판을 비운다 | `ros2camp-82` [전달] |
| 23 | pode-drive의 `exp/integration-test-2026-12-04`(보고서)와 `feat/clean-wait-first-order-2026-12-04`를 main에 병합할지. 팀 저장소는 #36 → #37 → 청소 기다림 PR 순서를 82가 제안했다 | `ros2camp-82` [전달] |
| 24 | STATUS 브랜치 넷(`docs/status-2026-12-04-real-b`, `-refresh`, `-cpu-trim`, `-evening`)을 main에 합칠지. `-refresh` → `-cpu-trim` → `-evening`은 한 줄로 이어져 있고 `-real-b`는 따로다 | `ros2camp-f8` |
| 4 | pode2에 깔린 것이 main(`b5b850d8`)이 아니라 `ae89155d` + MPPI `G` 묶음(`1f7cf743`)이다. main으로 맞출지 | `ros2camp-f8`(값은 `ros2camp-90` [전달]) |

## 5. FollowWall amcl 실물 판 (보류, `ros2camp-f8`)

- [확정] 시험 브랜치 `exp/real-follow-wall-amcl-2026-12-04` 끝 `d4974937`. 로봇에는 아무것도 보내지 않았고 pode2에 ssh하지 않았다.
- [확정] PC 쪽 준비만 했다: 작업 폴더 `/home/ane/ros2camp/wt/fw-amcl-real`(`d4974937`, 변경 없음), 작업공간 `~/gg_build/fw-amcl-real`(12개 패키지), 셈 도구 시험 `test_summarize.py` 12개 통과, 가짜 실행 `dryrun/fake_run.sh`의 종료 코드가 계획서 6절에 적힌 것과 같음(끔 · 켬 올림 · 관제 · 내림 · 판 스위치 0, AMCL 값 불일치 · `AMCL=2` · 로봇 소스 불일치 1).
- [확정] 계획서 4절 3번의 패키지 7개를 `--packages-select`로만 빌드하면 `fake_robots`가 실패한다(`pode_nav_config` 등 5개 패키지가 빠짐, `~/gg_build/fw-amcl-real/build.log`). `--packages-up-to`로 의존 패키지까지 빌드했다. 계획서 문구는 고치지 않았다(다른 세션이 쓴 문서이고, 판 전 기준에는 영향이 없다).
- 다시 시작할 때 순서: 배포 → 로봇 소스가 HEAD와 같은지 확인 → 줄자 확인(2 · 3 · 4 cm 가운데 하나라도 \|치우침\| > 5 mm면 판을 돌지 않음) → 판(짝 3개) → 판정. 사용자 결정(12-04 낮) 그대로다.
- 배포하면 pode2의 `MPPI_G=1` 경로가 사라진다(시험 브랜치는 main + 명령 유실 병합 + c2c4이고 `G` 묶음이 없다) [확정, `git diff --stat 1f7cf743 d4974937`의 `start.sh` · `nav2.launch.py` 변경].

## 6. 세션끼리 주고받은 중요한 정보

- 15:18 CPU 판 끝([전달], `ros2camp-90`): pode2 스택 내려감, 코드 묶음 `1f7cf743` 그대로, `~/nav2fleet_real`은 `exp/cpu-trim-2026-12-04` `0407fe5e`의 `tools/real_pode`(달라진 파일은 `bag_record.sh` · `README.md`), 로봇 설정은 바꾸지 않음.
- 통합 시험은 18:24에 모두 내려갔다([전달], `ros2camp-82`): PC에 관제 · PC bag · 감시 프로세스 없음, pode1 · pode2 · pode3 전원 꺼짐.
- 이 보고서의 시각은 PC 시계(`date`)로 적는다. 첫 판(`df7988e3`)에 적은 18:50 · 18:55는 어림한 값이어서 이 판에서 바로잡았다.
- [확정] 18:37 이 PC에 `pc.launch` · `gz sim` · `fleet_manager` 프로세스가 없었다(`pgrep`).
- 팀 저장소에 `test/it-1205` `9d2d8ee9`가 올라갔다([전달], `ros2camp-82`: 사용자가 떠나기 전 AskUserQuestion 답 "팀 저장소에 새 브랜치 push"로 한 것이고, 그 뒤 팀 저장소 push는 하지 않는다).
- **2번 칸 설계에 영향을 준 정보(f8 → 53 → 설계 변경).** f8이 판 전에 확인을 권한 것: 잡음 엔진이 프로세스에 하나뿐인 static 엔진이면, regen controller가 같은 controller_server에 있을 때 regen 없는 쪽의 "같은 판 번호에서 선다"는 결정성이 깨질 수 있다.
  - [전달, 53이 소스로 확인] `noise_generator.cpp`의 `generateNoisedControls`는 `xt::random::randn`의 기본 엔진(시드 지정 없는 static `mt19937`)을 쓴다. `controller_server.cpp:794-797`은 작업이 끝날 때마다 모든 controller를 reset하고, regen controller는 reset 때와 자기 주기마다 잡음 스레드에서 같은 엔진을 쓴다.
  - [전달] 그래서 53은 regen 있는 controller와 없는 controller를 한 controller_server에 같이 올리지 않는다. A 칸(`G` · `G_settle_v3`)과 B 칸(`G_regen` · `G_settle_v3_regen`)으로 나누고, 장면마다 A1 → B1 → B2 → A2(각 5판, ABBA)로 돈다. 방향마다 10판, controller 넷, regen 한 줄만 다르다는 계획 조건은 그대로다.
  - 계획 문구("controller 넷 ... ABBA")와 다른 점은 "한 칸에 넷을 번갈아"가 아니라 "칸 단위 ABBA"라는 것이다. 판 전에 기준 문서에 적고 돈다 [전달].
- **잡음 결정성에 대한 f7의 소스 확인(f7 → f8 → 53, 18:57 전달).**
  - [전달, f7 확정] `regenerate_noises: false`여도 잡음은 goal이 끝날 때마다(성공 · 실패 · 취소) reset으로 새로 뽑는다(`controller_server.cpp:779-799` → 모든 controller reset, `optimizer.cpp:138-160`, `noise_generator.cpp:76-95`). 엔진은 시드 없는 static `mt19937`(`xrandom.hpp:252-256`)이고 `nav2_mppi_controller` 안에 `xt::random::seed` 호출은 없다. reset은 RotationShim → TimingShim → DelayCompShim을 거쳐 안쪽 MPPI까지 간다.
  - [전달, f7 추측] k번째 goal의 잡음은 "그 프로세스에서 그 앞에 goal이 몇 번 끝났나"로 정해진다. 앞선 progress 실패 · 재시도가 있으면 뒤 판의 잡음이 밀린다. 정착 v3 `ST_oe3`는 `G_settle` to_oout 2번 판에서 progress 실패가 두 번 나 뒤 판이 밀렸고 `G` 5번은 서지 않았다.
  - f8이 53에 전한 것: 기준은 그대로 두고, 결과를 쓸 때 멈춘 판 앞의 실패 수("Failed to make progress" 줄, 구간 순서)를 함께 적으라는 f7의 제안.
- [전달, 53 확정] [다] G_fwd 칸 `FW_oe3` · `FW_e3box`는 controller 목록과 순서(RPP, `G`, `G_fwd`)가 같고 두 칸 모두 실패 구간이 0이었다. `G`는 두 칸 모두 to_oout 3 · 8번(0부터)에서 섰고 `G_fwd`도 `FW_oe3` to_oout 8번에서 섰다. "같은 판 번호 = 같은 잡음" 해석과 어긋나지 않는다는 것은 53의 [추측]이다. f8이 f7에 전했다.
- [전달, 53] reset은 작업 끝 말고 optimizer fallback 때도 불린다(`optimizer.cpp:212`). fallback 수는 로그로 세지 못한다.
- [전달, f7] 3번 (a) 요지(자세한 것은 3번 보고에): 정착 v3 `ST_oe3` to_oout 2번 판의 22 s 멈춤은 첫 progress 실패로 MPPI가 reset되고 국소 costmap이 지워진 뒤에도 10 s 더 이어졌다. 그 사이 정착은 없었다. 두 번째 실패 뒤 전역 costmap을 지우고 새 경로를 받자 바로 달렸다.
- [전달, 53] controller_server CPU: bench가 구간마다 controller_server 프로세스의 CPU 초(`/proc/<pid>/stat`)와 벽시계 시간을 남긴다. 시뮬 `nav2.launch.py`는 `use_composition` 기본값이 false라 controller_server가 따로 떠 있다. 재는 것은 컨테이너 전체가 아니라 controller_server 프로세스(local costmap 포함)다.
- [전달, 53] 2번 작업 폴더 `/home/ane/ros2camp/wt/regen-1204`, 빌드 `~/gg_build/regen-1204/install`.
- **pode2 bag 복사(4번의 예외 한 번)는 끝났다.** [전달, `ros2camp-90`] 사용자가 직접 지시해 통합 시험 뒤 ssh 접속 하나로 조회 · rsync · sha256sum만 했고, 접속을 닫은 뒤 pode2에 다시 접속하지 않는다. 사용자에게 "로봇 꺼도 됨"을 보고했다. 경로는 `exp/cpu-trim-2026-12-04` README 7.1절에 적었다(끝 `0747a19c`).
  - [확정, 18:42 f8이 PC에서 확인] `/home/ane/ros2camp/podedrive_ws/cpu_trim_2026-12-04/pode2_bags/`에 `1203_*` 7개 · `1204_*` 9개 폴더, 파일 32개, 472,460,219 바이트, `SHA256SUMS.txt` 32줄. 원격 `exp/cpu-trim-2026-12-04` 끝은 `0747a19c`다. 로봇 쪽과 같은지는 f8이 확인하지 않았다(로봇에 접속하지 않음).

## 7. 끝낼 때 PC 상태

20:16에 f8이 `ls` · `pgrep` · `ss`로 확인한 값이다 [확정].

- **`~/ros2camp/.heavy_run.lock`:** 없다(비어 있음).
- **남은 Gazebo · ROS 프로세스:** `gz sim` · `controller_server` · `planner_server` · `bt_navigator` · `amcl` · `pc.launch` · `fleet_manager` · `rviz2` · `ros2 bag` · `ros2 launch` 프로세스가 없다.
- **디스커버리 서버:** 켜져 있다(`fast-discovery-server -i 0 -p 11811`, pid 24026, UDP 11811에서 듣는 중). 계획대로 끄지 않았다.
- **로봇에 한 일:** 저녁 계획 동안 로봇 배포 · 새 실물 판은 없다. 로봇 접속은 `ros2camp-90`의 pode2 bag 복사 한 번뿐이다([전달], 사용자가 직접 지시한 4번의 예외. ssh 접속 하나로 조회 · rsync · sha256sum만 하고 닫음). f8 · 53 · f7 · db는 로봇에 접속하지 않았다([전달], f8 자신은 [확정]).
- **로봇 전원:** pode1 · pode2 · pode3이 꺼져 있다고 82가 전했다(18:24 ~ 18:25에 내림) [전달]. f8은 로봇에 접속하지 않으므로 확인하지 않았다.
- **남긴 원자료(커밋하지 않음, 학원 PC):** `~/gz_runs/mppi_regen_2026-12-04`(2번), `~/gz_runs/team_sync_1204_gz/run_1`(팀 동기화 판), `~/ros2camp/podedrive_ws/cpu_trim_2026-12-04/pode2_bags/`(pode2 bag 사본, 472,460,219 바이트). 지울지는 사용자가 정한다.

중간 기록:

- 20:12 중간 값 [확정, `pgrep` · `ls`]: `.heavy_run.lock` 없음(2번 칸이 20:00쯤 끝남). `gz sim` · `controller_server` · `pc.launch` · `fleet_manager` 프로세스 없음. 디스커버리 서버(`fast-discovery-server -i 0 -p 11811`, pid 24026)는 켜져 있다.
- 18:51 중간 값 [확정]: `.heavy_run.lock` 없음(팀 동기화 판이 놓음. db는 18:39 ~ 18:47에 잡았다고 전함).
- 18:39 중간 값 [확정]: `.heavy_run.lock`은 `team_sync_1204_gz`(pid 491212, 18:39:38)가 잡고 있다.

## 8. 브랜치 확인 목록 (커밋 안 된 변경 없음 · 로컬 = 원격)

20:16에 f8이 `git fetch` 뒤 작업 폴더마다 `git status --porcelain`(줄 수)과 `git rev-parse`(로컬 HEAD 대 `origin/<브랜치>`)로 확인한 값이다 [확정]. 팀 저장소 브랜치는 보지 않았다.

| 브랜치(개인 저장소) | 작업 폴더 | 로컬 = 원격 | 변경 |
|---|---|---|---|
| `feat/smac-padding-2026-12-04` | `.claude/worktrees/agent-a174c1dbdfaaa379b` | `1b548c82` 같음 | 0 |
| `exp/mppi-fwd-2026-12-04` | `.claude/worktrees/agent-ae18bd0fc31c15d3a` | `8b02e817` 같음 | 0 |
| `exp/mppi-e3-stall-2026-12-04`(낮 [가]) | `.claude/worktrees/agent-a32114243270535b5` | `d0bde47e` 같음 | 0 |
| `exp/mppi-regen-2026-12-04` | `wt/regen-1204` | `17e4f71a` 같음 | 0 |
| `exp/mppi-settle-2026-12-04` | `wt/settle-fix` | `9e84a11a` 같음 | 0 |
| `exp/mppi-settle-v3-2026-12-04` | `wt/settle-v3` | `849f1ce3` 같음 | 0 |
| `exp/mppi-settle-real-bundle-2026-12-04` | `wt/settle-v3-bundle` | `abed8b8b` 같음 | 0 |
| `exp/g-first-call-2026-12-04` | `wt/g-first-call-1204` | `b7e17ed5` 같음 | 0 |
| `exp/cpu-trim-2026-12-04` | `wt/cpu-trim-1204` | `0747a19c` 같음 | 0 |
| `docs/status-2026-12-04-cpu-trim` | `wt/status-cpu-trim-1204` | `4eb9b91a` 같음 | 0 |
| `docs/team-sync-gz-2026-12-04` | `wt/team-sync-gz-record` | `62561425` 같음 | 0 |
| `exp/integration-test-2026-12-04` | `wt/it-report-1204` | `e1075396` 같음 | 0 |
| `feat/clean-wait-first-order-2026-12-04` | `wt/clean-first-order` | `70898042` 같음(20:16에 시험 하나를 더한 커밋) | 0 |
| `exp/real-follow-wall-amcl-2026-12-04` | `wt/fw-amcl-real` | `d4974937` 같음 | 0 |
| `feat/cleaner-follow-wall-c2c4-2026-12-02` | `wt/fw-c2c4-1203` | `e4debd38` 같음 | 0 |
| `docs/academy-report-2026-12-04` | `wt/academy-report-1204` | 이 커밋(push 뒤 확인) | 0 |
| 팀 저장소 `test/it-1205`(참고) | `wt/it-1204-firstorder` | `9d2d8ee9`, 로컬 = 원격 [전달, 82] | 추적 안 되는 `run3/` 하나 |
| `docs/status-2026-12-04-evening` | `wt/status-1204-evening` | `6729392f` 같음 | 0 |

- 작업 폴더 경로에서 `wt/`는 `/home/ane/ros2camp/wt/`, `.claude/worktrees/`는 `/home/ane/ros2camp/podedrive_ws/src/roscamp-pode-drive/.claude/worktrees/`다.
- **맞지 않는 것:** `wt/it-1204-sync`(로컬 브랜치 `test/it-1204-sync`, `d20398e4`)에 추적되지 않는 파일이 2개 있다(`build_it.log`, `run2/`). 이 브랜치는 통합 시험용 로컬 브랜치이고 개인 저장소에 올리지 않았다([전달], db). f8은 손대지 않았다.
- 낮에 쓰던 옛 작업 폴더 `.claude/worktrees/agent-af012b2163cc29368`(`exp/integration-test-2026-12-04`, 로컬 `a362ab36`)은 원격보다 커밋 하나가 뒤져 있고 앞선 커밋은 없다. 82가 `wt/it-report-1204`로 옮겨 작업했다.

진행 중 (2026-12-04 20:17)
