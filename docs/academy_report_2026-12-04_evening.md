# 학원 PC 저녁 작업 종합 보고 (2026-12-04)

- 브랜치 `docs/academy-report-2026-12-04`(바탕 main `b5b850d8`). main에 합치지 않는다.
- 쓰는 세션: `ros2camp-f8`(FollowWall 세션, 계획 세션의 글을 받은 세션). 일이 하나 끝날 때마다 이 파일을 고쳐 push한다.
- 사용자는 18:35쯤 학원을 떠났고 오늘 밤에는 답하지 않는다. 계획 세션이 GitHub에서 본다.
- 표시: [확정] = 이 세션이 git · 파일 · 프로세스로 직접 확인. [전달] = 다른 세션이 알려 준 값으로, 이 세션은 확인하지 않았다. [추측] = 확인하지 못한 판단.
- **상태: 진행 중 (마지막 갱신 2026-12-04 19:00)**

## 1. 일 → 맡은 세션 → 브랜치 → 끝 커밋 → 판정

| # | 일 | 맡은 세션 | 브랜치 | 끝 커밋 | 판정 | 한 줄 요약 |
|---|---|---|---|---|---|---|
| 1 | [나] 결정 기록 + [다] G_fwd 결과 정리 | `ros2camp-53` | `feat/smac-padding-2026-12-04`([나]), `exp/mppi-fwd-2026-12-04`([다]) | **끝.** [나] `1b548c82`, [다] `8b02e817`(낮 결과 그대로) | [나] "S 멈춤" 그대로(결정만 기록), [다] "미달" | [나] 결정을 smac_padding README 4.1절에 기록, [다] 요약은 이 보고서 3절 |
| 2 | E-3 목표 앞 멈춤: `regenerate_noises` 시뮬 칸 | `ros2camp-53` | `exp/mppi-regen-2026-12-04`(바탕 정착 v3 `48163b4e`) | 진행 중(본 칸 코드 `18c76f60`) | - | 기준 문서 `docs/mppi_regen_criteria_2026-12-04.md`. 연기 판 18:55:02(`6d211334`), 본 칸 `RG_oe3_A1` 19:00:10 시작(`18c76f60`) [확정, `commits.txt`]. 도메인 79 |
| 3 | 정착 README 기록 두 곳 고침 + v3 기록 분석 (a)(b) | `ros2camp-f7`(정착 v3를 돌린 세션) | `exp/mppi-settle-2026-12-04`, `exp/mppi-settle-v3-2026-12-04` | 진행 중 | - | Gazebo 없이 기록만 |
| 4 | [라] G 첫 호출 직후 큰 값(기록 분석) | `ros2camp-90`(MPPI 세션) | 새 브랜치(이름은 90이 정함) | 진행 중 | - | 맡음. pode2 bag 복사 끝(6절), 새 실물 판 없이 기록 분석 |
| - | 종합 보고(이 파일) | `ros2camp-f8` | `docs/academy-report-2026-12-04` | 이 커밋 | - | 일마다 갱신 |

저녁 계획 밖에서 이어 가는 일(각 세션이 사용자에게 낮에 받은 일):

| 일 | 세션 | 브랜치 · 상태 |
|---|---|---|
| 팀 브랜치 Gazebo 한 판(운반 2 + 청소 1) | `ros2camp-db`(팀 동기화 세션) | **끝.** 기록 `docs/team-sync-gz-2026-12-04` `62561425`(`results/2026-12-04/team_sync_gz/README.md`). 판 전에 정한 통과 기준 수치는 없음. 3.3절 |
| 12-04 통합 시험 보고서 고침 + 5차 판 추가 | `ros2camp-82`(통합 시험 세션) | [전달] `exp/integration-test-2026-12-04`(18:04 push `a362ab36`, 고치는 중) |
| 청소 로봇 첫 주문까지 기다림 | `ros2camp-82` | [전달] `feat/clean-wait-first-order-2026-12-04` `3c4b5973`(기본 끔, 미병합, 시험 하나 더해 push 예정) |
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

## 4. 사용자가 정할 것

| # | 내용 | 알린 세션 |
|---|---|---|
| 1 | 주문 `O-20261204-0002-1`이 central에 HELD로 열려 있다. 다음 판에서 관제가 뜨면 바로 배차된다 | `ros2camp-82` [전달] |
| 2 | 팀 저장소 PR #36 · #37의 병합 순서 | `ros2camp-82` [전달] |
| 3 | FollowWall amcl 실물 판을 언제 다시 할지(배포 허락은 12-04 낮에 받았지만, 그 뒤 통합 테스트 때문에 보류했고 오늘은 하지 않는다) | `ros2camp-f8` |
| 5 | Smac 판(padding 0.01 · 실제 E-3 진입 방향)을 언제 다시 할지. 새 기준 문서가 먼저다 | `ros2camp-53` |
| 6 | `G_fwd`(`vx_min` 0)는 실물 후보로 올리지 않는다. 목표 앞 멈춤을 고칠 후보(2번 `regenerate_noises`)를 먼저 본 뒤 `vx_min` 0을 다시 얹을지 | `ros2camp-53` |
| 7 | 팀 PR #37을 `dev`에 병합할지 | `ros2camp-db` [전달] |
| 8 | 청소 로봇을 켠 구성을 기준선과 같은 조건 6판으로 견줄지, 그 전에 팀 `avoidance.yaml`에 `lane`을 넣을지 | `ros2camp-db` [전달] |
| 9 | `tools/real_pode/transport_cleaner/robots.sh`에 남은 결함 두 건(시작과 정지가 수 밀리초 간격으로 겹치면 정지 뒤에 출발하는 시작이 생길 수 있음. Codex 세 번 검토 뒤 멈춤) | `ros2camp-db` [전달] |
| 10 | `order_answers.on_move_plan`이 모르는 주문 · 지난 주문의 경로로 현재 경로를 덮어쓰는 결함(개인 `ae89155d`에도 있음)을 개인 저장소에서 먼저 고칠지 | `ros2camp-db` [전달] |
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

- 끝날 때 채운다: `.heavy_run.lock`, 남은 Gazebo · ROS 프로세스, 디스커버리 서버(192.168.0.252:11811), 로봇에 한 일.
- 18:51 중간 값 [확정]: `.heavy_run.lock` 없음(팀 동기화 판이 놓음. db는 18:39 ~ 18:47에 잡았다고 전함).
- 18:39 중간 값 [확정]: `.heavy_run.lock`은 `team_sync_1204_gz`(pid 491212, 18:39:38)가 잡고 있다.

## 8. 브랜치 확인 목록 (커밋 안 된 변경 없음 · 로컬 = 원격)

- 끝날 때 채운다.

진행 중 (2026-12-04 19:00)
