# 월요일(12-14) 학원 실물 준비물 한 장

> **먼저 읽을 것(12-14 02:40 창 2):** 최종 한 장 [`final_1214.md`](final_1214.md): 배포 코드 `4dd5aec36`, 켜는 기능, 판 결과(마지막 H4는 1판 합격 · 2판 불합격 · 3 ~ 7판 못 돌림), 남은 위험 9개, 0 ~ 8단계, 창 2 작업 기록과 이어 할 명령.
> **정함(사용자 12-13 15:55): 월요일은 ② `release/demo-1214b`로 간다.** 지금 끝 `7c9fd2652`(`d71384f17` + 시뮬 AMCL 실물 값 두 커밋, 시뮬 파일만). ①은 쓰지 않는다. 아래 ① 기준 설명과 "후보 둘" 절은 고르기 전 기록이다. W 근처 출구 갇힘은 고쳐서 가며, 고침이 들어가면 ② 끝 커밋이 바뀐다.
> **정함(사용자 12-13 16:05): W 출구 갇힘은 "가"로 고친다.** 관제 스위치 `dock_exit_replan`(기본 꺼짐): 로봇이 자기 도크 위에서 계획기 출구 다리(W → M_E)가 막히면 그 로봇에게 그 다리만 닫고, 둘레 고정 길은 막힘 표시하지 않고, 물러나기 · CheckClear 없이 고정 길(W → W_X → 급행)로 다시 고른다. Gazebo 2판(`r5def` 장면, 스위치 켬)이 합격하면 ②에 넣고 `demo_1214.conf`에서 켠다. 불합격이면 넣지 않는다. **운영 전제: 고정 길 위에 물건을 두지 않는다**(5절 운영 규칙).
> **넣음(12-13 17:0x): ② 끝은 이제 `91efe5603`**(`ccb6c0993` + 프로필 주석 한 줄 + Gazebo 판정기 고침, `7c9fd2652`에서 fast-forward, 관제 `pc/fleet_core` · 실물 실행기 `tools/real_pode/transport_cleaner` · 결과 기록만 바뀜, 로봇 코드 그대로). `demo_1214.conf`에 `DOCK_EXIT_REPLAN=true`. Gazebo `r5def` 장면 스위치 켬 2판 모두 PASS(출고 8/8, 접촉 0, 모두 IDLE)였지만, **두 판 모두 W 출구 갇힘 조건이 생기지 않아 고침이 한 번도 작동하지 않았다**(`DOCK_EXIT_PLAN_FAIL` 0). 작동 경로는 단위 시험으로만 확인했다. 끄려면 `DOCK_EXIT_REPLAN=false`(관제 파라미터라 `fleet.sh` 앞에). 기록: `results/2026-12-13/dock_exit/README.md`.
> **12-13 18:30 지시(창 2 정리):** release에는 합격한 것만 합친다(TB 키트 · 실물 폭 바퀴 · `clean_avoid` 기본 띠(창 1 A3) · 돌아가기 고침(창 1 B3)). 합칠 때마다 R0 프로필 · R1 빌드 · R2 관련 시험 묶음을 돌리고 끝 커밋을 이 줄에 적는다. **지금 ② 끝: 코드 `4dd5aec36`**(12-14 00:4x. 브랜치 끝은 합치기 기록(`results/`) 커밋으로 바뀐다, 12-14 00:44 `7c4bb9a9d`. 기록 `results/2026-12-13/release_merge/` 1 ~ 7절). 들어간 것: Gazebo goal controller 인자(시뮬만) · 실물 폭 바퀴(시뮬만) · TB 키트(`NAV_CTL=tb`로만 켜짐, `demo_1214.conf` 기본 `NAV_CTL=a3g` 그대로) · **`clean_avoid` 기본 띠(사용자 12-13 23:45 결정으로 켬,** A3 불합격은 가장자리 바퀴 동쪽 벽 탓이고 `clean_avoid` 항목은 5판 합격) · 키트 `CLEAN_AVOID` 키. 프로필은 가장자리 바퀴 0 · 원호 0이다. 창 1 가장자리 틈 0.045 고침은 **불합격**(12-14 01시대 창 1: e0 4판이 남동 모서리 원호를 빠져나와 북쪽으로 갈 때 벽에 닿음, 합격한 판도 최소 틈 1.0 · 0.9 · 4.2 mm)이라 넣지 않는다. 창 2가 준비한 키트 키 `CLEAN_EDGE_GAP`와 합치기 브랜치는 로컬에만 두고 push하지 않았다. 합칠 때마다 R0 · R1 · R2 모두 통과(TB는 12-13 19:19 ~ 23:1x 사용자 일시정지로 R2만 같은 빌드에서 다시 돌림, `clean_avoid`는 `fake_robots` 전체까지 R2). 돌아가기 고침(창 1 B3)은 **불합격**(12-14 00:5x 창 1: 8판 중 2판만 합격, 같은 줄 잇기는 판정 6판 모두 불합격) → 넣지 않음, `clean_avoid`는 건너뛰기 모드 그대로. 5단계 Smac 2D는 **건너뜀**(창 3 Smac 2D 정식 판 결과를 보고 사용자가 정하기 전까지). 운영 규칙은 5절(고정 길 · 청소 줄 · 남쪽 통로 대응). 마지막 Gazebo H4(월요일 설정 전부)는 칸 1 잠금 순서 맨 끝에 돈다.
> (고르기 전) **후보가 둘이다. 어느 것을 쓸지는 사용자가 고른다(아래 "후보 둘" 절).** ① `release/demo-1214` 코드 커밋 `09793918e`(12-12 05:0x, 팀 dev 12-11 동기화 없음) ② `release/demo-1214b` `0cb3a0378`(12-12 19:48에 `7a7a03f93`로 만들고 회귀를 돈 뒤 21:2x에 시험 · launch 고침 둘을 더함, 동기화가 들어간 새 개인 main `64a17e711`에서 만듦). 이 문서의 명령과 0 · 1 ~ 6절의 설명은 ①을 기준으로 적었고, ②를 쓰면 달라지는 단계는 "후보 둘" 절의 표에 모았다.
> ① 기준 설명: **기준 트리: `release/demo-1214`, 코드 커밋 `09793918e`** (12-12 05:0x). 그 뒤 브랜치 끝에 더한 커밋은 이 문서 같은 문서뿐이다(`git diff --stat 09793918e origin/release/demo-1214 -- . ':!docs'`가 비어야 한다). 모든 명령은 이 트리를 빌드한 학원 PC와, 이 트리를 배포한 로봇 세 대에서 친다.
> 배포는 늘 **[사용자 확인]**이다. 이 문서의 어느 명령도 사용자 말 없이 배포하지 않는다.

- 원칙(사용자 12-12 02:40): 시연 설정은 월요일 통과본으로 고정한다. 디벨롭은 기본 꺼짐으로만 넣었다. 안전 검사는 느슨하게 하지 않는다. 같은 실패가 두 번 나면 그 단계는 멈추고 대안 줄로 간다.
- 절 나눔: 이 파일(0 배포 · 3 도킹과 주차 · 4 실물 팔과 운반 · 7 시연 한 판 · bag과 올리기), 주행 절 [`nav.md`](nav.md)(1 · 2 · 5 · 8의 A3h1, 창 3), 청소 · FSM 절 [`cleaner.md`](cleaner.md)(6 · 7의 청소 확인 · 8의 꺼진 Pode 치우기와 재시작 복구, 창 1).

## 순서

| 순서 | 할 일 | 꼭 | 절 |
|---|---|---|---|
| 0 | 배포(PC 빌드, 로봇 세 대 배포 · 빌드 · md5 확인) + 경로 보고(MovePlan) 확인 | 꼭 | 이 파일 1절(경로 보고는 1.3) |
| 1 | RPP 한 바퀴 | 꼭 | `nav_1214b.md` 1 (①은 `nav.md`) |
| 2 | A3g 재확인 | 꼭 | `nav_1214b.md` 2 |
| 2b | TB 비교 칸(`NAV_CTL=tb`, TB 키트와 TB 고침이 ② `7911073e2`부터 들어 있음, 사용자 12-13 18:30). 월요일 기본은 A3g 그대로 | 순서대로 | `nav_1214b.md` 2b |
| 3 | 도킹 W · O + P-1(천천히) · P-2 주차 | 꼭 | 이 파일 3절 |
| 4 | 실물 팔과 운반 왕복 | 꼭 | 이 파일 4절 |
| 5 | **건너뜀**(사용자 12-13 18:30: 창 3 Smac 2D 정식 판 결과를 보고 사용자가 정하기 전까지. 12-12 밤 Gazebo 판정 "후보 아님") | — | `nav_1214b.md` 5 |
| 6 | 청소 한 바퀴(`clean_avoid` 켬, 가장자리 바퀴 꺼짐 · 원호 0. 사용자 12-13 23:45 규칙대로 창 1 가장자리 고침이 합격하면 되돌리려 했으나 12-14 고침 판이 불합격이라 월요일은 끔 그대로) | 꼭 | `cleaner_1214b.md` 6 (①은 `cleaner.md`) |
| 7 | 시연 한 판(운반 + 청소 동시, 영상) | 꼭 | 이 파일 5절, 청소 확인은 `cleaner.md` 7 |
| 8 | 남으면: A3h1 기록 칸, 꺼진 Pode 치우기(`/fleet/confirm_clear`) 연습, 재시작 복구(팀 #63 ~ #65가 dev에 들어갔으면) | 남으면 | `nav.md` 8, `cleaner.md` 8 |

## 후보 둘 (12-12 저녁, 사용자가 고른다)

- **정함(사용자 12-13 15:55):** ② `release/demo-1214b`로 확정. 청소 로봇 "소리 없는 멈춤" 기록(창 1 `clean_avoid` 브랜치의 (가))은 release에 넣지 않는다. W 근처 출구 갇힘은 고쳐서 간다. 자세한 것은 [`sunday_1213.md`](sunday_1213.md) 맨 위.
- **정한 것(사용자 12-12 21:40):** ② `release/demo-1214b`가 1순위, ① `09793918e`가 대안이다. 최종 선택은 일요일에 [`sunday_1213.md`](sunday_1213.md)(일요일 아침 한 장: 실물 설정 Gazebo 판 결과, 회귀에서 떨어진 둘의 원인, ①로 갈 때 빠지는 것)를 보고 사용자가 한다.
- **정한 것(사용자 12-12 21:50):** 운반 로봇 plan_keep은 월요일에 켠 채 둔다(청소 로봇만 끔, ② 키트 그대로. 근거는 창 3 옛 길 찾기 `exp/old-route-scan-2026-12-12` `362c83fc9`). 청소 로봇이 도크 지점 옆에 사건 없이 10 s 넘게 서 있거나 `CLEAN_STUCK`이면 손으로 옮기고 위치를 다시 잡는다([`cleaner_1214b.md`](cleaner_1214b.md) 7절).
- **디벨롭 목록(월요일 뒤):** 길 유지 노드 고침: 사이에 다른 목표를 거쳤거나 지킨 길 첫 점이 로봇에서 0.20 m 넘게 떨어지면 옛 길을 버림, 모든 로봇(사용자 21:50).

| | ① `release/demo-1214` | ② `release/demo-1214b` |
|---|---|---|
| 커밋 | 코드 `09793918e` | 끝 `d71384f17`(12-12 22:57) = `0cb3a0378` + ZoneWorld 시험 · 시뮬 세계 커밋 열 개(사용자 21:40 C, 로봇 · 실물 관제 코드는 같음). `0cb3a0378`까지: 회귀는 `7a7a03f93`(코드 `823741704`)에서 돌았고, 그 뒤 창 1 `959a88d48`(`real_pode.launch.py`가 `plan_keep`을 선언하지 않은 시험 launch에서도 pode_fsm을 띄움, 로봇 동작 같음) · `e21041ecb`(원호 기준 파일, 시험 자료만)를 더해 시험 셋으로만 다시 확인했다(키트 0.11 · 10.4절) |
| 바탕 | 개인 main `a3b81e005` | 새 개인 main `64a17e711` = `a3b81e005` + 팀 dev 12-11 동기화 + 붙어 서기 틈 0.05(12-12 19:47 병합, 팀 dev H4 3판이 병합 관문 PASS. 시간 항목은 못 지킴) |
| 그 위에 합친 것 | 창 3 `eeac89244` · 창 1 원호 `95590d6e8` · 대역 주차 `1284ed4ed` · 시연 프로필 `b66bc9035` · md5_check 고침 | ①과 같은 것 + 낡은 bag 토픽 시험 고침(`798c1e61a`) + H4 실행기 고침(시험 도구) + 창 1 `231a7d61a`(통로 끝 붙어 설 자리 빼기, 청소 로봇만 plan_keep 끔) |
| 시연 프로필 | `demo_1214.conf`(DOCK_MODE=wait, DOCK_FRONT=false, CLEAN_EDGE_EVERY=1, CLEAN_CORNER_R=0.12, NAV_CTL=a3g, NavFn) | 같음 |
| 회귀 R0 ~ R7 | 종합 "합격 아님"(판 전 규칙). 합격: R0 프로필 · R1 빌드 · R3 팀 시나리오 19개 · R5 Gazebo 운반 1판 · R6 Gazebo H4 1판 · R7 청소 칸 2판. 불합격: R2 전체 시험(낡은 bag 토픽 시험 1건, 실물 녹화 토픽은 그대로) · R4 수동 출고(`NOT_IMPLEMENTED`). 기록: 키트 `7b9d0d689` | 종합 "불합격"(판 전 규칙, `7a7a03f93`). 합격: R0 프로필 · R1 빌드 · R3 팀 시나리오 21개 · R4 수동 출고 세 경우 · R7 청소 칸 2판. 불합격: R2 전체 시험(다시도 실패 8건: 시뮬 시험 세계 ZoneWorld의 `dock_front` 문제 5건은 새 main에도 있고 고침은 팀 PR 브랜치에만, 원호 기준 파일 1건 · 시험 launch 2건은 새 끝에서 고침). 판정 불가: R5 Gazebo 운반 1판(WORK에서 나가는 길을 계획하지 못해 판이 멈춤, 시뮬의 `dock_front` 켬 도킹 흐름). 간헐: R6 Gazebo H4(1판 `CLEAN_STUCK` 2, 2판 합격). 기록: 키트 `test/release-demo-1214b-kit` `results/2026-12-12/release_demo_1214/README.md` 10절 **`d71384f17` 헤드리스 다시(12-13 02:33 ~ 03:44, 키트 11절):** R0 · R1 · R2 · R4 합격(R2 통과 7088 · 실패 8 = psycopg 없는 알려진 7 + 혼자 다시 돌아 통과한 간헐 1 `test_fms_restart`), R3 불합격(21개 가운데 `order_burst` 하나가 `GOAL_RETRY` 1번으로 사건 수 검사에 걸림, 출고 10/10, 기록용 다시 돌기는 합격. ① 05시 첫 실행과 같은 간헐). 실물 설정 Gazebo는 [일요일 한 장](sunday_1213.md) |

### ②를 쓰면 바뀌는 단계

| 무엇 | ①(`09793918e`) | ②(`release/demo-1214b`) | 바뀌는 단계 |
|---|---|---|---|
| 수동 출고(팀 C-05) | 없음(`/fleet/manual_ship`이 `NOT_IMPLEMENTED`를 돌려줌) | 있음. 출고 팔이 찬 바구니를 못 뺐거나(`TAKE_FULL`), 빈 바구니를 못 놓았거나(`PUT_EMPTY`), 출고 팔이 ERROR · 락 풀림일 때, 출고 도크 · 대기 줄의 운반 로봇에 대해 운영자가 부른다. **부르기 전에:** 출고 팔을 [락 해제]하거나 비상정지로 멈추고, 팔과 Pode가 멈췄는지 확인한 뒤, 찬 바구니를 출고대로 옮기고 빈 바구니를 Pode에 올린다(C-05 설계 `docs/superpowers/specs/2026-12-09-sprint6-c05-manual-ship-design.md` 확인 창 문구. 바구니를 그대로 두고 부르면 건은 출고로 끝나고 Pode는 빈 바구니로 여겨져 풀린다). **부르는 법:** 브리지 관리 화면 출고 팔 카드의 [수동 출고 완료]에서 Pode를 고르거나, `ros2 service call /fleet/manual_ship fleet_interfaces/srv/RobotCommand "{request_id: 'ms-<시각>', robot_id: 'pode1'}"`. **`request_id`는 부를 때마다 새로 쓴다**(관제가 같은 번호의 답을 600 s 동안 그대로 돌려주고 다시 실행하지 않는다, `admin_cache_s`). 받으면 그 로봇은 도크로 가지 않고 그 자리에 서고, 끝 보고 승인 뒤 풀린다(`pc/fleet_core/fleet_core/manager.py`). **이미 있는 주문 DB를 쓰면** 브리지를 켜기 전에 `design/db/migrate/2026-12-10-admin-action-manual-ship.sql`을 먼저 적용한다(없으면 관리 명령 기록이 DB CHECK에 걸려 버튼이 전달되지 않는다. 새로 만드는 DB는 필요 없음, `design/db/README.md`). Gazebo 아닌 헤드리스(가짜 팔)로 세 경우 모두 합격(release 회귀 R4). | 0단계(DB 마이그레이션), 4단계 · 7단계(실물 팔에서 출고가 막힐 때의 대안 줄) |
| 브리지 계약 1.8(팀 C-01 ①) | 1.7 | 1.8. 바뀐 것은 PC 안(관제 ↔ 브리지)의 보고 사유 코드(`late_report`)와 재시작 복구(지난 세대 건: 배정됨 → 접수됨, 담는 중 · 운반 중 → HELD(FLEET_RESTART), 재시작 뒤 바구니 확인 대기 `BASKET_CHECK`는 [다시 투입]으로 푼다). 메시지 칸 · 타입은 그대로(`interfaces/fleet_interfaces/contract.yaml` 7 ~ 13행)라 로봇 쪽은 바뀌지 않는다 | 0단계(PC 빌드). 브리지를 다시 켠 뒤 HELD가 남으면 관리 화면에서 [다시 투입] |
| 붙어 서기 틈 `clean_tuck_clear_m` | 0.03 m(제자리 회전 여유 1.5 mm, 0절 5) | 0.05 m. 그리고 통로 끝처럼 제자리 회전 때 벽 · 진열대와 0.02 m 안이 되는 자리는 붙어 설 자리에서 뺀다. 비킬 자리가 없으면 청소 로봇은 "no place out of its way"로 집(P-1)에 간다(H4 3판의 3판에서 2번). Gazebo: 팀 dev H4 3판 벽 · 진열대 최소 틈 1.94 ~ 2.02 cm. 창 1의 0.05 장면 5판은 판 전 기준 불합격(끝 조건 빈틈, 붙어 서기 항목은 유효 4판 모두 통과), 통로 끝 고침 뒤 5판은 "판정 못 함(유효 2판 < 3)", 무효 0(창 1, 12-12 19:45 ~ 20:21, `fix/clean-tuck-clear-1212` `325715c81` `results/2026-12-12/clean_tuck_gz2/README.md` 2절). 붙어 선 2건(y 0.258)은 서 있는 · 떠나는 동안 최소 틈 0.056 ~ 0.085 m로 항목을 채웠지만, 두 건 모두 운반 로봇이 0.40 m 안으로 오지 않아 "옆을 지나감"은 보지 못했다. 5판 모두 `CLEAN_LAPS_END` · P-1 IDLE, 청소 로봇 접촉 0(진열대 최소 0.0166 m), 5판째에 `CLEAN_STUCK` 1번(집에 5 s 못 감, 그 뒤 바퀴 끝냄). 이 5판은 동기화가 없는 트리(a56a91a0e)에서 돌았다 | 7단계 지켜볼 것(0절 5의 진열대 쪽 감시는 그대로 둔다) |
| 청소 로봇 plan_keep(Nav2 goal 길 유지) | 켬(운반 로봇과 같음) | 끔: `robots.sh`가 청소 로봇 `start.sh` 명령에만 `PLAN_KEEP=0`을 붙인다. 운반 로봇은 켠 채 둔다(사용자 21:50). 되돌리기: `CLEANER_PLAN_KEEP=1 ./robots.sh start <TAG>`. 로봇 쪽 `real_pode.launch.py`가 바뀌었으므로(길 유지를 끄면 `pode_fsm`이 planner의 `plan`을 경로 보고로 읽음) 재배포가 필요하다 | 0단계(로봇 세 대 배포 · md5 확인), 3 · 7단계 `robots.sh start` 출력 |
| 로봇에 보내는 파일 | — | `pode/` 아래는 ①과 같다. `tools/real_pode/`의 `real_pode.launch.py` · `start.sh`(인자 하나로 부를 때 기본 시작 자리 y 0.10 → 0.103, 주차 자리를 도크 마커 값으로) · keepout 지도 `arena_v7_keepout.pgm`(W 도크 동쪽 51칸이 빈 칸으로)이 바뀌었다. 그래서 `deploy.sh`로 세 대를 다시 보내고 `md5_check.sh`를 ② 커밋으로 본다 | 0단계 |
| 관제 `dock_front` 키 | 없음 | 있음(시뮬 기본 true). 키트 `fleet.sh`가 사본에 `false`를 쓰므로 키트로 띄우면 ①과 같다. **팀 `pc.launch.py`를 키트 없이 띄우면 기본 파일(true)이 읽혀 주차 Dock(P-x)을 대역이 거절하고 로봇이 격리된다**: 손으로 띄울 때는 `params_file:=<트리>/pc/fleet_core/fleet_core/data/fleet_params_real.yaml`을 준다 | 3 · 4 · 7단계(늘 `fleet.sh`로 띄운다) |
| 그 밖의 팀 dev 12-11 | 없음 | 로그 DB · 기록 노드, 도크 앞 자리(실물에서는 `dock_front` 끔이라 안 씀), CI. 이 PC에 `psycopg`가 없어 DB 묶음 시험은 돌지 못했다 | 없음 |

- **②에서 보지 않은 것:**
  - 청소 로봇 plan_keep 끔과 팀 dev 동기화(P-1 y 0.103, 시뮬 `dock_front` 켬)를 함께 둔 판은 Gazebo에서 아직 없다. 회귀 R6 · R7은 시뮬 기본(청소 로봇 plan_keep 켬)으로 돌았고, 창 1의 붙어 서기 5판은 plan_keep 끔이지만 동기화 없는 트리에서 돌았다(창 1 지적). 기록용 판 하나(키트 0.10)를 칸이 비면 돈다.
  - Gazebo는 시뮬 기본 `dock_front` 켬으로 돈다. 실물 키트는 끈다. 그래서 R5의 WORK 출구 멈춤이 실물에서도 나는지는 모른다.
  - 수동 출고는 가짜 팔(헤드리스)로만 보았다. 브리지 관리 화면 버튼과 실물 팔은 보지 않았다.
- ②의 0 · 1 · 3 · 4 · 7단계 명령은 경로와 커밋만 바꾼다: worktree `~/ros2camp/wt/release-1214b`(`git worktree add ~/ros2camp/wt/release-1214b origin/release/demo-1214b`), 확인 줄은 코드 커밋으로 본다(브랜치 끝은 `results/` 기록 커밋이 더해지며 바뀐다): `git merge-base --is-ancestor 4dd5aec36 HEAD && git diff --stat 4dd5aec36 HEAD -- . ':!results' ':!docs'`가 끝 코드 0이고 아무것도 찍지 않아야 한다(`4dd5aec36`는 맨 위 "지금 ② 끝"의 코드 커밋, 바뀌면 그 값으로). 아니면 `git fetch` 뒤 `git checkout --detach origin/release/demo-1214b`로 맞추고 다시 본다(옛 `0cb3a0378`로 맞추면 TB 키트 · W 출구 고침 등 그 뒤 변경이 빠진다). **0단계는 특히:** PC 빌드를 이 worktree에서 하고(계약 1.8 인터페이스), 로봇 세 대 배포도 이 worktree의 `tools/real_pode/deploy.sh`로 키트 전체를 보낸 뒤, **로봇 빌드는 1.2절의 한 줄(`colcon build --parallel-workers 2`) 대신 두 번 나눠 한다**(②의 `deploy.sh`가 끝에 알리는 대로, TB 키트가 `pode_turn_band`를 더해서): 1) `cd ~/nav2fleet_ws && colcon build --parallel-workers 2 --packages-skip pode_turn_band`(실패 0이어야 다음으로), 2) `cd ~/nav2fleet_ws && MAKEFLAGS=-j1 colcon build --packages-select pode_turn_band --parallel-workers 1 --cmake-args -DBUILD_TESTING=OFF`. 2)가 실패해도 1)과 `NAV_CTL=a3g`는 그대로이므로 2b(TB 비교 칸)만 건너뛰고 나머지 단계는 한다. 실행서 2절의 `&&` 사슬(빌드 → SOURCE_COMMIT 쓰기 → 키트 확인) 안에는 1)만 넣고, 2)는 사슬이 끝난 뒤 따로 `... || echo "TB 빌드 실패: 2b 칸 건너뜀"`으로 돈다(한 줄 빌드나 2)까지 사슬에 넣으면 `pode_turn_band` 실패 때 SOURCE_COMMIT 쓰기 · 키트 확인을 건너뛴다. 모양은 `nav_1214b.md` 1절 준비와 같다). 그 뒤 `md5_check.sh`를 이 커밋 기준으로 본다(① worktree의 `deploy.sh`를 쓰면 ①의 `real_pode.launch.py` · `start.sh` · keepout 지도가 깔린다). 주행 절은 창 3의 [`nav_1214b.md`](nav_1214b.md)를 본다(브랜치 `docs/monday-nav-1214b`, 이 브랜치에 합침). 청소 절은 창 1의 [`cleaner_1214b.md`](cleaner_1214b.md)를 본다(브랜치 `docs/monday-cleaner-1214`, 이 브랜치에 합침. `cleaner.md`는 ① 판).

## 0. 먼저 알아 둘 것 (12-12 확인, 시연 설정에 바로 걸림)

1. **실물 마커 도킹은 아직 없다.** 로봇 pode_fsm의 Dock은 늘 `DOCK_UNAVAILABLE`로 실패하고(`pode/pode_fsm/pode_fsm/core.py:203-206`), 팀 `pode_dock`은 빈 패키지다(팀 미병합 `feat/pode-dock-server`도 goal을 거절, S4 미구현). 그래서 시연은 **로봇 `DOCK_STUB=1` + PC `dock_wait_robots` + `dock_front: false`**로 간다(팀 실물 설정 `fleet_params_real.yaml`의 기본과 같다). 이 조합에서
   - W · O "도킹"은 Nav2로 도크 지점까지 간 뒤, PC 대역(`real_dock_wait_node`)이 정해진 시간을 기다리고 보고 자세가 도크 지점 0.15 m 안이면 성공으로 낸다. 마커를 보고 들어가는 몸 움직임은 없다.
   - 주차(P-1 · P-2 · P-3)는 Dock 없이, 칸 입구 E-x에 Nav2 goal로 선 뒤 관제의 물러나기(Retreat) 명령으로 P-x까지 **후진**해 북쪽을 보고 선다(지도 `fleet_map_v7.yaml`의 `bay_in_*` 후진 구간, 로봇 `pode_fsm/retreat.py`). 후진은 Nav2 `FollowPath`에 거꾸로 가는 경로를 보내는 것이고, FSM이 뒤를 따로 지켜보지는 않는다. Nav2가 중단하면 그 결과 코드가 사유로 남을 뿐이므로, 뒤에 무엇이 있을 때 스스로 선다고 기대하지 않는다. 주차 때는 한 사람이 칸 뒤쪽을 본다(3단계).
   - 팀 dev 12-11 동기화를 넣은 트리에서도 실물 설정(`dock_front: false`)이면 주차가 같은 길로 들어감을 헤드리스로 확인했다(12-12 낮 창 2, 출고 4건 · 세 대 후진 주차 · 대역 거절 0). 기본 파일(`dock_front: true`)로 띄우면 주차 Dock(P-x)을 대역이 거절해 로봇이 격리된다. 이 release는 키 자체가 없어 해당 없다.
   - 사용자 지시의 "dock_front true + dock_node_robots"는 지금 PC launch가 `dock.launch.py not found`로 멈춘다(`bringup/iponic_bringup/launch/pc.launch.py`의 `_dock_nodes`). 팀 `pode_dock`이 들어온 뒤에만 켠다. `dock_front: true`를 대역과 같이 쓰면 주차 Dock(P-x)을 대역이 abort해 로봇이 격리된다.
2. 청소 원호 0.12(틈 3 cm 고정)는 Gazebo에서 **청소 로봇 혼자 도는 칸**으로만 합격했다: release 회귀 R7, RPP + 가장자리 1 + 원호 0.12, 2판 모두 합격(6절). 운반 로봇과 같이 도는 장면에서 원호 0.12는 Gazebo로 보지 않았다(R6 H4는 원호 0). 그 전의 Gazebo 합격 N2는 틈 4 cm + 청소 로봇 AMCL 후보를 켠 판이었고 그 둘은 이 트리에 없다(창 1, 12-12). 6단계에서 떨어지면 원호 0으로 돌아간다. **12-13 23:45 사용자 결정 뒤에는 `demo_1214.conf`가 가장자리 바퀴 0 · 원호 0이다(12-14 가장자리 틈 고침 불합격으로 월요일도 그대로).** 이 2번은 창 1 가장자리 고침이 합격해 1 · 0.12로 되돌렸을 때만 해당한다.
3. 사람 모형의 새 동작은 이 트리에 없다(꺼짐). 회전 안전 3회차는 넣지 않았다.
4. **이 release에는 팀 dev 12-11 동기화가 없다.** 12-12 새벽 동기화 브랜치의 Gazebo H4 3판이 병합 조건을 못 채웠다(2판 벽 · 진열대 틈 0, 3판 도크 판정 불가). 12-12 낮에는 두 원인을 고쳐 H4 3판을 다시 돌 준비를 했지만, 그 전제인 창 1의 붙어 서기 틈 0.05 Gazebo 5판이 판 전 기준으로 불합격이라(5판에서 청소 로봇이 바퀴를 끝내기 전에 시나리오가 끝남, 붙어 서기 틈 · 접촉 항목은 유효 4판 모두 통과) 지시대로 다시 돌지 않았다. 그래서 개인 main에 넣지 않았고(사용자 조건부 승인 조건 미달), release도 다시 만들지 않았다. 그래서 관제 파라미터에 `dock_front` 키 자체가 없고, 도크 앞 자리(W_F · O_F) 흐름도 없다. 실물은 위 1번 조합 그대로다(W · O는 대역, 주차는 E-x에서 후진). 팀 #57 ~ #65(로그 수집 · 수동 출고 기능 일부 · 재시작 복구 등) 가운데 main에 없는 것은 이 트리에도 없다.
5. **청소 로봇이 붙어 선 뒤 제자리에서 돌면 진열대와 여유가 거의 없다.** 붙어 서는 틈 `clean_tuck_clear_m` 0.03 + 몸 반폭 0.056 = 면에서 0.086 m인데, 제자리 회전 때 뒤 모서리가 0.0845 m까지 나간다(여유 1.5 mm). 12-12 Gazebo H4 2판에서 2 mm 겹쳤다(`results/2026-12-11/team_dev_sync/h4_1212/README.md`, 동기화 브랜치). 시연 설정은 바꾸지 않았다(틈 0.05 고침은 창 1 브랜치 `fix/clean-tuck-clear-1212`에만 있고 이 release에는 없다). 7단계에서 청소 로봇이 운반 로봇을 비켜 진열대 쪽에 붙어 섰다가 출발할 때 한 사람이 진열대 쪽을 보고, 닿을 것 같으면 `./robots.sh stop`.

## 1. 0단계: 배포 [사용자 확인]

### 1.1 PC

```bash
cd ~/ros2camp/pode-drive && git fetch origin
git worktree add ~/ros2camp/wt/release-1214 origin/release/demo-1214     # 이미 있으면: git -C ~/ros2camp/wt/release-1214 checkout --detach origin/release/demo-1214
cd ~/ros2camp/wt/release-1214 && git diff --stat 09793918e HEAD -- . ':!docs' | tail -1   # 비어야 한다(코드가 09793918e와 같음)
source /opt/ros/jazzy/setup.bash && colcon build --symlink-install 2>&1 | tail -3
source install/setup.bash
```

- 통과: 위 diff가 비고(코드가 `09793918e`), colcon `Summary: N packages finished`에 실패 0.
- 떨어지면: 빌드 실패 패키지 이름을 적고, 어제까지 쓰던 트리(12-10 실물 판 트리)로 1 · 2단계만 한다. 3단계부터는 하지 않는다.

### 1.2 로봇 세 대

```bash
K=~/ros2camp/wt/release-1214/tools/real_pode
for h in pinky@<pode1 주소> pinky@<pode2 주소> pinky@<pode3 주소>; do $K/deploy.sh $h || break; done
# 로봇마다(ssh): cd ~/nav2fleet_ws && colcon build --parallel-workers 2 2>&1 | tail -3
$K/transport_cleaner/md5_check.sh HEAD pinky@<pode1 주소> pinky@<pode2 주소> pinky@<pode3 주소>
```

- 통과: 세 대 모두 빌드 실패 0, `md5_check.sh`가 세 대 모두 "같음".
- 떨어지면: 그 로봇에 `deploy.sh`를 한 번 더 한다(네트워크 · 디스크 확인). 그래도 안 되면 3 · 4 · 6 · 7단계는 하지 않는다. 키트가 로봇 세 대를 요구한다(`robots.sh` 35행 "HOSTS는 로봇 셋이어야 한다"). 1 · 2단계(`nav.md`, 한 대씩)만 한다.
- A3g를 쓰려면 `pode_delay_comp` 패키지가 로봇에 깔려야 한다(창 3 `feat/demo-nav-1214`의 deploy.sh가 보냄). `nav.md` 0절과 9절 확인 목록을 본다.

### 1.3 경로 보고(H4, MovePlan) 확인 (사용자 12-13 23:45)

로봇 세 대와 관제를 띄운 뒤 한 번 본다. 로봇의 `pode_fsm`은 주문의 Nav2 goal 구간을 가는 동안 Nav2가 짠 경로를 `/<로봇>/move_plan`(`fleet_interfaces/msg/MovePlan`, reliable)으로 관제에 알린다(구간 첫 경로, 0.05 m 넘게 바뀔 때 1 s에 한 번까지, 그대로여도 10 s마다, 구간 끝에 빈 경로). 관제는 이 경로로 청소 로봇 비키기 띠와 ETA 첫 구간을 짠다.

```bash
# PC, ros2 명령 터미널(② worktree의 0단계 빌드를 읽게 한다. 이 줄이 없으면 pc_env.sh는 ~/ros2camp/nav2fleet_ws를 읽는다)
cd ~/ros2camp/wt/release-1214b && export NAV2FLEET_WS_SETUP=$PWD/install/setup.bash && SUPER=1 source tools/real_pode/pc_env.sh
# (1) 서 있을 때도 된다: 로봇마다 알리는 쪽이 하나(로봇이 보내는지)
for r in pode1 pode2 pode3; do echo "$r: $(ros2 topic info /$r/move_plan | grep 'Publisher count')"; done
# (2) 첫 주문들이 나가 두 운반 로봇이 Nav2 goal 다리(예: E-3 -> Q2 남쪽 통로)를 한 번씩 달린 뒤: 관제 코어가 받은 경로 보고 수
F=~/iponic_runs/transport_cleaner/fleet_<TAG>.jsonl      # <TAG>는 fleet.sh를 띄울 때 준 TAG(키트 OUT을 바꿨으면 그 폴더)
for r in pode1 pode2 pode3; do echo "$r: $(grep -c "\"in\": \"on_move_plan\", \"args\": \[\"$r\"" "$F")"; done
```

- 기대: (1) 세 줄 모두 `Publisher count: 1`. (2) 두 운반 로봇은 1 이상. 청소 로봇은 0이어도 된다(청소 다리는 고정 길이라 Nav2 goal로 돌아갈 때만 보낸다).
- (1)이 `0`이면 그 로봇의 `pode_fsm`이 안 떴거나 `move_plan_report`가 꺼진 것이다. 토픽이 아예 없으면 이 터미널이 `pc_env.sh`(도메인 6, discovery server 슈퍼 클라이언트)를 읽지 않은 것이다.
- (1)이 1인데 (2)가 0이면 관제가 그 로봇을 닿을 수 없는 로봇으로 보고 버렸거나(`fleet_manager_node.py` `_on_move_plan`의 `_reachable`), 아직 Nav2 goal 다리를 달리지 않은 것이다. (2)는 관제 코어가 받았는지까지 본다. 받은 보고가 주문 · 다리 번호가 맞지 않아 코어 안에서 버려졌는지(`order_answers.py`)는 이 확인으로 알 수 없다.
- 안 들어와도 시연은 돈다. 다만 관제는 그 로봇의 지금 다리를 **곧은 선 띠**로 보고(`pc/fleet_core/fleet_core/traffic/zone/cleaning.py` `_clean_way`), ETA 첫 구간도 곧은 선 길이로 센다. 그래서 청소 로봇 비키기(H4)가 실제 경로와 덜 맞고 ETA가 덜 맞는다. 이 되돌아감은 사건 · 로그를 남기지 않으므로 이 확인으로만 안다. 그 로봇 이름과 (1) · (2) 출력을 적어 둔다.
- 근거(release 코드): 토픽 `interfaces/fleet_interfaces/contract.yaml` 71행, 알리기 `pode/pode_fsm/pode_fsm/node.py` 129 · 195행과 `plan_report.py` 20 ~ 22행, 관제 받기 `pc/fleet_manager/fleet_manager/fleet_manager_node.py` `_on_move_plan`.

## 2. bag 녹화와 올리기 (모든 단계 공통)

- 로봇 bag은 `robots.sh start <TAG>`가 로봇마다 `bag_record.sh`로 켠다(로봇 SD 카드에 씀). **90 MB 조각으로 자른다:** `bag_record.sh`가 기본으로 `ros2 bag record --max-bag-size 90000000`을 쓴다(`BAG_MAX_BYTES`, 기본 90000000, 0이면 자르지 않음. 창 3 `feat/demo-nav-1214`에서 넣음, release에 들어갔는지 `grep -n max-bag-size ../bag_record.sh`로 본다).
- 손으로 켤 때(로봇 안):

```bash
cd ~/nav2fleet_real && mkdir -p bags
ros2 bag record --max-bag-size 90000000 -o bags/<TAG> \
  /<ns>/scan /<ns>/odom /<ns>/cmd_vel /<ns>/amcl_pose /<ns>/plan /<ns>/tf /<ns>/tf_static /<ns>/state
```

- 판 뒤 PC로 가져와 GitHub Release에 올린다(개인 저장소 `PJW-1/roscamp-pode-drive`. 팀 저장소에 올리려면 `--repo`만 바꾼다. 어느 쪽에 올릴지는 사용자가 정한다):

```bash
D=~/real_1214/bags; mkdir -p $D
for r in pode1=pinky@<pode1 주소> pode2=pinky@<pode2 주소> pode3=pinky@<pode3 주소>; do
  rsync -a "${r#*=}:nav2fleet_real/bags/<TAG>/" "$D/<TAG>_${r%%=*}/"; done
gh release view real-1214 --repo PJW-1/roscamp-pode-drive > /dev/null 2>&1 \
  || gh release create real-1214 --repo PJW-1/roscamp-pode-drive --title "12-14 학원 실물 bag" --notes "release/demo-1214 09793918e"
for f in $D/<TAG>_*/*; do                       # 조각마다 이름 앞에 판 · 로봇을 붙여 올린다(같은 이름 금지)
  n="$(basename "$(dirname "$f")")_$(basename "$f")"; cp "$f" "/tmp/$n" && gh release upload real-1214 "/tmp/$n" --repo PJW-1/roscamp-pode-drive && rm "/tmp/$n"
done
gh release view real-1214 --repo PJW-1/roscamp-pode-drive | grep -c '^asset'   # 올린 조각 수
```

- 관제 기록(`OUT`의 `fleet_<TAG>.jsonl` · `run_<TAG>.log` · `result_<TAG>/`)도 같은 방법으로 `<TAG>_pc_` 이름을 붙여 올린다.

## 3. 3단계: 도킹 W · O + 주차 P-1(천천히) · P-2

시연 프로필(`tools/real_pode/transport_cleaner/demo_1214.conf`)로 띄운다. 설정 키와 한 줄 대안은 그 파일과 키트 README의 "월요일 시연 프로필" 절에 있다.

```bash
cd ~/ros2camp/wt/release-1214/tools/real_pode/transport_cleaner
export PROFILE=$PWD/demo_1214.conf               # DOCK_MODE=wait, DOCK_FRONT=false, CLEAN_CORNER_R=0.12, NAV_CTL=a3g, NAV_PLANNER=(NavFn)
SUPER=1 source ../pc_env.sh
./robots.sh start 1214_s3 && ./robots.sh status  # 청소(P-1) → P-2 → P-3, 앞 로봇 IDLE 뒤 다음. 0이 아니면 아래로 가지 않는다
TAG=1214_s3 ./fleet.sh                           # 앞 줄이 성공했을 때만. 주문 W · O 도킹 → 주차. 모든 로봇이 주차해 IDLE이 되면 Ctrl+C
./robots.sh stop && ./robots.sh status           # 셋 모두 "없음"(bag도 여기서 닫힌다)
```

- `robots.sh start`가 "시작 실패"로 끝나면 `./robots.sh stop && ./robots.sh status`로 세 대를 내린 뒤, 원인을 고치고 **새 TAG**로 다시 시작한다(같은 TAG는 `fleet.sh`가 거절한다: "이미 있다. TAG를 바꾼다").
- 지켜볼 것: 도크마다 관제 사건 `DOCKED at WORK` · `DOCKED at OUTBOUND`, 주차마다 `PARKED`. P-1(진열대 옆, 12-12 시뮬에서 몸 틈이 거의 0이었던 자리)은 한 사람이 옆에서 보고 닿을 것 같으면 `./robots.sh stop`.
- 통과: 도킹 실패 0(`DOCK_FAILED` · 도크 `GOAL_RETRY` · `ROBOT_ISOLATED` 모두 0), 주차한 로봇이 진열대 · 벽에 닿지 않음, 모든 로봇 IDLE로 끝남.
- 떨어지면: 대역 도킹이 15 cm 밖이라 실패하면 그 로봇의 위치 추정부터 다시 맞춘다(`/<ns>/initialpose`). 주차에서 진열대에 닿을 것 같으면 그 판을 멈추고, P-1에 로봇을 손으로 놓은 채 4단계로 간다.

## 4. 4단계: 실물 팔과 운반 왕복

3단계와 같고, 팔만 실물이다. 팔 쪽(JetCobot 세 대)은 팀이 띄운다. 관제는 가짜 팔을 띄우지 않는다.

```bash
./robots.sh start 1214_s4 && ./robots.sh status  # 3단계 끝에 내렸으므로 다시 켠다(새 TAG). 0이 아니면 아래로 가지 않는다
FAKE_ARMS=none TAG=1214_s4 ./fleet.sh            # 프로필은 그대로, 팔만 실물. 모든 로봇이 주차해 IDLE이 되면 Ctrl+C
./robots.sh stop && ./robots.sh status           # 셋 모두 "없음"
```

- 통과: 출고 주문이 모두 `ORDER_SHIPPED`(빠짐 없음), 도킹 실패 0, 모든 로봇 IDLE.
- 떨어지면: 팔 하나가 안 되면 그 팔만 가짜로(`FAKE_ARMS="arm_ship"` 등, arm_left · arm_right는 같이) 위 세 줄을 새 TAG(`1214_s4b`)로 다시 한 판. 그래도 안 되면 가짜 팔로 7단계를 한다.

## 5. 7단계: 시연 한 판(운반 + 청소 동시, 영상)

```bash
./robots.sh start 1214_demo && ./robots.sh status  # 0이 아니면 아래로 가지 않는다(3단계의 "시작 실패" 처리)
FAKE_ARMS=none TAG=1214_demo ./fleet.sh          # 4단계가 실물 팔로 통과했을 때만 FAKE_ARMS=none. 마지막 주차 뒤 Ctrl+C
./robots.sh stop && ./robots.sh status           # bag을 닫는다. 이 뒤에 2절 방법으로 가져와 올린다
```

- **운영 규칙: 고정 길 위에 물건을 두지 않는다(사용자 12-13 16:05).** 고정 길은 지도에 선으로 그려 로봇이 그 선을 따라가는 길이고, 실물 키트는 이 길의 로봇 쪽 충돌 검사를 끈다(아래 5.1 지도의 빨간 선과 분홍 띠). 월요일(`dock_front: false`)에 쓰는 것: 대기 줄 Q2 → Q1, WORK 들어가기 Q1 → W, WORK 나가기 W → W_X, 급행 W_X → O_X → O, 출고 들어가기 O_IN → O, 출고 나가기 O → O_OUT, 주차 칸 들어가기 E-x → P-x(후진), 주차 칸 나가기 P-x → E-x. 도크 앞 자리(W_F · O_F)를 지나는 길(Q1 → W_F, W_F → M_E, O_X → O_F, O_IN → O_F, O_F → O_OUT)은 월요일에 쓰지 않지만 마커 도킹으로 바꿀 때를 위해 비워 둔다. 시연 전에 이 길 위에 상자 · 가방 · 공구가 없는지 보고, 시연 중에도 올려 두지 않는다.
  - 까닭: W 출구 고침(`dock_exit_replan`, 켜면)은 W에서 계획기 출구가 막힌 로봇을 고정 길로 보내고, 그때 장애물 점 둘레 이음을 막힘 표시하지 않으며 다른 로봇에게 묻는 확인(CheckClear)도 하지 않는다. 그 막힘이 실제로는 물건 때문이었다면 다른 로봇이 그 둘레 길을 받을 수 있다. 로봇 쪽 주행 충돌 검사와 keepout은 그대로다.
- **운영 규칙: 청소 줄 위 물건은 조건을 지켜서만 둔다(`clean_avoid` 켬, 사용자 12-13 23:45).** 청소 줄 다리도 충돌 검사가 꺼진 고정 길 주행이다. 그 대신 관제 `clean_avoid`(기본 띠 0.185 m)가 청소 로봇 비용 지도에서 줄 위 물건을 보고 닿기 전에 세운 뒤, 그 줄의 남은 부분을 건너뛰고 바퀴 끝에 한 번 다시 해 본다(또 막히면 `CLEAN_SKIPPED`). Gazebo에서는 돌아가기가 한 번도 허락되지 않았으므로 월요일에도 "멈춤 → 건너뜀"으로 본다. 물건은 (1) 고정 길 분홍 띠 · 회색 금지 구역에 조금도 걸치지 않고, (2) 청소 줄 위 한가운데에 통째로 둔다(초록 띠 가장자리, 벽 · 진열대 옆 틈에 둔 물건은 `clean_avoid`가 보지 못해 닿을 수 있다). 자리는 5.1의 표를 따른다. 창 1 A3 불합격(12-13)은 가장자리 바퀴의 동쪽 벽 문제였고 `clean_avoid` 항목은 5판 모두 합격이었다(사용자 결정의 까닭).
  - **`clean_avoid`가 세우지 못하는 때(코드 `clean_avoid.py`):** (a) 청소 로봇 전역 비용 지도가 없거나 3 s보다 오래됐을 때(감시를 끈다, `cleaner_1214b.md` 6.2의 비용 지도 확인 줄로 미리 본다), (b) 다른 로봇이 0.30 m 안에 있을 때 그 둘레 칸, (c) 줄 다리와 집으로 가는 다리가 아닐 때(다른 로봇을 비키는 `CLEAN_YIELD` 다리 등). 이때도 청소 다리는 충돌 검사가 꺼진 고정 길 주행이라 물건에 닿을 수 있다.
  - (d) 바퀴 끝 다시 시도 다리: 창 1 B3 s1b 3판(Gazebo, 12-14)에서 줄 2 다시 시도 다리가 상자 안으로 9.4 mm 들어갔고 관제 멈춤은 0.7 s 뒤였다(같은 다시 시도에서 A3 s1b 1 · 2판은 닿지 않음, 최소 0.042 m). 이 흐름은 월요일 건너뛰기 모드에도 있다. 원인은 창 1이 분석 중(`feat/clean-avoid-path-1213` README 3.3절).
  - 그래서 물건을 둔 동안에는 사람 한 명이 청소 로봇 옆에서 지켜본다. 바퀴 끝 다시 시도는 아래 "줄 시작 옆 주의"대로 미리 막는다. 청소 로봇이 물건 쪽으로 0.20 m 안까지 서지 않고 다가가면 `cleaner_1214b.md`의 멈춤 줄(`cmd_vel` 한순간 멈춤, 급할 때는 전원 스위치)로 세우고, 물건을 치운 뒤 "청소 로봇 손으로 옮기기" 절차로 이어 간다.
- **운영 규칙: 남쪽 통로 대응(사용자 12-13 18:30).** 청소 로봇이 남쪽 통로 줄(12 · 13) 등에서 멈췄을 때:
  - `CLEAN_STUCK`이 나오면 **60 s 기다린다.** 그 안에 스스로 풀려 다시 움직이면 그대로 둔다. 60 s가 지나도 서 있으면 `cleaner_1214b.md`의 "청소 로봇 손으로 옮기기"(멈춘 뒤 들어서 0.20 m 넘게 떨어진 바닥 표시에 놓고 위치 다시 잡기)를 한다.
  - 청소 로봇이 도크 지점(W · O · E-x · P-x) 옆에 **사건 없이 10 s** 서 있으면 기다리지 않고 **바로** 같은 방법으로 옮긴다(소리 없는 멈춤은 기다려도 풀리지 않는다, `cleaner_1214b.md` 0절 8번).
  - 이 규칙이 `cleaner_1214b.md` 7절 표의 `CLEAN_STUCK` 줄("바로 옮기기")보다 앞선다. 그 표는 창 1이 이 규칙에 맞춰 고친다.
- **운영 규칙: 시연 중 사람이 로봇 바로 앞을 가로지르지 않는다.** 사람은 로봇이 건널목 근처에 있을 때 로봇 앞을 가로지르지 않고, 건너야 하면 로봇이 건널목을 지나간 뒤에 건넌다.
  - 근거(창 3, 12-12): Gazebo 비교(설정 다섯 × 6판)에서 비키지 않는 사람 대역이 0.10 m/s로 통로를 쉬지 않고 오가게 하자, 사람 대역과 닿은 판이 설정마다 6판 중 3 ~ 6판이었다(사건 63건). 판마다 첫 접촉(23판)은 모두 접촉 전 0.5초 안에 로봇이 움직이던 때에 났고, 그중 17판은 로봇도 사람 쪽으로 다가가고 있었다. 3판(DWB)은 로봇이 0.10 ~ 0.12 m/s로 달리는데 사람이 로봇 앞 오른쪽에서 걸어 들어온 경우였다. 63건 중 57건은 사람 쪽이 더 빨리 다가왔고, 26건은 접촉 전 0.5초 동안 로봇이 서 있던 중이었다(모두 첫 접촉 뒤). 판 기록으로 확인되는 것은 "로봇이 서 있거나 느린 때에도, 비키지 않는 사람이 로봇 쪽으로 걸어와 닿은 경우가 많았다"는 것까지다. 로봇이 사람을 보고 섰는지, 닿지 않고 지나간 접근이 얼마나 되는지는 이 기록으로 확인하지 못했다.
  - 자료: 브랜치 `exp/nav-families-rules-2026-12-11`의 `results/2026-12-11/nav_families/c_moving_contacts/README.md`. [추측] 실물 사람은 로봇을 보면 서므로 접촉 빈도는 이보다 낮을 것이다.
- 영상: 경기장 전체가 보이는 자리에서 처음 주문부터 마지막 주차까지 끊지 않고 찍는다.
- 통과: 4단계 통과 기준 + 청소 한 바퀴 끝(`CLEAN_LAP_DONE`) + 청소 로봇이 집 P-1에 섬, 로봇끼리 닿음 0.
- 떨어지면: `./robots.sh stop` 뒤 **로봇부터 새 TAG로 다시 켜고** 관제도 새 TAG로 띄운다. 청소가 막히면 원호를 끈다: `./robots.sh start 1214_demo2`, 그다음 `CLEAN_CORNER_R=0 FAKE_ARMS=none TAG=1214_demo2 ./fleet.sh`(관제 파라미터라 `fleet.sh` 앞에 붙인다). 주행이 막히면 RPP로: `NAV_CTL=rpp ./robots.sh start 1214_demo2`(로봇 시작 때 적용되므로 `fleet.sh`만 다시 띄워서는 바뀌지 않는다), 그다음 `FAKE_ARMS=none TAG=1214_demo2 ./fleet.sh`.

### 5.1 장애물 둬도 되는 자리 (사용자 12-13 23:45, Gazebo 없이 코드와 지도로 그림)

![v7 장애물 지도](obstacle_map/obstacle_map_v7.png)

자세한 근거(파일 · 행)와 다시 그리는 법은 [`obstacle_map/obstacle_map.md`](obstacle_map/obstacle_map.md)에 있다. 그림은 `clean_avoid` 켬과 가장자리 바퀴 꺼짐(`CLEAN_EDGE_EVERY=0`)을 전제로 한다. 둘 가운데 하나라도 아니면 청소 줄 위에도 물건을 두지 않는다. 가장자리 바퀴를 1로 되돌리면 남쪽 벽(y 0.086) · 동쪽 벽(x 1.894) · 서쪽 벽(x 0.086)을 따르는 가장자리 다리도 고정 길이 된다.

| 영역(그림 색) | 거기서 달리는 것 | 물건 |
|---|---|---|
| 금지 구역(회색) | 고정 길로만 지남, Nav2 계획기는 길을 내지 않음 | **안 됨** |
| 고정 길(빨간 선, 몸 띠 ±0.085 m 분홍) | 위 운영 규칙의 월요일 고정 길. 로봇 쪽 충돌 검사 꺼짐 | **안 됨**. 띠 밖으로 5 cm 더 떨어뜨리기를 권함(잰 값 아님) |
| 월요일에 안 쓰는 고정 길(옅은 빨간 점선) | 도크 앞 자리 길 | 안 됨(마커 도킹 대비로 비워 둠) |
| 청소 줄 L0 ~ L13(초록) | 청소 로봇 줄 다리(충돌 검사 꺼짐, `clean_avoid`가 세움) | **조건부로 됨**: 위 운영 규칙의 (1) · (2). L9 · L10 · L11 동쪽 끝, L3 · L4의 O_OUT · O_IN 둘레, L12 · L13 서쪽 끝, L0은 고정 길과 겹쳐 안 됨 |
| 넓은 바닥(옅은 파랑) | 운반 로봇 Nav2 goal(계획기가 돌아감), 청소 로봇 돌아가기 | 조건부로 됨: 좁은 통로(남쪽 0.364 m, 가운데 0.35 m)는 막힐 수 있어 두지 않음 |

| 자리 | 중심 · 크기(m) | 판정 | 까닭 |
|---|---|---|---|
| s2 카트, 가운데 통로 줄 L6 | (1.413, 0.638) · 0.12 x 0.10 | **권장** | 창 1 Gazebo s2(청소 로봇만, 기본 띠) 물체 항목 2판 합격. 고정 길 중심선까지 0.244 m, 금지 사각형까지 0.156 m. 다만 O_IN ↔ M_E 우회로와 0.073 m이고 남쪽에 남는 통로 폭이 0.184 m라, 출고가 막혀 운반 로봇이 우회로를 타면 여기서 막힐 수 있다([추측], 운반 로봇과 함께 도는 마지막 H4 4 · 5판은 12-14 새벽 메모리 부족 정지로 돌지 못했다, `final_1214.md` 3.2절). **또 줄 6 시작점(1.1625, 0.6375)에서 카트 서쪽 끝까지 0.19 m로, 아래 s1b가 닿은 꼴(0.20 m)과 같다**: 바퀴 끝 다시 시도 때 로봇이 남쪽 · 동쪽에서 줄 시작으로 되돌아와 꺾으면 모서리를 잘라 카트에 닿을 수 있다([추측]. 창 1 s2 2판은 다시 시도를 포함한 물체 항목이 합격이었지만, 그 다시 시도 다리가 줄 시작으로 되돌아와 크게 꺾는 꼴이었는지는 확인하지 않음) |
| s1b 상자, 서쪽 넓은 곳 줄 L2 | (0.375, 0.4875) · 0.08 x 0.08 | **월요일에는 권하지 않음** | 창 1 A3 s1b 2판은 합격(청소 로봇만, 최소 틈 0.042 m)이지만, B3 s1b 3판(12-14)에서 바퀴 끝 다시 시도 줄 2 다리가 멈춘 자리 (0.262, 0.318) → 줄 시작 (0.1375, 0.4875) → 동쪽으로 거의 반대로 꺾였고, 로봇(RPP)이 모서리를 잘라 상자 남서쪽 모서리에 9.4 mm 들어갔다(관제 멈춤은 0.65 s 뒤: 앞보기 0.20 m가 보낸 길을 따라 재서 상자를 0.38 m 뒤로 봄). 같은 흐름이 월요일 건너뛰기 모드에 있다. 고칠 방법은 사용자 결정 거리(창 1 `feat/clean-avoid-path-1213` README 3.3절 `aa055d124`) |
| s3 판자, 줄 L0 | (0.49, 0.28) · 0.12 x 0.08 | **월요일에는 안 됨** | 서쪽 끝(x 0.43)이 주차 칸 고정 길 E-2 ↔ P-2(x 0.38)에서 0.05 m라 몸 띠 0.085 m 안. Gazebo 합격 판은 `dock_front: true`(그 길을 안 씀)였다 |
| 남쪽 통로(L9 · L11 · L12 · L13) | — | 두지 않기를 권함 | 운반 로봇 주 흐름(E-3 → Q2)이 지나는 좁은 통로, 시험한 적 없음([추측]) |

- **줄 시작 옆 주의(창 1, 12-14):** 바퀴 끝 다시 시도(`CLEAN_AVOID_RETRY`)는 멈춘 자리에서 줄 시작으로 되돌아갔다가 꺾는다. 꺾임이 크면 로봇이 모서리를 잘라 줄 시작 근처의 물건에 닿을 수 있고, `clean_avoid`는 보낸 길을 따라 재므로 늦게 멈춘다. 줄 하나가 0.45 ~ 0.6 m뿐이라 줄 가운데에 두어도 물건 가장자리에서 줄 시작까지 0.2 m 안팎이다(s2 카트 0.19 m, s1b 상자 0.20 m). 자리를 바꿔 피할 수는 없다. 그래서 잘라 들어오는 것을 보고 세우면 늦다. **추천: 건너뛰기(첫 바퀴 사건 `CLEAN_AVOID_GAP` "… retries at the end of the lap")를 보여 준 뒤, 청소 로봇이 물건이 있는 통로를 떠나면 물건을 치운다**(로봇 옆에 손을 넣지 않는다. 다시 시도는 줄 14개를 모두 닦은 뒤 나오므로 시간은 넉넉하다, `cleaner_1214b.md` 6.5)(다시 시도는 빈 줄을 닦는다. `CLEAN_SKIPPED`는 다시 시도가 또 막혔을 때만 나오므로, 그것을 기다리면 늦다). 치우지 않고 다시 시도까지 보일 때는 그 줄에 `CLEAN_AVOID_RETRY`가 뜨고 로봇이 줄 시작 쪽으로 가기 시작하면 바로 세운다(줄 시작이 물건에서 0.2 m 안이라 위 0.20 m 규칙에 이미 걸린다).
- 확인하지 못한 것: Nav2 계획기가 실제로 짜는 길(파선은 이음의 두 끝을 곧게 이은 것), 실물 추적 오차, 운반 로봇 둘과 함께 실물에서 물건을 두고 돈 판(없음), `clean_avoid`가 물건을 못 본 경우(비용 지도가 3 s보다 오래됨, 다른 로봇 0.30 m 안) 무엇이 청소 로봇을 세우는지.

## 6. 정할 것 · 확인 필요 (12-12 기준)

- release 코드 커밋 `09793918e`의 회귀(R0 ~ R7) 결과는 `test/release-demo-1214-kit` 브랜치 `results/2026-12-12/release_demo_1214/`(`7b9d0d689`)에 있다. 판 전 규칙으로 종합 "합격 아님"이다.
  - 합격: R0 프로필, R1 빌드, R3 팀 시나리오 19개, R5 Gazebo 운반 1판, R6 Gazebo H4 1판, R7 청소 칸 2판(RPP + 가장자리 1 + 원호 0.12). 그래서 ① 기준으로는 6단계를 원호 0.12로 시작했다. **② 기준(월요일)은 가장자리 0 · 원호 0이다(맨 위 줄).**
  - R2 전체 시험 불합격: 시험 하나(`tools/test/test_coverage_report.py`)가 창 3의 `bag_record.sh` 변경(토픽 목록을 변수로 옮김)을 따라가지 못해 `$3`을 토픽 이름으로 읽었다. 실물 녹화 토픽은 그대로다. 시험 고침은 `fix/bag-topics-test-2026-12-12` `798c1e61a`(release에는 넣지 않음).
  - R4 수동 출고 불합격: 이 release에는 수동 출고가 없다(`NOT_IMPLEMENTED`). 월요일 단계에 수동 출고는 없다.
  - 배포 여부는 사용자가 정한다.
- 실물 마커 도킹이 없다는 것(0절 1)은 팀에 알린다(팀 PR 부록).

- 디벨롭 목록(월요일 끔) — `clean_share`(넓은 곳에서 청소 로봇이 앞 띠만 쥠, 창 3): 12-13 02:22 Gazebo H4 3판 관문 불합격(판 1 · 2 CLEAN_STUCK 1씩, 남쪽 통로 좁은 줄 12 · 13에서 집 다리 거절. 넓은 곳 옆 지나감 기능은 세 판 모두 못 봄. 출고 8/8 · 접촉 0 · 벽 틈은 채웠으나 H4 만남은 세 판 모두 없었음). release에 넣지 않았고 기본값 `clean_share: false` 그대로 끈다. 근거: `feat/clean-share-1213` af4b0e102 `results/2026-12-13/clean_share_h4/README.md`.

### 6.1 release `09793918e`에 맞춰 본 것 (12-12, 창 2)

`cleaner.md` 10절 · `nav.md` 9절의 "확인 필요"를 release 트리 파일로 맞춰 본 결과다.

| 항목 | 결과 |
|---|---|
| 프로필 이름 | `tools/real_pode/transport_cleaner/demo_1214.conf`에 `CLEAN_EDGE_EVERY=1`(19행) · `CLEAN_CORNER_R=0.12`(21행). `PROFILE=<파일>`로 준다. `cleaner.md`와 같다 |
| 청소 로봇 앞머리 | `robots.sh` 111행 `${LT}${NV}DOCK_STUB=1 PEER_ROBOTS=$PEERS ./start.sh`. `NV`(주행 스위치)는 운반 로봇에만 붙고, 청소 로봇은 `CLEANER_NAV=1`일 때만 받는다. 주행 스위치를 주지 않으면 main과 같다 |
| bag | `bag_record.sh`가 `BAG_COSTMAP`을 받는다(창 3 `feat/demo-nav-1214`). 기본 녹화에 `--max-bag-size 90000000`이 붙는다(`BAG_MAX_BYTES`, 0이면 안 나눔) |
| 배포 검사 | `md5_check.sh`가 커밋에 있으면 `pode_delay_comp`(A3g용)까지 본다(release에서 고침, 통합 검토 지적) |
| 청소 칸 Gazebo 결과 | release 회귀 R7 결과는 `test/release-demo-1214-kit`의 `results/2026-12-12/release_demo_1214/` 판정 표. 불합격이면 6단계는 원호 0으로 시작한다 |
| 학원 PC 경로 · 주소 | 학원 PC에서 확인할 것: release worktree `~/ros2camp/wt/release-1214`(1.1절이 만듦), 키트 설정 `~/.config/iponic/transport_cleaner.conf`의 `HOSTS` · `CLEANER=pode2` |
