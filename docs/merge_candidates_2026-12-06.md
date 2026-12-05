# 개인 `main` 병합 후보 표 (2026-12-06)

- 이 문서는 표 하나로 "무엇을 어떤 순서로 main에 합칠 수 있는가"를 모은다. 병합은 하지 않았고, 문서만 더했다. 병합 결정은 사용자가 한다.
- 기준: 개인 `origin/main` = `b5b850d8`. 후보는 12-01 이후 브랜치 가운데 보고서가 "끝"이라 한 코드·문서 브랜치다. 실험(판 기록만 있는 `exp/*`)은 아래 "뺀 브랜치"에 이유와 함께 적었다.
- 표시: [확정] = 이 문서를 쓰며 git 명령이나 파일로 직접 확인. [전달] = 보고서(아래 출처)에 적힌 값을 그대로 옮긴 것으로 원자료는 다시 세지 않았다. [추측] = 확인하지 못한 판단.
- 출처 약칭: **주말** = 브랜치 `origin/docs/home-weekend-2026-12-06`(끝 `29203db2`)의 `docs/home_weekend_2026-12-06.md`(1절 표, 4절 결정 1~15번, 6.1~6.3절). **학원** = 브랜치 `origin/docs/academy-report-2026-12-04`(끝 `ab418c13`)의 `docs/academy_report_2026-12-04_evening.md`. **STATUS** = main의 `docs/STATUS.md`(마지막 갱신 12-03 23시대, 12-04 이후 브랜치는 이 문서에 없다).
- 시험 숫자는 모두 위 출처 문장에서 옮겼다. 이 문서를 쓰며 시험이나 빌드, Gazebo를 돌리지 않았다.

## 1. 병합 가능성 확인 방법과 결과

- [확정] 각 브랜치를 `git merge-tree --write-tree origin/main origin/<브랜치>`로 시험했다(작업 트리를 건드리지 않음). 아래 표의 모든 후보는 main과 **충돌 0**이다(`exp/mppi-regen*`, `exp/mppi-0b6`은 바탕이 옛 `5191b286`이라 4건 충돌 — "뺀 브랜치").
- [확정] 후보 두 개씩 `git merge-tree`로 충돌을 쟀다. 충돌은 **런치·시작 파일 한 무리**(`pode_nav_config/launch/nav2.launch.py`, `tools/real_pode/real_pode.launch.py`, `tools/real_pode/start.sh`, `sim/fleet_gz_sim/.../launch_parts.py`)와 **관제 파라미터 한 무리**(`pc/fleet_core/fleet_core/common/params.py`, `test_params_validate.py`)에서만 난다. 둘 다 서로 다른 새 인자를 같은 자리에 더한 꼴이라 손으로 합치기는 쉬울 것이다 [추측: 충돌 줄 내용은 읽지 않음].
  - 런치·시작 무리끼리 부딪히는 쌍: 청소 정적 장애물 사슬 × people-stop × aisle-first × TT-74 묶음 × (장애물 발자국 · Smac). 서로 모두 부딪히므로 **하나를 먼저 합치고 나머지는 그 위에서 다시 합쳐야 한다.**
  - 파라미터 무리: 청소 정적 장애물 사슬 × clean-wait × eta-plan-wait.
  - 따로 있는 쌍: `fix/on-move-plan-stale` × `feat/eta-plan-wait`(`traffic/zone/robots.py` 한 파일).
  - main과 충돌하지 않고 다른 후보와도 충돌하지 않는 것: `fix/robots-sh-overlap`, `feat/eta-speed-model`, `docs/*` 둘.

## 2. 후보 표

| 브랜치 (끝 커밋) | 더하는 것 (한 줄) | 기본값 | 시험·결과 (숫자, 기록 위치) | Gazebo·실물 판정 | 위험 (충돌) | 의존 | 권고 |
|---|---|---|---|---|---|---|---|
| `fix/robots-sh-overlap-2026-12-05` (`1969e8de`) | `robots.sh`가 정지 뒤 이전 시작이 출발하던 결함 고침, 계약을 "stop이 성공하면 그 전 시작은 모두 내려가 있다"로 좁힘 | 결함 고침(항상 켬) | [전달] 새 clone에서 시험 3회 모두 `실패 0`(주말 6.1 A3 줄), 3회차 검토까지 마침(주말 1절 N10 줄). 결과 `results/2026-12-05/robots_sh_overlap/README.md`(그 브랜치) | 실물·Gazebo 판 없음(스크립트 시험만). strace 부재로 printf 한 번 쓰기는 확인 못 함(주말 A3) | main과 충돌 0. 다른 후보와 충돌 0 [확정]. 남은 한계: start가 PC 시각을 잡기 전에 밀리면 stop 뒤 출발 가능(주말 4절 3번, 설계 한계) | 없음(바탕 `ae89155d`가 main 조상) | **지금 병합.** 결함 고침이고 충돌이 없다. 실물 시작·정지 스크립트라 사용자가 4절 3번 한계를 아는 상태로 |
| `fix/on-move-plan-stale-2026-12-05` (`13201747`) | 지금 주문·보낸 조각이 아닌 이동 경로가 현재 경로를 덮어써 청소 비키기가 곧은 띠로 되돌아가던 결함 고침 | 결함 고침(항상 켬) | [전달] 실패 시험 7개 먼저, fleet_core 2001 passed, fleet_manager 350 passed(주말 1절 N7 줄). Codex 2회, 로그 한 번 고침 | 헤드리스 시험만, Gazebo 없음 | main과 충돌 0 [확정]. `feat/eta-plan-wait`와 `robots.py` 한 파일 충돌 [확정] | 없음 | **지금 병합**(eta-plan-wait보다 먼저 두면 충돌을 eta 쪽에서 풀면 됨) |
| `feat/clean-wait-first-order-2026-12-05` (`e586a091`) | 청소 로봇이 첫 주문이 올 때까지 출발하지 않고 기다리는 옵션(`CLEAN_WAIT_ORDER`) | 끔(주말 1절 N9: "끔 상태 … main과 차이 0") | [전달] 끔 상태 헤드리스 30판 main과 차이 0(고친 뒤 다시 돌려도 0), fleet_core 2006 passed(주말 N9). 12-04 학원 보고 3.7절: 첫 주문에 같이 출발은 실물 확인, 주문 전 기다림은 열린 옛 주문 때문에 실물에서 못 봄(단위 시험만) | 실물 일부 확인(학원 3.7절), Gazebo 없음 | main과 충돌 0. 파라미터 무리(`params.py`)에서 청소 정적 장애물 사슬 · eta-plan-wait와 충돌 [확정] | 12-04 판 `70898042`는 이 브랜치의 조상(포함됨) | **지금 병합**(끔이라 동작이 안 바뀜). 3회차 검토 결과와 남은 지적(주말 4절 6번)은 병합 때 확인 |
| `feat/eta-plan-wait-2026-12-05` (`44f0b8bf`) | ETA를 운반 로봇의 보고받은 경로로 재기(`eta_from_plan`)와 대기 자리 기다림(`queue_spot_wait`) 옵션. 12-02 `feat/eta-from-plan`의 기능 커밋(`leg_left`, 예 `a1dc6cfb`)을 이미 품음 [확정: 조상 확인] | 둘 다 끔(주말 4절 7번) | [전달] 헤드리스 400판: R1 통과(main 대 끔 80판 사건 해시 · 주문 끝 · 멈춤 같음), S 통과(멈춤 0 · 실패 0). ETA MAE nav_goal 전체 3.202 → 3.072 s(−4.1 %), 경로가 0.1 m 넘게 긴 표본 6.300 → 4.695 s(−25.5 %). 주문 완료 시간 모든 조건에서 2 % 안(주말 N4). 기록 `results/2026-12-05/eta_plan_wait/README.md` | 헤드리스뿐, Gazebo·실물 없음. 실물에서는 move_plan 보고가 켜져 있어야 효과(주말 4절 7번) | main과 충돌 0. `params.py`(청소 정적 장애물 사슬 · clean-wait와), `traffic/zone/robots.py`(on-move-plan-stale와) 충돌 [확정] | 없음 | **지금 병합**(끔, 판 결과 같음). `queue_spot_wait`를 켤지는 별도(결정 4절 7번: 운반 3대에서 손해일 수 있음 [추측]) |
| `feat/eta-speed-model-2026-12-05` (`bd3e554f`) | ETA 속도 모델 자리 셋(`eta_depart_s` 등)과 보정값 분석 | 끔(코드 기본값 모두 끔, 주말 4절 1번) | [전달] 날짜를 나눈 어림에서 고정 경로 구간 평균 절대 오차 1.63 → 1.52 s, 1.29 → 1.02 s, 큰 각 표본은 6개뿐(주말 4절 1번). 실물 RPP 0.1192 m/s = 0.994배(주말 N5) | 새 판 없음(기록 분석) | main과 충돌 0, 다른 후보와 충돌 0 [확정]. 남은 문서 지적 둘은 주말 4절 4번 | 없음. 주말 4절 1번: `depart_s`를 관제 ETA에 잇는 한 줄은 N4(eta-plan-wait) 병합 뒤 | **결정 1번(보정값 켤지) 뒤.** 코드만 합치면 켜지지 않는다. eta-plan-wait 다음에 |
| `feat/aisle-first-robot-2026-12-05` (`ae7e2597`) | 로봇 쪽 "통로 먼저, 막히면 우회"(새 패키지 `pode_aisle_first`) | 끔(실물 launch `AISLE_FIRST=1` 필요, 주말 N3 줄·G3 줄) | [전달] `pode_aisle_first` 33(WSL) · 24+1 skip(Windows), nav2 launch 91, 시뮬 연결 35, WSL 새 복제 `tools/test` 276 passed(주말 G3 줄). Gazebo 칸 8개 × 10판: RPP `f_cart` 22.79 s(끔 14.19 s), MPPI L1 `f_cart` 14.45 s(끔 17.41 s), 우회 비용 RPP 15.38 s(문턱 15 s) | **Gazebo 통과(단서 둘)**: RPP 우회 비용이 문턱을 0.38 s 넘음, 10 s 멈춤 판(RPP 7 · 10, MPPI 8). 실물 판 없음 | main과 충돌 0. 런치·시작 무리 전부와 충돌 [확정](청소 정적 장애물 사슬, people-stop, TT-74 묶음, 장애물 발자국) | 없음 | **결정 15번(실물에 켤지, 10 s 멈춤 처리) 뒤.** 기본 끔이라 병합 자체는 안전하지만 런치 충돌이 많아 합치는 순서를 정해야 함 |
| `feat/people-stop-2026-12-05` (`a9ff2e33`) | 라이다만으로 사람 앞에서 서는 Nav2 controller 감싸개(`pode_people_stop`) | 끔(주말 G2 줄) | [전달] gtest 33 · 37, nav_bench 46 통과(주말 G7 줄, 두 gtest 묶음 이름은 그 줄에 없음). 결과 `results/2026-12-05/people_stop_hold_gz/README.md`(그 브랜치) | **Gazebo 불합격 두 번**: 12-05 접촉 6판 · 0.116 m(주말 G2), 고친 뒤 G3 미달(`p_pass` 3.0 s 초과 5판) + TIMEOUT 5(`p_loop` 성공 9/10 → 6/10)(주말 G7). G9 관제 판은 안 돌림 | main과 충돌 0. 런치·시작 무리와 충돌 [확정] | 없음(G9 관제 판 브랜치는 이 위) | **아직 아님.** 안전 기능이라 불합격 상태로 두고, 결정 6.3절 1번(다시 출발 둘레 조건) 뒤 새 기준·새 판 |
| `exp/cleaner-static-v2-gz-2026-12-05` (`3688c3fb`, 바탕 사슬 `77f5ffc6` → `1e49fc7b`(끼임 match) · `f94a4992`(관제 v2)) | 청소 로봇 정적 장애물(TT-75): 감지·끼임 판정·남은 칸 건너뛰기·다시 시도, 그리고 Gazebo 재판 도구. 이 브랜치는 세 갈래를 모두 품는다 [확정: 조상 관계] | 끔(`clean_obstacle_skip_rest` 기본 끔, `clean_static_obstacle`을 함께 켜야 함 — 설계 문서 `design_cleaner_static_v2_2026-12-05.md` 11줄) | [전달] 단위 시험 `test_zone_clean_static_v2.py` 12개(설계 문서 96줄). Gazebo 재판 G6: 필수 13판 중 합격 7 · 불합격 6(V8b 2/2, V1 3/3 — 판 때 도구로는 0/3, 판 뒤 도구 고침으로 바뀜 —, V2 1/2, V3 0/3, V7 1/3), V6 여유 3/3(주말 G6 줄). 12-05 G1: V5 3/3 합격, V8b 판정 못 함 | **Gazebo 미달**(관제 동작 문제로 보임: V3 미룬 줄을 상자 옆으로 보냄, V7 후진 거절이 끝없이 되풀이, 주말 6.2절 18번). 판정 도구를 결과 뒤 고쳐 V1이 0/3 → 3/3이 된 점은 느슨해진 점으로 밝혀져 있음(주말 6.2절 16번). 실물 판 없음 | main과 충돌 0. 런치·시작 + 파라미터 무리 모두와 충돌 [확정]. 변경 규모: 이 브랜치 main 대비 59커밋 [확정] | 바탕 `77f5ffc6` · `1e49fc7b` · `f94a4992`는 이 브랜치의 조상 | **아직 아님.** 결정 6.3절 3번(V7 · V3 · 도구 고침 수용 여부)과 4절 12번 뒤. 합칠 때는 세 갈래를 한 브랜치로 합칠 이 후보를 쓰되 판 도구 폴더(`results/`·`tools/`의 판 스크립트)를 따로 합칠지 정할 것 [추측] |
| `merge/team-dev-1.5-2026-12-05` (`68138752`, 병합 커밋 `25613fc1`) | 개인 main에 팀 `dev`(PR #36 포함, contract 1.5 + 1.6) 병합. add/add 131개 파일을 공통 바탕으로 다시 합침 | 해당 없음(팀 주문 코어·보고 대기열로 교체) | [전달] fleet_core Windows 2019 passed · 7 xfailed, fleet_manager 150 passed · 18 skipped, pode_fsm 504 passed · 16 skipped, fake_robots WSL 1262 passed · 30 xfailed(주말 N8). 주 세션이 다시 돌려 같음(주말 N8). 기록 `docs/merge_team_dev_1.5_2026-12-05.md`(그 브랜치) | 판 없음 | main이 부모라 충돌 0 [확정]. **느슨해진 점**: main의 주문 코어·보고 시험 파일 7개(137개) 삭제, 남은 파일 11개 안에서 시험 함수 54개 삭제(`test_node_wiring` 9개 포함, 그 가운데 8개가 ReportOutbox 시험. 합 191개, 병합 기록 4.1절 · 주말 N8). 잃는 동작 5가지(A 격리 중 주문 처리 17, B 늦은 팔 결과 13, C 출고 실패 HELD 보고 1, J1 보고 대기열 1024번 실패 뒤 `OverflowError`, J2 ListOpenTrips · ReportEvent). 이 브랜치는 354커밋 [확정: `rev-list --count`] | 이 브랜치를 먼저 합치면 아래 후보들이 쓰는 `fleet_core` 파일(`params.py`, `robots.py`, 주문 코어)이 팀 판으로 바뀌어 다시 충돌 확인이 필요함 [추측: 확인하지 않음] | **결정 뒤.** 주말 `docs/merge_team_dev_1.5_2026-12-05.md` 0.2절의 정할 것 9개를 먼저. 다른 후보보다 나중이 안전하다(바뀌는 범위가 가장 큼) |
| `exp/mppi-tt74-real-bundle-2026-12-05` (`e324796f`) | TT-74 실물 판 묶음: 정착 v3 실물 묶음 위 R1·R2 판 스크립트·분석·판정, `MPPI_G_REGEN` 스위치 | 끔(스위치 기본 끔, 끄면 파라미터가 바이트까지 같음, 주말 N3 줄) | [전달] 판 스크립트 `f5332845` 174 passed, `7de67ae6` 188 passed(WSL, 주 세션 확인)(주말 6.1 A1 줄) | **실물 판 전**(12-08 이후 계획). 정착 v3는 시뮬 미달(학원 3.5절), 판정 기준은 `docs/tt74-real-criteria` 브랜치 | main과 충돌 0. 런치·시작 무리와 충돌 [확정] | `exp/mppi-g-real-bundle-2026-12-03` → `exp/mppi-settle-real-bundle-2026-12-04`가 조상 [확정]. 문서 후보 `docs/tt74-real-criteria` · `docs/real-week-runbook`와 짝 | **아직 아님.** 실물 판(사용자 결정 15·16번, 주말 4절 11번)을 한 뒤. 판 스크립트 3회차 남은 안전 지적(`order_g.sh:183` 가드 확인 실패 시 다음 주문)을 고칠지 먼저 정함 |
| `docs/tt74-real-criteria-2026-12-07` (`21a51756`) | TT-74 실물 판 판정 기준 확정(문서만) | 해당 없음 | 문서. Codex 지적 5개 반영, 문서라 재검토 없음(주말 N3) | 판 전 기준 | main과 충돌 0 [확정] | 판 묶음의 기준 | **지금 병합 가능**(문서만). 판 묶음과 같이 합치는 편이 읽기 쉬움 [추측] |
| `docs/real-week-runbook-2026-12-07` (`fa98505f`) | 월~목 실물 실행서와 `robot_cpu_trim.sh` · 시험 | 해당 없음(`robot_cpu_trim.sh apply`는 사용자 결정 뒤에만 씀) | [전달] CPU 스크립트 시험 89 passed, Codex 3회(3회차 "결함 없음")(주말 6.1 A2). 실행서 검토 지적 일곱 모두 고침 | 판 없음 | main과 충돌 0 [확정]. 남은 지적(주말 4절 5번)은 `apply` 쓰기 전에 정하면 됨 | 실행서가 TT-74 묶음 · TT-75 기준 경로를 가리킴 | **TT-74 묶음 결정 뒤.** 실행서만 먼저 합쳐도 동작은 안 바뀌지만 가리키는 브랜치가 아직 없다 |
| `docs/home-weekend-2026-12-06` (`29203db2`) · `docs/academy-report-2026-12-04` (`ab418c13`) | 주말 종합 보고 · 12-04 학원 보고(문서만) | 해당 없음 | 두 문서 | - | main과 충돌 0 [확정] | - | **보고서는 병합 전 결정 뒤 같이.** 학원 보고 머리에 "main에 합치지 않는다"고 적혀 있어 [확정] 사용자가 정할 일. 같은 push에서 STATUS 갱신 규칙(`merge-with-report`)을 따르려면 이 표와 함께 |

## 3. 권고 병합 순서 (제안)

1. **지금 가능 (충돌 없음, 서로 독립):** `fix/robots-sh-overlap-2026-12-05` → `fix/on-move-plan-stale-2026-12-05` → `feat/clean-wait-first-order-2026-12-05`. 결함 고침 둘과 끔 상태 동작이 같은 옵션 하나.
2. **이어서:** `feat/eta-plan-wait-2026-12-05`. `robots.py`(on-move-plan-stale와)와 `params.py`(clean-wait와) 충돌을 손으로 합친다 [확정: 충돌 파일, 내용은 미확인]. 끔이다.
3. **결정 1번 뒤:** `feat/eta-speed-model-2026-12-05`.
4. **결정 15번 뒤:** `feat/aisle-first-robot-2026-12-05`. 런치·시작 무리를 처음 합치는 브랜치가 된다. 이 뒤의 런치 무리 후보는 이 위에서 다시 합친다.
5. **실물 판 뒤:** TT-74 묶음 + `docs/tt74-real-criteria` + `docs/real-week-runbook`.
6. **새 판 뒤 (아직 아님):** `feat/people-stop-2026-12-05`, `exp/cleaner-static-v2-gz-2026-12-05`.
7. **맨 마지막, 사용자 결정 뒤:** `merge/team-dev-1.5-2026-12-05`. 바뀌는 범위가 가장 커서 나머지를 다 합친 뒤에 다시 충돌을 재야 한다 [추측].
8. 병합마다 `docs/STATUS.md`와 보고서를 같은 push에 넣는다(사용자 규칙 `merge-with-report`, 2026-12-01). STATUS는 12-03 이후 갱신이 없다 [확정: main의 `마지막 갱신` 줄].

## 4. 뺀 브랜치와 이유

| 브랜치 (끝) | 뺀 이유 |
|---|---|
| `exp/mppi-regen-2026-12-04` (`17e4f71a`), `exp/mppi-regen2-2026-12-05` (`779027d2`), `exp/mppi-settle-v3-2026-12-04` (`849f1ce3`), `exp/mppi-0b6-2026-12-03` (`642a6ac2`) | 판·분석 기록 브랜치. 바탕이 옛 `5191b286`이라 main과 각각 4건 충돌 [확정]. regen은 "해 없음 · 효과 보이지 못함"(주말 G4), 정착 v3는 "미달"(학원 3.5절) |
| `exp/mppi-settle-real-bundle-2026-12-04` (`abed8b8b`), `exp/mppi-g-real-bundle-2026-12-03` (`d2fa2e23`) | TT-74 묶음의 조상 [확정]. 정착 v3 묶음은 커밋 메시지가 "배포 안 함"이고 시뮬 미달. 따로 합칠 이유 없음 |
| `exp/mppi-fwd-2026-12-04` (`8b02e817`), `exp/g-first-call-2026-12-04` (`b7e17ed5`), `exp/settle-first-call-2026-12-05` (`6764e42e`), `exp/mppi-noshim-2026-12-03` (`ed9bb18e`) | 판정이 "미달" 또는 "원인 미확정" 또는 "시뮬로는 판단 못 함"인 분석 기록(학원 3.2·3.4절, 주말 N6) |
| `feat/obstacle-footprint-2026-12-04` (`270d540d`), `feat/smac-padding-2026-12-04` (`1b548c82`) | 사용자 결정: Smac 트랙 보류, 전역 계획기 NavFn 유지, main에 합치지 않음(학원 3.1절 [전달]). 발자국 판정은 Smac 위 갈래라 같은 취급 [추측: 발자국 README 판정은 읽지 않음] |
| `feat/cleaner-static-obstacle-2026-12-03` (`f24ce4bf`) | G5 3판 모두 거짓 끼임 의심으로 불합격. 청소 정적 장애물 사슬(`77f5ffc6`)의 조상으로 이미 포함됨 [확정: `f24ce4bf`가 `feat/cleaner-static-v2-2026-12-05`의 조상] |
| `feat/eta-from-plan-2026-12-02` (`d4276b63`) | `feat/eta-plan-wait`가 그 기능 커밋(`a1dc6cfb`)을 품고 그 뒤 고쳤다 [확정]. 남은 것은 보고서 합침 커밋이고, 따로 합치면 `robots.py`가 충돌한다 [확정] |
| `feat/clean-wait-first-order-2026-12-04` (`70898042`) | 12-05 판의 조상 [확정] |
| `exp/people-stop-g9-2026-12-05` (`ded7dadd`) | G9 관제 판 "판정 못 함"(장면 미생성, 도킹 대역 미사용), G7 불합격이라 다시 하지 않음(주말 G2 · 6.2절 19번) |
| `exp/cpu-trim-2026-12-04` (`0747a19c`) | 185개 파일 · 55만 줄 가까이 추가(bag 기록 포함) [확정: `git diff --stat`]. 병합이 아니라 기록 보관용 [추측] |
| `exp/integration-test-2026-12-04` (`e1075396`), `docs/team-sync-gz-2026-12-04` (`62561425`), `docs/status-2026-12-04-*`, `exp/mppi-settle-2026-12-04` (`9e84a11a`) 등 | 기록 · STATUS 갱신 브랜치. STATUS는 병합 때 한 번에 새로 고치는 편이 낫다(같은 표를 여러 브랜치가 고치면 충돌, 학원 2절 6번) |
| 12-01 ~ 12-03 병합이 끝난 브랜치(`fix/followpath-cancel-race-*`, `feat/cleaner-h4-merge-*`, `exp/rl-real-*` 등) | 이미 main에 들어감(STATUS 최근 병합 표) |
| 12-01 ~ 12-03 청소 FollowWall 고침·MPPI 튜닝 브랜치들(`feat/cleaner-follow-wall-fix-*`, `feat/cleaner-c3c5-fix-*`, `feat/mppi-sim-tune-*` 등) | STATUS 미병합 표가 이미 병합 조건(기준 미달)을 적고 있음. 이 표는 12-04 이후 "끝" 브랜치에 집중했고, 이쪽은 다시 판정하지 않았다 [확정: 범위 밖] |

## 5. 사용자가 정할 것 (이 표에서 나온 것)

1. 지금 가능한 세 개(`robots-sh`, `on-move-plan-stale`, `clean-wait`)를 병합할지.
2. `eta-plan-wait`를 병합하고 켜지는 않을지(주말 4절 7번).
3. 런치·시작 충돌 무리를 합칠 순서: aisle-first부터 합칠지(15번이 정해지면).
4. 팀 `dev` 병합(`merge/team-dev-1.5-2026-12-05`)을 언제, 느슨해진 시험 120 + 54개를 받아들이는지(주말 N8, 그 브랜치 문서 0.2절).
5. STATUS 갱신 방식: 12-04 이후 상태를 이 표 병합과 함께 한 번에 고칠지.

## 6. 12-06 추가 후보 (12-06 06시 갱신, 병합하지 않음)

- 기준: 개인 `origin/main` = `b5b850d8`(그대로). 출처: **12-06** = 종합 보고 `docs/home_weekend_2026-12-06.md` 7절(브랜치 `origin/docs/home-weekend-2026-12-06`). Gazebo 칸은 이 표를 쓴 때 판 전이면 "판 전"으로 적었고, 판이 끝나면 고친다.
- [확정] 아래 모든 브랜치를 `git merge-tree --write-tree origin/main origin/<브랜치>`로 시험했다: 모두 main과 **충돌 0**. 서로 사이의 충돌은 재지 않았다(12-06 브랜치 대부분이 런치 무리 · 관제 파라미터 무리를 건드린다 [추측: 2절 같은 무리]).

| 브랜치 (끝 커밋) | 더하는 것 | 기본값 | 시험 · 결과 | Gazebo · 실물 | 위험 | 권고 |
|---|---|---|---|---|---|---|
| `fix/robots-sh-sequential-2026-12-06` (`e41b1b46`) | `robots.sh start`를 한 대씩(앞 로봇 IDLE 뒤 다음), `PARALLEL=1`이 예전 | 새 순서(결함 고침) | 시험 스크립트 · Codex 3회 [전달: 12-06 7.3절] | 실물 전 | [확정] 바탕이 옛 main `ae89155d`라 12-03 판 B 기록(21커밋, 기록 파일 1.8만 줄)과 12-05 `fix/robots-sh-overlap`을 품는다 | 실물 주간에 쓰므로 병합 후보 1순위. 기록 파일을 같이 넣을지 정할 것 |
| `fix/tt74-bundle-2026-12-06` (`0f9d82c9`) | TT-74 실물 판 스크립트 고침(`results/2026-12-08/tt74_real/`만) | 해당 없음 | WSL 213 passed [전달] | 실물 판 전(12-08 · 09) | 2절 TT-74 묶음 위 | 2절 5번과 함께, 실물 판 뒤 |
| `docs/real-week-runbook-2026-12-07` (`351c28df`) | 실행서(시작 자리 표, 한 대씩, 송출 짝, N11 문장) | 해당 없음 | 문서(Codex 검토 반영) | 해당 없음 | 없음 | 실물 판 뒤 2절 5번과 함께 |
| `feat/fleet-config-2026-12-06` (`28c7b014`) | 팔별 교환 시간 초과 `swap_timeout_by_arm`, 실물 제안 설정 | 빈 사전 = 지금 동작 | Codex 2회 [전달] | 해당 없음 | 관제 파라미터 무리 | 끔 동작 같음, 실물 설정 제안은 사용자 결정 |
| `feat/tray-pillar-filter-2026-12-06` (`cd3b0842`) | pode1 트레이 기둥 라이다 거르개(`TRAY_FILTER=1`) | 끔 | Codex 3회 [전달] | 월요일 측정 전 | 런치 무리(`start.sh` · `real_pode.launch.py`). 켜면 그 각도 장애물을 못 봄(안전 검사 완화) | 측정 뒤 |
| `feat/eta-stack-2026-12-06` (`55b03190`) | ETA 출발 보정 · `work_early` · `eta_to_point` | 끔 | fleet_core 2148 passed, 끔 = 후보 3과 사건 같음 80/80 [전달] | 헤드리스만 | `eta_to_point` 결함 둘 남음. 2절 `eta-plan-wait` 위 | 이득을 못 보임: 보류 |
| `fix/bt-start-order-2026-12-06` (`f94bc14a`) | bt_navigator를 `compute_path_keep`이 보인 뒤 STARTUP | 새 순서(결함 고침) | pode_nav_config 183 passed 등 [전달], WSL 재현 [확정: 로그 다시 판정] | Gazebo 판 전 | 남은 지적 다섯(응답 예외 · 종료 겹침 · `call_async` 예외 등) | Gazebo 통과 + 남은 1 ~ 3 고친 뒤 |
| `feat/blocked-recovery-2026-12-06` (`3e87062d`) | 막힘 복구 기다림 → 후진 0.10 m → 다시 계획 | 끔 | WSL 109 · 96 · 40 · 11 passed [전달] | Gazebo 판 전 | 계약 3.7절과 어긋남(켜기는 사용자 결정) | Gazebo 뒤 |
| `feat/loc-trust-2026-12-06` (`e720983a`) | 시작 자리 확인 · 복구 | 끔 | 헤드리스 표 [전달: README 5절] | Gazebo 판 전 | 실물 배율 헛경보 2/36, 남은 지적 다섯 | Gazebo 뒤, 실물 켜기는 측정 뒤 |
| `feat/obstacle-footprint-v2-2026-12-06` (`d446389c`) | 발자국 막힘 판정 Gazebo 장면 · 판정 도구 | 끔 | 판정 도구 시험 12 [전달] | 칸 A 보류(도구 결함), 칸 B 판 전 | 216파일(판 기록 포함) | 보류 |
| `feat/o-exit-arc-2026-12-06` (`72ba14be`) | 출고 도크 O에서 원호로 나서기 | 끔 | Codex 3회 [전달] | Gazebo 판 전 | 지도 갈래 · 관제 파라미터 | Gazebo 뒤 |
| `feat/people-stop-v3-2026-12-06` (`4f419af9`) | TT-73 3차(앞쪽 둘레 · 시간 상한) | 끔 | gtest · 지표 [전달] | Gazebo 판 전(G10) | 2절 `people-stop` 위 | G10 합격 뒤 |
| `feat/cleaner-static-v3-2026-12-06` (진행 중) | TT-75 관제 고침 ① · ② + 판정 도구 | 고침(결함) | 진행 중 | Gazebo 판 전(G9) | 2절 청소 정적 사슬 위 | G9 뒤 |
| `feat/cleaner-yield-v2-2026-12-06` (`45083391`) | 청소 로봇 비키기 v2 네 동작 | 끔 | fleet_core 2097 passed, 끔 = 바탕 60/60(1회차 고침 뒤) [전달] | 1단계 Gazebo 판 전 | 남은 지적 셋(①을 켤 때만) | G9b 1단계 판 뒤 |

- 뺀 것: `exp/fleet-baseline-2026-12-06`(`7c6c87c3`, 헤드리스 비교 실험), `exp/cleaner-yield-gz-2026-12-06`(`645f171c`, G9b 장면 · 지표 도구, 판 기록이 끝나면 결과만), `ci/unit-tests-draft-2026-12-06`(`74f069be`, 계획 지시: main 병합 금지, push 트리거 범위는 정할 것).

