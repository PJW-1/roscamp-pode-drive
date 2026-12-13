# 집 PC 창 3(주행) 보고: 12-13 낮 ~ 12-14 새벽

> 이 문서 하나로 월요일(12-14) 학원에서 창 3 몫을 빠짐없이 확인하고 개발을 이어 갈 수 있게 적었다.
> 숫자는 모두 저장소의 결과 문서에서 옮겼고, 출처 경로를 함께 적었다. 시각은 `date`와 커밋 시각에서 읽었다.
> 창 1(청소 · FSM) · 창 2(release · 월요일 한 장) 문서는 13절에 목차로 건다.

## 0. 한눈에

| 일 | 결과 | 끝 커밋 · 브랜치 | 월요일에 쓰나 |
|---|---|---|---|
| A 실물 TB 키트 | 끝. TB 고침 네 커밋 넣음, release에 합쳐짐(창 2) | `feat/tb-real-kit-1213` `6643bdac0` → release 코드 `7911073e2`부터 | 2b 비교 칸에서만(`NAV_CTL=tb`). 기본은 A3g |
| B 실물 폭 바퀴(시뮬) | **합격**, 시뮬 기본값 `wheel_shape:=real` | main `c2eef9ba1`, release `d7c59eb6e`(창 2) | 시뮬만. 로봇과 무관 |
| C Smac 2D 정식 판 다시 | **후보 아님**(안전 여유 1 mm 모자람 둘 · 회전 14 대 11) | `exp/a3g-smac2d-real-1213` `3ffc29b79` | 5단계는 NavFn 그대로 |
| D1 라티스 설계 메모 | 끝 | `exp/lattice-redo-1213` `b057fb7a7` | 아니오(디벨롭) |
| D2 라티스 헤드리스 | 고른 갈래 L1이 관문 못 채움(실패 2 · S자 11) | `exp/lattice-redo-1213` `f4e2a26c6` | 아니오 |
| goal relax 플러그인 | 끝(D3 · D4에서 씀) | `exp/goal-relax-1213` `d30b18f4e` | 아니오 |
| D3 · D4 라티스 Gazebo | D3 4판 모두 성공(보기 판), D4 **후보 아님**(출발 점유 오류 실패 1판 · 10 s 멈춤 1 · 회전 29 대 11) | `exp/lattice-gz-1213` `82b2178fa` | 아니오(디벨롭 기록) |
| 월요일 주행 시트 고침 | 끝(창 2가 합침) | `docs/monday-nav-1214c` `31ebc7eda` → `docs/monday-readme-1214` | 예: 배포 · 빌드 절차 |

## 1. 받은 지시와 칸 1 순서

- **12-13 18:30 지시(창 3):** A TB 키트 → release(합치기는 창 2), B 실물 폭 바퀴 확인 · 합격하면 main과 release에 시뮬 파일만, C Smac 2D 정식 판 다시(12-12와 같은 여섯 장면 × 5판 × 두 계획기, 판 전 기준은 12-12 그대로, 조건만 새 시뮬 AMCL과 실물 폭 바퀴), D 라티스 다시(D1 메모 · D2 헤드리스 · D3 보기 판 화면 켬 · D4 정식 판). 불합격은 기록하고 다음으로 간다. 멈추는 경우는 같은 도구 · 안전 실패 두 번뿐이다.
- **일시정지:** 사용자 "전체적으로 일시정지"(12-13 20:37쯤) → "계속이어서해"(23:05쯤). 세 창에 전파했다. 그동안 창 3 D 빌드를 죽이고 다시 빌드했다(23:06:56 끝).
- **12-14 00:47:** "전체적으로 쭉 진행하고 마무리 push까지 되면 컴퓨터 종료, 다른 pane 확인하고 종료, 선택은 추천대로." 창 1 · 2에 전파했고, 종료는 창 3이 맡는다(14절).
- **12-14 01:1x:** "결과 디테일하게 보고 및 기록 push, 내일 학원에서 빠진 것 없이 확인하고 개발 진행 가능하게." 창 1 · 2에 전파했다. 이 문서가 창 3 몫이다.
- **칸 1(Gazebo) 실제 순서:** 창 3 B2(12-13 18:5x) → 창 1 A3 clean_avoid → (일시정지) → 창 3 C(23:08 ~ 23:59) → 창 1 A3 H4 재판 · B3 8판(00:00 ~ 00:52) → 창 1 가장자리 틈 판(00:52 ~, 사용자가 B3 다음으로 넣음) → 창 3 D3 · D4 → 창 2 마지막 H4(12-14 01:54 ~ 02:36, **미완**: 둘째 시도 1판 합격 · 2판 불합격 · 3 ~ 7판 못 돌림, 13절).

## 2. A 실물 TB 키트

- 브랜치 `feat/tb-real-kit-1213` 끝 `6643bdac0`(release/demo-1214b `7c9fd2652` 위). 커밋:
  - `319574cdf` `NAV_CTL=tb`: A3g 블록에 감속 회전 띠(20°, 지수 2) `FollowPathMPPI_G_settle_A3_e_f_g_tb` 블록을 더하고 Nav2 goal은 TB로 시작. A3g로는 controller 선택 토픽으로 되돌린다.
  - `3b5699ebb` `--speed`가 `turn_band_v_max`(0.12)와 다르면 거절(띠 속도는 MPPI vx_max를 거치지 않음).
  - TB 고침 네 커밋(사용자 18:30 "TB 고침 커밋 네 개를 실물 키트에 넣는다"): `f8c55a1c3` 로봇에서 가장 가까운 길 점으로 띠 각을 잰다, `00934d2d4` 그 점은 길 시작 근처에서만 찾는다, `fca062312` · `e955a73a6` map 길과 odom 로봇 시험.
  - `85331f2cf` · `6643bdac0` RL 배포 시험이 TB 패키지를 알게 함.
- **느슨해진 기준(이름 붙여 보고):** RL 배포 줄 검사에서 `--packages-select pode_turn_band` 단독 빌드 줄 하나만 예외로 뺐다. 이유: deploy.sh가 TB 패키지를 따로 빌드하라고 알리는 줄이 RL 배포 금지 검사에 걸렸기 때문이다. 다른 줄은 그대로 검사한다.
- 확인: rpp · a3g · a3h1 · 비움 출력이 `7c9fd2652`와 바이트 같음(16조합), 헤드리스 configure 통과, WSL 따로 clone에서 pytest 365 통과 · 21 건너뜀, `test_robots.sh` 실패 0.
- **release 합치기(창 2):** 코드 `7911073e2` = `d7c59eb6e` + `6643bdac0`(--no-ff). R1 26 패키지 · R0 · R2(tools/test 728 통과 · 1 건너뜀, pode_nav_config 201, pode_turn_band gtest 26/26) 통과. `demo_1214.conf`는 `NAV_CTL=a3g` 그대로.
- 그 뒤 release 코드는 `4dd5aec36`(clean_avoid 기본 띠, 창 2 12-14 00:4x)까지 나아갔다. `7911073e2..4dd5aec36`에서 **로봇이 빌드하는 패키지(`pode/`)와 `start.sh` · `make_params.py` · `deploy.sh`는 바뀌지 않았다**(diff 0). 다만 `tools/real_pode/transport_cleaner/`(demo_1214.conf · fleet_params.sh · 시험)는 바뀌었고, deploy.sh는 키트(`tools/real_pode/`) 전체를 로봇 `~/nav2fleet_real/`에 복사한다. 그래서 로봇에 놓이는 파일 전체가 `7911073e2` 때와 같지는 않다: 배포는 늘 지금 release 트리에서 하고 `kit_check.sh`로 그 트리와 견준다. 8절의 빌드 · SOURCE_COMMIT 절차 자체는 그대로다.

## 3. B 실물 폭 바퀴(시뮬)

- 발견(12-13 15:55): Gazebo 바퀴 충돌 모양 기본이 반지름 0.028 구라 바퀴 포함 몸 폭이 15.3 cm였다(실물 · Nav2 발자국 11.2 cm). 확인한 12-12 e3q2_cart_aisle 판 넷에서는 "몸이 명령보다 빨리 밀려 돎 → AMCL 오차" 순서였다(`exp/turn-band-watch-1213` README A1절). 밀린 까닭을 구 바퀴가 카트에 닿은 것으로 보는 근거는 계산(참 자세와 충돌 모양으로 낸 껍질 틈)뿐이고, Gazebo 접촉 기록이 없어 실제 접촉 위치는 확인하지 못했다. 모든 카트 판에 일반화한 결론은 아니다.
- 고침: `wheel_shape:=real`(실물 폭 원통, 바퀴 포함 폭 0.1120 m)을 시뮬 기본으로(`7af9af742` · `0baa380b1`, 서 있는 Pode도 같은 모양).
- **B2 판정 합격**(`results/2026-12-13/real_wheel/README.md`, main): real · disc 각 2판 유효(RTF 0.981 ~ 1.000), 기준 1(모양) · 기준 2(22개 값이 disc와 허용 안에서 같음) 모두 채움.
- 넣은 곳: main `c2eef9ba1`(사용자 미리 승인), release `d7c59eb6e`(창 2). 로봇 코드와 무관하다.

## 4. C Smac 2D 정식 판 다시

- 기록: `exp/a3g-smac2d-real-1213` `3ffc29b79`, `results/2026-12-13/a3g_smac2d_real/README.md` 5절, 판정 원문 `judge/summary.md` · `summary.json` · `conditions.md`. 원자료 WSL `~/gz_runs/a3g_smac2d_real_2026-12-13`.
- 판: 12-13 23:08:07 ~ 23:59:57, 칸 1, 도메인 92, 12칸 모두 rc 0. 판정 12-14 00:00(칸 2, nice 19).
- **판정: 후보 아님**(judge 끝 코드 1).

| 기준 | 판정 | Smac 2D | NavFn |
|---|---|---|---|
| 1 안전 | 못 채움 | e3q2_cart_side 카트 0.013 < 0.019 − 0.005, oi_me 모서리 0.089 < 0.095 − 0.005 | - |
| 2 가던 중 제자리 회전 합 | 못 채움 | 14 | 11 |
| 3 평균 시간 합 | 채움 | 76.57 s | 82.73 s |

- 1번은 두 장면 모두 문턱보다 1 mm 모자랐다(각각 5판 중 한 판의 최솟값). 판 전 기준(허용 0.005 m)은 결과를 본 뒤 바꾸지 않았다. 1번이 채워졌어도 2번 때문에 판정은 같다. 2번 차이는 주로 tb_drop(5 대 2).
- 60판 모두 성공, 접촉 · 5 mm 사건 · collision ahead 0. 10 s 멈춤 Smac 2D 0 · NavFn 2. Smac 2D가 여섯 장면 모두 빨랐다(합 7.4 %).
- 12-12 판(옛 AMCL · 구 바퀴)과 견줌: 판정 같음(후보 아님). 실패는 두 계획기 모두 0이 됐고(12-12 Smac 2D 2 · NavFn 1), 접촉 1판(12-12 Smac 2D)도 사라졌다. 회전 합은 51 → 14(Smac 2D), 46 → 11(NavFn).
- 판 유효성: 실시간 비 60판 모두 0.999 ~ 1.000(무효 0, `_r1` 없음). 조건표 12칸 모두 계획기 · 바퀴 0.112 m · AMCL 실물 값 맞음. 띄우기 실패 1번(oi_me__navfn 첫 launch: AMCL change_state 응답 시간 초과 → global_costmap TF 못 받음 → 사슬이 다시 띄워 5판 채움, 판으로 안 셈). 그 무렵 사슬 밖 c++ 빌드가 돌았다(누구 것인지 모름, 창 1 것 아님).
- 조건 기록기(판 중 nav2 파라미터 파일 복사 + bag의 robot_description)의 Codex 3회차 남은 지적 셋(pid 재사용 · 쓰는 중 복사 · 못 읽은 칸 통과)은 고치지 않고 판 뒤 손 대조로 확인했다: 복사본 13개 모두 `/tmp` 원본과 `cmp` 같음, 원본은 모두 그 칸 시작 몇 초 뒤에 쓰임, 못 읽은 것 0.
- **월요일:** 지시대로 "후보"일 때만 5단계를 Smac 2D 기록 칸으로 둘지 사용자가 정한다. 후보 아님이므로 **5단계는 NavFn 그대로**, 정할 것 없음.

## 5. D1 · D2 라티스 설계와 헤드리스

- D1 설계 메모: `exp/lattice-redo-1213` `b057fb7a7`.
- D2 헤드리스 길 비교: `exp/lattice-redo-1213` `f4e2a26c6`, `results/2026-12-13/lattice_headless/README.md`, 그림 `runs/paths_map.png` · `paths_cart_side.png` · `paths_cart_aisle.png`.
  - 갈래 넷(L1 · L1s · L1r · L1g0), 조각 `primitives/diff_r005_res001.json`(차동, 회전 반지름 0.05, 해상도 0.01, 방향 16). 고른 갈래 **L1**(rotation_penalty 0.5, smooth_path true).
  - L1 합계: 실패 호출 2, S자 합 11(S 다리 10), 몸 틈 최소 0.0207 m, NavFn 대비 길이 차 합 −0.380 m, p50 / p95 3.6 / 19.0 ms.
  - **관문 못 채움(기록만):** 실패 2는 네 갈래 모두 **W→M_E**(error_code 205 START_OCCUPIED). [추측] 도크 끝 자리 W에서 14점 다각형 + padding 0.005가 벽에 닿는다. "모든 다리" 두 관문은 길 없는 다리가 있어 "판정 못 함".
  - L1 길은 E-n goal보다 2 ~ 4 cm 앞에서 끝난다(그림). S자는 L1만 있는 다리 일곱, 공유 다리(M_E→Q2, cart_side, cart_aisle)가 있다.
  - Codex(문서 한 번) 7건 모두 확인 · 고침. `body.py`에 다각형 변이 칸을 가로지르는 경우 검사(`_seg_hits_boxes`)와 회귀 시험을 더했다(틈 값은 안 바뀜).
- goal relax 플러그인: `exp/goal-relax-1213` `d30b18f4e`. `pode_goal_relax::GoalRelaxPlanner`가 안쪽 계획기를 감싸 끝 방향을 풀어 준다(같은 이름이라 안쪽 계획기는 `GridBased.*`를 읽음). Codex 2회차 남은 지적 하나(로그 줄임 회귀 시험 없음)는 동작 결함이 아니라 안 고쳤다(추천대로 기록만).
- **선택(사용자 00:47 "추천대로"):** W→M_E 실패는 고치지 않고 D3 · D4를 그대로 돈다. 라티스는 디벨롭 기록이고 월요일 기본은 NavFn이라, 관문을 맞추려 설정을 바꾸면 판 전 기준을 결과 뒤에 바꾸는 셈이 되기 때문이다.

## 6. D3 · D4 판 도구(판 전에 고정)

- `exp/lattice-gz-1213` `010a7f024`(C 브랜치 + goal-relax + lattice-redo 병합), worktree `wt/latgz-1213`, 설치본 WSL `~/gg_build/latgz`(15 패키지, BUILD_TESTING OFF, 12-13 23:06:56), 도메인 94, 원자료 `~/gz_runs/lattice_gz_2026-12-13`.
- `results/2026-12-13/lattice_gz/README.md`: 1 무엇을 도나 · 2.1 판정(12-12 기준 항목, 후보 / 후보 아님 / 판정 못 함 우선순위, `_r1` 보충) · 2.2 확인 · 2.3 조건과 기록기 한계 · 2.4 한계 · 3 명령 · 4 판 전 바꾼 것(모두 조이기) · 5 결과.
- NavFn 비교 칸은 C 판의 `*__navfn` 칸을 다시 쓴다(같은 설치 조건 · 같은 날). judge는 D4 조건표와 C 조건표가 모두 맞고, C의 NavFn 여섯 칸과 D4 여섯 칸이 모두 DONE 또는 EARLY_STOP일 때만 판정한다.
- 판 전 확인(12-13 23:12): check ok, 바퀴 0.112(real), cond_check ok, 덮어쓰기 파일 같음, d_check ok, 칸 8.
- Codex 3회 끝(1회차 5건 · 2회차 4건 고침, 3회차 지적은 이미 고친 EARLY_STOP 하나).

## 7. D3 · D4 결과

- 기록: `exp/lattice-gz-1213` `82b2178fa`, `results/2026-12-13/lattice_gz/README.md` 5절, 원문 `judge/summary.md` · `summary.json` · `conditions.md` · `c_conditions.md` · `d3_table.md`. 원자료 WSL `~/gz_runs/lattice_gz_2026-12-13`.
- 판: 12-14 01:28:04 ~ 01:53:40, 칸 1, 도메인 94, 8칸 모두 rc 0. 판정 01:53:56 ~ 01:54:25(칸 2). NavFn 비교 칸은 C 판의 칸.
- **D3 보기 판(화면 켬, 판정 아님):** tb_pre 15.82 · 13.66 s, e3q2_cart_aisle 15.63 · 11.94 s, 네 판 모두 성공 · 접촉 0 · 가던 중 회전 0 · 실시간 비 1.000. e3q2_cart_aisle 판 1의 카트 거리 0.009 m가 D 판 전체에서 가장 가깝다(5 mm 사건 아님).
- **D4 판정: 후보 아님**(judge 끝 코드 1).

| 기준 | 판정 | Lattice | NavFn |
|---|---|---|---|
| 1 안전 | 못 채움 | e3q2_cart_aisle 실패 1판, oo_oi 10 s 멈춤 1번 | - |
| 2 가던 중 제자리 회전 합 | 못 채움 | 29 | 11 |
| 3 평균 시간 합 | 채움 | 81.96 s | 82.73 s |

- 실패 1판의 원인: e3q2_cart_aisle 판 2에서 계획기가 출발 자세 (0.77, 0.24)를 `"Start occupied"`로 거절해 5.5 s에 ABORTED(launch_1.out 156행). 같은 칸의 판 사이 복귀 다리도 다섯 번 중 세 번 같은 거절을 받았다. NavFn은 같은 자리에서 실패하지 않았다. 관측은 여기까지다. [추측] 라티스는 14점 몸 다각형 + padding 0.005로 출발 자세를 검사하므로 카트 옆 1 ~ 2 cm 자리에서 다각형이 치명 · 팽창 칸에 걸렸을 것이다(그때 비용 지도와 걸린 칸은 기록하지 않음). D2 W→M_E 실패와는 "출발 점유 오류"라는 점까지만 같다.
- 10 s 멈춤: oo_oi 판 2(12.90 s). NavFn 칸에도 같은 장면 10 s 멈춤 1번이 있지만 기준은 Lattice 칸만 본다.
- 거리 여유는 여섯 장면 모두 채웠고, 세 카트 장면 모두 카트 거리가 NavFn 이상이다. 접촉 · 5 mm 사건 · collision ahead 0.
- 회전은 여섯 장면 모두 Lattice가 많다(차이 18 중 9가 tb_drop). 시간은 0.9 % 빠르지만 e3q2_cart_aisle에서는 느리다.
- 판 유효성: 실시간 비 0.999 ~ 1.000(무효 0), 조건표 어긋남 0, 복사본 8개 손 대조 같음(안쪽 계획기 SmacPlannerLattice · 조각 diff_r005_res001.json 확인), 띄우기 실패 0.
- **다음(디벨롭):** 라티스를 더 본다면 먼저 출발 점유 오류의 원인을 확인한다(실패 순간 전역 비용 지도와 출발 다각형이 걸린 칸을 기록). 고침 후보(출발 자세만 다른 모양으로 검사, 막힌 출발 자세 대신 가까운 빈 자세에서 시작)는 충돌 검사를 느슨하게 하는 쪽이라 정한 것이 아니며, 실제 몸이 놓인 출발 자세의 충돌 여부와 가상 출발점까지 지나갈 수 있는지를 따로 보장해야 한다. 판 전 기준을 새로 적고 다시 돈다. 월요일 기본 NavFn은 그대로.
- 판 뒤 도구 고침(판정 값과 무관): `d3_table.py` 2판 기준 · `_r1` 거절, `judge_lattice.py` 판정기 자기 사본(`013ce3b1a` · 시험 보강 `dec9b48bf`, 세 폴더 시험 35개 통과, Codex 3회 끝 · 남은 지적 하나는 작은따옴표 경로에서만 거짓 실패하는 시험 한계로 README에 적음). D4 판정 원문은 고치기 전 도구로 낸 것이라 12-14 02:41에 고친 도구로 다시 냈다: `judge/` 네 파일이 git diff 없이 같고(끝 코드 1, 후보 아님), D3 표 판 줄 넷도 같다.

## 8. 월요일 주행 시트 고침(창 2가 합침)

- `docs/monday-nav-1214c` `040aabe65` · `31ebc7eda`(origin/docs/monday-readme-1214 위). 창 2가 `a7d51ab84` · `7c9a0c2cf`로 cherry-pick, README 60행도 같은 모양으로(`2c5a95561`).
- **로봇 `SOURCE_COMMIT`은 deploy.sh가 쓰지 않는다.** release · main · release/demo-1214 어디에도 쓰는 코드가 없고, 실행서 2절(`docs/real-runbook-2026-12-10` 211 ~ 213행)의 `ssh <R> "echo <SHA> > ~/nav2fleet_ws/src/SOURCE_COMMIT"` 줄이 쓴다. `<SHA>`는 배포한 worktree의 `git rev-parse --short=8 HEAD`다. release 브랜치 끝은 기록 커밋으로 계속 바뀌므로, 배포 때 적은 값과 견주고 코드는 README 60행 확인 줄(`git merge-base --is-ancestor <코드 커밋> HEAD && git diff --stat <코드 커밋> HEAD -- . ':!results' ':!docs'`)로 본다.
- **로봇 빌드는 두 단계, TB 빌드는 배포 사슬 밖:** 사슬 안에는 `colcon build --packages-skip pode_turn_band`만 두고, 사슬이 끝난 뒤 따로 `MAKEFLAGS=-j1 colcon build --packages-select pode_turn_band --parallel-workers 1 --cmake-args -DBUILD_TESTING=OFF || echo "TB 빌드 실패: 2b 칸 건너뜀"`. 한 줄 `colcon build`로 하면 TB 빌드가 실패할 때 `&&` 사슬이 SOURCE_COMMIT 쓰기와 kit_check를 건너뛴다(Codex 지적). 명령 블록은 `nav_1214b.md` 1절 준비.
- 2b 비교 칸(`NAV_CTL=tb`)은 `--speed 0.12`에서만 뜬다(다르면 make_params가 거절). **TB 빌드(2단계)가 실패한 로봇은 2b를 건너뛴다.** start.sh는 `AMENT_PREFIX_PATH`에 `pode_turn_band/package.xml`이 있는지만 보므로, 옛 설치본이 남아 있으면 새 빌드가 실패해도 `NAV_CTL=tb`를 띄울 수 있다. 빌드 실패를 봤다면 설치 흔적과 상관없이 2b를 돌지 않는다.

## 9. 12-13 낮에 한 다른 일(색인)

자세한 것은 각 README에 있다.

| 일 | 브랜치 · 커밋 | 요점 |
|---|---|---|
| TurnBandShim 보기 판 · 멈춤 원인 · 길 뒤집힘 | `exp/turn-band-watch-1213` `f51c5c644` | TB 멈춤 7번 중 6번은 새 길 각 86 ~ 174° → 바깥 RotationShim 반대 회전(각가속도로 0.6 ~ 0.7 s). 사용자 "20도 버전이 더 괜찮다". 시뮬 AMCL 실물 값 판 전 기준 → "SIM_AMCL이 원인일 가능성 큼" |
| TB 낡은 점 고침 | `fix/turn-band-nearest-1213` `482dd1262` | 지나온 길 점으로 띠 각을 재던 결함. 고친 TB는 pre 카트 장면 band_cycles 146 → 0, 이 장면에서 TB ≈ A3g. 키트에는 A로 들어감 |
| 곡선 지수 · knee | `feat/turn-band-shim-2026-12-12` `e8bd59fff` | `turn_band_shape`(p, 기본 1은 비트 같음), knee. one_pode.launch.py가 wheel_shape를 버리던 것 고침 |
| clean_share | `feat/clean-share-1213` | 12-13 02:22 H4 3판 불합격(CLEAN_STUCK 2판) → 월요일 끔, 디벨롭(12-12 보고 17절) |
| 시뮬 AMCL 실물 값 | main `8191bb143`, release `7c9fd2652` | `sim_amcl:=legacy`로 옛 값 |

## 10. 느슨해진 기준 · 사고 · 한계

- **느슨해진 기준(창 3):** A의 RL 배포 줄 검사 예외 하나(2절). C · D의 판 전 바꿈은 모두 조이기다(C README 4절, D README 4절). 그 밖에 창 3이 안전 검사를 푼 것 없음.
- **느슨해진 기준 · 한계(창 1, 월요일에 켜는 clean_avoid 관련):** 창 1 보고 `docs/report_home_2026-12-13_win1.md` 3.4절. H4에서 청소 로봇이 기다림을 알린 사건 뒤에는 사건 없이 10 s 넘게 서 있어도 통과로 센다(기다림 시간 상한 없음). clean_avoid는 벽 · 진열대 · 금지 구역에서 0.113 m 띠 안의 물체와 다른 로봇 둘레 0.30 m 안의 물체를 보지 않고, 비용 지도가 끊기거나 늦으면 멈추지 않고 지금 동작으로 돌아간다.
- **사고 · 실수와 고침:**
  - Codex 검토를 포그라운드 Bash에서 `&`로 띄움 → PID로 지켜봄. 그 뒤 늘 background로.
  - D2 `summary.md`가 Windows python 출력으로 CP949가 됨 → `PYTHONIOENCODING=utf-8`로 다시 만들고 CR 지움.
  - `plot_paths.py`가 다른 summarize.py를 읽음(body.py가 sys.path를 바꿈) → 파일 경로로 읽음.
  - `tb_pre.yaml` 머리를 sed로 지움 → turn-band-watch 원본에서 다시 만듦.
  - D judge가 EARLY_STOP 칸을 막던 결함 → `010a7f024`에서 고침(판 전).
  - C README 5절 첫 판에 "다섯 장면에서 빠름"(실제 여섯), "12-12에 Smac 2D만 실패 · 멈춤"(NavFn도 실패 1 · 멈춤 6) → 고침(`390b44c50` · `3ffc29b79`).
- **알려진 한계:**
  - C 조건 기록기 지적 셋은 코드로 안 고쳤다(손 대조로 이번 판 확인). D에도 같은 손 대조를 한다.
  - D: 라티스 길 끝 회전은 충돌 검사를 안 거친다, L1은 goal 2 ~ 4 cm 앞에서 끝난다, D2 관문 못 채움(README 2.4).
  - Gazebo 결과는 시뮬이다. 실물 판단은 월요일 실물 기록으로.

## 11. 정할 것

- **오늘 밤 "추천대로" 정한 것(사용자 00:47):** C 기록기 한계는 손 대조로 대신(코드 안 고침) · goal relax 로그 시험 없음은 기록만 · D2 W→M_E는 고치지 않고 D3 · D4 그대로.
- **사용자가 정할 것(막는 일 없음):**
  1. Smac 2D: 이번에도 후보 아님. 더 볼지(예: 회전 수를 줄이는 Smac 2D 설정을 판 전 기준으로 다시) 아니면 접을지.
  2. 라티스: D4도 후보 아님. 출발 자세 거절을 고쳐 다시 볼지(7절 다음), 아니면 접을지.
  3. 12-12 보고(`docs/home-2026-12-12-win3` 12절 · 15절)의 남은 결정: TB 처리와 "닿음 0" 기준, 사람 건너기 규칙 알리는 법, 길 유지 끔을 운반 로봇까지 넓힐지.

## 12. 월요일(12-14) 학원에서 할 일 · 이어 할 명령

1. **확인 순서:** `docs/monday-readme-1214`의 `docs/monday_1214/README.md` 맨 위 "지금 ② 끝"(코드 커밋) → 주행 절 `nav_1214b.md` → 이 문서 8절의 배포 · 빌드 · SOURCE_COMMIT.
2. **주행 칸:** 기본 A3g(`NAV_CTL=a3g`). 2b TB 비교 칸은 `NAV_CTL=tb`, `--speed 0.12`. 5단계는 NavFn(4절).
3. **결과 다시 보기(학원 PC, 원자료 없이):** C는 `git show origin/exp/a3g-smac2d-real-1213:results/2026-12-13/a3g_smac2d_real/judge/summary.md`. 원자료(bag)는 집 PC WSL `~/gz_runs/`에만 있다.
4. **판 다시 돌리기(집 PC):** 동작마다 따로 친다. 새 판은 기본 결과 폴더(끝난 칸은 건너뜀)가 아니라 새 폴더를 준다.
   - C(wt/smacreal-1213): `AS_COMMIT=<sha> AS_ROOT=~/gz_runs/<새 폴더> bash results/2026-12-13/a3g_smac2d_real/scripts/run.sh run`, 그다음 같은 `AS_ROOT`로 `... run.sh judge`.
   - D(wt/latgz-1213): `LG_COMMIT=<sha> LG_ROOT=~/gz_runs/<새 폴더> C_ROOT=<비교할 C 판 폴더> bash results/2026-12-13/lattice_gz/scripts/run.sh check`, 이어서 같은 변수로 `run.sh d3`, `run.sh d4`, `run.sh judge`를 한 줄씩.
   - 무효 판 보충: `AS_PLAN` · `LG_PLAN`에 `<칸>_r1` 줄만 든 계획 파일(12-12 criteria.md 4절).

## 13. 다른 창 문서

- 창 2(release · 월요일 한 장, 12-14 02:4x 끝): 기록 문서 `docs/monday-readme-1214` **`2c69a3e1d`**의 `docs/monday_1214/final_1214.md`(결론 · 켜는 기능 · 판 결과 · 남은 위험 9 · 0 ~ 8단계 · 6절 창 2 작업 기록과 학원에서 이어 할 명령). 월요일 한 장 본문은 같은 브랜치 `docs/monday_1214/README.md`. 월요일 배포는 `release/demo-1214b` 코드 **`4dd5aec36`**(브랜치 끝 `7c4bb9a9d`).
  - **마지막 H4(미완):** `test/final-h4-1213` `49b45c454`의 `results/2026-12-13/final_h4/README.md` 4절. 첫 시도(01:54 ~ 02:05)는 탐침 도구 결함(`ctl_probe.py` KeyError)이 두 번 나와 멈추고 고침(`6aa0514ab` · `912ed1afd`, 청소 로봇 끝 IDLE 판정을 느슨하게 한 것 하나 있음). 둘째 시도(02:10 ~ 02:36): 1판(장애물 없음) **합격**(출고 8/8, 접촉 0), 2판 **불합격**(pode1 W 도킹 y −9.5 cm 뒤 두 운반 로봇이 W · O 도킹을 세 번씩 실패해 격리), 3 ~ 7판 **못 돌림**(2판이 상한까지 서 있는 동안 Gazebo 12 GB → Claude Code가 메모리 부족으로 묶음 셸을 끔, 다시 띄우지 않음). 그래서 장애물 없는 장면은 불합격, 카트 장면 · 도킹 미리 보기는 판정 못 함. 이어 할 명령은 그 README 4.3절.
  - 같은 시각 창 3의 예비 감시 셸(`wait_w2_done.sh`, 읽기만)도 같은 메모리 부족으로 꺼졌다(02:35 확인, 다시 띄우지 않음).
- 창 1(청소 · FSM, 12-14 01:32 끝): 종합 보고 브랜치 `docs/home-2026-12-13-win1` `a2f25fabb`의 `docs/report_home_2026-12-14_win1.md`(판정 · 끝 SHA 표 · 이어 할 명령 · 사용자 결정 넷 · 학원 확인 순서). 결과 README 셋:
  - A3 clean_avoid 건너뛰기 6판: `feat/clean-avoid-only-1213` `6dc164f8e` `results/2026-12-13/clean_avoid_skip/README.md` — 판 전 기준으로는 불합격(s2 1판 동쪽 벽 0.7 mm, clean_avoid와 무관), 사용자 결정으로 월요일 clean_avoid 켬(release 코드 `4dd5aec36`).
  - B3 길 검사 8판: `feat/clean-avoid-path-1213` `3d943903a` `results/2026-12-13/clean_avoid_path/README.md` — 불합격, 넣지 않음.
  - 가장자리 틈 0.045 고침: `feat/clean-edge-gap-1214` `7750b5d49` `results/2026-12-14/clean_edge_gap/README.md` — 불합격(e0 4판 동쪽 벽 2.2 mm), 월요일 가장자리 끔 · 원호 0 그대로.
  - **월요일 운영 주의(창 1):** 청소 줄 위 물건은 첫 바퀴 건너뛰기(`CLEAN_AVOID_GAP`)가 나오고 청소 로봇이 그 통로를 떠난 뒤, 바퀴 끝 다시 시도(`CLEAN_AVOID_RETRY`) 전에 치운다(`cleaner_1214b.md` 6.5절 3번). 까닭: Gazebo B3 s1b 3판에서 다시 시도 다리가 상자에 9.4 mm 닿았다(창 1 보고 4.3절).

## 14. 마무리 · 컴퓨터 종료

- **창 끝 알림:** 창 1 `[창 1 끝]` 01:32(`a2f25fabb`, 남은 프로세스 없음), 창 2 `[창 2 끝]` 02:4x(`2c69a3e1d` · `49b45c454`, 남은 프로세스 없음). 두 SHA를 origin에서 확인했다(02:42).
- **WSL 확인(02:43):** Gazebo · ros2 · Nav2 · colcon · pytest · 판 사슬 · Codex 프로세스 없음. 칸 1 잠금 둘(`.heavy_run.lock` · `.a3gs_gz.lock`)과 칸 2 잠금(`.heavy_run.lock2`) 모두 빔. 메모리 15 GB 빔.
- **창 3 worktree:** 이번에 쓴 11개(`latgz-1213` · `report-w3-1213` · `smacreal-1213` · `tbkit-1213` · `realwheel-1213` · `goalrelax-1213` · `lattice-1213` · `nav1214b` · `mondaynav-1214` · `report-w3-1212` · `relmerge-wheel`) 모두 바뀐 파일 0, origin보다 앞선 커밋 0(`relmerge-wheel`은 upstream 없는 로컬 합치기 브랜치, 끝 `d7c59eb6e`가 `release/demo-1214b` 안에 있음).
- **다른 pane:** 창 1 · 창 2 Claude 세션은 쉬는 중(idle). mechdog 작업 공간의 wP:p1("성과공유회 우수 팀 발표 가이드라인" Claude 세션)은 입력 대기, wP:p2는 빈 PowerShell 프롬프트. 건드리지 않았다.
- **D 다시 판정(02:41):** 고친 도구로 낸 `judge/` 네 파일이 원문과 같음(7절).
- **종료:** 사용자 12-14 00:47 지시("다른 pane 확인하고 종료")대로 이 커밋을 push한 뒤 창 3이 `wsl --shutdown`, `shutdown /s /t 60`을 친다. 원자료(bag 등)는 WSL `~/gz_runs/`에 남는다(지우지 않음).
