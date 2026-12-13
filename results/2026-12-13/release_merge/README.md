# release/demo-1214b 합치기 기록 (사용자 12-13 18:30 지시 A, 창 2)

- 규칙(사용자): 각 브랜치 README 맨 위에 합격 판정과 끝 커밋이 적히면(또는 사용자가 넘기면) 합친다. 합격하지 않은 것은 넣지 않는다. 불합격은 기록하고 다음 일은 계속한다. 멈추는 것은 같은 도구 · 안전 실패가 두 번일 때뿐이다.
- 합칠 때마다: R0 프로필 · R1 빌드 · R2 관련 시험 묶음(`scripts/merge_check.sh`), 끝 커밋은 월요일 README(`docs/monday-readme-1214`의 `docs/monday_1214/README.md` 맨 위)에 적는다.
  - R1: release 사본 전체 `colcon build`(작업자 2, `-j2`, nice 10) 끝 코드 0 · 실패 패키지 0.
  - R0: 키트 `r0_profile.sh`(`test/release-demo-1214b-kit` `results/2026-12-12/release_demo_1214/scripts`): `test_robots.sh` · `test_fleet.sh` 실패 0 · 건너뜀 0, `demo_1214.conf` 사본의 바뀐 키가 정해진 것뿐.
  - R2: 바뀐 곳에 닿는 pytest 묶음과 C++ gtest만(합칠 때마다 아래에 적음). 전체 시험(키트 R2)은 아니다.
- 순서: 시작 release 끝 `91efe5603`(12-13 18:07).

## 1. 창 3 TB 키트 `feat/tb-real-kit-1213` `e955a73a6` — 불합격(R2), 넣지 않음

- 넣을 것(창 3, 18:4x): 키트 커밋 둘(`319574cdf` · `3b5699ebb`) + TB 고침 네 커밋의 cherry-pick(`f8c55a1c3` · `00934d2d4` · `fca062312` · `e955a73a6`, `pode_turn_band`는 `fix/turn-band-nearest-1213` `482dd1262`와 바이트까지 같음). 키트 바탕은 `7c9fd2652`(release 조상).
- 합치기 커밋(시험용, release 아님): `merge/release-1214b-1830` `517eaf219`(= `91efe5603` + `e955a73a6` merge), 그 위 `f9718de37`(이 스크립트). cherry-pick 여섯으로 만든 트리와 바이트까지 같다. `demo_1214.conf`의 `NAV_CTL=a3g` 그대로.
- 확인(18:31 ~ 18:48, `~/gg_build/r1214/merge_tb/summary.txt`):
  - R1 PASS: 26 패키지(`pode_turn_band` 포함), 2분 50초.
  - R0 PASS: `test_robots.sh` · `test_fleet.sh` 실패 0, 프로필 사본 PASS.
  - R2 FAIL: `pode_nav_config` 201 통과, `pode_turn_band` gtest 26/26, **`tools/test` 717 통과 · 4 실패**(`test_real_pode_rl.py`: `test_deploy_rl_lines_are_behind_with_rl`, `test_deploy_default_touches_no_rl[extra0 · 1 · 2]`).
  - 실패 까닭: 키트가 `tools/real_pode/deploy.sh`에 `pode/pode_turn_band`를 배포 목록에 더하고 빌드 안내 줄 `colcon build --packages-select pode_turn_band`(86행)를 넣었다. RL 시험은 `--packages-select`가 든 줄을 모두 RL 줄로 보고(WITH_RL 블록 밖이면 실패), 기본 배포 호출을 옛 패키지 목록(`OLD_PACKAGES`)과 견준다. 바뀌기 전 release `91efe5603`에서는 같은 파일 92개가 모두 통과했다(WSL 따로 clone, 18:5x).
  - 창 3 자체 확인(키트 `e955a73a6`, WSL 따로 clone): pytest(nav_choice · test_real_pode · test_bag_record) 365 통과 · 21 건너뜀, `test_robots.sh` 실패 0, `controller_server` 단독 configure inactive(TurnBandShim 20 ~ 75°, shape 2.00). `test_real_pode_rl.py`는 돌지 않았다.
- 판정: 사용자 조건("키트 시험이 통과하면 넣는다")을 채우지 못해 넣지 않았다. 창 3에 시험 고침을 부탁했다(키트 브랜치에서). 고쳐 오면 다시 합치고 같은 확인을 돈다.

## 2. 창 2 Gazebo goal controller 인자 `feat/gz-goal-controller-rel-1213` — 합격, 넣음

- 왜: 사용자 지시 C "운반 로봇 Nav2 goal을 A3g로 거는 방법을 찾아 건다". release의 여러 로봇 Gazebo launch(`gz.launch.py`)에는 그 길이 없었다(`launch_parts.pode()`가 `nav2.launch.py`의 `goal_controller`를 넘기지 않고, `nav_overrides`는 controller plugin을 막는다).
- 바꾼 것(시뮬 파일만, `sim/fleet_gz_sim`): launch 인자 `goal_controller`(기본 비움 = 지금과 같음). 블록 이름을 주면 `cleaners`에 없는 로봇에게만 `pode_nav_config/params/nav_ctl_blocks.yaml`의 그 블록을 Nav2 params에 더하고(`controller_plugins` 끝에 이름, `vx_max`만 속도 상한), `nav2.launch.py`의 `goal_controller`로 BT 기본 controller를 바꾼다. 실물 키트 `NAV_CTL=a3g`(`make_params.py --nav-ctl` + `real_pode.launch.py goal_controller`)와 같은 길이다. 오타면 Gazebo를 띄우기 전에 멈춘다.
- 커밋: `b3e886a8d`(시험 먼저) · `7e261fdd7`(코드), `91efe5603` 위. 원래 에이전트 브랜치 `feat/gz-goal-controller-1213`(`f9718de37` 위)에서 cherry-pick.
- 시험: 새 시험 7개(고치기 전 7 실패 · 고친 뒤 통과), `fleet_gz_sim` 전체 752 통과(에이전트, `f9718de37` 바탕).
- 확인(18:50 ~ 18:57, `~/gg_build/r1214/merge_gzgoal/summary.txt`, 커밋 `7e261fdd7`): R1 PASS(25 패키지, 3분 56초), R0 PASS, R2 `fleet_gz_sim` 752 통과 → `merge_check gzgoal ... R1 PASS R0 PASS R2 PASS`.
- Codex(1회, `91efe5603..7e261fdd7`): [확정] 셋.
  - 중복 이름 시험이 중복 검사에 닿지 않음(`FollowPathMPPI`는 블록 이름이 아니라 앞 검사에서 멈춤), 빈 인자 시험이 고치기 전 결과와 견주지 않음 → 시험을 고쳤다(`28b38915d`). 확인: WSL 따로 clone에서 새 시험 9개 통과, 중복 검사 줄을 지운 코드에서는 새 시험이 실패한다(분기에 닿음).
  - 시뮬은 실물 목록에 없는 `FollowPathMPPI`를 controller 목록에 저절로 더한다(이번 변경 전부터, `auto_mppi`). A3g 블록과 BT 기본 controller는 실물과 같고, 더해진 MPPI는 행동 트리가 고르지 않으면 쓰이지 않는다 → 고치지 않음(기록).
- 남은 것: Gazebo에서 A3g 사슬(RotationShim → TimingShim → DelayCompShim → MPPI)을 끝까지 돌려 보지는 않았다. 마지막 H4 판이 판 중에 `controller_server`의 `controller_plugins`와 `bt_navigator`의 트리 사본(`default_controller`)을 읽어 운반 로봇만 A3g인지 확인한다(`results/2026-12-13/final_h4`, 브랜치 `test/final-h4-1213`).
- release: `91efe5603` → 이 브랜치 끝(fast-forward).

## 3. 창 3 실물 폭 바퀴(시뮬 파일) — 합격, 넣음

- 넣을 것: 창 3 커밋 `7af9af742` · `0baa380b1`(Gazebo 바퀴 충돌 모양 `wheel_shape:=real`, 바퀴 포함 폭 0.112 m = 실물). 시뮬 파일만 바뀐다(로봇 · 관제 코드 그대로).
- 창 3 Gazebo 확인(사용자 지시 B2, `results/2026-12-13/real_wheel/README.md`, main `033e9ce71`): one_pode real 2판 · disc 2판, 모두 유효(RTF 0.981 ~ 1.000). 기준 1(판 중 robot_description의 바퀴 모양이 real) 통과, 기준 2(직진 · 원호 · 느린 회전 · 빠른 회전의 참 자세 · odom 오차 · 최고 속도가 disc와 허용 안에서 같음) 통과 → 합격.
- 합치기: `merge/release-1214b-wheel`에 cherry-pick `54207091b` · `d7c59eb6e`(`baf712580` 위). 시뮬 바퀴 파일은 main `600317d06`과 바이트까지 같다.
- 확인(18:59 ~ 19:05, `~/gg_build/r1214/merge_wheel/summary.txt`): R1 PASS(25 패키지, 4분 16초), R0 PASS, R2 `fleet_gz_sim` 764 통과 → `merge_check wheel d7c59eb6e R1 PASS R0 PASS R2 PASS`.
- release: `baf712580` → `d7c59eb6e`(fast-forward).

## 4. 창 3 TB 키트 다시(`feat/tb-real-kit-1213` `6643bdac0`) — 합격, 넣음

- 1절 불합격 뒤 창 3이 키트 브랜치에서 시험을 고쳤다: `85331f2cf`(RL 배포 시험이 TB 키트 패키지를 앎), `6643bdac0`(Codex 지적으로 예외를 좁힘). 창 3 확인: `85331f2cf`에서 `tools/test` 669 통과 · 40 건너뜀 · 실패 0, `6643bdac0`에서 RL 시험 파일 99 통과, Codex 결함 없음.
- **느슨해진 곳(이름을 밝힘):** `test_real_pode_rl.py`는 `--packages-select`가 든 배포 줄을 모두 RL 줄로 보고 WITH_RL 블록 밖이면 실패시켰다. 이제 `--packages-select pode_turn_band` 바로 뒤가 `--`로 시작하는 옵션이거나 줄 끝인 빌드 줄(정규식 `TB_BUILD_LINE`)은 RL 줄로 보지 않는다. 그런 줄도 WITH_RL 블록 밖이어야 하고 `pode_rl_controller`가 없어야 한다(시험이 확인). `--packages-select pode_turn_band other_package`나 `pode_turn_band_x`는 여전히 RL 줄로 본다(시험 7개). **예외가 기록보다 넓은 점(Codex 12-13):** 옵션 뒤는 보지 않으므로 `--packages-select pode_turn_band --packages-select other_package` 같은 줄도 예외가 된다. 지금 `deploy.sh`에서 `pode_turn_band`를 고르는 줄은 86행 안내 줄 하나뿐이라(`--parallel-workers 1 --cmake-args ...`) 지금 배포에는 닿지 않는다. 좁히는 일은 시험 주인인 창 3에 넘겼다(release 시험 코드는 그대로). 까닭: TB 키트가 배포 목록에 `pode/pode_turn_band`를 더하고 그 패키지만 따로 빌드하는 안내 줄을 넣었다(RL과 관계없는 줄). 기본 배포 호출을 견주는 옛 패키지 목록에도 `pode_turn_band`가 더해졌다.
- 합치기: `merge/release-1214b-tb2` `7911073e2` = `d7c59eb6e` + `6643bdac0` `--no-ff` merge(바뀐 파일 19개, `transport_cleaner/README.md`는 자동 merge). `demo_1214.conf`의 `NAV_CTL=a3g` 그대로(월요일 기본 A3g, TB는 2b 비교 칸에서 `NAV_CTL=tb`).
- 확인(`~/gg_build/r1214/merge_tb2/summary.txt`, 커밋 `7911073e2`):
  - R1 PASS(19:12, 26 패키지 `pode_turn_band` 포함, 5분 31초), R0 PASS(19:14).
  - R2: 첫 실행은 `tools/test` 도중 사용자 일시정지(19:19, 프로세스를 얼림)로 멈췄고, 재개(23:1x) 때는 pytest 90분 제한을 넘겨 끄고 **R2만 같은 빌드에서 다시 돌렸다**(nice 19, 빌드 트리 HEAD와 `install/.built_head`가 `7911073e2`인지 확인한 뒤, 스크립트 `scripts/r2_only.sh`). `tools/test` 728 통과 · 1 건너뜀(1절 `e955a73a6` 확인에도 같은 1 건너뜀, TB 합치기는 건너뜀 표시를 더하지 않음), `pode_nav_config` 201 통과, `pode_turn_band` gtest 26/26 → `merge_check tb2 7911073e2 R1 PASS R0 PASS R2 PASS (R2 rerun)`.
- release: `d7c59eb6e` → `7911073e2`(fast-forward).

## 5. 창 1 `clean_avoid` 기본 띠(A3) — 불합격, 넣지 않음

- 창 1 A3 묶음(`~/gz_runs/cs1213`, 빌드 `a50a9b443`, 바퀴 real): s1b 1 · s1b 2 · s2 2 · s3 1 합격, **s2 1 불합격**(`s2_1/judge.json`: `a_contact_0` false, `solid_min_gap` 0.0 = 청소 로봇이 벽에 닿음. 창 1 설명: 가장자리 바퀴 동쪽 끝에서 동쪽 벽 밖 0.7 mm. 카트와 사이 0.099 m). H4 1판은 사용자 일시정지(20:37)로 도중에 껐다.
- 판정: 사용자 조건("A3 합격 시")을 채우지 못해 넣지 않는다. 월요일 `clean_avoid`는 꺼짐(지금 release 기본), 운영 규칙 "청소 줄 위에도 물건을 두지 않는다"를 그대로 둔다. 마지막 H4는 `FH4_CLEAN_AVOID=off`로 돈다. **(12-13 23:45 사용자 결정으로 이 절 전체가 7절로 바뀌었다: `clean_avoid` 켬, 마지막 H4는 `FH4_CLEAN_AVOID=on`.)**

## 6. 합치기 확인 스크립트 고침(Codex 12-13)

- `scripts/merge_check.sh` · `scripts/r2_only.sh`는 `PY`와 `GT`가 둘 다 비면(공백만 든 경우 포함) 시험 없이 R2 PASS를 적을 수 있었다. 이제 두 목록의 시험 항목이 하나도 없으면 아무것도 하지 않고 끝 코드 1로 거절한다. 지금까지의 확인(gzgoal · wheel · tb2)은 summary 첫 줄에 시험 목록이 적혀 있어 빈 목록으로 돈 것이 아니다.

## 7. 창 1 `clean_avoid` 기본 띠 — 사용자 결정(12-13 23:45)으로 넣음

- 사용자 12-13 23:45: "clean_avoid(기본 띠)는 월요일에 켠다(사용자 결정). A3 불합격은 가장자리 바퀴 동쪽 끝 벽 문제 때문이고, clean_avoid 항목은 5판 모두 합격이었다. feat/clean-avoid-only-1213의 clean_avoid 기능만 release/demo-1214b에 넣고(소리 없는 멈춤 (가)는 뺀다) demo_1214.conf에서 켠다." 가장자리 바퀴는 "창 1 고침이 판에서 합격하기 전까지 CLEAN_EDGE_EVERY=0". 그래서 5절의 "넣지 않음"과 "마지막 H4는 `FH4_CLEAN_AVOID=off`"는 이 절로 바뀐다: 마지막 H4는 `FH4_CLEAN_AVOID=on`으로 돈다(판정기가 판의 사본에서 읽은 `clean_avoid` True와 대조한다).
- 코드(cherry-pick -x): `5e9dc1dbe`(원본 `4a90b4b4e` 기능, 관제 스위치 `clean_avoid` 기본 false) · `d61f8a5ee`(원본 `f47c62b61`, 꺼져 있을 때 청소 계획을 release와 같게) · `9fb3e260d`(원본 `f21c6daad`, 시뮬 시험). `feat/clean-avoid-only-1213`에서 `6cfd95b08` 뒤에 제품 코드와 그 시뮬 시험(`pc/` · `sim/` · `tools/` 아래)을 바꾼 커밋은 이 셋뿐이다. 그 밖의 커밋은 `results/2026-12-13/clean_avoid/` 아래 판 도구(판정기 · 실행 스크립트, 예: `7b90bfe99` · `6fe4b52f6`)와 판 기록이라 release에 넣지 않았다(시험 키트). 소리 없는 멈춤 (가)는 그 브랜치에 들어 있지 않다.
- 키트: `7d2e373fc`(시험 먼저: 고치기 전 66 통과 · 7 실패) · `983a0d9c5`(`CLEAN_AVOID` 프로필 키: `true|false`만 받고, 원본에 `clean_avoid` 줄이 없으면 거절, 환경 값이 프로필보다 앞섬) · `4dd5aec36`(Codex 고침: 원본이 true일 때 `CLEAN_AVOID=false`가 실제로 끄는지, 주석이 남는지 시험. 끄는 대안은 빈 값이 아니라 `false`). `demo_1214.conf`: `CLEAN_AVOID=true`, `CLEAN_EDGE_EVERY=0`, `CLEAN_CORNER_R=0`(가장자리 바퀴가 꺼져 있으면 키트가 원호 0만 받는다. 되돌릴 때 1 · 0.12). 키트 `test_fleet.sh` 76 통과 · 실패 0(WSL clone).
- R0 키트(`test/release-demo-1214b-kit` `7e93b1d53` · `d7f806eff`): 기대값 `dock_front` false · `clean_edge_every` 0 · `clean_edge_corner_radius_m` 0 · `clean_max_laps` 1 · `dock_exit_replan` true · `clean_avoid` true. `r0_profile.sh`가 셸의 `DOCK_EXIT_REPLAN` · `CLEAN_AVOID` · `CLEANER_PLAN_KEEP`도 지우고 읽는다(Codex: 셸 값이 남으면 거짓 합격 · 거짓 불합격). **느슨해진 잣대:** "원본과 실제로 달라야 하는 키"에서 `clean_edge_every` · `clean_edge_corner_radius_m`을 뺐다(이제 원본 기본값 0과 같기 때문. 값이 0인지는 그대로 본다). 남은 셋(`dock_front` · `dock_exit_replan` · `clean_avoid`)은 하나씩 빠져도 시험이 잡는다(`tests/test_judges.py` 35 통과).
- 확인 `merge_check.sh 4dd5aec36 ca`(`~/gg_build/r1214/merge_ca/summary.txt`, 셸에 `CLEAN_AVOID=false` · `DOCK_EXIT_REPLAN=false`를 둔 채 돌려 R0의 지우기도 확인):
  - R1 PASS(23:51, 26 패키지, 3분 17초), R0 PASS(23:53, 사본 차이 `dock_front` · `dock_exit_replan` · `clean_max_laps` · `clean_avoid` 넷, 키트 시험 둘 끝 코드 0).
  - R2(바뀐 곳: `fleet_core` · `fleet_manager` 코드, `fake_robots` 시험, 키트): `fleet_core` 전체 2489 통과 · 5 xfailed(00:00), `fleet_manager` 전체 434 통과(00:16), `fake_robots` `test_world_clean_avoid.py` 3 통과(00:17). 키트 시험은 R0가 돈다. C++ 변경이 없어 gtest는 없다.
  - `cleaning.py`가 바뀌므로 `fake_robots` 세계 시험 전체도 같은 빌드에서 R2로 더 돌렸다(`scripts/r2_only.sh`, nice 19): 1355 통과 · 1 건너뜀 · 30 xfailed(00:38, 20분 19초). 건너뛴 하나는 로그(`-q`)에 이름이 없어 어느 시험인지 확인하지 못했다(이 묶음의 건너뛰기는 배치에 해당 없는 상황 · 소스 트리 전용 도구 · 도메인 조건 셋뿐이다).
- release: `6cfd95b08` → `4dd5aec36`(fast-forward) → 이 기록 커밋. **월요일 코드 커밋은 `4dd5aec36`.**
- Codex: 키트 범위 [확정] 3건(false 시험이 이미 false인 원본을 씀 · 주석 보존 시험 없음 · "비움(끔)" 문구) → `4dd5aec36`로 고침, 재검토 결함 없음. R0 범위 [확정] 3건(셸 값 · 한꺼번에 바꾼 시험 · README 두 기준) → `d7f806eff`로 고침, 재검토 결함 없음.
