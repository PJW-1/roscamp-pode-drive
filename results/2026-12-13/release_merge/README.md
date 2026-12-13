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
- 남은 것: Gazebo에서 A3g 사슬(RotationShim → TimingShim → DelayCompShim → MPPI)을 끝까지 돌려 보지는 않았다. 마지막 H4 판이 판 중에 `controller_server`의 `controller_plugins`와 `bt_navigator`의 트리 사본(`default_controller`)을 읽어 운반 로봇만 A3g인지 확인한다(`results/2026-12-13/final_h4`, 키트 브랜치).
- release: `91efe5603` → 이 브랜치 끝(fast-forward).
