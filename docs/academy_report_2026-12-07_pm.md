# [학원 1207 오후] 작업 결과 (2026-12-07 17:00 ~ 22:00, 학원 PC)

지시서: 학원 PC `~/ros2camp/briefs/academy_1207_pm.md`(A절 = 사용자 지시 원문). 이 세션은 로봇에 ssh · 배포 · 명령을 하지 않았다. 팀 저장소, Drive, Jira는 건드리지 않았다.

## 0. 안전

- 실물 도메인: `tools/real_pode/net.sh:9` `export ROS_DOMAIN_ID=6`(main `97d5d189`). 디스커버리 서버 `192.168.0.252:11811`.
- 시뮬 환경 `~/ros2camp/academy_1207_pm/simenv.sh <도메인>`: 도메인 덮어쓰기, `ROS_DISCOVERY_SERVER` · `ROS_SUPER_CLIENT` · `FASTRTPS_DEFAULT_PROFILES_FILE` unset, `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` + `ROS_LOCALHOST_ONLY=1`, 판마다 고유 `GZ_PARTITION`, 6 · 81 · 84 금지.
- 도메인: Gazebo 71, 헤드리스 72, ① ROS 시험 73, G10 · G9 · G9b 비 Gazebo 시험 74 · 75 · 76. fleet_manager 묶음(스스로 50 ~ 59)은 한 갈래만 돌렸다.
- 판마다 `precheck.sh`(그 판 환경의 `ros2 topic list --no-daemon`에 `/pode1~3` 없음)를 남겼다. 실물 토픽이 보인 판은 없다. 한 번 rc 1이 났는데, 같은 도메인 73에서 돌던 내 pode_fsm ROS 시험이 띄운 `/pode1`이었다(① README).
- Gazebo는 차례 파일 + `flock`으로 한 번에 하나만 돌렸다: G10(17:3x) → G9(18:05 ~ 19:5x) → G9b(19:51 ~ 21:32) → 2단계(21:35 ~ 21:39) → G10 2회차(21:42 ~). 다른 세션(eve1207, 도메인 61)의 Gazebo가 같은 때 돌았지만 판 RTF는 모두 0.9 이상이었다.
- 렌더링: RTX 2060, 드라이버 580.196.07, 소프트웨어 렌더링 변수 없음, 화면 없이(headless). RTF 0.97 ~ 1.00(무효 판 0).
- `gz_queue.sh`(집 PC용) GALLIUM_DRIVER 빠짐 고침: `docs/home-weekend-2026-12-06` `c5856425` → Codex 지적 반영 `a0d8c674`(WSL이면 `d3d12` 고정, `LIBGL_ALWAYS_SOFTWARE` 지움, 렌더링 변수를 판 로그에). 이 PC에서는 돌리지 않았다.

## 1. 청소 · 사람 앞 고침 판(Gazebo)

| 항목 | 브랜치 · 끝 커밋 | 판정 | 결과 폴더 |
|---|---|---|---|
| G10 사람 앞 상한 | `feat/people-stop-v3-2026-12-06` `620680b1` | 상한 칸 **합격**(1회차 `24d6329d`: 끝 − 선 때 9.87 ~ 9.91 s, 2회차 `f5ce2020`: 9.91 ~ 10.00 s; 12-06은 27.5 ~ 28.4 s) | `results/2026-12-07/people_stop_v3_cap_rerun/` |
| G9 청소 정적 장애물 | `feat/cleaner-static-v3-2026-12-06` `f7edc2fc` | **불합격**(합 3 · 불 7, V1 · V2 회귀) | `results/2026-12-07/cleaner_static_v3_rerun/` |
| G9b 청소 비키기 줄 나누기 | `exp/cleaner-yield-v2-strand-gz-2026-12-07` `681b6a04` | **종합 불합격**(p3park 합격 124.0 mm ≥ 106.3 mm, fleet8 접촉 1 · 0.0 mm < 59.2 mm) | `results/2026-12-07/cleaner_yield_v2_rerun/` |

- G10: 권고 A대로 오류 코드만으로 가르지 않는다. 사람 앞 상한 표지 토픽 `people_wait_cap`과 BT 조건 `PeopleWaitCapped`를 두고, FollowPath 코드가 `PATIENCE_EXCEEDED`이고 표지가 있을 때만 복구 없이 끝낸다. 표지가 0.3 s 안에 없으면 지금처럼 복구한다. 계획 실패(`compute_path_error_code` ≠ 0)는 지금처럼 복구한다. 상한 · 사람 앞 멈춤이 꺼지면 트리와 파라미터가 바이트 그대로 같다(시험). 켬 칸은 다시 돌지 않았다: G10 종합은 12-06 켬 칸 판정(G0을 판정 장면만으로 읽을 때 합격)에 기댄다.
- G9: 이동 길 몸 틈 검사에서 시작점 모서리 곡선을 예외로 두면 V3이 닿고, 빼면 V1 · V2 다시 시도가 막힌다. "이미 몸 틈 안" 허용이 V7 상자 쪽 길을 연다. 고침 · 검토 3회로 멈췄다. V8b 판정 도구는 지시대로 `CLEAN_NO_PROGRESS`도 읽게 판 전 커밋(`19accb90`).
- G9b: 둘레 0.28 m가 p3park 몸 틈은 되찾았지만, fleet8에서 `CLEAN_HOME`(비킬 자리 없음)이 6번 나고 집으로 가던 청소 로봇 옆에서 pode2가 돌다 닿았다. 줄 0이 잘려 참 덮음이 떨어졌다(판 전 PLAN에 적은 위험).

## 2. 구역 놓기 결함 고침 ①

- 브랜치 `fix/zone-release-node-2026-12-07`, 끝 **`ab591b4f`**(바탕 main `97d5d189`). 고침 `pc/fleet_core/fleet_core/traffic/zone/progress.py:121`: node 갈래에 `not self._leaving(m)`(`route.done < route.granted`면 떠나는 중 → 보고 위치로 잼). 지도 검사 경고 `fleet_map/checks.py` `zone_side_warnings`(동작 변경 없음): d2 8곳, v7 2곳(O_IN → O · EXPRESS 0.065 m, W_X → O_X · HALL 0.075 m).
- 판 전 기준(`adca9ba8`) 셋 통과:
  - 전체 시험: 첫 판 fleet_manager `operator_recovery` 1 실패(`ORDER_REQUEUED` 1, 기대 2, 부하 큰 판 330 s), 묶음 다시 361 passed, `operator_recovery` 고침 13/13 · main 3/3. 원인은 밝히지 못했다(그 사건은 로봇 치움 · 격리 때 주문이 묶여 있으면 나므로 조작 시점에 민감).
  - `shared_lane_failure`: main+고침 10/10, 2단계+고침 10/10, 위반 0/20.
  - 헤드리스 80판: 주문 80/80, 멈춤 0, 주문 완료 221.8 → 221.6 s(−0.08 %). ETA MAE는 판 도구가 남기지 않아 내지 못했다.
  - Codex 검토 1회: 코드 결함 없음(기록 지적 둘은 README에 반영).
- **main fast-forward는 하지 못했다.** 자동 모드 분류기가 `git push origin HEAD:main`을 막았다. 사용자가 할 명령: `git -C ~/ros2camp/podedrive_ws/src/roscamp-pode-drive push origin ab591b4f:main`(origin/main `97d5d189`에서 fast-forward). `ab591b4f`에는 STATUS 한 줄(“main에 fast-forward”)이 이미 들어 있다.

## 3. 2단계 재판정

- `merge/main-2026-12-07-1.5` 끝 **`810db0fc`**(push함, main 아님): `92741db4` + `ab591b4f` 머지 `ebf7ca27`. 충돌 1건(`pc/fleet_core/test/test_fleet_map.py` 끝, 양쪽 시험 살림).
- 전체 시험 실패 0(fleet_core 2191, fleet_manager 389 + `shared_lane_failure` 포함, pode_fsm 747 + ROS 90, nav_config 188, fleet_gz_sim 699, fake_robots 1265 + ROS 213, tools 545, fpcr 21, test_robots.sh 67).
- Gazebo 1판 합격(RTF 1.0): 3대 IDLE, `START_POSE_SUSPECT` 0, 출고 8/8, 접촉 0, 230.4 s. 기록은 그 브랜치 `docs/merge_2026-12-07.md` 8.9절.
- Codex 검토: 병합 결함 없음. 지적 하나(RTF 0.9 미만 판을 같은 실패로 세지 않는 규칙이 느슨함)는 사용자 지시 규칙이고 이번 판 RTF 1.0이라 그대로 둠.

## 4. 실행서

- `docs/real-week-runbook-2026-12-07` 끝 **`b194fb0e`**: 배포 main을 `ab591b4f`로(2절 · 3.1 · 5.x의 `rw-main`, `SOURCE_COMMIT`, `kit_check.sh` 기대값), 로봇 빌드 줄에 `source /opt/ros/jazzy/setup.bash &&`, `rw-main`이 이미 있으면 깨끗할 때만 옮기는 줄, 배포 묶음 앞에 `rw-main` HEAD = `ab591b4f` 확인(Codex 문서 검토 반영).

## 5. 느슨하게 한 것(이름과 까닭)

- G9 V8b 판정 항목 `no_progress_within_5s`가 `CLEAN_NO_PROGRESS` 알림도 인정(사용자 지시, 판 전 커밋).
- G9b 기존 시험 셋: 둘레 0.18 → 0.28 m로 줄 0도 나뉘게 되어 `splits` 전체 비교를 마지막 항목 비교로, 나눔 사건 수를 줄 12만 거르게 바꿈. 뒤 조각 시험의 줄 끝 1.10 → 1.25.
- G10: 표지를 기다리는 시간 50 ms → 0.3 s(늦으면 복구하는 안전한 쪽). 상한을 켰을 때 `failure_tolerance`가 낸 `PATIENCE_EXCEEDED`는 문마다 최대 0.3 s 늦게 복구된다.

## 6. 남은 지적 · 사용자가 정할 것

1. main fast-forward(위 2절 명령).
2. G10: G0 읽기(판정 장면만 / `p_loop`까지), 켬 칸 다시 돌기 여부, 정규식 지적(P2, 우리 트리 셋은 시험으로 자리 확인), pode_fsm 경로(상한 뒤 BLOCKED) 미확인. **Codex 3회차에서 확정 결함 하나가 남았다**: 계획 요청이 응답 시간 초과로 끝나면 `compute_path_error_code`가 이전 성공 값 0으로 남아(Nav2 `bt_action_node.hpp:226-233`), 상한 표지가 참이면 바깥 문이 계획 복구를 건너뛸 수 있다(드문 경로, 상한 기본 꺼짐). 고침 · 검토 3회를 채워 고치지 않았다. G10 README 9절.
3. G9: 모서리 곡선 예외와 "이미 몸 틈 안" 규칙을 함께 맞출 방법, Codex 3회차 확정 지적(`_way_gap` 마지막 곡선 구간 빠짐, `cleaning.py:1660` 부근) 미확인.
4. G9b: 넓힌 둘레가 비킬 자리 길 찾기를 막는지 코드 확인, fleet8_baseline_5 `lap_start` 없음.
5. 구역 놓기: d2 · v7 지도 구역 목록 고침(②)과 v7 두 곳 실물 확인.
6. 2단계를 main에 넣을지(밤에 사용자가 정함).
