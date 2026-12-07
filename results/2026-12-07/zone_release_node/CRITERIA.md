# 구역 놓기 node 갈래 고침: 확인 기준 (판 전)

브랜치 `fix/zone-release-node-2026-12-07`(바탕 main `97d5d189`). 고침 커밋 `2d0b2f3c`(시험 먼저 `99231cec` · `838e123d`), 지도 경고 `b52983ac`.
이 문서는 판을 돌리기 전에 커밋한다. 결과를 본 뒤 기준 · 판정 도구를 바꾸지 않는다.

## 환경

- 학원 PC(Linux), `nice -n 19`. ROS를 쓰는 것은 `source /opt/ros/jazzy/setup.bash; source /home/ane/ros2camp/academy_1207_pm/simenv.sh 73`(헤드리스는 72), 묶음마다 앞에 `precheck.sh <도메인>` 출력을 로그에 남기고 rc != 0이면 멈춘다.
- fleet_manager 묶음은 안에서 도메인 50 ~ 59를 잡는다. 그런 묶음 둘을 동시에 돌리지 않는다.
- 빌드: `/home/ane/ros2camp/academy_1207_pm/ws_zone1/`(고침), `/home/ane/ros2camp/academy_1207_pm/ws_zone1_s2/`(2단계+고침).

## (a) 전체 시험 통과

`docs/merge_2026-12-07.md` 3절과 같은 묶음: colcon build(20 패키지), `pc/fleet_core`, `pc/fleet_manager`, `pode/pode_fsm`(한 번에 + `test_ros_*` 파일마다 따로), `pode/pode_nav_config`, `sim/fleet_gz_sim`, `sim/fake_robots`(ROS 밖 + ROS 파일 따로), `tools/test`, `tools/fpcr_bench`(따로), `tools/real_pode/transport_cleaner/test_robots.sh`.
합격: 모든 묶음 실패 0. 건너뜀 · xfail 수는 3절 값과 다르면 까닭을 적는다(fleet_core는 xfail이 7 → 5로 준다: 늦은 보고 xfail 2개를 실패 시험으로 바꿈).
실패가 나면 원인을 적는다. 같은 실패가 두 번이면 멈춘다.

## (b) shared_lane_failure 20판

- 명령(판마다): `python3 -m pytest -q "pc/fleet_manager/test/test_scenario_integration.py::test_scenario_finishes_and_matches_the_contract[shared_lane_failure]"` (그 빌드를 source 한 셸).
- main+고침(이 브랜치) 10판, 2단계+고침(로컬 `tmp/s2-plus-zone-fix-1207` = `origin/merge/main-2026-12-07-1.5` `92741db4` 위에 고침 커밋 cherry-pick, push 안 함) 10판. 판마다 rc와 위반 수(`safety.json` early · near, 실패 메시지의 `released from`)를 적는다.
- 합격: 20판 모두 통과, 위반 0/20.

## (c) 헤드리스 80판

- 판 도구 · 기준은 `results/2026-12-07/merge_main/headless/CRITERIA.md`(`34768f37`) 그대로: `results/2026-12-05/eta_plan_wait/run_compare.py`(고치지 않음), 조건 `default` · `no_cleaner` · `d2_default` · `d2_no_cleaner` × seed 1 ~ 20, `--set` 없음, `--jobs 2`.
- 같은 판 코드로 둘을 잰다: main `97d5d189`과 고침(이 브랜치 고침 커밋 뒤). 각 커밋을 `git archive`로 따로 풀어 `--root`로 준다(작업 폴더 대신 풀어 둔 사본, 파일은 같다).
- 합격(고침 쪽, 모두):
  1. 주문 끝 80/80(900 s 넘김 0).
  2. 멈춤(90 s 사건 없음) 0판.
  3. 실패 사건 0(`ROBOT_ISOLATED` · `GOAL_FAILED` · `DOCK_FAILED` · `RETREAT_FAILED` · `ROBOT_TIMEOUT` · `DEADLOCK_SEEN` 합).
  4. 불변식 위반은 main에도 있는 `d2_default` seed 4 한 건(`I5_STANDING pode1`)뿐이거나 없음. 다른 판에 하나라도 있으면 불합격.
  5. 기다림 시간 변화는 작아야 한다. 판 도구가 남기는 기다림 값은 주문 완료 시간(`orders_end`)과 대기 자리 기다림(`spot_waited_s`, `queue_spot_wait` 끔이라 0)뿐이므로 `orders_end`로 잰다. 수치 한계(판 전): 같은 seed끼리 짝지은 고침 − main 차이의 평균이 조건마다 +3 % 이하, 80판 전체 +2 % 이하. 줄어드는 쪽은 한계 없음. `spot_waited_s` 합은 0으로 같아야 한다.
- 적기만: ETA MAE, 관제 사건 SHA-1이 main과 같은 판 수.
