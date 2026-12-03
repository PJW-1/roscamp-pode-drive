# fpcr_bench: 명령 유실(H1 · H2) Nav2만 띄운 재현 판

기준: `docs/followpath_cancel_race_criteria_2026-12-03.md` 2절. Gazebo · 로봇 · 네트워크를 쓰지 않는다.

## 띄우는 것 (`bench.launch.py`, 이름공간 `pode3`)

- Nav2: map_server, controller_server, planner_server, behavior_server, bt_navigator, lifecycle_manager 둘.
  실물처럼 `component_container_isolated` 한 프로세스. 로그 수준 info.
  - 파라미터는 `make_params.py`가 만든다: 로봇 `nav2_params.yaml` + 회피 파일 `FollowPathGoal`
    (nav2.launch.py와 같은 합치기), 두 costmap은 정적 층 하나. 지도는 6 m × 6 m 빈 칸(2.5 cm).
  - navigate_to_pose 트리는 기본 트리(길 유지 노드 없이). 이 판은 follow_path만 쓴다.
- `kinematic.py`: `cmd_vel`을 적분해 `odom`과 TF(map → odom 고정, odom → base_footprint)를 낸다.
  `bench_reset`(Trigger)으로 (0, 0, 0)으로 되돌린다.
- `pode_fsm`: 기본 파라미터 + `through_controller_id:=FollowPathThrough`(pode_fsm.launch.py 기본과 같다).
  `fsm_params:=<yaml>`로 덮는다.
- `trial.py`(가짜 관제): `/fleet/heartbeat` 0.5 s, `/pode3/move_to`로 A · B를 보내고
  `/pode3/follow_path/_action/status` · `_action/feedback`, `/pode3/cmd_vel`, `/pode3/odom`을 잰다.

## 경우 (기준 2.3 · 2.6)

| 경우 | A | B를 보내는 때 | 보는 시간 |
|---|---|---|---|
| g0 · g1 · g5 · g20 | 앞으로 1.0 m | A FollowPath 피드백 뒤 cmd_vel이 0 아니고 1 cm 움직인 뒤, (V0) A 취소 → 간격 → B | g0: B MoveTo 끝까지(궤적 기록, 판정은 3.0 s 창). 나머지: 3.0 s 또는 B MoveTo 끝까지 |
| near | 앞으로 0.3 m | A 목표까지 0.06 m(= xy_goal_tolerance 0.05 + 0.01) 아래 | 위와 같다 |
| order | 주문(update_id 0, base 한 조각 follow_path) 1.0 m | g0과 같다, B도 새 주문 | B MoveTo 끝까지 |
| single | (0,0)→(0.4,0)→(0.4,0.4) | B 없음 | MoveTo 끝까지 |

B는 그 자리에서 +y로 0.6 m(끝 방향 90°). 판 뒤에는 B MoveTo를 취소하고, 끝나지 않은 FollowPath goal이
남아 있으면 제자리 FollowPath goal 하나로 대기 칸을 밀어낸 뒤(`clean_kicks`) 시작 자세로 되돌린다.

## 돌리기

먼저 빌드(이 판은 `~/gg_build/fpcr-bench/install`을 쓴다):

```bash
source /opt/ros/jazzy/setup.bash && source ~/pinky_pro/install/local_setup.bash
colcon build --base-paths interfaces pc bringup sim pode arm --packages-skip pode_compute_bench \
  --build-base ~/gg_build/fpcr-bench/build --install-base ~/gg_build/fpcr-bench/install
```

```bash
# 변형마다 네 판(도메인 64~67)으로 나눠 돈다: g0 | g1,g5 | g20 | near,order(,single)
# 경우마다 500번, 주문 100번, 단독 30번(V0 · V2). 끝나면 OUT/summary_<변형>을 낸다
tools/fpcr_bench/run_variant.sh OUT V0
tools/fpcr_bench/run_variant.sh OUT V1
```

V2(pode_fsm 고침이 든 따로 빌드한 install, 예: a6834615를 `~/gg_build/fpcr-bench-v2/install`에):

```bash
printf '/**:\n  ros__parameters:\n    follow_watch_s: 1.0\n    follow_resend_max: 2\n' > OUT/v2_fsm.yaml
FPCR_INSTALL=~/gg_build/fpcr-bench-v2/install tools/fpcr_bench/run_variant.sh OUT V2 OUT/v2_fsm.yaml
python3 tools/fpcr_bench/analyze.py OUT/V0_? OUT/V2_? --out OUT/summary_V0_V2   # 2.6 견주기 compare_V0_V2.json
```

- 한 경우만: `FPCR_DOMAIN=64 tools/fpcr_bench/run.sh OUT/x V0 g0 500`. analyze.py는 같은 변형의 RUN_DIR을 합친다.
- `run.sh`는 판을 `setsid`로 띄우고 끝날 때 그 프로세스 그룹만 내린다.

## 판정 (analyze.py, 기준 2.4)

- B goal: B를 보낸 때 이미 본 goal id(`known`)가 아닌 것 가운데 처음 수락된 것.
- H1: B goal이 피드백 없이 ABORTED(3.0 s 안). H2: 수락 뒤 1.0 s 동안 피드백도 끝 상태도 없음.
- B 미수락: 1.0 s 안에 새 goal 없음. MoveTo 거절은 따로 센다.
- 되살아남: 1.5 s 안에, B 뒤 수락된 goal의 첫 피드백 **뒤** 0 아닌 cmd_vel.
- `Forgot to handle a preemption` · `NAV_CMD_LOST`는 stack.log의 시각으로 판에 붙인다
  (B 뒤 보는 시간 안 = 판 안, A를 보낸 때부터 정리 끝까지의 나머지 = 정리 등). V2 코드의 `FOLLOW_LOST_H1/H2`, `got no feedback, resent` 줄도 같은 창으로 센다.
- 기록이 빠지거나 A가 출발하지 못했거나 판 시작 때 앞 판의 goal이 남아 있던 판은 못 잰 판으로 따로 센다.
- 두 변형(V0 · V2)을 함께 주면 2.6 정상 경우 견주기(`compare_V0_V2.json`)도 낸다.

## 한계

- 시계는 실제 시간, 운동학은 이상적(가속 제한 없음). 실물 · Gazebo의 시간 관계와 같지 않다.
- status 토픽은 받은 때를 수락 시각으로 쓴다(메시지에 시각이 없다).
- H1 판정 창은 3.0 s(또는 B MoveTo 끝). g0 · order는 궤적을 위해 B MoveTo 끝까지 기록하지만 판정에는 3.0 s 안만 쓴다.
- near 경우에 pode_fsm이 남은 경로를 다시 보내는(0.5 s마다) goal이 B 직전에 나가 B 뒤에 수락되면
  정의대로 B goal로 잡힌다(가려낼 길이 없다).
