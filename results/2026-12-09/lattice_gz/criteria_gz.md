# Lattice 2차 Gazebo 판 기준 (2026-12-09 저녁, 판 전에 커밋)

이 파일은 판을 돌리기 전에 커밋한다. 결과를 본 뒤에는 바꾸지 않는다. 첫 커밋(`10c4c624`) 뒤, 판을 돌리기 전에 Codex 지적 넷으로 기준을 조였다: 참값 기록이 판 전체를 덮어야 유효, launch가 끝난 칸만 통과, 멈춘 폴더 다시 돌리기 거절과 불완전 launch 수 이어 세기, 설치 확인. 재검토 지적 둘로 다시 조였다: 참값 빈 곳 한도 1.0 → 0.2 s, 끊긴 칸도 불완전 launch로 셈. 느슨해진 것은 없다. 도구는 같은 폴더의 `make_scenes.py`(장면), `run_gz.sh`(사슬), `gz_summary.py`(판정 · 그림)다.

## 무엇을 비교하나

- **A: RPP + NavFn.** 실물 지금 설정이다(전역 costmap 사각형 몸, padding 0.01). 비교 기준으로 쓴다.
- **B: RPP + Lattice `lattice_noae_pad0`.** 2차 후보 고르기(`../lattice_prep/criteria_v3.md`)에서 고른 설정이다. `rotation_penalty` 0.5, 반지름 0.15 m 조각, 해석적 확장 끔(`analytic_expansion_max_length` 0), 다각형 몸, padding 0.
- 컨트롤러는 두 갈래 모두 RPP(`FollowPathGoal`) 하나다.
- 설정은 launch 인자로 처음부터 넣는다(`one_pode.launch.py global_planner:=lattice global_footprint:=poly global_footprint_padding:=0 lattice_analytic_expansion:=false`). 실행 중에 값을 바꾸지 않는다. 장면 하나와 설정 하나마다 Gazebo를 한 번 띄우므로, launch는 모두 여섯 번이다.

## 왜 이 단계인지

경로 길이와 계획 시간은 헤드리스에서 끝냈다. Lattice 경로를 RPP가 실제로 따라갈 때 생기는 몸 접촉, 멈춤, 목표 근처 움직임은 Nav2 · 라이다 · 몸이 결과를 바꾸므로 Gazebo에서 본다. 주문 전체 게임이 아니라 다리 하나씩 짧은 장면으로 본다(`docs/시험_단계_안내.md` 2절 2번).

## 장면 셋과 판 수

출발 · 도착 자세는 헤드리스 25 다리(`tools/real_pode/plan_time.py` `legs()`)와 같다. 장면마다, 설정마다 5판이다(사용자 지시, 시험 단계 안내의 "작은 고침 확인" 칸과 같은 수).

| 장면 | 출발 → 도착 | 넣은 까닭 | 헤드리스 계획 길이 m (NavFn / B) |
|---|---|---|---|
| `oo_oi` | O_OUT (0.18, 0.62, 0.92°) → O_IN (0.49, 0.625, 110°) | B가 NavFn보다 0.1 m 넘게 긴 하나뿐인 다리다. 운영에서 Nav2 goal로 다닌다(아래) | 0.315 / 0.622 |
| `me_q2` | M_E (1.645, 0.55, −87.85°) → Q2 (1.66, 0.15, 0°) | 해석적 확장을 끄면서 우회가 없어진 다리다(지금 Lattice 1.257) | 0.436 / 0.406 |
| `oi_me` | O_IN (0.49, 0.625, 110°) → M_E (1.645, 0.55, −3.72°) | 가운데 통로(HALL)를 지나는 nav_bench `a_hall`과 같은 구간이다. `a_hall`은 도착 방향이 0°다 | 1.202 / 1.168 |

- **O_OUT→O_IN이 운영에서 Nav2로 다니는지 확인한 결과:** Nav2 goal로 다닌다. 고정 경로가 아니므로 장면에 넣는다.
  - `pc/fleet_core/fleet_core/data/fleet_map_v7.yaml` 108행 `nav:`(Nav2 goal 이음) 그룹에 116행 `{nodes: [O_OUT, O_IN]}`가 있다. 주석은 "우회로로 가는 이음"이다.
  - `fleet_map/parse.py`는 nav 그룹의 쌍마다 두 방향 모두 `NAV_GOAL` 이음을 만든다.
  - `traffic/zone/routes.py` `move_command`는 `NAV_GOAL` 이음을 점 목록 없이 도착 노드 자세 하나로 보낸다. 로봇은 그것을 `NavigateToPose`로 보낸다(`pode_fsm/nav_goal_ros.py`). 그래서 전역 계획기를 거친다.
  - O_IN은 급행으로 오지 않는 로봇이 출고 앞에서 기다리는 자리다(130행 `queue: [O_IN, O_X]`). 출고 뒤 O→O_OUT은 고정 경로(`out_out`, FollowPath)라서 계획기와 상관없다.
- 장면 셋 가운데 `me_q2`는 제가 더한 것이다. B가 지금 Lattice와 가장 크게 다른 다리라서 넣었다.

## 판 하나

- `tools/nav_bench/bench_node.py`의 한 판과 같다. 출발 자세에서 Nav2 goal(`NavigateToPose`)을 보내고 결과를 받는다. 판 시간 제한은 90 sim s다. 3 sim s 안에 움직이지 않고 ABORTED면 한 번 다시 보낸다(기록에 `retried`).
- 판 사이에는 같은 설정의 Nav2로 출발점에 되돌아간다. 이 되돌아가기는 재지 않는다. 세 번 실패하면 Gazebo에서 옮긴다(bench 출력의 `resets`).
- 첫 판의 시작 자세가 출발점에서 0.03 m · 5°보다 벗어나 있으면 Gazebo에서 옮기고 `replaced`로 남긴다(launch는 O_IN에서 띄운다).

## 꼭 채울 것 (시연 기준, 판마다)

값은 모두 `tools/nav_bench/scenarios.yaml` 그대로다.

1. **성공:** Nav2가 SUCCEEDED이고, Gazebo 참값 위치가 goal에서 0.10 m 안이다(`arrive_m`).
2. **접촉 0:** 몸(local costmap 다각형 발자국)과 벽 · 진열대 면 사이의 실제 거리가 0.005 m 이하인 사건이 없다(`collision_m`).
3. **10 s 멈춤 0:** 참값 위치가 10 s 동안 0.05 m 안에 머문 사건이 없다(`blocked_window_s`, `blocked_move_m`).

## 유효한 판과 판정

- **유효한 판:** 시작 자세가 출발점에서 0.03 m · 5° 안이고(`start_ok`), 그 판의 rtf(sim 시간 / 벽시계 시간)가 0.8 이상이고, Gazebo 참값 기록이 판 전체를 덮는다(참값은 30 Hz다. 판 처음 · 끝 · 중간에 0.2 sim s보다 긴 빈 곳이 없음).
- **칸(장면 × 설정) 판정:**
  - 그 칸의 launch가 끝까지 마쳤고(`run_gz.sh`가 남긴 `done` 표지), 유효한 판 5개가 모두 꼭 채울 것 셋을 채우면 **통과**다.
  - 유효한 판 가운데 하나라도 어기면 **실패**다.
  - 그 밖(launch가 끝나지 않았거나, 판이 5개보다 적거나, 유효하지 않은 판이 있음)은 **판정 불가**다. 유효하지 않은 판에서 어긴 것도 결과에 적는다.
- **B 판정:** B의 세 칸이 모두 통과면 **통과**, 하나라도 실패면 **실패**, 그 밖은 **판정 불가**다. A(NavFn) 칸은 비교 기준이라 결과를 함께 적지만, A가 실패해도 B 판정은 바뀌지 않는다.

## 기록만 하는 것 (판정에 쓰지 않음)

- 판 시간, 실제 길이, 첫 계획 길이.
- 목표 근처 움직임: 참값 위치가 goal 0.15 m 안에 처음 든 뒤 판 끝까지의 시간, 그 안의 제자리 회전 시간(vx 0, |wz| ≥ 0.3 rad/s), wz 부호 바뀜 수(0.02 rad/s 아래는 건너뜀), 끝 방향 오차.
- rtf 최소, 다시 보낸 판 수, bench `resets`.

## 대표 판과 그림

- 칸마다 성공한 판 가운데 시간이 가운데인 판을 대표 판으로 고른다. 성공한 판이 없으면 모든 판 가운데서 고른다.
- 장면마다 그림 하나(`plots/<장면>.png`)에 두 설정을 나란히 둔다. 각 쪽에는 모든 판의 실제 궤적(파랑), 대표 판의 실제 궤적(빨강)과 첫 계획(검은 점선)을 그린다.

## 조기 종료와 멈춤

- **같은 실패 두 번:** 한 칸에서 같은 실패(Nav2 상태별 실패, 접촉, 10 s 멈춤 중 하나)가 두 판 이상에 나오면, 그 칸이 끝난 뒤 사슬을 멈추고 기록한다. 그 칸은 이미 실패다.
- **불완전 launch:** Nav2가 뜨지 않았거나 판 5개를 채우지 못한 launch를 말한다. 첫 번째는 기록을 `<칸>.try1`로 옮기고 그 칸을 한 번 더 돈다. 사슬 전체에서 두 번째가 나오면 멈춘다.
- **멈춘 뒤:** 사슬이 멈추면 `OUT/STOPPED`에 까닭을 남기고, 같은 폴더로 다시 돌리면 거절한다. 불완전 launch 수는 `<칸>.try*` 폴더 수로 이어 센다. `done` 없이 남은 칸(사슬이 launch 도중 끊김)도 불완전 launch로 센다.
- **설치 확인:** launch 전에 `fleet_gz_sim` · `pode_nav_config`가 이 브랜치 빌드에서 오는지, 설치된 launch 파일 넷(`one_pode.launch.py`, `launch_parts.py`, `nav2.launch.py`, `pode_nav_params.py`)이 작업 트리와 같은지 본다. 다르면 돌리지 않는다.
- **메모리:** launch 전 여유 메모리가 6000 MB보다 적은 상태가 10분 이어지면 멈춘다. 판 중 1500 MB보다 적어지면 그 launch를 멈추고 사슬도 멈춘다. `run_bench.sh`는 시작할 때 3072 MB를 따로 본다.

## 차례와 환경

- **차례:** MPPI v2 칸이 모두 끝난 뒤에 시작한다(사용자 지시, `WAIT_PIDS` = v2 사슬). launch마다 두 잠금(`~/ros2camp/.heavy_run.lock`, `~/ros2camp/academy_1207_pm/gz.lock`)을 함께 잡고, launch가 끝나면 놓는다. 다른 세션 판이 차례를 받으면(12-09 청소 판) `OUT/HOLD`를 만들어 새 launch를 멈춘다.
- **환경:** 이 브랜치 HEAD 빌드(`~/gg_build/lattice-1209`), 도메인 75, localhost만 쓴다. 실시간으로 돌리고 빠르게 하지 않는다(시험 단계 안내 2절 5번). 라이다 잡음은 0.003이다(nav_bench 기본).
- **알려진 차이:** 시뮬은 실물이 아니다(바퀴 · 라이다 모델, AMCL 시작). 이 판은 시연 기준을 확인하는 것이고 실물 판정은 아니다.

## 판 뒤

- B가 통과하면 문서(`docs/lattice_prep_2026-12-09.md`) 4절의 Pi 4 측정 순서에 이어서 같은 pode3 배포로 도는 실물 짧은 판 순서를 적는다(사용자 지시). 배포는 하지 않는다.
- 실패나 판정 불가면 원인을 기록하고 사용자에게 보고한다. 기준을 바꿔서 다시 돌리지 않는다.
