# W 출구 갇힘 고침 "가": `dock_exit_replan` (12-13, 창 2)

사용자 결정(12-13 16:05): W 출구 갇힘은 "가"로 고친다. 고정 길 위에는 장애물이 없다는 것을 운영 전제로 둔다(월요일 README 5절 운영 규칙).
원인 표와 방법 비교는 키트 브랜치 `test/release-demo-1214b-kit`의 `results/2026-12-12/release_demo_1214/w_exit_1213/README.md`(`a20c966e7`)에 있다.

## 1. 무엇을 바꿨나

브랜치 `feat/dock-exit-replan-1213`(`release/demo-1214b` `7c9fd2652` 위). 관제(`pc/fleet_core`)와 실물 실행기 배관만 바뀌고, 로봇 코드 · 지도 · keepout · Nav2 설정은 그대로다.

| 커밋 | 내용 |
|---|---|
| `f9bc5107d` | 파라미터 `dock_exit_replan`(기본 false). `fleet_params.yaml` · `fleet_params_real.yaml`에 `false`로 적고, 옛 파라미터 사본도 읽히게 `OPTIONAL`에 넣었다 |
| `22f22f378` | 규칙 본체: `traffic/zone/dock_exit.py`(새 믹스인), `blocked.py` · `goals.py` · `robots.py` · `controller.py` |
| `e5c5c8ddf`, 병합 `6403a5c2c` | 실물 실행기 배관: `DOCK_EXIT_REPLAN`(`true` · `false`, 비면 파일 그대로)을 `fleet_params.sh`가 파라미터 사본에 쓴다. `conf.sh` · `test_fleet.sh` · README 표 · `demo_1214.conf`(주석 줄만, 값은 아직 안 켬) |
| `2bd692d6d` | Codex 1회차 [확정] 셋 고침(아래 3절) |
| `2c57751fe` | Codex 2회차 [확정](시험 빈틈) 고침: 뒤 로봇이 있어도 출구 판단이 먼저인지 시험 |

### 1.1 규칙(켰을 때)

다음을 모두 만족하면 "도크 출구 계획 실패"로 본다(`dock_exit.py` `_dock_exit`).

- 지금 로봇 보고가 `BLOCKED`이고, 막힘 일화가 `blocked_mark_s`(10 s) 넘게 이어졌다. 오래 이어진 자가 복구(`SELF_RECOVERING`)는 해당하지 않는다.
- 로봇이 지금 달리는 다리가 지도에 있는 계획기 다리(`nav_goal`)이고, 그 다리가 도크 노드에서 시작한다. v7에서는 `W -> M_E`(`leave_dock`) 하나다. 나눈 goal(`plan_split`)의 첫 조각처럼 지도에 없는 이음은 해당하지 않는다.
- 로봇이 그 도크 노드 위에 있다(`_on_node`: 노드에서 `arrival_tolerance_m` 0.15 m 안).
- 그 도크에 다른 출구가 있다. v7 W는 고정 길 `W -> W_X`가 있다. 다른 출구가 없는 도크는 지금처럼 막힘 표시를 한다.

그때 하는 일(`_dock_exit_failed`)은 다음과 같다.

- (a) 그 로봇에게만 그 다리를 닫는다(`m.avoid.exit_shut`, 길 값 `_cost`에서 무한). 다른 로봇의 길 값은 그대로다.
- (b) 장애물 점 둘레 이음은 막힘 표시하지 않는다(`_blocked` · 막힘 표시 책에 아무것도 넣지 않음).
- (c) 물러나지 않고, 다른 로봇에게 비키라고 하지 않으며(`_yield_to_robot`보다 먼저 판단), CheckClear도 하지 않는다. goal을 취소하고 길을 다시 고른다.
- (d) 사건 `DOCK_EXIT_PLAN_FAIL`(WARN)을 남긴다: `W->M_E shut for it until it leaves W or 300 s pass, at (x, y), sees something at (x, y); no marks, no backing out`.

닫은 다리를 다시 여는 때는 둘이다(`_dock_exit_watch`, 사건 `DOCK_EXIT_REOPENED`).

- 로봇이 도크 노드를 떠났을 때(`left W`). 고정 길로 나가면 곧바로 다시 열린다.
- `blocked_retry_max_s`(300 s)가 지났을 때(`after 300 s`). W에서 주차 칸으로 가는 길은 `W -> M_E`뿐이므로, 출고가 아닌 길(주차)을 가야 하는 로봇이 W에 영영 갇히지 않게 하는 안전판이다. 다시 연 다리에서 또 막히면 또 닫는다.

다음 경우는 켜도 지금과 같다.

- 도크 밖(노드에서 0.15 m 넘게 나온 뒤)의 BLOCKED
- 고정 길(`W -> W_X` 등)의 BLOCKED
- 다른 출구가 없는 도크

### 1.2 느슨해지는 것

- 켰을 때, 위 조건의 BLOCKED 한 경우에 한해 장애물 점 둘레 이음을 **다른 로봇에게도** 막힘 표시하지 않고 CheckClear도 하지 않는다. 그 막힘이 실제로는 물건 · 사람 때문이었다면 다른 로봇이 그 둘레 길을 받을 수 있다. 그래서 "고정 길 위에 물건을 두지 않는다"를 운영 전제로 둔다(사용자 결정).
- 그 경우 장애물 점에 다른 로봇이 보여도 그 로봇에게 비키라고 하지 않는다. 대신 이 로봇이 다른 길로 간다.
- 로봇 쪽 주행 충돌 검사(controller, local costmap)와 keepout은 그대로다.
- 스위치를 끄면 지금과 같다(시험 `test_off_*`, 아래 2절).

## 2. 시험

- 새 시험 `pc/fleet_core/test/test_zone_dock_exit.py` 15개(하네스 v7, Seeing: 막힌 로봇이 앞 장애물 점을 보고한다). 장애물은 `W -> M_E` 선 위 W에서 0.12 m(`BEFORE_W`)에 두고, 급행(`W_X -> O_X`)을 막아 두어 로봇이 `W -> M_E -> O_IN`을 받게 했다.
  - 끔: 지금처럼 `Q1->W, Q1->W_F, W_F->M_E, W->W_X, W->M_E`를 막힘 표시하고 W로 물러난다(12-12 Gazebo 갇힘과 같은 표시).
  - 켬(`dock_front` 끔 · 켬): `W -> M_E`만 그 로봇에게 닫히고, 전역 막힘 표시는 시험이 막아 둔 급행뿐이며, 물러나지 않는다. 급행이 막혀 있는 동안 W에 서서 기다리고, 급행을 열면 고정 길로 나가 출고를 마친다. 떠난 뒤 `DOCK_EXIT_REOPENED: W->M_E left W`.
  - 켬: 300 s(시험은 120 s) 뒤 다시 열고, 또 막히면 또 닫는다.
  - 켬이어도 지금과 같음: 도크 밖 BLOCKED, 고정 길 BLOCKED, 다른 출구 없는 도크(지도에서 `work_out`을 뺀 사본).
  - Codex 1 · 2회차: 장애물 점의 로봇에게 비키라고 하지 않음, 뒤 로봇이 출구 판단을 막지 않음, 지금 BLOCKED일 때만, 지도에 있는 다리일 때만. 이 넷은 고치기 전 코드에서 실패하는 것을 확인했다.
- R5 모양(다른 로봇이 O_X에 있어 pode1이 O_IN 우회 출구를 받음)도 하네스로 돌려 보았다. `DOCK_EXIT_PLAN_FAIL` 뒤 같은 시각에 `WORK_DOCK+HALL+J_E+EXPRESS to O_X`(고정 길)를 받고, 1.2 s 뒤 `left W`로 다시 열렸다(기록만, 시험 파일에는 없음).
- 헤드리스(빌드 · fleet_core · fake_robots 전체 · R3 팀 시나리오): 3절.

## 3. 헤드리스 · Codex · Gazebo

### 3.1 Gazebo 판 전 기준(판 전에 커밋, 사용자 12-13 16:05 지시 3)

- 장면: `r5def`와 같다. R5 운반 왕복(키트 `b2140/ngc/g4/run_g4.sh`와 같은 launch: `layout:=v7 scenario:=gz_v7 sim_dock_stub:=true gui:=false rviz:=none`, 3대 cold start, 주문 8건), 시뮬 기본 `dock_front` 켬. 다른 점은 파라미터 사본에서 `dock_exit_replan`만 `true`로 바꾼 것 하나다(`scripts/run_g4_dx.sh` `make_dx`가 진짜 `load_params`로 설치본과 다른 키가 그것뿐인지 보고 `params_check.txt`에 남긴다).
- 판 수: 2판(`scripts/run_dx.sh`, 칸 1을 스스로 잡음, 도메인 86, 판 폴더 `~/gz_runs/r1214/dx1213/r5dx/g4/run<N>`). 무효 판(실시간 비율 0.9 미만)은 키트 규칙대로 같은 번호로 두 번까지 다시 돈다.
- 빌드: `~/gg_build/r1214/release`의 `2bd692d6d`. 최종 커밋 `67e3045b6`과의 관제 코드 차이는 `blocked.py`의 `ep.since = None` 한 줄 자리(`dock_exit.py` 안에서 `blocked.py` 호출 자리로)뿐이다. 그 사이 호출(`_cancel_goal` · 사건 · `_drop_route`)은 막힘 일화를 읽지 않으며, Codex 3회차도 결함 없음이었다. 다시 빌드하면 함께 도는 헤드리스 확인이 쓰는 설치본이 지워져서, 판은 이 빌드로 돈다.
- 판마다 합격 기준(모두 만족해야 PASS):
  1. 키트 `rel_gz_judge.py run g4`(= `b_judge.py`의 `r5def`와 같음): judge_gz 여섯 항목(모든 로봇 IDLE로 끝남, `START_POSE_SUSPECT` 0, `Error loading XML` 0, `pode_fsm_node` 죽음 없음, 출고 8/8 · 부분 0 · 보류 0, 접촉 0) + dock_check D1 ~ D3.
  2. `scripts/dx_judge.py`: `DOCK_EXIT_PLAN_FAIL`이 났으면 그 로봇의 다음 `ZONE_GRANTED`가 고정 출구 구역 `J_E`를 지나고(고정 길로 나감), 이어서 `DOCK_EXIT_REOPENED ... left W`가 오며, 그 사이 그 로봇의 `ZONE_MARKED_BLOCKED`가 없다. `DOCK_EXIT_PLAN_FAIL`이 없으면 이 항목은 해당 없음이고 기록에 `not_triggered`로 남긴다.
- 장면 합격: 두 판 모두 PASS. 하나라도 FAIL이면 불합격이고, release에 넣지 않고 보고한다(사용자 지시 4).
- 기록만(판정 아님): `DOCK_EXIT_PLAN_FAIL` 수와 자리, `W->W_X`를 막힘 표시한 수(`fixed_exit_marked`), 운반 왕복 시간.

### 3.2 결과

(판 뒤에 적는다)
