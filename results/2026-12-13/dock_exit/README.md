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
  - **판 뒤에 알게 된 것(Codex 12-13 17시 지적, 확인함):** 1의 "모든 로봇 IDLE로 끝남"은 실제로는 끝 상태를 보지 않는다. 판정기는 `launch.log`에 `all robots IDLE` 줄이 있는지만 보는데, 그 줄은 시작 전 준비 확인(`wait_ready`, `sim/fleet_gz_sim/fleet_gz_sim/stand_in_node.py:354`)이 찍는다(이번 두 판에서도 137행 · 135행에 한 번씩). 키트에서 물려받은 빈틈이라 키트는 고치지 않았고, 끝 상태 확인은 2(`dx_judge.py`)에 더했다.
  2. `scripts/dx_judge.py`: `DOCK_EXIT_PLAN_FAIL`이 났으면 그 로봇의 다음 `ZONE_GRANTED`가 고정 출구 구역 `J_E`를 지나고(고정 길로 나감), 이어서 `DOCK_EXIT_REOPENED ... left W`가 오며, 그 사이 그 로봇의 `ZONE_MARKED_BLOCKED`가 없다. `DOCK_EXIT_PLAN_FAIL`이 없으면 이 항목은 해당 없음이고 기록에 `not_triggered`로 남긴다.
     - 판 뒤 더함(Codex 지적 두 번, 시험 `scripts/tests/test_dx_judge.py` 12개, 1차 고침 전 판정기에서 6개 · 2차 고침 전에서 4개 실패): (a) 끝 상태: pode1 ~ 3과 두 파일에 나온 pode 로봇이 모두 `robots.csv`에 있고, 마지막 `state`가 IDLE이며 그 줄이 판 끝에서 5 s 안이고(`robots.csv`는 로봇마다 0.7 s 안 간격), `fleet_robots.csv` 마지막 줄이 `fsm_state` IDLE · `fault` NONE. (b) `DOCK_EXIT_REOPENED`가 고정 출구 허가보다 늦게 온다. (c) 실패 뒤 `robots.csv` 궤적이 W_X 0.15 m 안을 지나 O_X 0.15 m 안에 닿고, 그때까지 M_E 0.12 m 안에 들지 않는다(W_X에서 이어지는 이음은 급행 W_X -> O_X뿐). (d) 사건과 궤적은 실패부터 같은 로봇의 다음 `DOCK_EXIT_PLAN_FAIL` 전까지만 본다. 남은 한계(3회차 검토, Codex가 메모리 부족으로 중단되어 직접 검토): "판 끝"을 `robots.csv` 안의 가장 늦은 시각으로 잡으므로, 기록기가 세 로봇 모두에 대해 함께 멈추면 오래된 줄을 알아채지 못한다. 이번 두 판은 손으로 확인했다: 마지막 줄 run1 260.2 ~ 260.4 s · run2 257.6 ~ 258.1 s가 판 기록의 판 길이(`duration_s` 260.5 s · 258.1 s)와 맞는다. 고치지 않은 [추측] 지적: 시뮬 AMCL 위치 오차로 고정 길을 M_E 0.12 m 안으로 잘못 볼 수 있다 → 고정 길은 M_E에서 0.22 m 떨어져 지나 여유가 0.10 m이고, 이번 판 도킹 끝 오차는 7.3 cm 안이었다. 끝난 판은 `scripts/rejudge_dx.sh`로 다시 판정한다(`r5dx_run<i>.rejudge.json`, 원래 판정 파일은 둠).
- 장면 합격: 두 판 모두 PASS. 하나라도 FAIL이면 불합격이고, release에 넣지 않고 보고한다(사용자 지시 4).
- 기록만(판정 아님): `DOCK_EXIT_PLAN_FAIL` 수와 자리, `W->W_X`를 막힘 표시한 수(`fixed_exit_marked`), 운반 왕복 시간.

### 3.2 결과

**Gazebo(칸 1, 12-13 16:47:34 ~ 16:57:11, 빌드 `2bd692d6d`): 두 판 모두 PASS → 장면 합격.** 판정기를 고친 뒤 다시 판정해도 두 판 모두 PASS(1차 17:10 무렵 `rejudge_dx.sh`(커밋 `c6db8c7d4` 17:11 직전), 2차 17:13 무렵(커밋 `36c5952d6` 17:14 직전) 창 1 판 중이라 WSL 프로세스를 띄우지 않으려고 Windows Python으로 `dx_judge.judge`만 다시 돌림, 키트 판정 몫은 원래 판정 파일 값). 결과는 판 폴더 옆 `r5dx_run<i>.rejudge.json`. 끝 상태는 두 판 모두 pode1 ~ 3이 `state` IDLE · `fsm_state` IDLE · `fault` NONE이고, 마지막 줄은 판 끝에서 0.9 s 안(run1 260.2 ~ 260.4 s, run2 257.6 ~ 258.1 s), 자리는 주차 칸(y 0.08 ~ 0.19)이다.

- release에 들어간 코드는 `67e3045b6`이다. Gazebo 빌드 `2bd692d6d`와의 코드 차이는 한 줄을 옮긴 것뿐이다: `m.watch.blocked.since = None`을 `dock_exit.py`에서 빼고 `blocked.py`의 호출 자리에서 `ep.since = None`(`ep = m.watch.blocked`, `blocked.py:28`)으로 한다. 사이에 부르는 `_event` · `_drop_route`는 `watch.blocked`를 건드리지 않아(`_drop_route`는 `watch.wait`만 비움, `base.py:199`) 동작은 같다. 나머지 차이는 시험(`2c57751fe` · `67e3045b6`)뿐이다.

| 판 | judge_gz 여섯 항목 + D1 ~ D3 | 출고 | 접촉 · 가장 가까운 틈 | 실시간 비율 | 운반 왕복 | `DOCK_EXIT_PLAN_FAIL` | `W->W_X` 막힘 표시 |
|---|---|---|---|---|---|---|---|
| run1 | PASS(도킹 WORK 8 · OUTBOUND 8, 실패 0, 격리 0) | 8/8 | 0 · 0.233 m | 0.99 | 260.5 s | 0 | 0 |
| run2 | PASS | 8/8 | 0 · 0.223 m | 0.993 | 258.1 s | 0 | 0 |

- "접촉 0"은 로봇끼리의 틈(`safety.json`)이다. 벽 · 진열대 틈은 재지 않았다: G4 실행기 판에는 bag(참 자세 `/<로봇>/sim/truth`)과 `fleet_record.jsonl`이 없고, `robots.csv`는 AMCL 보고 위치라 쓸 수 없다. 창 1이 같은 바탕(release `7c9fd2652` + 새 시뮬 AMCL + 실물 설정)의 남쪽 통로 끔 3판에서 운반 로봇의 벽 틈 0 이하(북쪽 급행 줄 y ≈ 0.93에서 −0.8 · −7.2 mm, 동쪽 벽 x ≈ 1.93에서 −7.2 mm)를 보았다(`feat/clean-aisle-defer-1213` `95e5a8d5c`, `results/2026-12-13/clean_aisle_defer/README.md` 5.5절). 이 2판에도 있었는지는 모른다.
- 판 폴더 `~/gz_runs/r1214/dx1213/r5dx/g4/run1` · `run2`, 판 기록 `~/gz_runs/r1214/dx1213/run_dx.log`, 파라미터 사본 확인 `params_check.txt`: `params diff {'dock_exit_replan': (False, True)}`.
- **주의: 두 판 모두 W 출구 갇힘 조건이 생기지 않아 고침이 한 번도 작동하지 않았다(`DOCK_EXIT_PLAN_FAIL` 0).** 그래서 이 Gazebo 결과가 보여 주는 것은 "스위치를 켜도 평소 흐름(출고 8/8, 접촉 0, 모두 IDLE)이 그대로"라는 것까지다. 고침이 작동하는 경로는 단위 시험(2절)으로만 확인했다.
  - W에서 계획기 출구(`W -> M_E -> O_IN`)를 받은 것은 두 판에 두 번씩, 모두 네 번이고, 네 번 다 계획에 성공했다(`launch.log`의 계획 실패 문구 0). 나머지 출발 열두 번은 고정 길(`J_E` 지남)이었다.
  - 그 네 번의 출발 직전 보고 위치 y: run1 pode2 0.4213 · 0.4152, run2 pode2 0.4183 · pode3 0.4336. 12-12에 갇힌 두 판은 0.4141 · 0.4124였다. 키트 분석의 문턱 추정(보고 y가 0.415 아래면 NavFn 시작 칸이 keepout에 갇힘 [추측])과 맞고, 이번 0.4152는 문턱보다 0.2 mm 위였다.
  - 도킹 끝 오차(`DOCKED at WORK`)는 x −3.8 ~ −7.1 cm, y −5.1 ~ −7.3 cm로 12-12 갇힌 판(x −6.4, y −6.6)과 같은 범위다. 이번 빌드에는 시뮬 AMCL 실물 값(`7c9fd2652`)이 들어 있어 보고 위치가 12-12 판과 다르게 나왔을 수 있다 [추측].

**헤드리스(칸 밖, nice 10, `~/gg_build/r1214`, 기록 `dx_headless.log`):**

- 빌드 `2bd692d6d`: rc 0, 25 패키지, 4분 3초(작업자 2, `-j2`).
- fleet_core 전체(WSL, `2bd692d6d`): 2445 통과, 실패 1(`test_zone_episodes`: 감시 일화를 정해 둔 모듈만 쓴다는 구조 시험, `dock_exit.py`가 `m.watch.blocked`를 직접 씀) → `67e3045b6`에서 고침.
- fleet_core 전체(Windows Python, `67e3045b6`): 2445 통과, 실패 3(`test_comm_log::test_dir_expanduser`, `test_tuck` 두 개). 셋 다 바뀌기 전 release `7c9fd2652`에서도 Windows에서 똑같이 실패해 Windows 환경 탓이고, WSL에서는 통과했다.
- fake_robots 전체(WSL, `2bd692d6d`): 1352 통과, 1 건너뜀, 30 xfail, 실패 0.
- 실물 실행기 시험(WSL 따로 clone, `b45aed352`): `test_fleet.sh` 실패 0, `test_robots.sh` 실패 0.
- R3 팀 시나리오(G3 헤드리스 관문, `2bd692d6d`, `run_scenarios.sh -j 3`): **21개 모두 PASS**(17:03). 시나리오는 기본 파라미터(스위치 꺼짐)로 돌므로 "끄면 지금과 같다"의 확인이다. 앞선 release 회귀(`d71384f17`, 12-13 03:4x)에서 간헐로 실패했던 `order_burst`도 이번에는 통과(출고 10/10).
- 사용자 지시의 "헤드리스 G4"는 이렇게 읽었다: G4는 Gazebo 판(3.1의 R5 장면)이라, 헤드리스 관문인 G3(R3 팀 시나리오)를 돌렸다.

**Codex:** 1회차 [확정] 셋(비키기보다 먼저 · 지금 BLOCKED만 · 지도 다리만) → `2bd692d6d`. 2회차 [확정] 하나(뒤 로봇 시험 빈틈) → `2c57751fe`. 3회차(`2bd692d6d..67e3045b6`) 결함 없음.
