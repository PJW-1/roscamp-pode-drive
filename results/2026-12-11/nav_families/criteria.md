# 네 controller 계열 비교: 재는 것과 표 양식 (판 전에 커밋, 2026-12-11. 판 전 기준 변경 12-11 21:50 사용자 결정)

시연 결정에 안 쓰는 기록이다(포트폴리오 · 학습용). 판 결과로 기본 controller, 실물 설정, 시연 계획을 바꾸지 않는다.

## 1. 무엇을 비교하나

| 계열 | controller id | 출처 |
|---|---|---|
| RPP | `FollowPathGoal` | 기본 Nav2 goal controller 그대로(`pode/pode_avoidance/params/avoidance.yaml` `follow_path_goal`) |
| DWB | `FollowPathDWB` | 새 블록. Nav2 dwb_core 기본 critic 일곱(BaseObstacle · PathAlign · PathDist · GoalAlign · GoalDist · RotateToGoal · Oscillation, Nav2 1.3 예시 값) + 우리 속도 · 가속 한계(0.12 m/s, 후진 없음, 1.0 rad/s, 직진 가속 2.0, 회전 가속 3.2) |
| MPPI A3g | `FollowPathMPPI_G_settle_A3_e_f_g` | `exp/mppi-a3h-2026-12-11` c52af51d4 `sim/fleet_gz_sim/nav_overrides/mppi_a3h.yaml`의 같은 블록 값 그대로. `pode_delay_comp` 꾸러미도 같은 커밋에서 옮김 |
| RL | `FollowPathRL`(감싸지 않음), `FollowPathRLShim`(RotationShim이 감쌈) | 정책 `store_arena_4b`, 값은 11-22 `results/2026-11-22/compare_012/rl_and_shim.yaml`과 같음 |

- 다섯 블록은 모두 `sim/fleet_gz_sim/nav_overrides/nav_families.yaml` 하나에 있고 bench가 `nav_overrides`로 줄 때만 뜬다.
  실물 `nav2_params.yaml`과 기본 controller는 그대로다(`sim/fleet_gz_sim/test/test_nav_families.py`가 지킨다).
- 속도 상한 0.12 m/s(`pode/pode_nav_config/params/nav_speed.yaml`). RPP · RL은 `sim_nav_params`가 자르고, DWB · A3g는 값에 0.12를 직접 적었다.
- DWB 블록은 헤드리스 확인 뒤 한 번만 고칠 수 있다. 그 한 번을 판 전에 썼다: `xy_goal_tolerance` · `trans_stopped_velocity`
  0.25 → 0.05(README "DWB 확인" 절). 판 중에는 더 고치지 않는다.

## 2. 조건

- 기준: 좁은 틈 costmap 브랜치 `feat/narrow-gap-costmap-2026-12-11` 0daa81e52 위의 `exp/nav-families-2026-12-11`.
  판을 돈 커밋은 `run_families.sh`가 `<OUT>/commit.txt`에 적고, README에 옮겨 적는다.
- Gazebo v7 경기장 한 대(`one_pode.launch.py`, gui · rviz · fsm 끔, `mppi_auto:=false`), 라이다 잡음 0.003(`run_bench.sh` 기본).
- 시나리오와 지표는 11-22 비교(`results/2026-11-22/compare_012`, `tools/nav_bench`)와 같다.

| 시나리오 | 길 | 장애물 | 설정 |
|---|---|---|---|
| a_hall | O_IN → M_E | 없음 | `tools/nav_bench/scenarios.yaml` |
| e_corridor | O_IN → M_E | 진열대 A에 붙은 상자 + 그 아래를 오가는 작은 카트 | 같음 |
| d_robot | O_IN → M_E | 마주 오는 로봇 대역(0.25 m 안이면 멈춤) | 같음 |
| c_moving | O_IN → M_E | 남쪽 틈을 건너는 사람 대역 + 북쪽 줄 카트(비키지 않음) | 같음 |
| q2e3 | Q2 (1.66, 0.15, 0°) → E-3 (0.64, 0.24, 90°) | 없음 | `results/2026-11-22/compare_012/q2e3.yaml` |

- 시나리오마다 controller마다 **6판**(11-22의 q2e3은 3판이었다. 이번에는 다섯 시나리오 모두 6판).
- 순서: `tools/nav_bench/metrics.py` `run_order`(Williams 식). controller가 다섯이라 자리 균형이 다 맞으려면 10판이 필요하고, 6판은 완전하지 않다(11-22도 넷에 6판으로 같은 한계).
- 11-22와 다른 점(값을 그대로 견주지 않는다): 경기장 v7 진열대 자리가 바뀌어 `scenarios.yaml`의 장애물 y가 0.016 m 안쪽으로 옮겨졌다(b4d17b9 → 지금), 기준 브랜치(좁은 틈 costmap). Gazebo는 한 번에 하나(칸 1)만 돈다(12-11 19:58부터).

## 3. 판정과 유효 판 규칙(11-22와 같음)

- 성공 = Nav2 SUCCEEDED이면서 Gazebo 실제 위치가 goal에서 0.10 m 안. 판 제한 90 sim 초(넘으면 실패, goal 취소).
- 충돌(접촉) = 몸 발자국과 장애물 면의 실제 거리 0.005 m 이하. 움직이는 장애물이 서 있는 우리를 친 것도 센다.
- BLOCKED = 10 s 동안 실제 위치가 0.05 m보다 덜 움직이면 한 번.
- 3 sim 초 안에 움직이지도 않고 ABORTED면 한 번 다시 보낸다(retried로 남김). 출발점이 0.03 m · 5°보다 틀어지면 Gazebo에서 옮긴다(replaced로 남김).
- 통로 판: 계획 경로와 실제 궤적이 모두 corridor_band 안. 첫 표는 길(통로/밖)로 나눠 적고, Welch 차이는 통로 밖 판을 뺀다.
- 실시간 비(sim 시간 / 벽시계 시간) 0.9 미만 판은 칸마다 수를 적고 판정에서 빼지 않는다. 그런 판 때문에 다시 돌지 않는다.
- 칸(시나리오 하나)이 Nav2를 못 띄우거나 반복을 다 마치지 못하면 이유를 적고 그 칸만 한 번 통째로 다시 돈다. 다시 돈 것도 README에 적는다.
  다시 돌기는 자동이 아니다: 창 3이 `run_families.sh $OUT <그 시나리오>`를 한 번 더 부른다. 다시 돌 때 `run_families.sh`가 있던 `<OUT>/<시나리오>`를 `<시나리오>.old-<시각>`으로 옮기므로 앞 판과 섞이지 않는다.
  옮기지 못하면 판을 돌지 않고 칸 프로세스 실패로 센다. 옛 판으로는 아무것도 판단하지 않는다.
- **전제: 한 번에 실행 하나(판 전 검토 뒤 고침, 둘째).** 같은 `<OUT>`에는 실행 하나만 돈다. 실행은 시작할 때 `<OUT>/run.lock`을
  `flock -n`으로 잡고, 다른 실행이 쥐고 있으면 `<OUT>`의 다른 것을 건드리지 않고 끝 코드 3으로 끝난다(잠금 오류는 끝 코드 1).
  그래서 시나리오 잠금과 "경합으로 건너뜀"은 없앴다. 한 실행에서 같은 시나리오를 두 번 주면 시작 전에 거부한다(끝 코드 2).
  `run_bench.sh`와 그 아래 프로세스는 이 잠금을 물려받지 않는다.
- **조기 종료 없음(사용자 결정 12-11 21:50).** controller마다 시나리오마다 6판을 모두 돈다. 판 결과(TIMEOUT · ABORTED 등)로 controller를 빼거나 실행을 멈추지 않는다.
  (12-11 20시 판의 "앞 3판이 같은 실패면 뺌 · RPP면 전체 멈춤" 규칙은 지웠다. 판을 하나도 돌기 전이다.)
- "같은 실패 두 번이면 멈춤"(`docs/시험_단계_안내.md` 2절 4번)의 적용 범위(사용자 확인 12-11 21:50): 도구 · 칸 프로세스 실패
  (Nav2가 안 뜸, `run_bench.sh`가 0이 아닌 끝 코드, 옛 폴더 옮기기 실패, 칸 1 잠금 오류, 표지 쓰기 실패)에만 쓴다. controller 판의 TIMEOUT · ABORTED는 재는 자료다.
  - **판 전 검토 뒤 고침(12-11, 사용자 계약 "같은 실패 두 번"에 맞춤):** 칸 프로세스 실패가 **같은 종류로** 연달아 두 번이면 그 실행을
    멈추고 기록한다. 종류 = 단계(`run_bench.sh`를 부르기 전 / 부른 뒤) + 끝 코드. 종류가 다른 실패가 이어지면 이어짐을 1부터 다시 센다
    (20시 판은 원인을 가리지 않고 아무 실패 두 번이면 멈췄다). 성공한 시나리오는 이어짐을 지운다. 끝 코드 22를 포함해 어떤 끝 코드도 따로 다루지 않는다.
  - `run_bench.sh`는 한 시나리오 안에서 Nav2 기동을 두 번까지 시도한다. 두 번 다 실패하면(그 시나리오 `runs.txt`의
    "Nav2 did not come up (try 2)") 그 자체가 같은 실패 두 번이라 다음 시나리오로 가지 않고 바로 멈춘다. 그 로그를 읽지 못해도(grep 오류) 멈춘다.
    판 전 검토 뒤 고침, 셋째: `run_bench.sh`를 불렀는데 그 로그가 없으면 확인할 수 없어 멈춘다(끝 코드 0이어도). 다만 로그를 쓰기 전에 끝나는 끝 코드 4(메모리 부족) · 130(중단) · 126 · 127(실행 못 함)이면 멈추지 않고 칸 실패 하나로 센다.
  - 판 기록 판단과 이 실패 확인은 cell이 `run_bench.sh`를 부르기 바로 앞에 다른 일 없이 쓴 표지(`<OUT>/<시나리오>/.started` =
    "RUN_ID 시나리오 차례번호")가 이번 실행의 이 차례 것일 때만 한다. 표지가 없거나 옛 것이면 남아 있는 옛 판 기록으로 판단하지 않는다.
    표지를 쓴 뒤의 실패(`run_bench.sh`가 뜨지 못한 127 포함)는 "run_bench.sh를 부른 뒤" 단계로 센다.
  - 칸 1(판 전 검토 뒤 고침, 둘째): 실행기가 heavy_slot.sh를 거치지 않고 시나리오마다 `$HOME/ros2camp/.heavy_run.lock`을 스스로 `flock`으로 잡는다.
    다른 작업이 쥐고 있으면 놓일 때까지 기다리고(runs.txt에 적음), 잠금 파일을 못 열거나 `flock`이 오류를 내면 칸 프로세스 실패로 센다.
    잡은 잠금은 `run_bench.sh`와 그 아래 프로세스가 물려받고, 시나리오가 끝나면 놓는다.
  - 예외(사용자 결정 12-11 22:00, 세 창 공통): 원인이 도구 결함으로 확정되고(근거를 결과 README에 적음) 고침이 판정 기준 · 제품 코드를
    건드리지 않으면, 고친 뒤 한 번 다시 돌려도 된다. 다시 실패하면 멈추고 보고한다. 다시 돌기는 자동이 아니다: 창 3이 근거를 보고
    `run_families.sh $OUT <남은 시나리오 ...>`를 손으로 다시 부른다.
- **움직이지 않고 끝나는 판 두 번 → 그 controller만 멈춤(사용자 결정 12-11 21:50, 설정 문제 감지).**
  - "움직이지 않고 끝남" = 판 기록 `<OUT>/<시나리오>/legs/*.json`에서 `t_end − t_start < 10` sim 초이면서, 같은 기록의 `truth`
    (Gazebo 실제 위치 `[t, x, y, yaw]`, 판 기록을 시작한 때부터 끝날 때까지) 첫 점에서 가장 멀어진 거리가 0.05 m 미만.
    `t_start` · `t_end`는 goal을 보낸 sim 시각과 결과(또는 TIMEOUT 취소)를 받은 sim 시각이다(`tools/nav_bench/bench_node.py` `go` · `leg`).
    status는 가리지 않는다. 다시 보낸 판(retried)은 다시 보낸 쪽의 기록으로 본다. 0.05 m는 BLOCKED 판정의 움직임 문턱과 같다.
  - 한 controller의 판을 그 controller의 차례 순서(`t_start` 순)로 보아, 이런 판이 두 번 이어지면 그 controller를 멈춘다:
    다음 시나리오부터 그 controller 없이 돌고 `<OUT>/stopped.txt`와 `<OUT>/runs.txt`에 적어 보고한다. 이어짐은 같은 실행 안에서
    시나리오를 넘어서도 센다(앞 시나리오의 마지막 판과 다음 시나리오의 첫 판). 다른 controller는 그대로 돈다.
  - RPP(`FollowPathGoal`)가 멈추면 출발점으로 되돌아가기는 남은 controller 가운데 `FAM_CONTROLLERS`의 첫 것이 맡는다(`bench_node.py`가 목록의 첫 controller로 되돌아간다).
  - 판단 불가: 그 시나리오에서 controller의 판 기록이 잘렸거나(JSON을 못 읽음), 필요한 값(`controller` · `repeat` · `status` ·
    `t_start` · `t_end` · `truth`)이 없거나 `truth`가 비었거나, 판 수가 6보다 적으면 그 controller는 그 시나리오에서 판단하지 않고
    `<OUT>/runs.txt`에 "cannot judge"로 이유를 적는다. 그 controller를 멈추지 않고 이어짐 수를 0으로 되돌린다. 판단 도구가 통째로 실패해도 같다(모든 controller).
  - 한계: 한 시나리오(`run_bench.sh` 한 번, Gazebo 한 대 안에서 다섯 controller가 번갈아 돈다) 안에서는 끊지 않는다(사용자 규칙
    "돌고 있는 판은 끊지 않고"). 판단은 그 시나리오가 끝난 뒤 그 시나리오의 판 순서대로 한다. 그래서 시나리오 첫 두 판에서 이미 두 번이
    이어져도 그 controller는 그 시나리오의 6판을 다 돈다(최대 약 6 × 10 s = 1분 더).
  - controller가 모두 멈추면 `run_bench.sh`를 부르지 않고 실행을 멈춘다(빈 목록이면 설정 파일의 기본 controller가 돌기 때문).
  - 결정 기록(`<OUT>/runs.txt`, `<OUT>/stopped.txt`)을 쓰지 못하면 실행을 멈춘다.
  - 손으로 다시 부를 때(판 전 검토 뒤 고침): 실행은 시작할 때 `<OUT>/stopped.txt`를 읽어 앞 실행이 멈춘 controller를 뺀다. 읽지 못하면
    (대상이 없는 심볼릭 링크 포함) 아무 시나리오도 돌지 않고 멈춘다. 이어짐 수는 실행마다 0에서 센다(앞 실행의 마지막 판과 다시 부른 실행의 첫 판은 잇지 않는다).
- 같은 시나리오의 다섯 controller는 한 Gazebo 안에서 번갈아 돈다. 실행은 하나이고 칸 1에서 시나리오 다섯을 차례로 돈다.

## 4. 재는 것(표 양식, `tools/nav_bench/report.py`가 만든다)

본 표(시나리오 × controller, 판 = 6):

| 시나리오 | 컨트롤러 | 판 | 성공 | 시간 s (성공 판, 평균 ± SE) | 몸 여유 최소 m | 접촉 판 | BLOCKED | w 바뀜/분 | 각저크 RMS rad/s³ | 경로 오차 평균 m | 경로 오차 p95 m | CPU % | 주기 놓침 | 통로 밖 판 | 실시간 비 0.9 미만 판 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| a_hall | RPP | 6 | | | | | | | | | | | | | |
| a_hall | DWB | 6 | | | | | | | | | | | | | |
| a_hall | MPPI A3g | 6 | | | | | | | | | | | | | |
| a_hall | RL | 6 | | | | | | | | | | | | | |
| a_hall | RL+shim | 6 | | | | | | | | | | | | | |
| (e_corridor · d_robot · c_moving · q2e3도 같은 다섯 줄) | | | | | | | | | | | | | | | |

그 밖에 `report.py`가 그대로 내는 표: 길별 표(달린 길, 라이다 최소, 도리도리, 충돌 · BLOCKED 합 /분 /m, cmd 간격 p95), 시간 나누기(첫 명령까지, 제자리 회전, 멈춤, 주행, 주행 중 vx), 공정성(통로 판, 출발 오차, 옮긴 판, 다시 보낸 판), Welch 차이(시간, 달린 길, 몸 최소 거리, 도리도리 /분, 주행 vx), RPP 기준 짝 차이(같은 반복 번호).

## 5. 실행

창 3이 칸 1 차례에 돈다. 실행 하나가 시나리오 다섯을 차례로 돌고, 시나리오마다 칸 1(`~/ros2camp/.heavy_run.lock`, 도메인 88)을 스스로 잡고 놓는다
(heavy_slot.sh를 거치지 않는다. 칸 2는 Gazebo에 쓰지 않는다. 같은 OUT에 두 실행을 부르지 않는다: 둘째는 끝 코드 3으로 시작하지 않는다). WSL에서(Git Bash면 아래를 스크립트 파일에 넣고 `MSYS_NO_PATHCONV=1 wsl -e bash <파일>`):

```bash
W=/mnt/c/Users/pjw/ros2camp/wt/fam4b-1211
OUT=$HOME/gz_runs/nav_families_2026-12-11
mkdir -p $HOME/gz_runs
bash $W/results/2026-12-11/nav_families/run_families.sh $OUT a_hall e_corridor d_robot c_moving q2e3 > $OUT.log 2>&1
```

(OUT 폴더는 스크립트가 만든다. `mkdir -p $HOME/gz_runs`는 로그 파일 자리 때문이다.)

표 만들기(판 뒤):

```bash
cd $W
# 멈춤 등으로 돌지 않은 시나리오는 아래 목록 · --legs에서 뺀다(폴더가 없으면 report.py가 멈춘다)
# 주기 놓침은 launch 로그를 벽시계 시각으로 판에 대므로 시나리오마다 따로 만든다
for s in a_hall e_corridor d_robot c_moving; do
  python3 tools/nav_bench/report.py --config tools/nav_bench/scenarios.yaml --legs $OUT/$s/legs --base FollowPathGoal \
    --logs $OUT/$s/$s/launch_*.out --out results/2026-12-11/nav_families/main/$s
done
python3 tools/nav_bench/report.py --config results/2026-11-22/compare_012/q2e3.yaml --legs $OUT/q2e3/legs \
  --base FollowPathGoal --logs $OUT/q2e3/a_hall/launch_*.out --out results/2026-12-11/nav_families/q2e3
# 네 시나리오를 한 표·그림으로 볼 때는 로그 없이(주기 놓침 칸은 "-"): 주기 놓침은 위 시나리오별 표에서 옮긴다
python3 tools/nav_bench/report.py --config tools/nav_bench/scenarios.yaml --base FollowPathGoal \
  --legs $OUT/a_hall/legs $OUT/e_corridor/legs $OUT/d_robot/legs $OUT/c_moving/legs --out results/2026-12-11/nav_families/main
```

## 6. 시간 어림

11-22 실측(넷 × 6판 = 24판): a_hall 14.5분, e_corridor 14.5분, d_robot 20.5분, c_moving 24.3분, q2e3(넷 × 3판) 8분.
판 하나(되돌아가기 포함) 0.6 ~ 1.0분으로 다섯 × 6판 = 30판을 늘려 잡으면:

| 시나리오 | 어림(분) |
|---|---|
| a_hall | 18 |
| e_corridor | 18 |
| d_robot | 26 |
| c_moving | 30 |
| q2e3 | 20 |
| 합(칸 1에서 차례로) | 약 112 |

- 실행은 하나(칸 1, 차례로)라 벽시계도 약 112분(1시간 50분)이다. 시나리오마다 Gazebo를 띄우고 내리는 1 ~ 2분이 위 값에 들어 있다.
- 조기 종료가 없으므로 한 controller가 90 sim 초 제한을 6판 모두 채우면 그 시나리오에 약 9분(6판 × 90 s)이 더 붙는다.
  DWB 하나가 다섯 시나리오에서 모두 그러면 약 155분, 두 controller가 그러면 약 200분. "움직이지 않고 끝남" 두 번으로 멈춘 controller는 다음 시나리오부터 시간이 줄어든다.
- 칸을 기다리는 시간은 넣지 않았다.
