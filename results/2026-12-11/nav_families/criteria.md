# 네 controller 계열 비교: 재는 것과 표 양식 (판 전에 커밋, 2026-12-11)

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
- 11-22와 다른 점(값을 그대로 견주지 않는다): 경기장 v7 진열대 자리가 바뀌어 `scenarios.yaml`의 장애물 y가 0.016 m 안쪽으로 옮겨졌다(b4d17b9 → 지금), 기준 브랜치(좁은 틈 costmap), 집 PC에서 Gazebo 두 판이 동시에 돌 수 있음.

## 3. 판정과 유효 판 규칙(11-22와 같음)

- 성공 = Nav2 SUCCEEDED이면서 Gazebo 실제 위치가 goal에서 0.10 m 안. 판 제한 90 sim 초(넘으면 실패, goal 취소).
- 충돌(접촉) = 몸 발자국과 장애물 면의 실제 거리 0.005 m 이하. 움직이는 장애물이 서 있는 우리를 친 것도 센다.
- BLOCKED = 10 s 동안 실제 위치가 0.05 m보다 덜 움직이면 한 번.
- 3 sim 초 안에 움직이지도 않고 ABORTED면 한 번 다시 보낸다(retried로 남김). 출발점이 0.03 m · 5°보다 틀어지면 Gazebo에서 옮긴다(replaced로 남김).
- 통로 판: 계획 경로와 실제 궤적이 모두 corridor_band 안. 첫 표는 길(통로/밖)로 나눠 적고, Welch 차이는 통로 밖 판을 뺀다.
- 실시간 비(sim 시간 / 벽시계 시간) 0.9 미만 판은 칸마다 수를 적고 판정에서 빼지 않는다. 그런 판 때문에 다시 돌지 않는다.
- 칸(시나리오 하나)이 Nav2를 못 띄우거나 반복을 다 마치지 못하면 이유를 적고 그 칸만 한 번 통째로 다시 돈다. 다시 돈 것도 README에 적는다.
  다시 돌기는 자동이 아니다: 창 3이 `run_families.sh $OUT <그 시나리오>`를 한 번 더 부른다. 다시 돌 때 `run_families.sh`가 있던 `<OUT>/<시나리오>`를 `<시나리오>.old-<시각>`으로 옮기므로 앞 판과 섞이지 않는다.
  옮기지 못하면 판을 돌지 않고 칸 프로세스 실패로 센다. 그때는 남아 있는 옛 판으로 조기 종료를 판단하지 않는다.
- 시나리오 잠금: 시나리오마다 `<OUT>/<시나리오>.lock`을 `flock -n`으로 잡는다(`.old`로 옮기기 전에). 다른 실행이 쥐고 있으면
  그 폴더를 건드리지 않고 그 시나리오를 건너뛰고 `<OUT>/runs.txt`에 적는다. 이것은 실패로 세지 않고 실행은 다음 시나리오로 간다
  (같은 시나리오를 두 실행에 넘긴 실수라 한쪽이 돌면 충분하다. 건너뛴 쪽은 다시 부르지 않는다).
- 조기 종료(`docs/시험_단계_안내.md` 2절 4번, 이 비교에서 새로 둔 규칙). 판 전에 정해 두고 결과를 본 뒤 바꾸지 않는다.
  - controller 빼기: 칸이 끝날 때마다 그 칸에서 controller별 앞 3판이 모두 같은 실패(SUCCEEDED가 아닌 같은 status)면
    그 controller를 `<OUT>/excluded.txt`에 적는다. 두 실행 모두 시나리오를 시작하기 전마다 이 파일을 읽어, 다음 시나리오부터 모두 뺀다.
    뺀 controller는 다시 부르지 않는다(뺀 뒤의 시나리오는 그 controller 없이 끝난다). 판이 셋보다 적게 잡히면 이 규칙은 쓰지 않는다.
  - 전체 멈춤: 뺄 controller가 RPP(되돌아가기 담당)면 `<OUT>/STOP_ALL`을 만든다. 두 실행 모두 다음 시나리오를 시작하기 전에 이 파일을 보고 멈춘다.
  - 이미 도는 시나리오는 끊지 않는다(사용자 규칙 "돌고 있는 판은 끊지 않고"). 한 Gazebo 안에서 번갈아 돌므로 칸 중간에 controller를 빼지도 않는다.
  - 칸 프로세스(`run_bench.sh` 또는 옮기기)가 연달아 두 번 실패하면 원인을 가리지 않고 그 실행을 멈추고 기록한다.
- "같은 실패 두 번이면 멈춤"(`docs/시험_단계_안내.md` 31행)의 적용 범위 — **창 3 해석, 사용자 확인 대기**:
  이 규칙은 도구 · 칸 프로세스 실패(Nav2가 안 뜸, 칸이 중간에 죽음, 폴더 옮기기 실패)에 쓴다. 이 비교에서 controller 판의 TIMEOUT · ABORTED는
  재는 자료라 판 두 번 실패로 칸을 멈추지 않는다. 같은 controller가 되풀이해 실패하는 경우는 위의 "앞 3판 같은 실패면 뺌" 규칙이 맡는다.
- 같은 시나리오의 다섯 controller는 한 Gazebo 안에서 번갈아 돌므로 두 칸 병렬은 시나리오 단위로만 나눈다(controller를 칸에 나누지 않는다).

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

창 3이 무거운 작업 잠금 순서 9번에 돈다. WSL에서(Git Bash면 아래를 스크립트 파일에 넣고 `MSYS_NO_PATHCONV=1 wsl -e bash <파일>`):

```bash
W=/mnt/c/Users/pjw/ros2camp/wt/fam4-1211
OUT=$HOME/gz_runs/nav_families_2026-12-11
# 칸 A, 칸 B를 따로(동시에) 부른다. 각 줄이 시나리오마다 heavy_slot.sh 칸 하나를 잡고 놓는다
bash $W/results/2026-12-11/nav_families/run_families.sh $OUT c_moving q2e3          > $OUT.A.log 2>&1 &
bash $W/results/2026-12-11/nav_families/run_families.sh $OUT d_robot a_hall e_corridor > $OUT.B.log 2>&1 &
wait
```

(OUT 폴더가 없으면 스크립트가 만든다. 로그 파일 자리 때문에 `mkdir -p $HOME/gz_runs`가 먼저 있어야 한다.)

표 만들기(판 뒤):

```bash
cd $W
# 조기 종료 등으로 돌지 않은 시나리오는 아래 목록 · --legs에서 뺀다(폴더가 없으면 report.py가 멈춘다)
# 주기 놓침은 launch 로그를 벽시계 시각으로 판에 대므로, 동시에 돈 다른 시나리오의 로그가 섞이지 않게 시나리오마다 따로 만든다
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
| 합(한 칸으로 차례로) | 약 112 |

- 두 칸(A: c_moving + q2e3 ≈ 50분, B: d_robot + a_hall + e_corridor ≈ 62분)이면 벽시계 약 60 ~ 75분. 두 Gazebo가 같이 돌면 실시간 비가 떨어져 벽시계 시간이 늘 수 있다(판정은 sim 시간).
- DWB가 막혀 90 sim 초 제한을 자주 채우면 시나리오마다 최대 약 9분(6판 × 90 s)이 더 붙는다: 최악 합 약 155분.
- 칸을 기다리는 시간은 넣지 않았다.
