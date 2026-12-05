# TT-74 실물 판 준비(묶음 · 판 · 분석 스크립트, 2026-12-05, 판 전)

- 브랜치 `exp/mppi-tt74-real-bundle-2026-12-05`(main `b5b850d8` 위). 로봇에 접속하지 않았고 Gazebo를 쓰지 않았다(가짜 ssh · DRY만).
- 기준: `docs/tt74_real_criteria_2026-12-07.md`(브랜치 `docs/tt74-real-criteria-2026-12-07` `7eda3b8c`) 7절 P1 ~ P5. 기준 문서는 고치지 않았다. 구현하다 찾은 기준과 맞지 않는 곳은 6절에 적었다.
- 실행서 `docs/real_week_runbook_2026-12-07.md`의 자리표시에 넣을 값은 4절이다.

## 1. 들어간 커밋과 충돌 해소 (P1)

| 순서 | 커밋 | 내용 |
|---|---|---|
| 1 | `4df44c33` merge `abed8b8b` | 정착 v3 실물 묶음. 바탕 `ae89155d` 위 6커밋: G 묶음 `1f7cf743` · `d2fa2e23`(= `exp/mppi-g-real-bundle-2026-12-03`), 정착 `03ff1ba8` · `f20b21c8` · `144fefb4` · `abed8b8b` |
| 2 | `c88de0a5` · `ccc3eec7` 도구 가져오기 | 판 분석 도구를 출처 그대로(2절) |
| 3 | `55400623` P2 | `MPPI_G_REGEN` 스위치와 시험 |
| 4 | `2ceab534` · `6079cae9` P3 ~ P5 | 판 · 분석 · 판정 스크립트와 시험 |

- [확정] 충돌 없음. main의 `ae89155d..b5b850d8`(48커밋)은 묶음이 바꾼 파일(`pode/pode_nav_config`, `pode/pode_delay_comp`, `tools/real_pode`, `tools/test`)을 건드리지 않았다(`git diff --stat ae89155d b5b850d8 -- <그 경로들>` 빈 출력). 그래서 12-04 main 변경(명령 유실 병합 `pode_fsm` · `fleet_core` 등)이 모두 남는다.
- [확정] `git diff --stat b5b850d8 <병합>`: 24 파일, 더한 줄 3824, 뺀 줄 10(뺀 줄은 묶음 파일 안 수정 줄). main 파일을 지운 것은 없다.
- [확정] `pode/pode_delay_comp`는 정착 v3 판정 코드 `d6f1a0a9`와 같다(`git diff --stat d6f1a0a9 HEAD -- pode/pode_delay_comp` 빈 출력).
- [확정] `tools/real_pode/deploy.sh` 패키지 목록에 `pode/pode_delay_comp`가 있다. `MPPI_G` · `MPPI_G_SETTLE` 경로(start.sh → real_pode.launch.py → nav2.launch.py → pode_nav_params)는 main 위에서 시험이 통과한다(5절).

## 2. 가져온 분석 도구 (출처, 내용 그대로)

| 파일 | 출처 |
|---|---|
| `results/2026-12-02/mppi_pi4_real/analysis/bagio.py` · `handoff_classify.py` · `rotshim_timeline.py`, `tools/test/test_handoff_classify.py` | `exp/mppi-0b6-2026-12-03` `642a6ac2` |
| `results/2026-12-03/mppi_0b6/real_plan/real_legs.py`(+시험), `results/2026-12-03/mppi_0b6/sim/hesitation.py`(+시험) · `g_valid.py`, `tools/nav_bench/shim_metrics.py` | 같음 |
| `results/2026-12-04/mppi_settle/scripts/settle_metrics.py`(+시험) | `exp/mppi-settle-v3-2026-12-04` `849f1ce3` |
| `results/2026-12-04/g_first_call/first_call.py`(+시험) | `exp/g-first-call-2026-12-04` `b7e17ed5` |
| `results/2026-12-08/tt74_real/scripts/order_g.sh`(+시험)의 바탕 | `exp/cpu-trim-2026-12-04` `0747a19c` |
| `tt74_r1.sh`의 바탕 | `exp/mppi-0b6-2026-12-03` `642a6ac2`의 `run_g.sh` |

- `tools/mppi_timing/timing_report.py`는 main에 있는 것(더 새 판)을 쓴다.

## 3. 스위치 (P2)

| 켜는 법 | launch 인자 | 파라미터 | launch 로그 |
|---|---|---|---|
| `MPPI_G=1 MPPI_G_SETTLE=1 MPPI_G_REGEN=0 ./start.sh pode2 0.12 0.10 1.5708` (스택 A) | `mppi_g:=true mppi_g_settle:=true`(regen 인자 없음) | P1 묶음과 바이트까지 같음 | `MPPI G on`, `MPPI G settle on` |
| `MPPI_G=1 MPPI_G_SETTLE=1 MPPI_G_REGEN=1 ./start.sh pode2 0.12 0.10 1.5708` (스택 B) | 위 + `mppi_g_regen:=true` | `FollowPathMPPI.regenerate_noises: true`, `FollowPathMPPI_G.regenerate_noises: true`. 다른 값은 같음 | 위 + `real_pode: MPPI G regen on, every MPPI controller regenerates its noises` |

- 값은 `1` · 빈 값 · `0`만 받는다. `MPPI_G=1`이 아니면 끝 코드 2(`MPPI_G_REGEN=1 needs MPPI_G=1 ...`), `NO_MOTION=1`과 함께면 끝 코드 2.
- `pode_nav_params.with_mppi_g_regen`은 controller 목록(`controller_plugins`)에서 `primary_controller` · `timed_controller` · `inner_controller` 가운데 하나가 `nav2_mppi_controller::MPPIController`인 블록 모두에 켠다. G가 없으면 `ValueError("mppi_g_regen needs mppi_g ...")`.

### 3.1 SSH가 끊길 때 (Codex 1회차 3번, 12-05)

| | 보장되는 것(스크립트 · 로봇이 스스로) | 운영자 몫 |
|---|---|---|
| R1 `tt74_r1.sh` 구간 도중 | goal은 로봇에서 `setsid -w env --default-signal=INT timeout -s INT -k 10 120 ros2 action send_goal ...`로 보낸다(출력은 로봇 `logs/goal_<TAG>_<구간>.log`). 새 세션이고 출력이 로봇 파일이라 SSH가 끊겨도 그 프로세스는 남는다. 120 s(구간 최대 시간, 2.3절)가 지나면 `timeout`이 SIGINT를 보내고, `ros2 action send_goal`은 SIGINT에 goal을 취소한다(Jazzy `ros2action/verb/send_goal.py`의 `_sigint_cancel_handler`, [확정: WSL Jazzy 소스]). 그래도 끝나지 않으면 10 s 뒤 SIGKILL. PC는 goal 도중 1 s마다 로봇에 `ping -c 1 -W 1`을 하고, 3번 잇달아 안 되거나 ssh가 255로 끝나거나 goal이 150 s 넘게 끝나지 않으면 `!!! 로봇 연결이 끊겼다 ... 지금 바퀴를 손으로 멈춰라(1.5절) !!!`를 찍고 스택을 멈춘다 | 그 줄을 보면 바로 바퀴를 손으로 멈춘다. 로봇 쪽 취소는 길게는 120 s 뒤라 그 사이 로봇은 Nav2대로 계속 간다. 연결이 돌아오면 `stop.sh`로 내렸는지 확인한다(스크립트의 내리기도 SSH가 필요하다). 끊긴 구간은 `legs_<TAG>.csv`에 `LINK_LOST` · `link_lost`로 남는다. 분석은 bag에 그 goal의 CANCELED · ABORTED나 10 s 멈춤이 있으면 실패로 세고, 없으면 D5로 버려 6.4 판정 못 함으로 보내며 앞 구간은 그대로 판정한다(6절 11번) |
| R1 구간 사이 | 로봇에 goal이 없어 움직이지 않는다 | 없음 |
| R2 `order_g.sh`(`tt74_order.sh`가 `ORDER_GUARD_S=900 LINK_WATCH=1`로 부름) | 띄운 뒤 로봇에서 `setsid bash -c 'sleep 900; Nav2 PAUSE; ./stop.sh'`를 켠다(로봇 쪽 주문 시간 제한, `logs/guard_<TAG>.log`). 켠 뒤 1 s 기다려 살아 있는지 보고, 죽었으면 판을 멈춘다. 내릴 때는 PAUSE · `stop.sh`가 된 뒤에만 그 프로세스 그룹을 끄고, 정말 죽었을 때(`kill -0`)만 `logs/guard_<TAG>.pid`를 지운다. `stop.sh`가 두 번 실패하면 시간 제한을 남기고 경고를 찍는다. 주문을 시작할 때 로봇에 `logs/guard_*.pid`가 남아 있거나 남았는지 묻지 못하면(ssh 실패) 시작하지 않는다(남은 시간 제한이 새 스택을 내릴 수 있다). PC는 주문 도중 1 s마다 ping, 3번 잇달아 안 되면 같은 줄을 찍고 판을 멈춘다(관제 launch에 INT) | R2의 Nav2 goal은 로봇의 `pode_fsm`이 보낸다. 주문 도중 연결이 끊기면 로봇은 지금 goal을 마치거나 900 s 뒤 시간 제한이 멈출 때까지 움직일 수 있다. 줄을 보면 바로 바퀴를 손으로 멈춘다 |

- [추측] 로봇 쪽 취소와 PAUSE는 로봇 안의 DDS로 가므로 PC 디스커버리 서버가 끊겨도 닿는다고 보았다(이미 서로 찾은 뒤). 실물로 끊어 본 적은 없다.
- [실물 확인 거리] 로봇의 `ros2 action send_goal`이 SIGINT에 정말 goal을 취소하는지는 실물로 보지 않았다. WSL 시험(`test_the_robot_side_time_limit_sends_sigint_even_when_the_parent_shell_dies`)은 같은 `setsid -w env --default-signal=INT timeout -s INT -k 10 <시간>` 줄로 가짜 CLI를 돌리고, 부모 셸을 HUP · KILL로 죽여도 시간이 다 되면 SIGINT가 닿는 것만 확인한다. 판 첫날 구간 하나에서 시간 제한을 짧게 걸어 Nav2 goal이 CANCELED로 끝나는지 본다.
- 끊김 판단(ping 3번, 약 3 s)은 이번에 새로 정한 값이다. 무선이 잠깐 끊겨도 스택이 멈출 수 있다(멈추는 쪽으로 틀린다).

## 4. 실행서 자리표시에 넣을 값

| 자리 | 값 |
|---|---|
| `<MPPI_SHA>` | 이 브랜치 끝(보고의 묶음 끝 SHA) |
| `<RUN_TT74>` | `$WT/rw-mppi/results/2026-12-08/tt74_real/scripts/tt74_r1.sh` |
| `<ORDER_TT74>` | `$WT/rw-mppi/results/2026-12-08/tt74_real/scripts/tt74_order.sh` |
| `<JUDGE_TT74>` | `$WT/rw-mppi/results/2026-12-08/tt74_real/scripts/tt74_judge_all.sh` |

판 명령(실행서에 붙일 꼴):

```bash
# R1 (화): 스택 하나씩. 운영자 메모와 줄자 값은 터미널에서 묻는다
for S in A1 B1 B2 A2; do
  STACK=$S TAG=1208_r1_$S SSH_MUX=1 bash <RUN_TT74> || { echo "멈춤: 스택 $S"; pode2_down; break; }
done
# R2 (수): 스택마다 주문 4건(ABBA). 주문마다 로봇이 P-1에 서면 Ctrl+C. 스크립트가 SHIPPED · 주문판 · 메모를 묻는다
for S in A1 B1 B2 A2; do
  STACK=$S TAG=1209_r2_$S SSH_MUX=1 OVER_SLOW_STOP=1 DOCK_STUB=1 bash <ORDER_TT74> || { echo "멈춤: 스택 $S"; pode2_down; break; }
done
# 판정(PC, ROS 환경): 판 폴더 results/2026-12-08/tt74_real 아래 robot/ · runs/를 읽고 analysis/verdict.md를 낸다
bash <JUDGE_TT74> --r1 1208_r1_A1 1208_r1_B1 1208_r1_B2 1208_r1_A2 --r2 1209_r2_A1 1209_r2_B1 1209_r2_B2 1209_r2_A2
```

- `tt74_r1.sh`가 하는 일: bag(`BAG_MPPI_G=1 BAG_MPPI_DIAG=1`) · CPU 기록 → 스택 띄우기 → IDLE · launch 로그 줄(`MPPI G on` · `settle on` · B만 `regen on`, A에 `regen on`이 있으면 멈춤) → `ros2 param get` 셋(2.2절, 다르면 돌지 않음) → 배터리 50 % 미만이면 시작 안 함 → 출발 구간(RPP, 세지 않음) → 짝 여섯(A1 · B2 R C R C R C, B1 · A2 C R C R C R). 짝마다 앞에서 쓰로틀 · 50 ms 초과를 보고(쓰로틀이면 그 앞 짝에 D6 메모를 남기고 멈춤, 50 ms 초과면 멈춤), 짝이 끝날 때마다(마지막 짝 포함) 배터리를 읽어 40 % 미만이면 다음 짝을 돌지 않는다(남은 짝이 없으면 적기만 하고 줄자 확인으로 간다). 짝 뒤에 운영자 메모(S2 · S4 · D1 · D4 · N)를 받는다. goal은 로봇에서 보낸다(3.1절). compute_ms가 고른 controller와 맞지 않으면 D5. D1 · D4 · D5가 있는 짝은 스택 끝에 같은 controller로 다시 돈다(2짝까지). 구간이 SUCCEEDED가 아니면 멈춘다(로봇이 구간 끝에 없으므로). 마지막 구간 뒤 줄자 확인(운영자 x y cm + `amcl_pose` 하나, 0.05 m 넘으면 `D2: 0.05 m 넘음`) → RPP로 되돌림 → `timeout -k 5 30` Nav2 PAUSE → 내리기 · 가져오기.
- 판 기록: `runs/legs_<TAG>.csv`(열 `pc_time,tag,stack,idx,pair,controller,leg,goal_x,goal_y,cli_s,status,counted,watch,redo_of`), `runs/notes_<TAG>.csv`(운영자 메모), `runs/run_<TAG>.log`, `robot/<TAG>`(bag), `robot/launch_<TAG>.log`, `robot/cpu_<TAG>.csv`.
- `tt74_order.sh`: 주문마다 `order_g.sh`를 `CTL=RPP|G MPPI_G_SETTLE=1 MPPI_G_REGEN=<0|1> ORDER_GUARD_S=900 LINK_WATCH=1`로 부른다(`order_g.sh`가 띄우고 2.2절 셋을 확인한 뒤 주문 R-001 한 건, 가져온 launch 로그를 `robot/launch_<주문 TAG>.log`로도 둔다). 스택마다 4건을 ABBA 차례로 돈다(A1 · B2는 RPP G G RPP, B1 · A2는 G RPP RPP G). Ctrl+C로 그 주문을 끝내면 운영자에게 SHIPPED · P-1, 주문판 빔, 메모를 묻고 `runs/orders_<TAG>.csv`에 적는다. 판 기록에 `멈춤:`이 있거나 주문판이 비지 않았으면 다음 주문을 돌지 않는다. 주문 중 Ctrl+C는 그 주문만 끝내므로(판 스크립트가 INT를 삼킨다), 2 ~ 4번째 주문 앞에서 `주문 N(ctl)을 시작할까(n이면 판을 멈춘다)`를 묻는다. 접촉 등으로 판 전체를 그만두려면 여기서 n을 친다. 그러면 `멈춤: 운영자가 주문 N 앞에서 그만뒀다. 남은 주문은 TAG=<TAG>_r로(FROM_ORDER=N)`를 찍고 끝 코드 1로 끝난다(위 반복문도 그 스택에서 멈춘다). 마지막 주문 뒤에는 묻지 않는다. 남은 주문은 `TAG=<TAG>_r FROM_ORDER=N`으로 부른다. G 주문 뒤에는 정착 요약 줄을 읽어 timeouts > settles/2이거나 줄이 없으면 멈춘다(6절 11번).
- `tt74_judge_all.sh`: TAG 끝(`_A1` 등, 뒤의 `_r` 표시는 뗌)에서 스택을 읽어 `tt74_analyze.py`로 스택 JSON을 만들고 `tt74_judge.py`로 판정한다. 결과 `analysis/verdict.json` · `verdict.md`.

## 5. 시험 수치

모두 WSL(Jazzy, ROS_DOMAIN_ID 95)에서 이 브랜치로 돌렸다. 로봇 · Gazebo 없음.

| 무엇 | 명령 | 결과 |
|---|---|---|
| 빌드 | colcon build `pode_nav_config pode_delay_comp pode_timing_shim pode_follow_wall`(의존 포함 9패키지, `-j4`, `nice`) | 9 패키지 끝, 실패 0 |
| `pode_nav_config` 시험(P2 regen 시험 14개 포함) | 설치 폴더를 source한 뒤 `pytest pode/pode_nav_config/test` | 199 통과, 0 실패 |
| 같은 시험, colcon test | `colcon test --packages-select ...` | 319개 중 실패 3(시험 2개 + 묶음 1줄): `test_follow_wall_*` 2개가 `pode_follow_wall`을 찾지 못함. `pode_nav_config` package.xml이 그 패키지에 의존하지 않아 colcon 시험 환경에 없다. 같은 시험이 윗줄에서 통과하므로 P2와 무관 [확정] |
| `tools/test`(start.sh · launch · bag_record · handoff_classify, regen 시험 6개 포함) | `pytest tools/test` | 277 통과, 3 건너뜀, 2 실패. 실패 둘(`test_deploy_copies_every_repo_dependency` · `test_deploy_rollback_marks_changed_files_newer`)은 이 worktree의 `.git` 파일이 Windows 경로라 WSL git이 저장소를 못 여는 탓. WSL에 새로 clone한 이 브랜치(`2ceab534`)와 main `b5b850d8`에서 둘 다 2/2 통과 |
| 가져온 도구 시험 | real_legs · hesitation · settle_metrics · first_call · handoff_classify | 41 통과 |
| tt74 스크립트 시험 | `pytest results/2026-12-08/tt74_real/scripts tools/test/test_handoff_classify.py` | 111개 중 110 통과 · 1 실패 → 고침(줄자 `-0.000` 찍힘, 가짜 ros2 `--once` 인자) 뒤 `test_tt74_r1.py` 21/21 |
| tt74 스크립트 시험, Codex 2회차 고친 뒤(12-05, WSL `nice -n 19`) | 파일마다 `pytest` | judge 56 · analyze 12 · order_g 28 · order 13 · r1 33, 모두 통과 |
| 파라미터 바이트 | `params_bytes.py --p1 <abed8b8b launch>` | regen 끔: default 13544 B · g 16443 B · g_settle 16481 B 모두 P1과 같음. regen 켬(g · g_settle): 차이는 `regenerate_noises: false → true` 두 줄뿐 |
| 12-03 실물 bag으로 분석 | `tt74_analyze.py r1 --tag 1203_g`(`642a6ac2`의 bag · 판 기록, libzstd로 풂) | 12-03 보고(`analysis/1203_g/summary.json`)와 같음. RPP · L1 · G: 구간 6/6/6, 회전 3.667 · 9.167 · 6.0 s, 넘김 11 · 28 · 23, 지나침 1 · 24 · 9, missed 0 · 26 · 22, G 재개입 2.909 s, G low_v 평균 0.247 s, 10 s 멈춤 0, D5 0, D1 bag 0. 요약 줄 없음(그 판은 PAUSE에 답이 없었다) |

- 요약 줄이 없으면 C2가 "판정 못 함"으로 가는 것은 `test_missing_summary_line_means_unsure_c2`가 확인한다. 12-03 판처럼 PAUSE가 답하지 않으면 TT-74도 C2를 정하지 못한다(7절).

## 6. 기준과 맞지 않거나 정하지 않은 곳 (1 ~ 5번은 주 세션이 12-05에 정했다)

1. **R2 판 수 (주 세션 결정, 12-05).** 6.2절 최소(후보 4건 · RPP 8건)는 그대로 두고, 2.4절을 "스택마다 주문 4건(controller마다 2건)"으로 고친다. 스택 안 차례는 ABBA다: A1 · B2는 R X X R, B1 · A2는 X R R X. `tt74_order.sh`가 이 차례로 4건을 돈다. 스택 넷이면 후보마다 4건, RPP 8건이 된다(판정 시험 `test_four_abba_orders_per_stack_meet_the_r2_minimum`). 처음 묶음은 스택마다 2건이라 최소에 늘 못 미쳤다.
2. **C2 범위: 스택 전체 (주 세션 결정, 12-05).** 예측 계산 시간은 토픽에 없고(`delay_comp_pred`는 `nav_msgs/Odometry`라 시간 필드가 없다) DelayCompShim 요약 줄(`calls`, `predict_us_mean`, `predict_over_500us`)에만 있다. 요약 줄은 controller_server가 deactivate될 때 그 프로세스 전체 값으로 한 번 찍힌다(`pode/pode_delay_comp/src/delay_comp_shim.cpp` `deactivate()`). 그래서 C2는 스택마다 따로 잰다. 그 스택 프로세스의 요약 줄 전부를 쓰고, 버린 구간 · 다시 돈 구간도 들어간다. 한 스택에 프로세스가 여럿이면(R2는 G 주문마다 하나) calls를 합치고, 평균은 calls로 가중하고, 0.5 ms 넘는 호출 수도 합친다. 1 %의 분모는 합친 calls다. 한 스택이라도 넘으면 탈락이다. 넘은 스택이 없더라도 요약 줄이 하나라도 없는 스택이 있으면 판정 못 함이다(6절 4번). RPP 주문 프로세스는 G를 부르지 않아(calls 0) 합치지 않는다. 판정 출력(`verdict.md`)에는 "C2 범위: 스택 전체"가 찍히고, JSON `c2_r1` · `c2_r2`에 스택별 값이 들어간다. G 실물 계획(`docs/mppi_delay_comp_real_plan_2026-12-03.md` 3절 표, 4절 상한)도 같은 요약 줄을 썼다.
3. **R2의 "스택"은 프로세스 넷이다. R2는 주문마다 프로세스가 새로 뜨므로 잡음 상태가 주문마다 처음부터다. R1은 스택 하나가 한 프로세스다.** 기준 7절 P5(`CTL=G|RPP`로 주문마다 띄우는 `order_g.sh`)를 따른 것이라 그대로 둔다(주 세션 결정, 12-05). `order_g.sh`를 주문마다 부르므로 주문마다 스택을 새로 띄운다. 같은 스택 이름의 네 주문은 같은 값(정착 · regen)이지만 controller_server 프로세스는 주문마다 다르다. 0절 2번(다른 후보는 다른 프로세스)은 지켜진다. C2는 위 2번처럼 합친다.
4. **R2 S3의 goal 좌표 (그대로 둠, 주 세션 결정).** 주문 판 기록에는 Nav2 goal 좌표가 없어서, `tt74_analyze.py r2`는 goal 창 끝 자세를 goal로 두고 `stall_far`를 센다. 이렇게 두어도 되는 까닭은 S3를 보는 구간이 성공 구간뿐이기 때문이다. 실패한 구간(goal이 SUCCEEDED가 아님)은 이미 S1로 실패이고, 성공한 구간의 끝 자세는 Nav2 goal 허용치 안에 있어 goal과 거의 같다.
5. **S4와 D4가 같은 짝에 있으면 (그대로 둠, 주 세션 결정).** 판정 스크립트는 S4 메모를 늘 실패로 센다. 3.1절 S4의 "외부 원인은 빼고 센다"보다 엄격하다. 실행서에는 주 세션이 "외부 원인 때문에 멈춘 것은 개입으로 적지 말고 D4로만 적는다"를 넣는다.
6. **D1 두 번째면 스택을 내림, D3 `_r` 이어 돌기, D6 식힌 뒤 다시 띄움**은 스크립트가 자동으로 하지 않는다. 운영자가 판 기록을 보고 스택을 다시 띄운다(새 TAG, 예 `1208_r1_A1_r`). 판정 스크립트는 TAG 끝의 `_r`을 떼고 같은 스택으로 합친다.
7. **메모는 짝 단위다.** 운영자 메모 하나가 그 짝의 두 구간에 함께 붙는다(D1 · D4로 두 구간을 함께 버리고, S2 · S4도 두 구간에 붙는다). 한 구간만 버리려면 메모 코드에 구간을 고를 칸이 더 있어야 한다.
8. **다시 돌기 구간을 버리지 않았을 때.** 5절은 버린 구간을 다시 돈다고만 한다. D1 메모가 있었지만 bag에서 보이지 않아 버리지 않으면, 이미 돈 다시 돌기 짝은 세지 않는다(실패가 있으면 그 실패는 센다).

9. **판정이 더 보는 것 (Codex 1회차, 12-05).** R2 주문마다 2.2절 확인(`param_ok`), G 주문의 예측 비율 · 정착 표시(6절 3번), R2 RPP 주문의 S1 ~ S4 실패(6절 6번)를 본다. goal 구간이 bag에 없는 주문은 성공으로 치지 않고 6.4 판정 못 함이며, R2 다 됨은 후보 주문 4건 · Nav2 goal 구간 8개 · RPP 주문 8건(goal 구간이 있는 것)을 모두 채워야 한다. D6은 쓰로틀 메모가 붙은 구간부터 그 스택 끝까지 버린다(실패는 버리지 않는다). D2로 뺀 스택도 S1 ~ S4 실패와 접촉은 안전 판정에 넣는다(RPP 실패는 6.6). S3 문턱은 10 s 포함(`>= 10.0`). compute_ms가 없으면 C1은 탈락이 아니라 6.4 판정 못 함. "두 스택"은 서로 다른 스택 이름 수로 센다(A1과 A1_r은 하나).

10. **판정이 더 보는 것 (Codex 2회차, 12-05).** R2 G 주문의 요약 줄에도 5절 정착 시간 초과 규칙(timeouts > settles/2면 6.5 판정 못 함, 딱 절반은 아님)을 건다. R2 주문마다 goal 구간이 정확히 2개여야 하고(합만 8이어서는 안 된다), RPP 주문도 2개인 것만 센다. goal 구간에 odom이 없으면 10 s 멈춤을 0으로 치지 않고 None(자료 없음)으로 두어 6.4 판정 못 함으로 간다. R1에서 연결이 끊긴 구간(`LINK_LOST`)은 S1 실패가 아니고 세지도 않으며 6.4 판정 못 함이다.

11. **판 도중 멈춤 · 끊긴 구간 (Codex 3회차, 12-05).** (1) `order_g.sh`는 로봇이 남은 가드 없음(`none`)을 답할 때만 시작한다. 남은 가드를 묻는 ssh가 실패하거나(255) 원격 셸이 답 없이 실패하면 "모른다"를 찍고 시작하지 않는다. (2) R1에서 끊긴 구간이라도 bag에 그 goal의 끝 상태 CANCELED · ABORTED가 있거나 그 goal 창(끝이 없으면 bag 끝까지)에서 10 s 멈춤이 보이면 버리지 않고 실패(S1 · S3)로 센다(5절 "버리지 않는 것"). 근거가 없으면 D5(통신 오류)로 버리고 6.4 판정 못 함이다. 끊긴 구간이 있으면 앞 구간들의 bag 창이 SUCCEEDED로 끝나고 창 끝 자세가 출발점보다 goal에 가까운지 보고, 어긋나면(앞 구간 status가 bag에서 빠져 한 칸 밀림) 분석을 멈춘다. (3) `tt74_order.sh` `FROM_ORDER=<1 ~ 4>`(기본 1): ABBA 순서표의 그 번호부터 돈다. 주문 TAG는 원래 번호(`<TAG>_o3_G`). 그만둘 때 `남은 주문은 TAG=<TAG>_r로(FROM_ORDER=N)`를 찍는다. (4) G 주문 뒤 `robot/launch_<주문 TAG>.log`의 마지막 `delay_comp_settle FollowPathMPPI_G:` 줄에서 timeouts > settles/2면 멈춘다. 줄을 읽지 못해도 멈춘다. 마지막 주문 뒤에도 멈춤(끝 코드 1)으로 끝나 실행서의 반복이 남은 스택을 띄우지 않는다. (5) R2 bag에 odom이 없어도 예외로 멈추지 않고 창마다 멈춤 None(6.4)으로 낸다. goal 구간 수가 2가 아닌 RPP 주문은 정상 RPP 8건이 따로 있어도 두 후보 모두 6.4 판정 못 함이다.

12. **f5332845 검토 고침 (Codex 12-05 오후 1회차).**
    - 가드 조회: `none`은 로봇에 `logs`가 없거나, 읽히는 폴더인데 `guard_*.pid`가 하나도 맞지 않을 때만 답한다. `logs`가 폴더가 아니거나 읽히지 않으면 `err`이고 "모른다"로 멈춘다(ls 오류를 "없음"으로 보지 않는다).
    - launch 로그: 가져오기 전에 같은 이름의 PC 사본을 지운다. 가져오지 못하면 `launch_<TAG>.log`를 두지 않고 `!!! launch 로그를 가져오지 못했다 !!!`를 찍는다(정착 확인이 "모름"으로 멈춘다. 옛 요약을 쓰지 않는다).
    - 창 순서 확인: 첫 구간도 끝 자세를 다음 구간(끊긴 구간 포함) goal과 견준다. 앞 구간이 하나뿐일 때 그 status가 빠져도 잡는다.
    - 근거 없이 끊긴 RPP 구간(D5)은 두 후보 모두에 6.4 사유를 붙인다(RPP는 함께 쓴다).
    - 남은 주문 TAG 안내: `<TAG>`에서 `<TAG>_r`, `<TAG>_r`에서 `<TAG>_r2`. `_r2`(또는 `_rN`)로 끝나면 "판정기 이름 규칙(_r · _r2)을 넘는다. 사용자에게 묻는다"를 찍는다.
    - R1 bag에 odom(map→odom)이 없으면 예외로 죽지 않는다. 회전 · 10 s 멈춤 · 넘김 · D1 bag 확인 · F1은 모름(None, 넘김 0)이라 6.4 판정 못 함이다. 고른 controller 확인과 끊긴 goal의 CANCELED · ABORTED 근거는 그대로 판정에 간다. 창 순서 확인은 상태만 본다.
    - (Codex 2회차, 9d6028dc 검토) 가져오기 전에 같은 TAG의 옛 `launch_<TAG>.log`도 지운다. launch 로그는 따로 가져와 scp 끝 코드가 0이 아니면 받다 만 파일을 버리고 "가져오지 못했다"로 간다. odom은 있고 map→odom이 없는 R1 bag도 정착 · 끊긴 구간 멈춤을 None으로 두고 예외로 죽지 않는다.

## 7. 남은 위험

- 로봇 · 실제 ROS 그래프로는 한 번도 돌지 않았다. `ros2 param get` 출력 꼴(`Boolean value is: True`), `amcl_pose --field pose.pose.position` 출력 꼴, `battery/percent` 값 꼴은 가짜 ros2로만 확인했다.
- `analyze_r1`은 12-03 bag으로 돌려 12-03 값과 맞췄다(5절). 하지만 그 bag에는 정착 명령(`settle_cmd_n` 0)과 요약 줄이 없어서, 정착 재개입 계산과 요약 줄 읽기는 가짜 자료로만 확인했다. `analyze_r2`는 실물 주문 bag으로 돌려 보지 않았다.
- Nav2 PAUSE가 답하지 않으면(12-03 `1203_g`) 요약 줄이 남지 않고 C2 · settle 근거가 "판정 못 함"이 된다. `tt74_r1.sh`는 `timeout -k 5 30`으로 PAUSE를 한 번 건다. 요약 줄이 없을 때 다시 거는 동작은 넣지 않았다.
- 운영자 입력은 `/dev/tty`에서 읽는다. 터미널 없이(nohup 등) 돌리면 시작하지 않는다(끝 코드 2).

## 8. 12-05 오후 추가 작업 결과 (계획 세션 지시 Gazebo 없는 줄 1번)

- 판정: **고침 끝, 시험 통과, 실물에서는 돌리지 않음**(로봇 접속 금지). 판정 기준 문서(`21a51756`)의 판정 · 문턱은 바꾸지 않았다. 느슨하게 한 것은 없다.
- 지시 넷: (1) `order_g.sh` 가드 확인 ssh가 실패하면 "모름"으로 보고 띄우지 않음, (2) R1 `LINK_LOST` 구간은 bag에 끝 상태 · 멈춤 근거가 있으면 기준 5절대로 실패, (3) `tt74_order.sh` `FROM_ORDER`와 판 도중 정착 확인(timeouts > settles/2면 멈춤), (4) odom 없음은 예외 대신 판정 못 함. 6절 11번 · 12번에 자세히 적었다.

| 커밋 | 한 일 | 시험(WSL, 다섯 파일) |
|---|---|---|
| `f5332845` | 지시 넷 + 창 순서 밀림 검사 | 174 passed(서브에이전트 보고, 주 세션 재확인 174 passed 780.73 s) [확정] |
| `9d6028dc` | Codex 오후 1회차 지적 여섯(가드 조회 내부 오류, 옛 launch 로그 재사용, 첫 창 밀림, 근거 없이 끊긴 RPP는 두 후보, `_r2` 안내, R1 odom 없음) | 184 passed(서브에이전트 보고) |
| `7de67ae6` | Codex 오후 2회차 지적 셋(같은 TAG 옛 launch 로그, scp 끝 코드, map→odom 없음) | 188 passed(서브에이전트 보고, 주 세션 재확인은 아래) |

- 주 세션 재확인(`7de67ae6`): WSL에서 다섯 파일 188 passed(777.37 s, `nice -n 15`), 모든 `.sh`가 `bash -n` 통과 [확정].
- Codex 검토(오후): 1회차 여섯 · 2회차 셋은 모두 고쳤다. 3회차(`9d6028dc..7de67ae6`) 지적 하나(PC 결과 폴더의 `rm -f`가 실패하면 옛 · 받다 만 launch 로그가 남아 정착 확인이 읽을 수 있다)는 12-06에 고쳤다(8.2절 2번).
- 실행서 검토(문서 1회, Codex)에서 찾은 판 스크립트 문제 하나: `order_g.sh`가 가드 멈춤처럼 주문을 띄우기 전에 멈춰도 `tt74_order.sh`는 `orders_<TAG>.csv`에 그 주문 줄을 쓴다(`tt74_order.sh:120`). 그 주문의 bag 폴더(`robot/<주문TAG>`)가 없어 `tt74_analyze.py r2`가 멈췄다. 12-06에 고쳤다(8.2절 1번): 이제 멈추지 않고 그 주문은 "판정 못 함"(6.4)이 된다.
- 실행서(`docs/real-week-runbook-2026-12-07`, `fa98505f`)의 4절 · 5.2절 문구와 묶음 커밋(`7de67ae6`)은 주 세션이 맞췄다.

### 8.1 정할 것

1. **R1 연결 끊김 구간을 실패로 셀지.** 지시대로 bag에 끝 상태(CANCELED · ABORTED)나 10 s 멈춤이 있으면 실패로 센다(기준 5절 "D5와 겹쳐도 시간 초과 · 멈춤은 실패"). 그런데 연결이 끊기면 운영자는 1.5절대로 바퀴를 손으로 멈추므로 로봇은 goal 밖에 10 s 넘게 서고, 120 s 뒤 로봇 쪽 timeout이 goal을 CANCELED로 끝낸다. 그래서 끊길 때 goal이 로봇에 닿아 있던 구간은 거의 늘 실패로 셀 것이다. 손으로 멈춘 탓의 실패를 후보 탓으로 볼지는 정책 문제다. bag 시각으로는 끊긴 때를 알 수 없어 끊기기 전 부분만 따로 볼 수도 없다.
2. `_r2` 판에서 또 그만두면 스크립트가 "사용자에게 묻는다"를 찍는다. 판정기 규칙(`(_r[0-9]*)?$`)은 `_r3`도 읽지만 지시대로 묻게 했다.
3. ~~bag 없는 주문 줄~~ 사용자 결정 ③으로 12-06에 정했다: 판정 못 함(8.2절 1번).

### 8.2 12-06 고침 (사용자 결정 ① · ③과 Codex 3회차 남은 지적, 판정 규칙 · 문턱은 바꾸지 않음)

1. **bag 없는 주문 줄은 "판정 못 함"이다 (사용자 결정 ③).** `orders_<TAG>.csv`에 줄은 있는데 `robot/<주문TAG>/` bag 폴더가 없으면(예: 가드가 띄우기 전에 멈춘 주문) `tt74_analyze.py r2`는 멈추지 않고 그 주문에 `no_bag: true`를 표시한다. `tt74_judge.py`는 그 주문을 성공으로도 실패로도 세지 않고(S1 실패로 세지 않는다) 두 후보 해당 쪽에 `6.4 R2 bag 없는 주문 [...]`을 판정 못 함 까닭으로 적는다. G 주문이면 그 스택의 후보만, RPP 주문이면 두 후보 모두다. 줄을 조용히 빼지 않는다. 다른 주문에서 본 실패(S1 ~ S4 · C1 · C2)가 있으면 그 후보는 그대로 탈락이다(6절: 본 실패가 없을 때만 판정 못 함). 손으로 볼 것: `verdict.md`의 "판정 못 함 까닭"에 `bag 없는 주문`이 나오면 그 주문 TAG가 정말 띄우지 못한 것인지, 아니면 bag을 PC로 가져오지 못한 것인지(`robot/`에 폴더가 있는지) 본다. 가져오지 못했다면 가져온 뒤 판정을 다시 돌린다. 띄우지 못한 주문이면 판정 못 함이 맞다. [확정: 시험 `test_r2_order_row_without_a_bag_is_unsure_not_a_failure`, `test_r2_order_row_without_a_bag_folder_is_marked_not_an_exception`].
2. **PC 결과 폴더의 옛 launch 로그 지우기 (Codex 3회차 남은 지적).** `order_g.sh`의 `pc rm -f`는 그 자리가 폴더이거나 지울 수 없으면 실패하고 옛 로그가 남았다. 이제 `pc_rm_logs`가 결과 폴더(`robot/`) 안에서 이름 하나씩만 지운다(폴더여도 그 이름만 `rm -rf`). 결과 폴더 경로가 비었거나 `/`이면, 이름이 비었거나 `/` · `.` · `..`을 담으면 지우지 않고 실패(1)한다. 지운 뒤에도 남아 있으면 `!!! 옛 ...을 지우지 못했다 !!!`를 찍고 launch 로그를 가져오지도 쓰지도 않는다. ~~그래서 손으로 볼 필요가 없다~~: 이 판(`db3f33b4`)에서는 지우지 못한 옛 로그가 그대로 남고 끝 코드는 130이라 정착 확인이 그 옛 요약 줄을 읽고 다음 주문으로 갈 수 있었다(Codex 4회차 지적 2, 8.3절 2번에서 고침) [확정: 시험 `test_old_launch_log_that_is_a_directory_is_removed_not_left_for_the_settle_check`, `test_cleanup_never_deletes_outside_the_result_folder`].
3. **연결 끊김(LINK_LOST) 구간 (사용자 결정 ①).** 코드는 이미 기준 5절 글자대로다: bag에 끝 상태 CANCELED · ABORTED가 있거나 그 goal 창에서 10 s 멈춤(`>= 10.0`)이 있으면 실패로 센다(버리지 않는다). 근거가 없으면 D5로 버리고 판정 못 함이다. 바꾸지 않았다. 시험을 더했다(`test_a_link_lost_candidate_leg_aborted_in_the_bag_is_a_failure`, `test_a_link_lost_leg_stall_of_exactly_ten_seconds_is_a_failure`; CANCELED · 멈춤 12 s · RPP ABORTED는 12-05 시험이 이미 있다). 8.1절 1번 그대로: 연결이 끊겨 손으로 바퀴를 멈추면 그 구간이 실패로 세어지는 일이 많다. 이것을 후보 탓으로 보는 것이 사용자 결정 ①이다.

### 8.3 12-06 Codex 4회차(`db3f33b4` 검토) 고침 (판정 규칙 · 문턱 · 사용자 결정 ① · ③은 바꾸지 않음)

1. **bag 없는 주문의 `stopped=1`을 50 ms 초과로 읽지 않는다.** `tt74_order.sh`의 `stopped`는 50 ms 초과만이 아니라 모든 멈춤이다(판 기록의 `멈춤:` 줄, 또는 끝 코드가 0 · 130이 아님). 그런데 `tt74_analyze.py`는 모든 `stopped=1`을 `over_slow_stop`으로 바꿔, 가드 확인으로 띄우기 전에 멈춘 bag 없는 G · RPP 주문 하나가 그 후보의 C1_r2를 실패로 만들었다(RPP 주문이면 그 스택 후보). 이제 bag 없는 주문은 판 기록에 `멈춤: MPPI 호출이 50 ms를 넘었다` 줄이 있을 때만 50 ms 초과로 센다(결정 ③: 판정 못 함) [확정: 시험 `test_r2_no_bag_order_stopped_by_the_guard_is_unsure_not_a_c1_failure`(G · RPP, orders csv → 분석 → 판정)]. **bag 있는 주문은 바꾸지 않았다(정할 것):** 쓰로틀 비트 · 감시 실패 세 번 · 연결 끊김(`LINK_WATCH`) · 시작 확인 실패(`멈춤:`)나 G compute_ms를 못 봄(끝 코드 4), 아래 2번의 지우기 실패(끝 코드 3)로 멈춘 bag 있는 주문도 `stopped=1`이라 지금은 50 ms 초과 멈춤(C1_r2 실패)으로 센다(`tt74_analyze.py` `order_record`, `tt74_order.sh:115-116`). 기준 0절 10번 · 4.1절 C1이 말하는 "50 ms 초과로 멈춤"과 다르다. 고치면 판정이 바뀌므로 사용자에게 묻는다. 그런 주문이 나오면 `run_<주문TAG>.log`의 `멈춤:` 줄로 까닭을 손으로 본다.
2. **PC의 옛 launch 로그를 지우지 못하면 그 주문은 멈춤(끝 코드 3)이다.** `pc_rm_logs`는 이름마다 따로 지운다(첫 이름이 실패해도 둘째를 지운다). 하나라도 남으면 `!!! 옛 <이름>을 지우지 못했다 !!!`와 `!!! 멈춤: PC의 옛 launch 로그를 지우지 못했다(...) !!!`를 찍고, 운영자가 Ctrl+C(130)로 끝냈거나 정상(0)으로 끝났어도 끝 코드 3으로 끝난다. `tt74_order.sh`는 이것을 멈춤으로 보고(0 · 130이 아님) 정착 확인 · 다음 주문으로 가지 않는다. `tt74_analyze.py`는 판 기록에 그 줄이 있거나 `orders_<TAG>.csv`의 끝 코드가 3이면(판 기록에 그 줄을 쓰지 못했을 때) 남은 `launch_<주문TAG>.log`를 읽지 않는다(요약 줄 없음 → G 주문은 C2 모름, 6.4 판정 못 함). 그래서 옛 로그를 지금 판 것으로 읽는 일은 없다: 손으로 볼 필요가 없다. 그 줄이 나오면 결과 폴더(`robot/`)의 권한 · 링크를 고치고 남은 주문부터 다시 돈다 [확정: 시험 `test_old_launch_log_that_cannot_be_deleted_stops_the_order_before_the_settle_check`(읽기 전용 `robot/`, 진짜 `order_g.sh` + `tt74_order.sh`, 가짜 Ctrl+C), `test_a_refused_first_name_does_not_skip_the_second`, `test_order_whose_old_launch_log_could_not_be_deleted_does_not_read_it`].
3. **결과 폴더가 링크면 띄우지 않고 지우지도 않는다.** `order_g.sh`는 시작 전에 `robot/`이 링크이거나 폴더가 아니면 로봇에 아무것도 보내지 않고 끝 코드 2로 끝난다(정리의 가져오기 `scp`가 링크 너머 같은 이름 파일을 덮어쓰지 않게). 시작 뒤에 바뀐 경우도 `robot/`이 링크이거나 진짜 폴더가 아니거나 그 실제 경로가 판 폴더 실제 경로 바로 아래가 아니면 `pc_rm_logs`는 하나도 지우지 않고 실패한다(2번대로 멈춤) 검사와 `rm` 사이에 다른 프로세스가 링크로 바꾸는 경쟁은 막지 않는다(판 도중 누가 결과 폴더를 바꾸는 일은 없다고 본다) [확정: 시험 `test_a_symlinked_result_folder_stops_before_the_robot_starts`, `test_pc_rm_logs_refuses_a_symlinked_result_folder`, 끝 코드 보존 `test_a_delete_failure_keeps_an_earlier_stop_code`].
4. **`DRY=1`은 관제 pid 파일(`runs/.fleet_<TAG>.pid`)을 지우지 않는다.** 같은 TAG로 진짜 주문이 도는 중에 DRY로 확인해도 그 주문의 멈추기(`stop_run`)가 쓰는 파일이 남는다 [확정: 시험 `test_dry_run_never_deletes_the_pid_file_of_a_real_order`].
5. **R1 끊긴 구간에 적은 운영자 메모를 넘긴다.** 전에는 끊긴 구간(`LINK_LOST`) 줄의 S2 · S4가 늘 거짓이라, 끊긴 구간에 접촉(S2)이나 판정 개입(S4)을 적어도 bag에 끝 상태 · 10 s 멈춤이 없으면 D5로 버리고 판정 못 함이 됐다. 이제 그 구간 메모(S2 · S4 · D1 · D4 · D6)를 넘기고, S2 · S4가 있으면 실패다(실패가 판정 못 함을 이긴다). 결정 ①(끝 상태 · 10 s 멈춤이 있으면 실패, 근거가 없으면 D5)은 그대로다 [확정: 시험 `test_a_note_on_a_link_lost_leg_without_bag_evidence_makes_it_a_failure`(S2 · S4 따로, 분석 → 판정)].

#### 8.3 남은 것 (고치지 않음, 주 세션 결정 12-06 · 고치기-검토 세 번 한도)

- **결과 폴더를 판 도중 링크로 바꾸는 경쟁.** 주문 도중 `robot/`이나 판 폴더가 링크로 바뀌면 검사(`order_g.sh` 시작 전 검사, `pc_rm_logs`의 검사)와 `rm` · `scp` 사이에 링크 너머를 지우거나 덮어쓸 수 있다(`order_g.sh:101` · `110` · `126` · `185` 근처). 위협 모델 밖이라 고치지 않는다: 운영자 한 사람의 PC이고 다른 프로세스가 이 폴더에 쓰지 않는다. 시작 전에 이미 링크이거나 폴더가 아니면 띄우지 않는다(8.3절 3번).
- **앞 멈춤 끝 코드(1 · 4)와 판 기록 쓰기 실패가 겹친 경우.** 판이 이미 1(멈춤)이나 4(G compute_ms 못 봄)로 끝나 끝 코드가 3으로 바뀌지 않고, 게다가 `run_<주문TAG>.log`에 지우기 실패 줄도 쓰지 못하면, 분석은 남은 옛 `launch_<주문TAG>.log`를 읽을 수 있다. 고치지 않는다: 세 실패(앞 멈춤 · PC 결과 폴더 지우기 실패 · 판 기록 쓰기 실패)가 함께 나야 하고, 그 주문은 이미 멈춤이라 `tt74_order.sh`가 다음 주문 · 정착 확인으로 가지 않는다. 분석 전에 `run_<주문TAG>.log`가 비었거나 없으면 손으로 본다.
- **bag 없는 주문의 판 기록 50 ms 초과 줄 · S2 · S4 메모.** bag 없는 주문이라도 판 기록에 `멈춤: MPPI 호출이 50 ms를 넘었다` 줄이 있으면 C1 실패로, S2 · S4 메모는 실패로 센다(기록된 사실이라 그대로 둠). 결정 ③("판정 못 함")을 이 경우까지 넓힐지는 사용자에게 묻는다.
- **bag 있는 주문의 `stopped=1`을 50 ms 초과 멈춤으로 셈**(8.3절 1번): 사용자에게 묻는다.
