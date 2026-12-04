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

- `tt74_r1.sh`가 하는 일: bag(`BAG_MPPI_G=1 BAG_MPPI_DIAG=1`) · CPU 기록 → 스택 띄우기 → IDLE · launch 로그 줄(`MPPI G on` · `settle on` · B만 `regen on`, A에 `regen on`이 있으면 멈춤) → `ros2 param get` 셋(2.2절, 다르면 돌지 않음) → 배터리 50 % 미만이면 시작 안 함 → 출발 구간(RPP, 세지 않음) → 짝 여섯(A1 · B2 R C R C R C, B1 · A2 C R C R C R). 짝마다 앞에서 쓰로틀 · 50 ms 초과 · 배터리를 보고(쓰로틀 · 50 ms 초과면 멈춤, 40 % 미만이면 그 짝 뒤 멈춤), 짝 뒤에 운영자 메모(S2 · S4 · D1 · D4 · N)를 받는다. compute_ms가 고른 controller와 맞지 않으면 D5. D1 · D4 · D5가 있는 짝은 스택 끝에 같은 controller로 다시 돈다(2짝까지). 구간이 SUCCEEDED가 아니면 멈춘다(로봇이 구간 끝에 없으므로). 마지막 구간 뒤 줄자 확인(운영자 x y cm + `amcl_pose` 하나, 0.05 m 넘으면 `D2: 0.05 m 넘음`) → RPP로 되돌림 → `timeout -k 5 30` Nav2 PAUSE → 내리기 · 가져오기.
- 판 기록: `runs/legs_<TAG>.csv`(열 `pc_time,tag,stack,idx,pair,controller,leg,goal_x,goal_y,cli_s,status,counted,watch,redo_of`), `runs/notes_<TAG>.csv`(운영자 메모), `runs/run_<TAG>.log`, `robot/<TAG>`(bag), `robot/launch_<TAG>.log`, `robot/cpu_<TAG>.csv`.
- `tt74_order.sh`: 주문마다 `order_g.sh`를 `CTL=RPP|G MPPI_G_SETTLE=1 MPPI_G_REGEN=<0|1>`로 부른다(`order_g.sh`가 띄우고 2.2절 셋을 확인한 뒤 주문 R-001 한 건). 스택마다 4건을 ABBA 차례로 돈다(A1 · B2는 RPP G G RPP, B1 · A2는 G RPP RPP G). Ctrl+C로 그 주문을 끝내면 운영자에게 SHIPPED · P-1, 주문판 빔, 메모를 묻고 `runs/orders_<TAG>.csv`에 적는다. 판 기록에 `멈춤:`이 있거나 주문판이 비지 않았으면 다음 주문을 돌지 않는다.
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
| 파라미터 바이트 | `params_bytes.py --p1 <abed8b8b launch>` | regen 끔: default 13544 B · g 16443 B · g_settle 16481 B 모두 P1과 같음. regen 켬(g · g_settle): 차이는 `regenerate_noises: false → true` 두 줄뿐 |
| 12-03 실물 bag으로 분석 | `tt74_analyze.py r1 --tag 1203_g`(`642a6ac2`의 bag · 판 기록, libzstd로 풂) | 12-03 보고(`analysis/1203_g/summary.json`)와 같음. RPP · L1 · G: 구간 6/6/6, 회전 3.667 · 9.167 · 6.0 s, 넘김 11 · 28 · 23, 지나침 1 · 24 · 9, missed 0 · 26 · 22, G 재개입 2.909 s, G low_v 평균 0.247 s, 10 s 멈춤 0, D5 0, D1 bag 0. 요약 줄 없음(그 판은 PAUSE에 답이 없었다) |

- 요약 줄이 없으면 C2가 "판정 못 함"으로 가는 것은 `test_missing_summary_line_means_unsure_c2`가 확인한다. 12-03 판처럼 PAUSE가 답하지 않으면 TT-74도 C2를 정하지 못한다(7절).

## 6. 기준과 맞지 않거나 정하지 않은 곳 (1 ~ 5번은 주 세션이 12-05에 정했다)

1. **R2 판 수 (주 세션 결정, 12-05).** 6.2절 최소(후보 4건 · RPP 8건)는 그대로 두고, 2.4절을 "스택마다 주문 4건(controller마다 2건)"으로 고친다. 스택 안 차례는 ABBA다: A1 · B2는 R X X R, B1 · A2는 X R R X. `tt74_order.sh`가 이 차례로 4건을 돈다. 스택 넷이면 후보마다 4건, RPP 8건이 된다(판정 시험 `test_four_abba_orders_per_stack_meet_the_r2_minimum`). 처음 묶음은 스택마다 2건이라 최소에 늘 못 미쳤다.
2. **C2 범위: 스택 전체 (주 세션 결정, 12-05).** 예측 계산 시간은 토픽에 없고(`delay_comp_pred`는 `nav_msgs/Odometry`라 시간 필드가 없다) DelayCompShim 요약 줄(`calls`, `predict_us_mean`, `predict_over_500us`)에만 있다. 요약 줄은 controller_server가 deactivate될 때 그 프로세스 전체 값으로 한 번 찍힌다(`pode/pode_delay_comp/src/delay_comp_shim.cpp` `deactivate()`). 그래서 C2는 스택마다 따로 잰다. 그 스택 프로세스의 요약 줄 전부를 쓰고, 버린 구간 · 다시 돈 구간도 들어간다. 한 스택에 프로세스가 여럿이면(R2는 G 주문마다 하나) calls를 합치고, 평균은 calls로 가중하고, 0.5 ms 넘는 호출 수도 합친다. 1 %의 분모는 합친 calls다. 한 스택이라도 넘으면 탈락이다. 넘은 스택이 없더라도 요약 줄이 하나라도 없는 스택이 있으면 판정 못 함이다(6절 4번). RPP 주문 프로세스는 G를 부르지 않아(calls 0) 합치지 않는다. 판정 출력(`verdict.md`)에는 "C2 범위: 스택 전체"가 찍히고, JSON `c2_r1` · `c2_r2`에 스택별 값이 들어간다. G 실물 계획(`docs/mppi_delay_comp_real_plan_2026-12-03.md` 3절 표, 4절 상한)도 같은 요약 줄을 썼다.
3. **R2의 "스택"은 프로세스 넷이다.** `order_g.sh`를 주문마다 부르므로 주문마다 스택을 새로 띄운다. 같은 스택 이름의 네 주문은 같은 값(정착 · regen)이지만 controller_server 프로세스는 주문마다 다르다. 0절 2번(다른 후보는 다른 프로세스)은 지켜진다. C2는 위 2번처럼 합친다.
4. **R2 S3의 goal 좌표 (그대로 둠, 주 세션 결정).** 주문 판 기록에는 Nav2 goal 좌표가 없어서, `tt74_analyze.py r2`는 goal 창 끝 자세를 goal로 두고 `stall_far`를 센다. 이렇게 두어도 되는 까닭은 S3를 보는 구간이 성공 구간뿐이기 때문이다. 실패한 구간(goal이 SUCCEEDED가 아님)은 이미 S1로 실패이고, 성공한 구간의 끝 자세는 Nav2 goal 허용치 안에 있어 goal과 거의 같다.
5. **S4와 D4가 같은 짝에 있으면 (그대로 둠, 주 세션 결정).** 판정 스크립트는 S4 메모를 늘 실패로 센다. 3.1절 S4의 "외부 원인은 빼고 센다"보다 엄격하다. 실행서에는 주 세션이 "외부 원인 때문에 멈춘 것은 개입으로 적지 말고 D4로만 적는다"를 넣는다.
6. **D1 두 번째면 스택을 내림, D3 `_r` 이어 돌기, D6 식힌 뒤 다시 띄움**은 스크립트가 자동으로 하지 않는다. 운영자가 판 기록을 보고 스택을 다시 띄운다(새 TAG, 예 `1208_r1_A1_r`). 판정 스크립트는 TAG 끝의 `_r`을 떼고 같은 스택으로 합친다.
7. **메모는 짝 단위다.** 운영자 메모 하나가 그 짝의 두 구간에 함께 붙는다(D1 · D4로 두 구간을 함께 버리고, S2 · S4도 두 구간에 붙는다). 한 구간만 버리려면 메모 코드에 구간을 고를 칸이 더 있어야 한다.
8. **다시 돌기 구간을 버리지 않았을 때.** 5절은 버린 구간을 다시 돈다고만 한다. D1 메모가 있었지만 bag에서 보이지 않아 버리지 않으면, 이미 돈 다시 돌기 짝은 세지 않는다(실패가 있으면 그 실패는 센다).

## 7. 남은 위험

- 로봇 · 실제 ROS 그래프로는 한 번도 돌지 않았다. `ros2 param get` 출력 꼴(`Boolean value is: True`), `amcl_pose --field pose.pose.position` 출력 꼴, `battery/percent` 값 꼴은 가짜 ros2로만 확인했다.
- `analyze_r1`은 12-03 bag으로 돌려 12-03 값과 맞췄다(5절). 하지만 그 bag에는 정착 명령(`settle_cmd_n` 0)과 요약 줄이 없어서, 정착 재개입 계산과 요약 줄 읽기는 가짜 자료로만 확인했다. `analyze_r2`는 실물 주문 bag으로 돌려 보지 않았다.
- Nav2 PAUSE가 답하지 않으면(12-03 `1203_g`) 요약 줄이 남지 않고 C2 · settle 근거가 "판정 못 함"이 된다. `tt74_r1.sh`는 `timeout -k 5 30`으로 PAUSE를 한 번 건다. 요약 줄이 없을 때 다시 거는 동작은 넣지 않았다.
- 운영자 입력은 `/dev/tty`에서 읽는다. 터미널 없이(nohup 등) 돌리면 시작하지 않는다(끝 코드 2).
