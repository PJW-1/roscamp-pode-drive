# A3g + NavFn / Smac 2D Gazebo 판 전 기준 (12-12 창 3)

판을 돌기 전에 이 문서를 커밋한다. 결과를 본 뒤에는 기준을 바꾸지 않는다. 바꿔야 하면 9절에 시각 · 까닭과 함께 적고, 바뀐 기준으로 낸 판정은 따로 적는다.

## 1. 목적과 결과 쓰는 법

- 사용자 12-12 20:10 지시(집 PC 잠금 5번, 월요일 5단계 근거). `exp/smac2d-2026-12-10`의 Gazebo 비교는 controller가 RPP로 고정이었고(Smac 2D 후보: 구간 시간 합 50.6 ≤ 51.5 s, 제자리 회전 합 593 ≤ 616°), 시연 controller A3g와 Smac 2D를 함께 돌린 적은 없다. A3g의 "멈칫"은 가던 중 제자리 회전이고 Gazebo에서도 나온다(감속 회전 구간 판에서 A3g 25번).
- 이 판은 A3g + Smac 2D가 A3g + NavFn보다 안전을 잃지 않으면서, 가던 중 제자리 회전을 줄이고 구간 시간을 늘리지 않는지 본다.
- 결과 쓰는 법:
  - **후보**이면 `docs/monday_1214/nav_1214b.md`(1214b 판) 5단계를 A3g + Smac 2D 한 칸으로 적는다.
  - **후보 아님 · 판정 불가**이면 5단계는 건너뛰고 NavFn 그대로라고 적는다.
  - 어느 쪽이든 결과 표를 붙여 창 2에 넘긴다. main 병합 · 실물 · 배포는 하지 않는다.

## 2. 트리와 실행 틀

- 시험하는 코드: `release/demo-1214b`의 코드 커밋 **823741704**(README 맨 위: 7a7a03f93은 그 위에 README만 고침). 이 브랜치 `exp/a3g-smac2d-gz-2026-12-12`는 823741704에서 갈라졌고, `pode/` · `tools/real_pode/` · 지도는 손대지 않는다.
  - 12-12 21시대 `release/demo-1214b`의 끝이 0cb3a0378로 바뀌었다(창 1의 959a88d48 · e21041ecb를 더함). 823741704와의 코드 차이는 `tools/real_pode/real_pode.launch.py` 6줄(실물 launch, 시뮬은 쓰지 않음)과 `pc/fleet_core` 시험 자료 · 시험 파일뿐이다(`git diff --stat 823741704 0cb3a0378 -- . ':(exclude)*.md'`). 그래서 이 판은 823741704 그대로 돌고, 결과는 0cb3a0378에도 쓴다.
- controller는 A3g(`FollowPathMPPI_G_settle_A3_e_f_g`) 하나로 고정한다. 계획기만 NavFn / Smac 2D로 바꾼다. 두 설정의 값은 1214b 실물 스위치에서 그대로 뽑는다:
  - `scripts/make_overrides.py`가 `tools/real_pode/make_params.py`의 `write_params(speed 0.12, nav_ctl a3g, planner navfn|smac2d)`(= `start.sh`의 `NAV_CTL=a3g NAV_PLANNER=...`)로 실물 사본을 만들고, 그 사본의 controller 목록 · A3g 블록 · 전역 계획기 `GridBased` 블록만 `overrides/a3g_navfn.yaml` · `a3g_smac2d.yaml`로 옮긴다. 나머지 Nav2 값은 시뮬 설정(`sim_nav_params`) 그대로다.
  - A3g 블록은 감속 회전 구간 판의 시뮬 A3g(`mppi_a3h.yaml`)와 같은 값이다(사슬 RotationShim → TimingShim → DelayCompShim → MPPI).
  - 시뮬은 덮어쓰기를 깊이 합치므로(`launch_parts.merge`) Smac 2D 칸의 `GridBased`에 NavFn 전용 키 `use_astar: false`가 남는다. Smac 2D는 이 키를 읽지 않는다. 실물 사본에는 이 키가 없다.
- 시험 도구(시뮬 · 벤치 전용, 로봇 코드 아님)는 감속 회전 구간 판(`feat/turn-band-shim-2026-12-12`)의 것을 옮겼다. 그 판과 같은 조건으로 A3g의 멈칫을 재려는 것이다.
  - `tools/nav_bench/` 전체(돌아가기 controller `back_controller`, 칸 실행 `tune_cell.sh` 등). 여기에 `exp/smac2d-2026-12-10`의 `static_always`(서 있는 장애물을 판 사이에도 둠) 한 가지를 더했다.
  - 명령 응답 모형 `cmd_response`(지연 + 1차 응답, `sim/fleet_gz_sim/fleet_gz_sim/cmd_response.py` · `cmd_response_node.py`와 `one_pode.launch.py` · `launch_parts.py`의 연결). 인자를 비우면 꺼지고, 그때는 823741704와 같은 launch가 된다.
  - 사슬 실행기 `results/2026-12-09/mppi_v2/scripts/v2_chain.sh`, 집 PC 환경 · 판 전 확인 `results/2026-12-11/mppi_a3h/scripts/home_env.sh` · `precheck_home.sh`, 판정 도우미 `results/2026-12-03/mppi_a4/sim/a4_analyze.py`, `results/2026-12-12/turn_band/scripts/tb_judge.py`, `results/2026-12-10/smac2d/gz/gz_summary.py`.

## 3. 판 조건

- 장면 여섯(`scenes/`, `scripts/make_a3g_scenes.py`가 만든다):
  - smac2d 비교 장면 다섯 `e3q2_cart_aisle`, `me_q2`, `e3q2_cart_side`, `oo_oi`, `oi_me`: `exp/smac2d-2026-12-10`의 장면 파일에서 controllers만 A3g로 바꾸고, 돌아가기를 RPP(`FollowPathGoal`)로 두고, 이 벤치에 없는 기록 키 둘(`record_kept`, `record_costmap`)을 뺐다. 출발 · goal · 장애물 · 판정 값 · `static_always`는 그대로다.
  - 감속 회전 구간 판 장면 `tb_drop`: controllers만 A3g 하나로 줄였다.
- 설정 둘: NavFn(`a3g_navfn.yaml`), Smac 2D(`a3g_smac2d.yaml`). 칸 = 장면 × 설정, 칸마다 launch 한 번에 A3g 5판.
- 순서(`plan.txt`): 장면 순서는 위와 같다. 장면마다 앞 설정을 바꾼다(첫 장면 Smac 2D → NavFn, 둘째 NavFn → Smac 2D, …).
- 공통 조건(`scripts/run.sh`): 명령 응답 모형 `v_delay=0.03,v_tau=0.065,w_delay=0.03,w_tau=0.072`, 모델 각가속도 한계 20 rad/s²와 odom 30 Hz(`sim_angular_accel:=20`, `sim_odom_hz:=30`; 셋 다 v2_chain.sh 값이고 감속 회전 구간 판 `TB_drop`의 launch와 같음), 전역 1 cm 지도(`nav_map_variant:=a1`), 라이다 잡음 0.003, `mppi_auto:=false`, 길 유지 노드 켬(1214b 운반 로봇 기본), 잰 구간 뒤 출발점으로 돌아가기는 RPP(재지 않음), ROS 도메인 92, localhost만, 칸 1 잠금(`~/ros2camp/.heavy_run.lock`)을 차례대로 기다려 쥔다.
- 판 전 확인(`scripts/check.py`와 `run.sh`, 통과해야 시작): 다섯 패키지가 이 설치본에서 오고 `nav2_smac_planner`가 깔려 있다. 설치본의 시뮬 launch · 모델 xacro · 응답 노드 · Nav2 설정이 작업 트리와 같고, 응답 노드 실행 파일이 깔려 있다. 설치본 xacro를 `angular_accel:=20 odom_hz:=30`으로 펼치면 DiffDrive에 각가속도 한계 20과 odom 주기 30이 들어간다. 판정 도구 `judge.py` · `test_judge.py`가 있다. 덮어쓰기 · 장면이 만드는 스크립트의 결과와 같다. 덮어쓰기를 합친 controller 목록 끝이 A3g이고, 계획기 플러그인이 설정대로이며, 두 설정의 A3g 블록이 같다.

## 4. 유효 판과 다시 돌기

- 유효 판: 구간 기록(`legs/*.json`)이 있고, 실시간 비(`a4_analyze.rtf`, 감속 회전 구간 판과 같은 계산)가 있으며 0.9 이상이고, 참 자세가 잰 구간 전체를 덮는 판(`gz_summary.truth_covered`).
- 무효 판:
  - 실시간 비 < 0.9, 실시간 비를 셀 수 없는 판, 참 자세가 구간을 덮지 못한 판.
  - 메모리 가드가 칸을 멈춰 기록이 아예 생기지 않은 판(칸의 유효 판과 무효 판을 더해도 5가 안 되는 만큼).
- 무효 판은 같은 번호 자리를 다시 돈다. 그 칸에서 모자란 수만큼 `<칸>_r1` 줄을 든 계획 파일로 다시 돌린다(`AS_PLAN`). 판정은 앞 칸의 유효 판에 `<칸>_r1`의 유효 판을 순서대로 채워 5판을 만든다. 보충 판의 번호표(예: `merge_cell`의 100 + 번호)는 판정에 쓰지 않는다: 판정은 칸 5판의 합 · 최솟값 · 평균만 쓴다.
- 멈춤(사용자 12-12 15:00 공통 규칙): 불합격은 기록하고 뒤 칸은 이어서 돈다. 같은 일에서 같은 실패가 두 번(도구 · 안전)일 때만 멈춘다.
  - 사슬 실행기의 멈춤(불완전 launch 두 번, 메모리 가드, 판 전 확인 실패)은 그대로 둔다.
  - 사슬 실행기는 조기 종료가 두 칸에서 나오면 단계를 멈춘다. 두 칸의 실패가 같은 종류(벤치 결과 상태와 `a4_analyze` 실패 갈래가 같음)이면 그대로 멈춘다. 다르면 사슬을 다시 시작한다(끝난 칸은 건너뜀).
- 사슬 실행기의 조기 종료(칸의 앞 3판이 모두 같은 실패면 그 칸을 끊음)는 그대로 둔다. 조기 종료한 칸의 판도 위 유효 판 규칙으로 가른다.
  - Smac 2D 칸: 유효 판 가운데 실패가 있으면 6절 1번 실패다(다시 돌지 않음). 유효 판에 실패가 없으면(실패가 모두 무효 판) 모자란 판을 다시 돈다.
  - NavFn 칸: 비교 기준(거리 · 회전 · 시간)이 5판을 채우지 못하므로, 유효 판에 실패가 있으면 판정 불가다. 유효 판에 실패가 없으면 모자란 판을 다시 돈다.
- 장면마다 두 설정은 launch를 따로 띄운다(전역 계획기는 launch 인자로만 바뀜). 그래서 판마다가 아니라 장면마다 앞 설정을 바꾼다(사용자 지시 "앞 설정을 장면마다 바꿈" 그대로).

## 5. 지표 (판마다, 잰 구간 A3g 판만)

- 성공: 벤치 결과 `SUCCEEDED`이고 `tools/nav_bench/metrics.leg_metrics`의 `ok`.
- 접촉: 참 자세(`/pode1/sim/truth`)의 몸 다각형(`metrics.footprint()`)과 진열대 · 벽 · 장애물 상자 사이 최소 거리(`leg_metrics`의 `body_min_m`)가 **0 m 이하**인 판.
- 10 s 멈춤: 10 s 동안 0.05 m를 못 움직인 일(`leg_metrics`의 막힘, 장면 파일 `blocked_window_s` · `blocked_move_m`).
- 카트까지 몸 최소 거리: `gz_summary.cart_min`(그 장면의 장애물 상자까지). 장애물이 없는 장면은 없음.
- 모서리까지 몸 최소 거리: `gz_summary.corner_min`(진열대 모서리 점까지).
- 가던 중 제자리 회전 횟수: `tb_judge.in_drive_turns`(TimingShim `compute_ms`로 나눈 회전 조각 가운데 가는 중 · 그 밖이고, 출발 자리에서 0.05 m 밖에서 시작한 것. 출발 · 도착 회전은 뺀다). 감속 회전 구간 판과 같은 셈이다.
- 구간 시간: `leg_metrics`의 `time_s`.
- 기록만(판정에 쓰지 않음): 0.5 s 넘는 멈춤 수(`tb_judge.long_stops`), collision ahead 멈춤 수(칸 launch 로그의 "collision ahead" 줄 덩어리, `gz_summary`와 같은 셈. A3g 구간에서 그 줄이 나올 때만 0이 아님), 5 mm 안 근접 사건 수(`leg_metrics`의 `collisions`, 감속 회전 구간 판의 "닿음"), 제자리 회전 시간 합, 장애물 10 ~ 15 cm 옆 속도(`results/2026-12-11/mppi_a3h/scripts/clearance_speed.py`의 정의).

## 6. 판정

A3g + Smac 2D를 **후보**로 보려면 아래 셋을 모두 채워야 한다.

1. **안전**: 장면 여섯 모두에서 Smac 2D 칸이
   - 유효 5판 모두 성공,
   - 접촉 0판,
   - 10 s 멈춤 0번,
   - 카트(있는 장면) · 모서리까지 몸 최소 거리(5판의 최솟값)가 같은 장면 NavFn 칸의 최솟값보다 0.005 m 넘게 줄지 않음(Smac 2D ≥ NavFn − 0.005).
2. **멈칫**: 가던 중 제자리 회전 횟수의 여섯 장면 30판 합이 Smac 2D < NavFn.
3. **시간**: 장면마다 성공한 유효 판의 구간 시간 평균을 여섯 장면 더한 값이 Smac 2D ≤ NavFn.

- NavFn 칸의 실패(성공 < 5, 접촉, 10 s 멈춤)는 기록만 한다. 다만 NavFn 칸에 성공 판이 하나도 없으면 3번은 판정 불가다.
- **판정 불가**: 어느 칸이든 다시 돌아도 유효 판 5개를 채우지 못함(4절의 조기 종료 규칙은 따로), 회전 횟수를 셀 `compute_ms`가 없는 유효 판이 있음, 카트가 있는 장면에서 카트 궤적을 구할 수 없는 유효 판이 있음, 위 3번의 경우.
- 1번이 하나라도 안 되면 2 · 3번과 상관없이 **후보 아님**이다. 1번을 채우고 2 · 3번 가운데 하나라도 안 되면 후보 아님이다.
- 판정 도구는 `scripts/judge.py`이고, 판을 돌기 전에 이 기준대로 만들어 커밋한다. 끝 코드: 0 후보, 1 후보 아님, 2 판정 불가.

## 7. 집 PC 규칙

- 창 3은 잠금 순서 5번(창 2 1214b 회귀 → 창 1 cartq 옛 길 3판 다음)에만 칸 1을 쓴다. 빌드는 칸 2(`heavy_slot.sh`, nice 19, 코어 0-3).
- 로봇 접속 · 배포 · main 병합 · 팀 저장소 push는 하지 않는다. 끝나도 컴퓨터는 켜 둔다.

## 8. 한계

- 시뮬 쪽 시험 도구(명령 응답 모형, 벤치)는 1214b에 없던 것을 옮긴 것이다. 로봇 코드는 823741704 그대로지만, Gazebo의 A3g 동작은 이 도구의 응답 모형에 기댄다.
- 로봇 한 대, 길 유지 노드 켬, 돌아가기는 RPP다. 관제 · 다른 로봇과의 만남은 보지 않는다.
- 판 수는 장면마다 설정당 5판이다. 작은 차이(예: 회전 몇 번)는 우연일 수 있다.

## 9. 기준 바꾼 기록

- 12-12 판 전(첫 커밋 84f13da81 뒤, 판을 하나도 돌기 전), Codex 판 전 검토 반영:
  - 3절: 감속 회전 구간 판의 모델 조건(각가속도 20, odom 30 Hz)이 1214b 시뮬 launch에 없어 조용히 무시될 뻔했다. 연결(`model()` · xacro · launch 인자)을 옮기고 조건에 적었다.
  - 4절: 유효 판에 "실시간 비가 있음"과 "참 자세가 구간을 덮음"을 더했다(조임). 가드로 기록이 없는 판도 다시 돌 대상으로 셌다. 조기 종료한 칸도 실시간 비로 가르게 했다. 두 칸 조기 종료에서 실패가 다르면 사슬을 다시 시작한다(사용자 공통 규칙에 맞춤).
  - 6절: 판정 불가에 카트 궤적이 없는 판을 더했다(조임).
  - 판 전 확인에 응답 노드 · xacro 펼침 · 판정 도구 있음을 더했다.
- 12-12 판 전, 판정 도구 `scripts/judge.py`를 쓰며 정한 해석(판을 하나도 돌기 전):
  - 셋 가운데 하나라도 미달이 확정되면, 다른 것이 판정 불가여도 **후보 아님**이다(6절 "1번이 하나라도 안 되면 …"을 2 · 3번에도 같게). 어느 쪽이든 NavFn을 그대로 두므로 쓰는 결과는 같다.
  - 거리 비교의 미달은 NavFn 칸이 유효 5판일 때만 확정한다(NavFn 판이 더 있으면 NavFn 최솟값이 더 내려갈 수 있다). 그 전에는 판정 불가다.
  - 0.005 m 비교는 허용 오차 없이 `Smac 2D < NavFn − 0.005`이면 미달이다(첫 판정 도구의 1e-9 m 허용은 Codex 검토로 뺐다).
  - 카트가 있는 장면에서 카트 위치 기록이 잰 구간을 덮지 못한 판(처음 · 끝 · 중간에 0.2 s 넘게 빔, 참 자세와 같은 문턱)은 "카트 궤적 없음"이다. 그 판의 카트 거리와 접촉은 모르는 것으로 두고(판정 불가), 카트 거리 비교는 두 칸 모두 궤적 없는 판이 없을 때만 확정한다.
  - `<칸>_r1`을 돌고도 모자라면 판정 도구는 모자란 수만 알린다. 4절은 `_r1` 한 번만 정하므로 그 칸은 판정 불가다.
  - 장애물 10 ~ 15 cm 옆 속도(기록만): 시뮬 구간 기록에는 라이다 전 방향 최솟값(`scan_min`)만 있어, 옆 구역이 아니라 그 값으로 `clearance_speed.py`의 구간(10 ~ 15 cm)과 전진 명령 > 0.01 m/s 문턱을 쓴다.
  - 판 전에 알려진 사실(예전 자료, 이번 판 결과 아님): 감속 회전 구간 판 `TB_drop`의 A3g + NavFn 5판은 2판이 카트에 닿았고(몸 최소 거리 0.0 m) 4판에 10 s 멈춤이 있었다. 이 판정 도구로 그 판의 값(가던 중 회전 25, 0.5 s 멈춤 2, 5 mm 근접 5, 평균 37.69 s)을 그대로 다시 얻었다. 기준은 사용자 지시 그대로 둔다.
