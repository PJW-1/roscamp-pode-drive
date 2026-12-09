# MPPI 넘김 정착 G_settle 실물 판 계획 초안 (2026-12-04, 준비만 함 · 돌리지 않음)

- 이 문서는 실물 판을 돌리기 전에 커밋한다. 판을 돌리는 것, 배포, 로봇 빌드는 사용자가 말할 때만 한다.
- **쓰는 조건:** `G_settle`이 시뮬 기준(`docs/mppi_settle_criteria_2026-12-04.md` 4절, 이 브랜치에는 없고 `exp/mppi-settle-2026-12-04`에 있다)을 **통과했을 때만** 이 묶음을 쓴다. 미달이거나 판정 못 함이면 쓰지 않는다.
- **v3로 갱신(12-04 16시, 사용자 결정 12-04 14시: 감속 정의를 명령 w 기준으로 되돌림).** `pode/pode_delay_comp`와 설계 문서는 `exp/mppi-settle-v3-2026-12-04`의 `d6f1a0a9`와 같다. 정착 명령은 매 주기 \|w\| = 앞 명령 \|w\| − decel · dt(decel 2.0, dt 0.05)이고, 예측 w는 끝 판정(0.3 rad/s 아래)과 충돌 검사에만 쓴다. 충돌 검사는 예측 w 쪽과 명령 w 쪽 회전을 모두 덮는다. 파라미터 이름 · 값과 켜는 법은 그대로다.
- **v3 시뮬 결과(학원 PC, 판정 칸 코드 `d6f1a0a9`): 미달 → 이 묶음은 여전히 쓰는 조건을 채우지 못했다.** 보고서는 `exp/mppi-settle-v3-2026-12-04`의 `results/2026-12-04/mppi_settle/README_v3.md`다. 기준 1 · 3 · 4 · 5번은 채웠고(성공 20/20 · 20/20, 접촉 0, `oe3` 재개입 0.29 대 G 1.44 s/구간, `oe3` 평균 11.0 대 G 12.1 s), 2번(10 s 멈춤 0)을 못 채웠다(`oe3` 2 · `e3_box` 1, 같은 칸 `G` 1). 둘은 `G`에도 나는 목표 앞 멈춤이고, 하나(`oe3` to_oout 2번 판)는 정착 바로 뒤 다리 출발점에서 MPPI가 17 s 동안 vx ≈ 0을 낸 것이라 정착과의 인과를 배제하지 못했다. 정착 시간 초과는 0/23 · 0/38(v2 56 ~ 62 %)이고, 넘길 때 \|odom w\| 평균 0.21 / 0.26(같은 칸 `G` 0.48 / 0.58)이다. 그래도 확인 판(판정 없음)을 하겠다고 사용자가 정할 때만 쓴다.
- v2 결과(판정 칸 코드 `bd0427e7`, 미달, 정착 시간 초과 56 ~ 62 %)는 `exp/mppi-settle-2026-12-04`의 `results/2026-12-04/mppi_settle/README.md`에 있다.
- 형식은 `docs/mppi_delay_comp_real_plan_2026-12-03.md`(G 실물 판 계획)를 따른다. 거기와 같은 것은 다시 적지 않고 절 번호로 가리킨다.
- 근거: 설계 `docs/mppi_settle_design_2026-12-04.md`(이 브랜치에 복사, 2 · 4 · 5 · 9절), G 실물 판 계획 1.1 · 2 · 5절.

## 1. 묶음과 켜는 법

- 브랜치 `exp/mppi-settle-real-bundle-2026-12-04`: G 실물 묶음 `exp/mppi-g-real-bundle-2026-12-03`(main `ae89155d` 위 `1f7cf743` + 계획서 `d2fa2e23`)에 다음만 더했다.
  - `pode/pode_delay_comp`: `exp/mppi-settle-v3-2026-12-04` `d6f1a0a9`의 정착 코드(v2 변경 `463d7f61` · `bd0427e7` · `f18afa22` 위에 v3 `089f4858` · `abeb282a` · `d6f1a0a9`, 시험 포함). 묶음의 `pode_delay_comp`는 0b-6 바탕(`642a6ac2`)과 같았고(`git diff` 빈 결과) 차이는 정착 몫뿐이다 [확정]. 갱신 뒤 `git diff d6f1a0a9 -- pode/pode_delay_comp pode/pode_timing_shim`도 빈 결과다 [확정].
  - `MPPI_G_SETTLE=1` 경로: `start.sh` → `real_pode.launch.py mppi_g_settle:=true` → `nav2.launch.py` → `pode_nav_params.with_mppi_g_settle`.
  - 시뮬 덮어쓰기 파일(`mppi_settle.yaml`)과 칸 스크립트는 가져오지 않았다.
- **켜는 법:** `MPPI_G=1 MPPI_G_SETTLE=1 ./start.sh pode2 X Y YAW [SPEED]`
  - `FollowPathMPPI_G`(L1 + TimingShim + DelayCompShim)의 블록에 `delay_comp_settle_enabled: true` 한 줄만 더한다. 나머지 정착 값은 DelayCompShim 기본값이다: 문턱 0.3 rad/s, 최대 0.4 s, 감속 2.0 rad/s², 빈틈 0.075 s(시뮬 `G_settle`과 같다).
  - `MPPI_G_SETTLE=1`인데 `MPPI_G=1`이 아니면 `start.sh`가 거절한다(종료 코드 2). launch에서 직접 `mppi_g_settle:=true`를 주면 `nav2.launch.py`는 덮어쓴 파라미터에 `FollowPathMPPI_G`가 없을 때 거절한다. `params_file`에 G 블록이 이미 있으면 `mppi_g` 없이도 켜진다(시뮬 덮어쓰기 파일과 같은 쓰임, Codex 검토).
  - `MPPI_G_SETTLE`는 `1`, 빈 값, `0`만 받는다. `NO_MOTION=1`과 함께 쓰지 못한다.
- **주지 않으면 묶음 그대로:** `MPPI_G_SETTLE`를 주지 않거나 0이면 controller 목록 · 트리 · 파라미터 파일 값과 `start.sh`가 launch에 넘기는 인자가 G 묶음과 같다 [확정, 코드 읽기: `start.sh`는 끔일 때 인자를 더하지 않고, `nav2.launch.py`는 값이 `true`일 때만 덮어쓴다]. 시험(`test_without_mppi_g_settle_the_g_run_is_unchanged`, `test_without_mppi_g_settle_the_default_run_is_unchanged`, `test_start_without_settle_passes_the_same_args`)은 바꾼 뒤 코드의 기본값과 명시적 끔을 견주며, G 묶음 커밋과 직접 견주지는 않는다(Codex 검토).
  - 다만 DelayCompShim은 정착 스위치 `FollowPathMPPI_G.delay_comp_settle_enabled`(false)를 늘 선언하므로, 실행 중 파라미터 목록에는 bool 하나가 더 보인다. false면 정착 상태 · 충돌 검사를 쓰지 않아 명령은 G 묶음과 같다(설계 6절, 단위 시험 S1).
- **G와 G_settle은 한 스택에 함께 뜨지 않는다.** 정착은 `FollowPathMPPI_G` 자체의 설정이라, 둘을 바꾸려면 스택을 다시 띄워야 한다(2절).

## 2. 판 구성 (확인 판, 판정 없음)

| 항목 | 값 |
|---|---|
| 로봇 | pode2, 도메인 6(G 실물 판과 같다) |
| 구간 | O_OUT (0.18, 0.62) ↔ E-3 (0.64, 0.24), 도착 방향 = 가는 방향(G 실물 판 1절과 같다) |
| 출발 | P-1 (0.12, 0.10) 북쪽. 첫 구간 P-1 → O_OUT은 세지 않는다 |
| 속도 | 0.12 m/s(`start.sh` 기본) |
| controller | `FollowPathMPPI_G`. 스택 A = `MPPI_G=1`(G), 스택 B = `MPPI_G=1 MPPI_G_SETTLE=1`(G_settle) |
| 번갈아 | **A B B A** 네 스택, 스택마다 두 방향 3번씩(6구간), 모두 24구간(G 12 · G_settle 12). 스택 안에서는 `controller_selector`로 `FollowPathMPPI_G`를 고른다 |
| 구간 시간 상한 | 120 s |
| MPPI visualize | 끔 |

- **A B B A로 둔 까닭:** 정착을 켜고 끄려면 스택을 다시 띄워야 하고, 띄울 때마다 AMCL 초기 자세 · Nav2 기동(1~3 분)이 든다(G 실물 판 1.2절). 판 앞 · 뒤의 배터리 · 온도 차이가 한쪽에 몰리지 않게 A B B A로 한다 [추측: 차이 크기는 모른다]. 스택을 다시 띄울 때는 로봇을 P-1로 되돌린다.
- **판 스크립트는 아직 없다.** G 실물 판의 `run_g.sh`(`exp/mppi-0b6-2026-12-03`, `results/2026-12-03/mppi_0b6/real_plan/scripts/`)는 `MPPI_G=1 ./start.sh`로 한 번만 띄우고 L1 · G · RPP를 번갈아 고른다. 이 판에 쓰려면 띄우는 줄에 `MPPI_G_SETTLE`를 넘기고 고를 controller를 G 하나로 줄인 사본이 필요하다(4절 1번).

## 3. 기록

- 로봇 판 bag: `BAG_MPPI_G=1 BAG_MPPI_DIAG=1 ./bag_record.sh start pode2 <TAG>`(G 실물 판 2절과 같다. `cmd_vel`, `odom`, `plan`, `plan_kept`, `FollowPathMPPI_G/compute_ms`, `FollowPathMPPI_G/delay_comp_pred`, `controller_selector`, `navigate_to_pose/_action/status` 등). 스택마다 TAG를 따로(`<TAG>_A1`, `_B1`, `_B2`, `_A2`).
- **launch 로그의 deactivate 요약 줄:** 내리기 전에 Nav2 navigation 묶음을 PAUSE해서 deactivate를 부른다(G 실물 판 1.1절, 그냥 `stop.sh`면 줄이 남지 않는다).
  - `delay_comp FollowPathMPPI_G: calls=.. predicted=.. unknown_cmd=..`(두 스택 모두)
  - `delay_comp_settle FollowPathMPPI_G: handoffs=.. settles=.. timeouts=.. blocked=.. wait_s_mean=.. wait_s_max=.. w_start_abs_mean=.. w_end_abs_mean=..`(B 스택에만. A 스택에 있으면 정착이 잘못 켜진 것)
  - `timing FollowPathMPPI_G: ..`(TimingShim, `over_slow`)
- CPU · 온도 · 쓰로틀: `cpu_log.py`(G 실물 판과 같다).
- 적을 값(controller마다, 판정 없음): 성공 수, A↔B 시간, 제자리 회전 시간, 재개입 회전 명령 시간(정착 명령을 회전으로 센다, 시뮬 기준 문서 3절), 정착 기다린 시간, 넘길 때 |w| · 넘긴 뒤 지나침(`handoff_classify.py`), 10 s 넘는 멈춤, 주기 놓침, `compute_ms` p50 · p95 · 최대 · 50 ms 초과. 구간 나누기 · 지표 도구는 G 실물 판 3절 표와 같다.
- 정착 명령은 bag에서 "`compute_ms`와 맞물린 명령 가운데 선속도가 정확히 0인 것"으로 가른다(시뮬 기준 문서 3절).

## 4. 정하실 것

1. **판 스크립트:** `run_g.sh` 사본을 A B B A 네 스택용으로 만들지, 사람이 스택마다 `start.sh`를 손으로 칠지.
2. **구간 수:** 스택마다 6구간(모두 24)으로 할지, 시간이 모자라면 A B 두 스택만(각 6)으로 할지.
3. **이 판 뒤:** 확인 판이라 판정이 없다. 실물 판정을 할지, 한다면 어떤 문턱으로 할지는 이 판 결과를 보기 전에 정한다.

## 5. 멈출 조건과 방법

| 보이는 것 | 누가 | 근거 |
|---|---|---|
| 진열대 · 기둥에 닿을 듯 가까워짐(접촉 위험) | 사람(RViz · 눈) → 멈춤 명령(아래) | G 실물 판 5.1절 |
| goal 밖에서 10 s 넘게 거의 안 움직임 | 사람 → 멈춤 명령. 스크립트가 있으면 120 s에 goal 취소 | G 실물 판 5.1절 |
| 위치 추정 튐 | 사람 → 멈춤 명령 | G 실물 판 5.1절 |
| **정착이 시간 초과로 자주 끝남** | 사람: 스택을 내린 뒤 요약 줄에서 `timeouts`가 `settles`의 절반을 넘으면 다음 B 스택을 돌지 않는다 [추측: 문턱은 제안. 예측 \|w\|가 0.3 아래로 내려오지 않는다는 뜻이라 실물 τ가 모형보다 길 수 있다, 설계 9절]. v3 시뮬에서 정착 토막 길이 가운데값이 0.36 ~ 0.40 s로 상한 0.4 s에 붙어 있어, 실물 회전 응답이 느리면 이 규칙에 걸릴 수 있다 [추측] | 설계 9절 "예측 회전 속도는 모형 값" |
| 넘긴 뒤 회전이 멈칫하거나 제자리에서 앞뒤로 흔들림 | 사람 → 멈춤 명령 | 정착 명령은 선속도 0이고 최대 0.4 s다. 그보다 길게 멈추면 뜻밖이다 |
| 구간이 SUCCEEDED가 아님 · 50 ms 초과 · 쓰로틀 비트 | 스크립트(만들 경우)나 사람 | G 실물 판 5.1절 |

- **Ctrl+C는 판 스크립트 터미널에서만 goal을 취소한다.** `start.sh`는 스택을 따로 띄우고 돌아오므로, 손으로 `start.sh`를 쳐서 도는 판에서는 어느 터미널의 Ctrl+C도 goal 취소 · 바퀴 정지를 하지 않는다. 120 s 자동 취소도 판 스크립트가 있을 때만이다(Codex 검토). 손으로 돌 때는 아래 goal 취소와 바퀴 멈춤 명령을 판 전에 터미널 두 개에 미리 쳐 두고 Enter만 누른다.
- 멈춤 명령은 G 실물 판 5.2절과 같다: goal 취소 `ros2 service call /pode2/navigate_to_pose/_action/cancel_goal action_msgs/srv/CancelGoal "{}"`, 바퀴 멈춤 `ros2 topic pub --once /pode2/cmd_vel geometry_msgs/msg/Twist "{}"`, 스택 정지 `ssh pinky@192.168.0.201 'cd ~/nav2fleet_real && ./stop.sh'`.

## 6. 되돌리는 법

- **정착만 끄기:** 스택을 내리고 `MPPI_G_SETTLE=0 MPPI_G=1 ./start.sh ...`로 띄운다. `FollowPathMPPI_G`가 정착 없는 G로 뜬다(1절 "주지 않으면 묶음 그대로"). 셸에 `export`된 값이 남아 있어도 끄도록 0을 명시한다(Codex 검토). 뜬 뒤 launch 로그에 `real_pode: MPPI G settle on` 줄이 없는지 본다.
- **G 판까지 끄기:** `MPPI_G=0 MPPI_G_SETTLE=0 ./start.sh ...`. G · L1이 뜨지 않는다.
- **배포 되돌리기:** 배포 전 로봇의 `SOURCE_COMMIT`을 적어 두고(12-03 G 묶음 배포 뒤면 `1f7cf743` 쪽 묶음), 그 커밋에서 `tools/real_pode/deploy.sh pinky@192.168.0.201` → 로봇에서 `colcon build`(`pode_nav_config`, `pode_delay_comp`). 정착 코드는 `delay_comp_settle_enabled`가 false(기본)면 상태도 충돌 검사도 쓰지 않는다(설계 6절, 단위 시험 S1 · `NestedTest`).

## 7. 정착 넘김 판정의 한계 (설계 9절, 실물에서 볼 것)

- RotationShim은 넘김을 알리지 않는다(Jazzy). DelayCompShim은 "호출 빈틈 + 마지막 명령 꼴(v 0, w ≠ 0) + 최신성 + 자기 출력 뒤 받은 명령 수"로 넘김을 미룬다. 구독 콜백 시각만으로는 넘김을 확실히 가를 수 없다.
- **콜백이 늦을 때 넘김을 놓친다(Codex 3회차 지적 1, 고치지 않음):** 자기 출력 뒤 RotationShim 회전 명령이 아직 콜백에 닿지 않았을 때 빈틈 뒤 호출이 오면 넘김이 아니라고 본다. 그러면 정착 없이 MPPI 명령을 내거나 앞 정착을 잇는다. Pi 4는 PC보다 콜백이 늦을 수 있다 [추측].
- **콜백이 몰릴 때 거짓 넘김(Codex 3회차 지적 2, 고치지 않음):** 자기 출력 두 개의 콜백이 늦게 함께 처리되면 새 넘김으로 보아 정착을 새로 시작하고, 정착이 처음 시작부터 0.4 s를 넘을 수 있다.
- 늦게 닿는 이전 goal의 회전 명령(DDS 지연)은 새 goal 첫 호출에서 정착을 일으킬 수 있다. 정착 중 버린 MPPI 출력으로 MPPI 제어열이 실제 명령과 어긋난다.
- **어긋남 확인:** 판 뒤 B 스택마다 요약 줄의 `handoffs`와 bag에서 가른 넘김 수(`handoff_classify.py`)를 견준다. 시뮬 칸에서 같은 비교를 주 세션이 보고한다(설계 9절).
- 충돌 검사는 정지한 costmap 한 장에 대한 것이다(RotationShim과 같다). 정착 중 사람이 지나가면 정착을 멈추지 못할 수 있다(최대 0.4 s, 선속도 0).

## 8. 사전 조건

- 배포 · 빌드는 사용자가 말할 때만. 로봇에서 `pode_nav_config`, `pode_delay_comp`를 다시 빌드해야 한다(정착 코드는 `pode_delay_comp`, 켜는 경로는 `pode_nav_config`). `deploy.sh` 목록은 G 묶음과 같다(`pode/pode_delay_comp` 포함).
- 실물 판 동안 같은 PC에서 Gazebo는 돌리지 않는다(G 실물 판 6절).
- 시뮬 기준 통과(맨 위 "쓰는 조건").
