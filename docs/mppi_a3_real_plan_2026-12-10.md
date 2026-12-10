# MPPI(A3f · A3e) · 라티스 실물 4칸 계획 (2026-12-10, 준비만 함 · 돌리지 않음)

- **칸:** RPP · MPPI × NavFn · 라티스. 판정 기준과 칸마다 돌리는 조건은 `results/2026-12-10/mppi_a3_real/criteria.md`(판 전 고정)에 있다.
- **배포 신호(사용자):** 셋 가운데 하나다.
  - "4칸 배포해": 이 키트로 배포하고 NavFn 칸 둘부터 돈다. 라티스 칸은 시뮬 결과가 오면 돈다.
  - "A3f로 배포해"
  - "A3e로 배포해"
- **실행 순서**(배포 [사용자 확인] → 판 → main 되돌림 [사용자 확인]): 실행서 `docs/real_runbook_2026-12-10.md` 7.5절(`docs/real-runbook-2026-12-10` 브랜치)에 있다.
- **브랜치:** `exp/mppi-a3-real-2026-12-10`. 로봇 키트 main `ab591b4f` 위에 판에 필요한 것만 얹었다.
- **12-10 저녁 사용자 결정:** A3f로 배포하고 NavFn 칸 둘(rpp_navfn → mppi_navfn)만 돈다. 라티스 칸은 라티스 4차 미달로 빠졌다. A3f는 "시뮬 hall 회전 항목 미달(길 선택 차이), 사용자 판단으로 실물 확인(A3f)"이다. 실물에서 A3f가 기준을 채우면 시연은 MPPI(A3f) + NavFn, 못 채우면 RPP + NavFn이다(criteria.md).

## 1. MPPI 블록 (저장소에서 값 그대로)

- **출처:** `exp/mppi-v2-2026-12-09` `102fa341`의 `sim/fleet_gz_sim/nav_overrides/mppi_v2_V4s_ef.yaml` 안 두 블록이다.
  - 이 파일은 `tools/nav_bench/mppi_tune.py`가 만든다(`G+settle+A3` 위에 11.6절 A3e · A3f).
  - **A3f** = `FollowPathMPPI_G_settle_A3_e_f`
  - **A3e** = `FollowPathMPPI_G_settle_A3_e`
- **실물 파일:** `pode/pode_nav_config/params/mppi_a3.yaml`에는 두 블록만 있다. 프로그램으로 꺼내 썼고, 다시 읽어 원본과 같은지(블록마다 키 50개) 확인했다.
  - 바뀌는 값은 `vx_max` 하나다. 실물 launch가 FollowPath 속도(`start.sh` SPEED, 기본 0.12)로 바꾼다. 기본 속도에서는 시뮬 값과 같다.
- **A3와 다른 키(꺼낼 때 확인):**
  - A3e: `angular_disengage_threshold` 0.20 하나(A3에는 이 키가 없어 Nav2 기본값을 썼다).
  - A3f: 그것과 `max_angular_accel` 2.0 → 3.2, 둘이다.
  - 3.2는 RPP(`FollowPathGoal`)의 `max_angular_accel`과 같다.
- **로봇 Nav2 판:** pode2의 `nav2_rotation_shim_controller`는 1.3.12, PC는 1.3.13이다. 두 라이브러리 모두 `angular_disengage_threshold`를 안다(`strings`로 확인).
- **기대는 설정:**
  - RotationShim 넘김 0.25 rad는 블록 안에 있다.
  - goal checker · progress checker · controller 주기는 `nav2_params.yaml`에 있다. `cae1261f`와 `ab591b4f`의 이 파일은 같다.
  - DelayCompShim은 `pode_delay_comp` 소스를 `cae1261f`에서 그대로 가져왔다. `102fa341`에서도 같다.
- **고르기:** `MPPI_A3=f` 또는 `e`다. 비거나 그 밖의 값(`1` 포함)은 거절한다. MPPI · MPPI_G · CLEANER · RL_POLICY와 함께 주거나 NO_MOTION=1이면 거절한다. `PLANNER=lattice`와는 함께 받는다.

## 2. 라티스 (라티스 실물 브랜치에서 지원만)

- **출처:** `exp/lattice-pi4-real-2026-12-10`(`7fea35f3`).
- **옮긴 것:**
  - r005 조각 파일 두 개(`params/lattice/diff_r005_res0025.json`, `_config.json`).
  - `start.sh` `PLANNER=lattice` · `LATTICE_PRIM=r005` · `LATTICE_AE=off` · `GLOBAL_FOOTPRINT=poly` · `GLOBAL_PAD`.
  - `nav2.launch.py` 인자와 `pode_nav_params.py` `with_planner` · `with_global_footprint`. Lattice 회전 벌점 0.5와 NavFn 허용 범위 유지를 포함한다.
  - 그 시험들.
- **가져오지 않은 것:** r015 조각, 길 유지 노드 로그 수준 인자, 계획 시간 측정 도구 등 다른 변경이다.
  - 이 키트에는 r005 조각만 있어서 `lattice_file` 기본값도 r005다. `lattice_primitives`는 비거나 `r005`만 받는다(r015는 거절).
- **후보 `lattice_r005_noae_pad001`:** `PLANNER=lattice LATTICE_PRIM=r005 LATTICE_AE=off GLOBAL_FOOTPRINT=poly GLOBAL_PAD=0.01`
- pode2에는 `nav2_smac_planner`가 있다. 12-10 Pi 4 계획 시간 측정에서 이 플러그인으로 계획했다.

## 3. 키트에 얹은 것 (`ab591b4f..` 이 브랜치)

| 파일 | 바꾼 것 |
|---|---|
| `pode/pode_delay_comp/` | `cae1261f`에서 가져옴(DelayCompShim, settle · arrive 포함) |
| `pode/pode_plan_keep/` | keeper 판단 기록 토픽 `plan_keep/decision`(JSON 문자열, 기록만, 동작은 그대로). `102fa341`에서 가져옴 |
| `pode/pode_nav_config/params/mppi_a3.yaml` | A3f · A3e 블록(값 그대로) |
| `pode/pode_nav_config/params/lattice/` | r005 조각 두 파일 |
| `pode/pode_nav_config/launch/pode_nav_params.py` | `MPPI_A3_BLOCKS`, `with_mppi_a3(…, 블록 이름)`, `with_planner`, `with_global_footprint` |
| `pode/pode_nav_config/launch/nav2.launch.py` | `mppi_a3`(false · f · e), 고른 블록을 Nav2 goal 기본으로 한 트리 사본(`nav2_tree_mppi_a3f_*` · `a3e_*`), 계획기 · 전역 몸 모양 인자 |
| `tools/real_pode/real_pode.launch.py` | 위 인자들을 nav2에 넘긴다 |
| `tools/real_pode/start.sh` | `MPPI_A3=f\|e`, 라티스 선택지들 |
| `tools/real_pode/bag_record.sh` | `BAG_IMU=1`(`imu_raw`), `BAG_MPPI_A3=f\|e`(블록 compute_ms · delay_comp_pred, controller_selector, navigate_to_pose 상태, plan_keep/decision) |
| `tools/real_pode/deploy.sh` | 패키지 목록에 `pode/pode_delay_comp` |

- 전역 경로 `/pode2/plan`과 `/pode2/plan_kept`는 원래부터 기본 bag 토픽이다.

## 4. 시뮬과 실물 판의 다른 점

| 항목 | 시뮬(V4s, 라티스 4차) | 실물 4칸 |
|---|---|---|
| MPPI 블록 값 | `mppi_v2_V4s_ef.yaml` | 같은 값. `vx_max`만 FollowPath 속도(기본 0.12로 같음) |
| 같이 실린 시험 controller | A3e와 A3f 둘 | 고른 하나만 |
| 기본 controller · 고르기 | 트리 기본 RPP, bench가 구간마다 고름 | 트리 기본 MPPI 블록, 스크립트가 다리마다 고름 |
| 로봇 응답 | 시뮬 전용 응답 노드 `cmd_response`(v 지연 0.03 · 시정수 0.065, w 지연 0.03 · 시정수 0.072), 각가속도 한계 20 | 실제 모터와 펌웨어(`sim/` 패키지는 배포하지 않는다) |
| 오도메트리 | 30 Hz | 실제 바퀴 오도메트리(12-03 기록 간격 0.03 ~ 0.04 s) |
| 라이다 | 시뮬 라이다, 잡음 0.003 | 실제 라이다. 몸 옆 약 3 cm 안쪽은 못 잰다 |
| 시간 · 계산 | `use_sim_time`, PC | 벽시계, Pi 4 |
| Nav2 RotationShim | 1.3.13 | 1.3.12(같은 키를 안다) |
| AMCL · 지도 | 시뮬 AMCL 덮어쓰기, `arena_v7` | 키트 AMCL, 실물 키트 지도 |
| 카트 | MPPI V4s_two: 둘(가운데 (0.85, 0.684), 남쪽 (0.859, 0.294), 진열대에서 2 cm) | 하나: 남쪽 (0.859, 0.314), 진열대 W 남쪽 면에 붙임(틈 0.264 m) |
| 다리 | V4s: O_IN → M_E 등, 장면마다 10판 | 칸마다 왕복 O_OUT ↔ E-3 6구간 + 카트 E-3 → Q2 3구간 |
| 회전 한도의 RPP 값 | 같은 장면 RPP | 같은 장면 rpp_navfn 칸 |
| 성공 끝 거리 · 멈춤 | 참값 위치 | AMCL 위치 |
| 접촉 | 참값 몸 거리 ≤ 0.005 m | 사용자가 눈으로 센 값 |

## 5. 카트 자리와 사전 확인

- **자리:** map 좌표 x 0.799 ~ 0.919, y 0.264 ~ 0.364(가운데 (0.859, 0.314)).
  - 0.12 m 면을 동서(x) 방향으로 두고, 남쪽 서쪽 진열대 W의 남쪽 면(y 0.364)에 붙인다.
  - 진열대 서쪽 끝(0.704)과 동쪽 끝(1.014)에서 각각 0.095 m 안쪽이다.
  - 카트 옆 틈은 카트 남쪽 면에서 남쪽 벽까지 0.264 m다.
- **고른 까닭:** 남쪽 통로 다리 E-3 → Q2는 돌아갈 길이 약 0.7 m 길고 좁은 곳도 둘 지난다. 그래서 카트 옆으로 지나갈 가능성이 크다.
- **사전 확인**(`results/2026-12-10/mppi_a3_real/precheck/navfn_precheck.md`, NavFn만):
  - 두 방향 모두 계획이 카트 남쪽 틈으로 지나간다. 경로 y는 0.110 ~ 0.115, 카트까지 최소 0.150 · 0.130 m, 틈 병목 비용은 110이다.
  - Lattice로는 사전 확인하지 않았다. Lattice 칸 카트 다리가 다른 통로로 돌면 criteria.md의 판정 못 함이다.

## 6. 판 · 기록

- **스크립트:** `results/2026-12-10/mppi_a3_real/scripts/run_a3.sh`. `DRY=1`이면 명령만 찍는다. 시험은 `test_run_a3.py`(41개)다.
  - **입력:** `MPPI_A3=f|e`(필수), `CELLS=navfn`(기본) `|lattice|all` 또는 칸 하나(`rpp_navfn` · `mppi_navfn` · `rpp_lattice` · `mppi_lattice`). 조건을 채운 칸만 돌 때 칸 하나를 준다. TAG 기본값은 `1210_<CELLS>_a3<V>`다.
  - **순서:** 온도 확인(70 °C 넘으면 끝 코드 2) → bag(`BAG_MPPI_A3=<V> BAG_IMU=1`) → CPU 기록 → 계획기마다 launch.
  - **launch마다:** IDLE까지 기다린다. 칸마다 온도를 보고 70 °C를 넘으면 식을 때까지 기다린다. 그다음 파라미터를 확인하고 구간을 돈다.
  - **정리:** RPP로 되돌림 → Nav2 PAUSE → `stop.sh` → CPU 기록 끔 → bag 끔 → 가져오기.
  - **`CELLS=all`:** NavFn 칸 뒤에 RPP로 P-1에 돌아가 스택을 내리고, Lattice로 다시 띄운다. bag과 CPU 기록은 이어진다.
  - **칸마다 확인하는 파라미터:**
    - 확인하는 것: controller 목록, MPPI 블록의 풀림 문턱 0.2와 회전 가속(3.2 · 2.0), 트리 사본 이름, `GridBased.plugin`, 전역 padding 0.01.
    - Lattice 칸만 확인하는 것: 조각 파일, 해석적 확장 길이 0.0, 전역 몸 모양 = local 다각형.
    - 다르면 멈춘다. 읽은 값은 모두 `runs/params_<TAG>.csv`에 남는다.
  - **ssh:** 칸 안에서는 로봇 ssh를 하지 않는다(12-03 분석에서 ssh 로그인과 50 ms 넘는 호출이 겹쳤다). 칸 사이 온도 확인만 ControlMaster 연결 하나로 한다.
  - **멈춤과 RViz:** 한 구간이라도 SUCCEEDED가 아니면 다음 구간으로 가지 않고 정리한다. RViz는 한 번 띄운다(`RVIZ=0`이면 띄우지 않는다).
  - **시작 판정 표식:** launch마다 `runs/idle_<TAG>_<navfn|lattice>.txt`와 `runs/launch_<TAG>_<…>.txt`를 남긴다. 첫 칸에 실행 번호(`RUN_ID`)를 적는다.
- **분석 도구:** 아직 만들지 않았다. 판 뒤 `criteria.md` 정의대로 만든다. v2 브랜치의 `shim_metrics.py`, `handoff_classify.py`, `metrics.time_split`, `v2_cause.py`의 keeper 판단 읽기를 가져온다.

## 7. 로봇 확인 (pode2, 읽기만)

| 항목 | 결과 |
|---|---|
| `nav2_mppi_controller` · `nav2_rotation_shim_controller` | `/opt/ros/jazzy`(1.3.12). shim은 `angular_disengage_threshold`를 안다(17:25 확인) |
| `nav2_smac_planner` | 12-10 Pi 4 계획 시간 측정에서 썼다 |
| `pode_timing_shim` · `pode_delay_comp` | ws 설치본에 있다. `pode_delay_comp`는 12-03 옛 소스라 배포가 덮어쓴다 |
| 17:25 상태 | 온도 54.0 °C, 쓰로틀 `0x80000`(오늘 앞서 온도 소프트 한도에 닿은 기록만), 배터리 7.43 V(약 78 %, 충전 중이라 높게 읽혔을 수 있음), 소스 `ab591b4f` |

## 8. 시험 (이 브랜치)

- `pode/pode_nav_config/test`:
  - A3f · A3e 파일 값, A3e와 A3f의 차이(회전 가속 하나, RPP와 같음), 바탕과 다른 키.
  - `with_mppi_a3`가 고른 블록 하나만 더하는지.
  - launch `mppi_a3:=f|e`(프로세스 · 합친 컨테이너, 기본 · 길 유지 트리), 잘못된 값, `mppi_timed`와 함께.
  - 라티스 시험(r005만), MPPI + Lattice 한 launch.
- `pode/pode_plan_keep/test`: keeper 판단 기록.
- `tools/test`:
  - `start.sh` `MPPI_A3`(값 · 거절 · 함께 주기 · NO_MOTION), 라티스 선택지, MPPI와 Lattice 함께.
  - launch 인자, deploy 목록, bag 토픽 두 스위치.
- launch 시험에는 이 브랜치의 `pode_nav_config` · `pode_avoidance` · `pode_follow_wall` 설치본이 필요하다. 학원 PC `podedrive_ws` 설치본은 옛것이라, 이 패키지들을 임시 설치 폴더에 빌드해 위에 얹어 돌렸다.
