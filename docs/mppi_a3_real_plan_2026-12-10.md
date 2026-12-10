# MPPI A3 실물 판 계획 (2026-12-10, 준비만 함 · 돌리지 않음)

- **돌리는 조건:** MPPI 세션이 보고할 V4s_two에서 A3가 통과일 때만 돌린다. 판정 기준은 `results/2026-12-10/mppi_a3_real/criteria.md`(판 전 고정)에 있다.
- **실행 순서**(배포 [사용자 확인] → 판 → main 되돌림 [사용자 확인]): 실행서 `docs/real_runbook_2026-12-10.md` 7.5절(`docs/real-runbook-2026-12-10` 브랜치)에 있다.
- **브랜치:** `exp/mppi-a3-real-2026-12-10`. 로봇 키트 main `ab591b4f` 위에 A3에 필요한 것만 얹었다.

## 1. A3 설정 (저장소에서 값 그대로)

- **출처:** `exp/mppi-v2-2026-12-09` 끝 `cae1261f`의 `sim/fleet_gz_sim/nav_overrides/mppi_v2_V4s.yaml` 안 `FollowPathMPPI_G_settle_A3` 블록이다.
  - 이 파일은 `tools/nav_bench/mppi_tune.py`가 만든다.
  - 만드는 순서: `nav2_params.yaml`의 `FollowPathMPPI`에 L1(배치 500, 56단계, 0.05 s)과 TimingShim을 덮는다. 이어서 G(DelayCompShim, 지연 0.055 s · 시정수 0.065 s), settle(도착 전 감속), A3(도착 단계 arrive)를 차례로 겹친다.
- **실물 파일:** `pode/pode_nav_config/params/mppi_a3.yaml`. 블록을 프로그램으로 꺼내 썼고, 다시 읽어 원본 블록과 같은지(키 49개) 확인했다.
  - 바꾼 값은 `vx_max` 하나다. 실물 launch가 FollowPath 속도(`start.sh` SPEED, 기본 0.12)로 바꾼다. 기본 속도에서는 시뮬 값 0.12와 같다.
- **기대는 설정:**
  - RotationShim 넘김 0.25 rad(`angular_dist_threshold`)는 블록 안에 있다.
  - goal checker(`general_goal_checker` xy 0.05 · yaw 0.12), progress checker(0.05 m · 10 s), controller 주기 20 Hz는 `nav2_params.yaml`에 있다. `cae1261f`와 `ab591b4f`의 이 파일은 같다.
  - DelayCompShim 코드 기본값(settle · arrive 세부)은 `pode_delay_comp` 소스를 `cae1261f`에서 그대로 가져와 같다.
- **블록 값 요약:**
  - shim 사슬: RotationShim(넘김 0.25 rad, 회전 1.0 rad/s, 각가속 2.0) → TimingShim → DelayCompShim → MPPIController.
  - MPPI: 배치 500, 56단계, `model_dt` 0.05, temperature 0.3, critics 8개(10.2절과 같은 블록).
  - DelayCompShim: delay 0.055, tau 0.065, `use_stamp_age` · settle · arrive 모두 켬.
- **시험이 지키는 것:** A3 블록은 바탕 `FollowPathMPPI`와 L1 두 키(배치, 단계 수), shim 키, 지연 보상 · settle · arrive 스위치만 다르다(`test_nav_config.py`).

## 2. 키트에 얹은 것 (`ab591b4f..` 이 브랜치)

| 파일 | 바꾼 것 |
|---|---|
| `pode/pode_delay_comp/` | `cae1261f`에서 가져옴(DelayCompShim, settle · arrive 포함) |
| `pode/pode_nav_config/params/mppi_a3.yaml` | A3 블록(값 그대로) |
| `pode/pode_nav_config/launch/pode_nav_params.py` | `with_mppi_a3`: A3를 controller 목록 끝에 더한다. `vx_max` = FollowPath 속도 |
| `pode/pode_nav_config/launch/nav2.launch.py` | `mppi_a3` 인자. A3를 더하고 Nav2 goal 기본 controller를 A3로 바꾼 트리 사본(`nav2_tree_mppi_a3_*`)을 쓴다. RPP(`FollowPathGoal`)는 남는다. `mppi_timed`와 함께면 멈춘다 |
| `tools/real_pode/real_pode.launch.py` | `mppi_a3`를 nav2에 넘긴다. 켜지면 시작 줄 "MPPI A3 on"을 남긴다 |
| `tools/real_pode/start.sh` | `MPPI_A3=1` → `mppi_a3:=true`. 비면 지금과 같고, 그 밖의 값은 거절한다. MPPI · MPPI_G · CLEANER · RL_POLICY와 함께 주거나 NO_MOTION=1이면 거절한다 |
| `tools/real_pode/bag_record.sh` | `BAG_IMU=1`(`imu_raw`), `BAG_MPPI_A3=1`(A3 compute_ms · delay_comp_pred, controller_selector, navigate_to_pose 상태) |
| `tools/real_pode/deploy.sh` | 패키지 목록에 `pode/pode_delay_comp` |

- main에는 `MPPI_G=1`이 없다(G 묶음 브랜치에만 있었다). 그래도 `MPPI_A3=1`과 `MPPI_G`(0 · 빈 값이 아닌 값)를 함께 주면 거절한다.

## 3. 시뮬(V4s_two)과 실물 판의 다른 점

| 항목 | 시뮬 V4s_two | 실물 A3 판 |
|---|---|---|
| A3 블록 값 | `mppi_v2_V4s.yaml` | `params/mppi_a3.yaml` 같은 값. `vx_max`만 FollowPath 속도(기본 0.12로 같음) |
| 같이 실린 시험 controller | A3와 A2_40(A2_40은 돌리지 않음) | A3만 |
| 기본 controller · 고르기 | 트리 기본 RPP, bench가 구간마다 `controller_selector`로 고름 | 트리 기본 A3(`MPPI_A3=1`), 스크립트가 묶음마다 `controller_selector`로 고름(A3 · RPP 모두 직접 고름) |
| 로봇 응답 | 시뮬 전용 응답 노드 `cmd_response`(v 지연 0.03 · 시정수 0.065, w 지연 0.03 · 시정수 0.072), 각가속도 한계 20 | 실제 모터와 펌웨어. 응답 노드는 없다(`sim/` 패키지는 배포하지 않는다). DelayCompShim 값 0.055 · 0.065는 실물 G 값에 맞춘 것이다(v2 기준 문서 1절) |
| 오도메트리 | 30 Hz(`ODOM_HZ=30`) | 실제 바퀴 오도메트리(12-03 실물 기록 간격 0.03 ~ 0.04 s) |
| 라이다 | 시뮬 라이다, 잡음 0.003 | 실제 라이다. 몸 옆 약 3 cm 안쪽은 못 잰다 |
| 시간 | `use_sim_time` | 벽시계 |
| 계산 | PC | Pi 4(TimingShim `compute_ms` 기록) |
| AMCL | 시뮬 AMCL 덮어쓰기(`SIM_AMCL`) | 키트 AMCL 값 |
| 지도 | 시뮬 지도 `arena_v7`(0.025 m) | 실물 키트 지도 |
| MPPI 자동 추가 | `mppi_auto:=false`(FollowPathMPPI를 목록에 넣지 않음) | 실물 기본 목록에도 MPPI가 없다(같은 효과) |
| 카트 | 둘: 가운데 (0.85, 0.684), 남쪽 (0.859, 0.294), 진열대 면에서 2 cm | 하나: 남쪽 (0.859, 0.314), 진열대 W 남쪽 면에 붙임(틈 0.264 m, 시뮬 남쪽 카트는 0.244 m) |
| 다리 | O_IN (0.49, 0.625) → M_E (1.645, 0.55), controller마다 10판 | 왕복 O_OUT ↔ E-3 6구간 + 카트 E-3 → Q2 3구간(controller마다) |
| 성공의 끝 거리 | 참값 위치 | AMCL 위치 |
| 접촉 | 참값 몸 거리 ≤ 0.005 m | 사용자가 눈으로 센 값 |
| 10 s 멈춤 | 참값 위치 | AMCL 위치 |

## 4. 카트 자리와 사전 확인

- **자리:** map 좌표 x 0.799 ~ 0.919, y 0.264 ~ 0.364(가운데 (0.859, 0.314)).
  - 0.12 m 면을 x 방향으로 두고 남쪽 서쪽 진열대 W의 남쪽 면(y 0.364)에 붙인다. 진열대 서쪽 끝(0.704)과 동쪽 끝(1.014)에서 각각 0.095 m 안쪽이다.
  - 카트 옆 틈은 카트 남쪽 면에서 남쪽 벽까지 0.264 m다.
- **고른 까닭:** 남쪽 통로 다리 E-3 → Q2는 돌아갈 길(서쪽 넓은 곳 → 가운데 통로 → 틈 0.25 m → 남쪽 통로)이 약 0.7 m 길고, 좁은 곳도 둘 지난다. 그래서 카트 옆으로 지나갈 가능성이 크다.
  - 가운데 통로 자리는 시뮬 V4s_hall에서 카트 하나일 때 남쪽으로 돈 판이 있었다. 사전 확인(m1)에서는 가운데로 지나갔지만, 비교로만 남긴다.
- **사전 확인**(`results/2026-12-10/mppi_a3_real/precheck/navfn_precheck.md`, Gazebo 없이 NavFn만, 도메인 84):
  - s1(E-3 → Q2)과 s1r(Q2 → E-3)은 계획이 카트 남쪽 틈으로 지나간다. 경로 y는 0.110 ~ 0.115이고, 카트까지 최소 0.150 · 0.130 m다.
  - 틈 병목 비용은 110(253 미만)이다.
  - 이 확인은 근사다: 라이다 대신 지도에 카트를 칠했고(한 변마다 최대 한 칸 크게), 시뮬 지도를 쓰며, 첫 계획 하나만 본다.

## 5. 판 · 기록

- **스크립트:** `results/2026-12-10/mppi_a3_real/scripts/run_a3.sh`. `DRY=1`이면 명령만 찍는다. 시험은 `test_run_a3.py`(17개)다.
  - 순서: 온도 확인(70 °C 넘으면 끝 코드 2) → bag(`BAG_MPPI_A3=1 BAG_IMU=1`) → CPU 기록 → `MPPI_A3=1 ./start.sh pode2 0.12 0.10 1.5708 0.12` → IDLE → controller 목록과 트리 확인 → 자리 잡기(RPP) → 묶음 6개(ABBA) → 정리.
  - 정리: RPP로 되돌림 → Nav2 PAUSE → `stop.sh` → CPU 기록 끔 → bag 끔 → 가져오기.
  - 다리 중간에는 로봇 ssh가 없다(12-03 분석에서 ssh 로그인과 50 ms 넘는 호출이 겹쳤다). ssh는 ControlMaster 연결 하나를 다시 쓴다.
  - 한 구간이라도 SUCCEEDED가 아니면 다음 구간으로 가지 않고 정리한다.
  - RViz를 함께 띄운다(`RVIZ=0`이면 띄우지 않는다).
- **12-03 `run_g.sh`와 다른 점:**
  - 묶음 사이 `health()`(로봇 ssh로 쓰로틀 · 50 ms 초과 조회)를 뺐다. 판 도중 쓰로틀이나 50 ms 초과로는 멈추지 않는다. 쓰로틀은 `cpu_log`에, 계산 시간은 bag에 남는다.
  - G 전용 분석(`g_valid.py`, `real_legs.py`)은 부르지 않는다.
  - 8절의 두 결함(bag 시작 전 `started=1`, 트리 확인 실패 통과)을 고쳤다.
- **분석 도구:** 아직 만들지 않았다. 판 뒤 `criteria.md` 정의대로 만든다. v2 브랜치의 `shim_metrics.py`, `handoff_classify.py`, `metrics.time_split`을 가져온다.

## 6. 로봇 패키지 확인 (pode2, 12-10 15:39, 읽기만)

| 패키지 | 결과 |
|---|---|
| `nav2_mppi_controller` | `/opt/ros/jazzy`(1.3.12) |
| `nav2_rotation_shim_controller` | `/opt/ros/jazzy`(1.3.12) |
| `pode_timing_shim` | `~/nav2fleet_ws/install/pode_timing_shim`(main과 같은 소스) |
| `pode_delay_comp` | `~/nav2fleet_ws/install/pode_delay_comp`. 12-03 G 묶음 때 깔린 옛 소스가 src에 남아 있다. A3 배포가 이 브랜치 것으로 덮는다 |

## 7. 시험 (이 브랜치)

- `pode/pode_nav_config/test`: A3 파일 값, 바탕과 다른 키, `with_mppi_a3`, launch `mppi_a3`(프로세스 · 합친 컨테이너, 기본 · 길 유지 트리), 잘못된 값, `mppi_timed`와 함께.
- `tools/test`: `start.sh` `MPPI_A3`(값 · 거절 · 함께 주기 · NO_MOTION), launch 인자, deploy 목록, bag 토픽 두 스위치.
- launch 시험에는 이 브랜치의 `pode_nav_config` · `pode_avoidance` · `pode_follow_wall` 설치본이 필요하다. 학원 PC `podedrive_ws` 설치본은 옛것이라, 이 세 패키지를 임시 설치 폴더에 빌드해 위에 얹어 돌렸다.
