# pode-drive 지금 상태

마지막 갱신: 2026-12-02 오전 (사용자 결정: 아래 "12-02 정한 것". MPPI Pi 4 기준을 측정 체크리스트 4절에 고정. main 코드 변화 없음)

이 문서는 `main`에 병합할 때마다 같은 push에서 고친다. 저장소를 처음 읽는 사람이나 AI는 이 문서부터 읽는다.
대화에만 남은 결과는 기록으로 치지 않는다. 결과 표와 보고서는 병합과 함께 저장소에 들어 있다.

## 최근 병합 (새것이 위)

| 날짜 | 병합한 브랜치 | 보고서 | 결과 폴더 | 한 줄 결론 |
|---|---|---|---|---|
| 12-01 | `fix/nav2-active-before-idle-2026-12-01` + `fix/real-battery-topic-2026-12-01`(시험 병합 `merge/nav-active-battery-2026-12-01`을 빨리 감기) | [report_2026-12-01_pre_integration.md](report_2026-12-01_pre_integration.md) (1 · 2 · 7절) | 보고서 안 | 통합 테스트 전 고침 둘. TT-54 남은 틈: Nav2 서버가 보여도 activate 전에는 goal을 거절하므로, `lifecycle_manager_navigation/is_active`가 참일 때 IDLE을 보고한다. O-03 배터리 −1: 실물 묶음이 핑키의 `battery/percent`(Float32, 0~100으로 자름)를 pode_fsm에 넘긴다. 병합 검토에서 늦은 `is_active` 답을 읽지 못하는 결함을 찾아 고쳤다(`87662e7e` · `47e20c93`). **느슨해진 기준:** 답 없는 요청을 지우는 시각 0.5 → 2.0 s. 병합 트리 `c0fcb9e9` 시험은 모두 통과했다(빌드 19 패키지, fleet_core 1909, fake_robots 1251, fleet_gz_sim 656, pode_nav_config 161, tools 436, pode_fsm 555). 로봇에는 아직 배포하지 않았다 |
| 12-01 | `feat/mppi-real-prep-2026-12-01` | [report_2026-11-27_mppi_light.md](report_2026-11-27_mppi_light.md) (7절), 측정 순서는 [mppi_real_measure_2026-12-01.md](mppi_real_measure_2026-12-01.md) | `results/2026-12-01/mppi_prep_smoke/` | MPPI 단계 1(Gazebo 추가 판)은 하지 않고 잠정 후보 L1을 실물에서 재기로 했다(사용자 결정 12-01). 그 준비를 들였다: 계산 시간을 재는 controller plugin `pode_timing_shim`(RotationShim → TimingShim → MPPI, `<이름>/compute_ms`), `MPPI=1 start.sh`(Nav2 goal의 기본 controller만 FollowPathMPPI L1로 바꾼 측정 판), `cpu_log.py`, `timing_report.py`, deploy가 `pode_timing_shim`을 복사. **기본값은 그대로다:** `mppi_timed` 기본 false라 MPPI 없이 띄우면 controller 목록 · 트리 · 주행은 병합 전과 같다. PC 스모크는 7개 확인 모두 통과(PC compute_ms p95 2.26 ms, Pi 4 값 아님). 병합 트리 `9268313c` 시험은 모두 통과했다(빌드 19 패키지, fleet_core 1909, fake_robots 1251 + ROS 11파일, fleet_gz_sim 656, pode_nav_config 161, tools 434, TimingShim gtest 22, 보고서 7.3절). Pi 4에서는 아직 재지 않았다 |
| 12-01 | `feat/cleaner-follow-wall-off-2026-12-01`(바탕 `feat/cleaner-follow-wall-2026-11-30` 포함) | [report_2026-11-30_cleaner_follow_wall.md](report_2026-11-30_cleaner_follow_wall.md) ("12-01 1단계: 기본값 끔" 절, Gazebo 두 판은 10절) | `results/2026-11-30/cleaner_fw_gz/` | 청소 로봇의 가장자리 한 바퀴(관제)와 FollowWall controller(청소 로봇에만)를 들였다. **기본값은 끔**이라 주행은 main과 같다: `clean_edge_every: 0`(키 없는 옛 파일도 0), 시뮬 `cleaner_follow_wall:=false`, 실물은 `CLEANER=1 start.sh`일 때만 켠다. 11-30 Gazebo 켬 판은 운반 로봇 pode2가 LOCALIZING에 머물러 운반 비교를 못 했고, 벽 틈은 범위(3 ± 1 cm) 안이지만 목표보다 4~7 mm 벽 쪽이었다. 병합 트리 `fac12b88` 시험은 모두 통과했다(빌드 18 패키지, fleet_core 1909, fake_robots 1251 + ROS 11파일, fleet_gz_sim 656, pode_nav_config 143, tools 386, 보고서 끝 절). 청소 2단계는 브랜치에만 둔다 |
| 12-01 | `perf/pode-fsm-drive-cpu-2026-11-27` | [report_2026-11-27_pode_fsm_drive_cpu.md](report_2026-11-27_pode_fsm_drive_cpu.md) ("12-01 새벽 남은 측정" 절) | `docs/pode_fsm_cpu_2026-11-27/`, 12-01 측정은 `night_2026-12-01/` | P1(보조 노드) + P2(rclpy 기본 QoS 이벤트 콜백 끔)로 조용한 PC에서 주행 CPU −23 %, 정지 −19 %. 병합 조건 둘을 채웠다: 자세 지연 p12 − main = −2.6 ms(2 SE 13.6 ms 안, 각 12판), 종료 경고 main 1/12 대 p12 0/12. 한계: 판정에 쓴 24판은 자세 유무를 적지 않아, 자세 없이 낸 메시지(지연이 0 가까이로 잡힘)가 섞였는지는 그 판들로 입증하지 못한다. 같은 조건으로 따로 돌린 6판(900개)에서는 0개였다(보고서 끝 절). Pi 4에서는 아직 재지 않았다 |
| 12-01 | `feat/mppi-light-2026-11-27` + `feat/mppi-light-r2-2026-11-30` | [report_2026-11-27_mppi_light.md](report_2026-11-27_mppi_light.md) (6절이 2차) | `results/2026-11-30/mppi_light/`, `results/2026-11-30/mppi_light_r2/` | 세 장면 규칙을 모두 채운 단계는 없다. 잠정 후보는 L1(500 × 56, 20 Hz). L2는 c_moving에서 두 번 연속 떨어졌다. 판정과 관계없이 기록으로 합쳤다(사용자 결정 12-01) |
| 11-30 | `feat/follow-wall-lidar-check-2026-11-30` | [report_2026-11-30_follow_wall_lidar_check.md](report_2026-11-30_follow_wall_lidar_check.md) | 보고서 안 | 11-26 bag로 lidar 반복성 기준 통과(0.3~0.4 mm). 지도 대비 치우침 +6~+21 mm라 실물 전에 줄자 확인이 필요하다 |
| 11-30 | `feat/cleaner-region-wait-2026-11-25` | [report_2026-11-25_cleaner_region_wait.md](report_2026-11-25_cleaner_region_wait.md) | 보고서 안 | 청소 로봇 영역별 청소, 줄 앞 기다리기, 비키기 |
| 11-27 | 실물 측정 기록 11-23 · 11-24 · 11-26, 팔 관제 합의 1~14(contract 1.0) | [report_2026-11-27_arm_fleet_rules.md](report_2026-11-27_arm_fleet_rules.md) | `data/` | 팔 관제 합의와 실측 기록 |

그보다 앞의 기록은 `git log --first-parent --merges main`과 `docs/report_*`에 있다.

## 미병합 브랜치

| 브랜치 | 상태 | 병합 조건 |
|---|---|---|
| `feat/cleaner-follow-wall-fix-2026-12-01` | 청소 2단계(코드 `816ae729`, 브랜치 끝 `6da5609d`): FollowWall을 고친 뒤 켜기. 바깥 벽만 보고, 경로 끝 앞 0.2 m 동안 보정을 줄여 끝점을 옮기지 않는다. 판 끝 조건 `end_after_clean_laps`, deploy가 `pode_follow_wall`을 복사한다. 벽 쪽에서 끝난 가장자리 다리를 앞으로 마치게 했다(아래 실물 쪽 주의의 결함 고침). Gazebo 켬 · 끔 짝 3개(`e14aa846`)는 모두 출고 8/8, `CLEAN_STUCK` 0이다. 미리 정한 기준 6개 중 둘을 채우지 못했다: 켬 판 가장자리 틈 2~4 cm 비율 85.6 %(기준 90 %, 끔 판은 40~69 %), 벽에서 먼 줄의 보정 비율 5.48 · 5.15 %(기준 5 %). 12-01 낮에 `5e6a378f` · `0cc6de96`까지 넣은 `816ae729`로 짝 3개를 다시 돌렸다(`332d01b9`): 출고 8/8, `CLEAN_STUCK` 0, 기준 2는 통과했지만 기준 3(먼 줄 보정 6.11 · 5.22 · 4.44 %)과 기준 5(접촉 없음)를 채우지 못했다. 5는 새로 생겼다: v7 edge 2를 앞으로 마치기가 거절되어 물러나기를 쓰다가 남동 모퉁이 옆 남쪽 벽에 닿았다(6판 중 5판, 최소 −4.1 mm, 켬 · 끔 모두라 `5e6a378f` 탓). 3의 먼 줄 보정은 모두 진열대 · 칸막이 면을 바깥 벽으로 잘못 믿어서 생겼고(수로 확인), 원인이 `isOuterWall`의 광선 하나라는 것은 추측이다. 보고서 11.5절(그 브랜치) | 브랜치에만 둔다(사용자 결정 12-01). 기준 3 · 5를 고치고 Gazebo로 다시 확인하기 전에는 켜지 않는다. 12-01 저녁 사용자 결정: 기준 3은 아래 원인 확인 브랜치의 후보 1로, 기준 5도 같이 고치고 Gazebo 6판(scan · TF 기록)으로 확인한다. 결과는 아래 `feat/cleaner-c3c5-fix-2026-12-01` 줄 |
| `feat/cleaner-c3-cause-2026-12-01` | 청소 기준 3 원인 확인(`f9cc7000`, 위 2단계 브랜치 위). 실제 `isOuterWall`을 함께 컴파일한 재현 도구로 12판 bag을 다시 계산했다. 미리 정한 기준으로는 판정 보류(재현 검증 74.6 · 75.3 % < 80 %, bag에 scan · TF가 없어 근사)지만, 검증된 표본의 97.6 · 98.7 %가 원인 꼴(광선이 진열대 끝 옆으로 빠져 진열대 면을 바깥 벽으로 봄)에 맞는다. 고칠 후보 1 · 3은 잘못된 보정 430/430을 막고 바른 보정은 0/2,507 막는다. 그 브랜치의 보고서 11.6절. 개인 저장소에 올렸다(12-02) | 고침 브랜치의 바탕. 따로 병합하지 않는다 |
| `feat/cleaner-c3c5-fix-2026-12-01` | 청소 기준 3 · 5 고침(끝 `de5ecd50`, 위 원인 확인 브랜치 위, 개인 저장소에 올림). 기준 3은 후보 1(`d2dad00b`, `wall_geometry.cpp` `measureSide`: 법선 광선에 기대 직선 양 끝 쪽 광선 둘을 더해 셋 모두 바깥 벽일 때만 믿음), 기준 5는 물러나기 꼭짓점을 바깥 벽에서 0.113 m(기존 원 검사 거리) 떼어 따름(`dccaeee3`, `cleaning.py` `back_path`). 시험 먼저 쓰고 실패를 봄. `pode_follow_wall` 48, `fleet_core` 1918 통과. Gazebo 6판(켬 · 끔 · 끔 · 켬 · 켬 · 끔, scan · TF 기록, 결과 `results/2026-12-01/cleaner_fix_gz3/`): 출고 8/8, `CLEAN_STUCK` 0. 기준 1 · 3(먼 줄 보정 0 %) · 5(최소 틈 바깥 벽 15.0 mm, 진열대 31.0 mm) · 6 통과, **기준 2(1_on 가장자리 틈 2~4 cm 84.4 % < 90 %)와 4(5_on 제자리 돌기 3.30 s > 3 s) 미달**. 2는 전부터 있던 edge 2 끝 dip 자리(AMCL이 벽 쪽으로 12~21 mm 치우침), 4의 3.30 s는 edge 3 시작 돌기 2.70 s(끔 판도 2.5~2.7 s)와 끝 dip 돌기 0.60 s를 더한 것이다. v7 edge 2는 여전히 앞으로 마치기가 거절되어 물러난다(물러나기 중 최소 틈 15.0~23.8 mm). 보고서 11.7절(그 브랜치) | 기준 6개를 다 채우지 못해 켜지 않는다. 다음은 사용자 결정(아래 "사용자가 정할 것") |
| `feat/rl-tracks-2026-11-26` | RL 통합 브랜치(9070fb95). main과 맞춰 둠 | 12-01 밤 사용자: 구현은 해도 됨, main 병합과 실물 배포는 계속 보류(그 전에는 "잠깐 기다려") |
| `feat/rl-xcross-diag-2026-12-01` | RL B단계 진단(`d326a8db`, RL 통합 브랜치 위). Isaac x_cross 4096판에서 `demohistsym`의 사람 충돌 72.6 %로 Gazebo 실패를 재현했다. 사람은 닿기 약 5.4 s 전부터 라이다 섹터의 가장 가까운 점인데도 정책은 최고 속도로 간다. 보고서 `docs/rl_xcross_diag_2026-12-01.md`(그 브랜치). 개인 저장소에 올렸다(12-02) | RL 통합 브랜치와 함께 정한다. 12-01 밤 사용자 결정으로 C단계 대신 아래 D단계 8판을 돌렸다 |
| `feat/rl-vision-obs-2026-12-02` | RL 보상 R2와 비전 관측 V(끝 `5865654f`, 진단 브랜치 위, 개인 저장소에 올림). Isaac 쪽: R2(도착 +100, 충돌 −100, 시간 −0.1, 사람 충돌 −300, 사람 근접 −2.0), S+ 섞기 30 %, 카메라 잡음 모델 V 8칸(화각 약 60°, 지연 0.1~0.4 s, 놓침 5~30 %, 0.5 s 만료), widen. C++ 쪽: 정책 명세의 `vision` 블록이면 `vision_msgs/Detection3DArray`를 구독해 같은 8칸을 만든다(vision 블록 없는 정책은 동작이 같다). 감지 결과 형식 `docs/rl_vision_detection_format_2026-12-02.md`. 시험: `pode_rl_controller` 182 · learning 496 통과. **D단계 8판({R0, R2} × {V 없음, 있음} × seed 2, Isaac 12-02 00:15~07:18) 판정: R2 통과 아님(사람 충돌 감소는 seed 1만, 회전 흔들림 · 시간 초과 증가), 비전은 도움이 된다고 볼 수 없음(R0+V 대 R0 사람 충돌 −7.0 · +6.4 %p, 문턱 13.3 %p).** 기준 · 결과 `docs/rl_vision_d_stage_2026-12-02.md` 9절, 판정 원문 `results/2026-12-02/rl_d_stage/`(그 브랜치) | main 병합 · 실물 배포 보류. 판정대로 E단계(Gazebo · 실물 비전 연결)는 하지 않는다. 다음은 사용자 결정 |

## 12-02 정한 것 (사용자, 제안대로)

- MPPI Pi 4 계산 시간 기준: Nav2 goal 구간 `compute_ms` p95 25 ms 이하, 50 ms 초과 0번. 쓰로틀 비트 0~3이 켜진 판은 판정에서 빼고 다시 잰다. [mppi_real_measure_2026-12-01.md](mppi_real_measure_2026-12-01.md) 4절에 측정 전에 고정했다. 미달이면 시뮬 단계 1a(56단계 · 20 Hz는 두고 batch만 300 · 200 · 100). 기본 controller를 MPPI로 바꾸는 것은 Pi 계산 시간과 품질 비교를 모두 통과한 뒤에 정한다.
- MPPI f_cart 통로 판: 실제 궤적 기준으로 바꾼다. 결과를 본 뒤 바꾼 기준이므로 보고서에 그 사실과 두 기준의 결과를 함께 적고, 잠정 후보 L1을 바꾸는 근거로는 쓰지 않는다(보고서 고침은 할 일).
- 청소 2단계: 다음은 기준 4(제자리 돌기)부터 본다. 고치기 전 코드로 기준 3 원인을 확정하는 판은 돌리지 않는다. v7 edge 2를 앞으로 마치지 못하고 물러나는 동작은 실물 줄자 확인 뒤 다시 본다. 켜지 않는 것은 그대로다.
- RL: 여기서 멈추고 2주차 컨트롤러 비교에 시간을 쓴다. 제약 RL과 비전 담당 요청문은 하지 않는다. RL 브랜치는 main 병합 · 실물 배포 보류 그대로다.
- TT-54 재비활성 처리와 O-04 로봇별 집 자리: 지금은 그대로 둔다.

## 사용자가 정할 것

- 팔 관제 B-01(담기 없는 작업대의 팔이 `PAUSED`여도 새 담기를 보냄, [report_2026-12-01_pre_integration.md](report_2026-12-01_pre_integration.md) 4절): 12-02에 팀 PR로 올리기로 했다. 관리자 [복구]가 담기 없는 `PAUSED` 팔에도 `set_pause(false)`를 보내게 하고, 팀 합의 문서 Q-03에 규칙을 더한다. 팀 dev 기준 작업은 개인 저장소 `PJW-1/roscamp-repo-2`의 `feat/arm-fleet-sprint5-2026-12-02`에서 한다(D-14 ③ · ④, OPERATOR_ABORT 팔 쪽 포함, 주문 코어 PR TT-60과 같이 병합). 남은 정할 것: pode-drive에도 넣을지.
- lidar 치우침 +6~+21 mm: 실물 줄자 확인.

## 실물 쪽 주의

- 실물 Nav2의 기본 `controller_plugins`에는 MPPI가 없다. Pi에 `nav2_mppi_controller`가 없어서 뺐다([report_2026-11-22_night.md](report_2026-11-22_night.md) 1.2절). `MPPI=1 start.sh`(12-01 병합)는 FollowPathMPPI(L1)와 TimingShim을 더해 측정 판을 돈다. 그 전에 Pi에 `ros-jazzy-nav2-mppi-controller`를 깔고, 체크리스트 1절의 설치 확인 셋을 통과해야 한다.
- 12-01 병합 뒤 `deploy.sh`는 `pode_timing_shim`도 복사한다. 로봇의 `colcon build`가 처음으로 C++ 패키지를 빌드하므로 시간이 더 걸린다. 빌드에는 Nav2 헤더(`nav2_core`, `nav2_costmap_2d`, `nav2_util`)가 필요하고, 시험을 켠 기본 빌드는 `ament_cmake_gtest` · `tf2_ros`도 찾는다. 시험 쪽에서 막히면 `colcon build --cmake-args -DBUILD_TESTING=OFF`로 빌드한다. MPPI 없이 띄우는 판은 이 패키지를 불러오지 않는다.
- 청소 1단계(12-01 병합) 뒤에도 실물 청소 로봇은 `CLEANER=1 start.sh`일 때만 FollowWall을 쓴다. 켜려면 Pi에 `pode_follow_wall`이 깔려 있어야 하고, 그 전에 lidar 치우침(+6~+21 mm)을 줄자로 확인한다. 관제의 가장자리 한 바퀴는 설정 파일에 `clean_edge_every: 1`을 넣어야 돈다. **main에서는 켜지 않는다:** 12-01 병합 검토(Codex)에서 켰을 때만 생기는 결함을 찾았다. 가장자리 다리가 재연결 점보다 벽 쪽에서 성공으로 끝나면 후진 없이 다음 다리로 간다(`cleaning.py:1332`). 고친 판은 2단계 브랜치(`5e6a378f`, `0cc6de96`)에만 있다.
- TT-54 남은 틈 · 배터리(12-01 저녁 병합)는 로봇에 아직 배포하지 않았다. 배포 뒤에는 IDLE 보고가 Nav2 lifecycle이 active가 된 뒤로 늦어지고(WSL 실측 약 2 s), 실물 `start.sh`가 `battery/percent`(Float32)를 구독한다. 처음 실물에서 `ros2 topic echo /pode1/battery/percent --once`로 단위가 0~100인지 확인한다. 값이 1보다 크면 0~100이다. 1 이하이면 한 번 읽은 값으로는 가를 수 없으니(0.8은 0.8 %일 수도 80 %일 수도 있다), 같은 때의 `battery/voltage`나 알려진 충전 상태와 대조한다. 0~1이면 관제가 100분의 1로 본다.
- pode_fsm CPU 줄이기(12-01 병합)는 로봇에 아직 배포하지 않았다. P2로 rclpy 기본 QoS · 타입 불일치 경고가 pode_fsm 쪽에서는 꺼지므로, 그런 불일치는 PC 쪽 로그나 `ros2 topic info -v`로 확인한다. Pi 4 CPU는 실물 날 배포한 뒤 다시 잰다.
- 지난 인수인계 문서: [worklog_drive_handoff_2026-11-17.md](worklog_drive_handoff_2026-11-17.md) (11-17 기준, 그 뒤 상태는 이 문서와 보고서를 본다).
