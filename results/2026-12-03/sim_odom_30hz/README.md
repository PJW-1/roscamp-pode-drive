# 시뮬 odom 주기 30 Hz 바로잡기 (2026-12-03)

브랜치 `fix/sim-odom-30hz-2026-12-03`(main `a52dae05`에서 시작). **push만 했고 병합하지 않았다. 병합은 사용자 말을 기다린다.**

## 무엇이 틀렸나

- `sim/fleet_gz_sim/urdf/pode_sim.urdf.xacro`의 DiffDrive 플러그인에 odom 주기가 `<odom_publisher_frequency>30</odom_publisher_frequency>`로 적혀 있었다.
- 설치된 gz-sim8 DiffDrive가 읽는 이름은 `odom_publish_frequency`다. 틀린 이름은 조용히 무시되므로 시뮬 odom(과 odom TF)은 플러그인 기본값 50 Hz(간격 0.020 s)로 나왔다.
- 실물 odom은 약 30 Hz다(12-02 실물 bag: 3975개 / 140.5 s = 28.3 Hz). 모델 파일이 뜻한 값도 30 Hz였다.
- 찾은 경위: MPPI 0b-6 맞추기에서 시뮬과 실물 bag의 odom 간격을 견주다 드러났다(`exp/mppi-0b6-2026-12-03`의 `docs/mppi_0b6_time_rule_2026-12-03.md` 5.2.2절).

## 고친 것

- 태그 이름을 `odom_publish_frequency`로 바꿨다(값 30 그대로). 한 줄이다.
- 시험 `test_the_drive_plugin_publishes_odom_at_30_hz_under_the_name_gazebo_reads`(`sim/fleet_gz_sim/test/test_pode_model.py`)를 더했다: 모델을 xacro로 풀어 DiffDrive 플러그인에 `odom_publish_frequency`가 30으로 있고 틀린 이름이 없는지 본다. 고치기 전에는 실패한다.

## 확인

| 확인 | 결과 |
|---|---|
| `colcon test --packages-select fleet_gz_sim`(새 빌드 폴더, 12 패키지 빌드 뒤) | 690 tests, 0 errors, 0 failures, 0 skipped |
| Gazebo bag의 odom 간격(아래) | p05 · p50 · p95 모두 0.0360 s, 27.8 Hz |

bag 확인 방법: 로봇 한 대를 headless로 띄우고(`one_pode.launch.py gui:=false rviz:=false fsm:=false start:=O_IN`, 도메인 65, `.heavy_run.lock`을 쥐고) 주행 없이 `/pode1/odom`과 `/clock`을 25 s 녹화했다. 스크립트는 이 폴더의 `check.sh`, 간격 계산은 `intervals.py`, 출력은 `check.out` · `intervals.txt`다. 저장소에 둔 `check.sh`는 돌린 것에서 두 가지만 다르다: 앞 판의 bag이 있으면 지우지 않고 멈추며, 다시 돌릴 때 도메인과 폴더를 바꾸라는 주석이 있다(경로와 빌드 폴더는 이 PC 것이라 다른 곳에서는 고쳐 쓴다).

```
n 669 interval p05 0.0360 p50 0.0360 p95 0.0360 mean 0.0360 rate 27.8 Hz rtf 1.000
```

- 사용자가 정한 확인 범위 0.033~0.036 s 안이다. 30 Hz(0.0333 s)가 아니라 0.036 s인 까닭은 물리 걸음이 4 ms라서 플러그인이 0.0333 s를 넘는 첫 걸음(9걸음 = 0.036 s)에 내기 때문이다. 실물(28.3 Hz, 0.0353 s)과는 0.0007 s 차이다.
- 실시간 비 1.000(머리 시각 구간 / 받은 시각 구간).
- bag은 저장소에 넣지 않았다(이 PC의 `~/ros2camp/podedrive_ws/odom30_2026-12-03/bag`, 876 KB).

## 병합하면 달라지는 것

- **시뮬 odom · odom TF 기본 주기가 50 Hz → 30 Hz(실제 27.8 Hz)로 바뀐다.** odom 속도를 입력으로 쓰는 것(RotationShim 닫힌 고리, MPPI 출발 상태, pode_fsm의 odom 입력)이 모두 영향을 받는다.
- 이 병합 전에 잰 Gazebo 기준선은 모두 odom 50 Hz였다. 예외는 선택 인자로 30 Hz를 준 칸이다: `exp/mppi-0b6-2026-12-03`의 `M_odom30`과 (가) 칸 `G_oe3` · `G_e3box`.
- 12-03에 FollowWall(c2c4) · 청소 기준선 세션이 50 Hz로 Gazebo 칸을 돌았으므로, 그 결과와 병합 뒤 결과는 조건이 다르다. 그래서 main 기본값은 아직 바꾸지 않았다.
- 원격의 `exp/mppi-0b6-2026-12-03`(12-03 15:10 기준 `9e07a5e5`)은 같은 파일에 선택 인자 `odom_hz`(one_pode `sim_odom_hz`, 기본 0 = 플러그인 기본)를 더했다. 두 브랜치를 모두 병합하면 이 태그 줄에서 충돌한다. 그때는 기본을 30으로 두고 `odom_hz`가 0보다 클 때만 그 값을 쓰게 합치면 된다.

## STATUS에 넣을 한 줄 (병합하는 날 적는다)

> 이날부터 시뮬 odom 30 Hz(실제 간격 0.036 s), 그 전 Gazebo 기준선은 모두 50 Hz(예외: 선택 인자로 30 Hz를 준 MPPI 0b-6의 `M_odom30` · `G_oe3` · `G_e3box`).
