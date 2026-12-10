# MPPI L1 Pi 4 실측 (pode2, 2026-12-02)

체크리스트 `docs/mppi_real_measure_2026-12-01.md`의 실물 측정을 했다. 측정 전에 정한 것은 [prereg.md](prereg.md)에 있다
(판정 수치는 체크리스트 4절, 워밍업 없음, 3바퀴, 같은 날 RPP는 MPPI가 통과한 뒤).

## 한 줄 결과

- **계산 시간: 통과.** Pi 4가 L1(500 × 56, 20 Hz)을 감당한다. 두 MPPI 판 모두 p95 17~18 ms, 최대 35~39 ms, 50 ms 초과 0.
- **주행 품질: 나쁘다.** 처음 설정은 RotationShim이 새 경로(약 1 s)마다 끼어들어 멈춤 · 제자리 회전이 잦았다.
  `rotate_to_heading_once: true`로 바꾸자 끊김은 없어졌지만 한 구간에서 목표 8 cm 앞에 멈춰 120 s 시간 초과로 끝났다.
- 다음: 실물 기본 controller는 RPP 그대로. 시뮬에서 RotationShim 문턱 · 검사 방식과 MPPI 경로 추종 가중치를 하나씩 바꿔 맞춘다(사용자 결정 12-02).
- **12-02 오후 bag 분석으로 바뀐 것**([analysis/ab_analysis.md](analysis/ab_analysis.md)): 아래 원인 추정 가운데 E-3 멈춤은 장애물 국소 최소보다 goal 접근 critic(goal 0.25 m 안에서 GoalAngle이 Goal을 누름) 쪽이 유력하다. 오른쪽 반사 무리는 P-3 쪽이 아니라 map (0.50, 0.09)이고, 성공한 E-3 도착 7번에도 있었다. 재개입의 각도는 경로 옆 오프셋 · AMCL 보정이 아니라 머리 방향 오차에서 왔다. 다음 계획은 `docs/mppi_sim_tune_criteria_2026-12-02.md`.

## 판

모두 pode2(192.168.0.201), SPEED 0.12, 출발 P-1 (0.12, 0.10) 북쪽, 구간 O_OUT (0.18, 0.62) ↔ E-3 (0.64, 0.24),
관제 없이 `navigate_to_pose`를 직접 보냄([scripts/laps.sh](scripts/laps.sh), [scripts/run_l1.sh](scripts/run_l1.sh)).

| 판 | 코드 | controller | 구간 결과 | 계산 시간 (bag) |
|---|---|---|---|---|
| `1202_l1` | main `c9a33ecd` | MPPI L1, RotationShim 매번 검사 0.25 rad | 6/6 SUCCEEDED, A↔B 13.5~17.6 s | n 628, p50 9.14, p95 18.09, 최대 39.37 ms, 50 ms 초과 0 → PASS |
| `1202_rpp` | main `c9a33ecd` | RPP (FollowPathGoal) | 6/6 SUCCEEDED, A↔B 11.0~13.5 s | 해당 없음 |
| `1202_l1_once` | `b5b952df` (`exp/mppi-rotshim-once-2026-12-02`, main에는 기록만 가져옴) | MPPI L1, `rotate_to_heading_once: true` | 3/6, lap2 B가 120 s 클라이언트 시간 초과(NO_RESULT) | n 2573, p50 10.31, p95 16.95, 최대 34.70 ms, 50 ms 초과 0 → PASS |

- 구간 시간은 `ros2 action send_goal` 실행 시간이라 CLI가 뜨고 끝나는 시간이 들어 있다. 첫 구간은 P-1 → A(0.52 m)라 나머지(0.60 m)와 다르다.
- 판정은 `tools/mppi_timing/timing_report.py --max-p95 25 --max-over-slow 0`([analysis/timing.txt](analysis/timing.txt)). 백분위는 nearest-rank.
- TimingShim은 MPPI 호출만 잰다. controller 전체 주기는 launch 로그의 "Control loop missed its desired rate" 경고로 본다:
  `1202_l1` 14번, `1202_rpp` 0번, `1202_l1_once` 4번(19.7 Hz 안팎). 마지막 `timing_total` 줄은 세 판 모두 로그에 없어 bag 수와 누적 수를 끝까지 대조하지 못했다.
- 쓰로틀: 세 판 모두 1초마다 `0x80000`(부팅 뒤 한 번 있었음 비트만). 지금 상태 비트 0~3은 표본에서 한 번도 켜지지 않았다. 온도 63.7~80.8 °C.

## 움직임 나누기 (odom 기준, [analysis/motion.py](analysis/motion.py) → [analysis/motion.txt](analysis/motion.txt))

| 판 | 범위 | 앞으로 | 제자리 회전 | 느림 | 멈춤 |
|---|---|---|---|---|---|
| `1202_l1` | 93.6 s | 35.0 s | 29.5 s | 7.0 s | 22.5 s |
| `1202_rpp` | 75.1 s | 32.5 s | 22.0 s | 0.5 s | 20.5 s |
| `1202_l1_once` | 154.3 s | 26.0 s | 15.0 s | 23.0 s | 90.5 s |

- 멈춤에는 구간 사이 쉼(2 s + CLI)이 들어 있어 RPP에도 20 s쯤 있다. 처음 MPPI가 RPP보다 길었던 18.5 s는 주로 제자리 회전(+7.5 s)과 느림(+6.5 s)이다.
- `1202_l1`: MPPI 호출 조각 18개(6구간). 조각 끝 17개 중 12개가 `/plan` 직후 0.08 s 안이다. Nav2 Jazzy RotationShim은
  `rotate_to_heading_once`가 false(기본)면 새 경로마다 방향을 다시 재고, `forward_sampling_distance` 0.15 m 앞 점 기준 0.25 rad를 넘으면
  제자리 회전을 맡는다(옆으로 4 cm쯤 비켜도 걸린다). 이것이 끊김의 주된 원인으로 보인다. 나머지 조각 끝은 목표 도착 뒤 `rotate_to_goal_heading`일 수 있다.
  어느 분기가 명령을 냈는지는 bag에 표시가 없어 확정하지 못했다.
- `1202_l1_once`: 조각 7개, 새 경로 직후 끝난 조각 0. 2바퀴째 B에서 AMCL (0.564, 0.207) → (0.613, 0.170), 목표에서 8.3 → 7.5 cm에 머물렀다.
  그동안 cmd_vel은 대부분 0에 가깝고, Nav2가 "Failed to make progress"(5 cm / 10 s)를 8번 내며 follow_path를 다시 시도했다.
  lidar 기준 0.12 m 반사가 로봇 **오른쪽**(lidar가 몸과 180° 돌아 달림)에 있었다. 위치로는 P-3 (0.64, 0.10) 쪽이다.
  장애물 근처에서 목표로 가지 못하는 국소 최소로 보이지만, local costmap · critic 점수 · 최적 궤적을 담지 않아 원인은 확정하지 못했다(추측).
- RPP는 같은 E-3에 세 번 모두 들어갔다.

## 같이 본 것

- **pode2 자동 업데이트:** 부팅 1시간 뒤(10:58) `unattended-upgrade`가 CPU 한 코어의 86 %를 29분 쓰며 Pi를 75 °C로 데웠다.
  설치 전 계산 단계여서 멈췄고(`dpkg --audit` 이상 없음), 측정은 그 뒤에 했다. 타이머(`apt-daily-upgrade.timer`, `apt-daily.timer`)는 같은 날 오후에 사용자 허락으로 껐다(pode1은 아직).
  드라이런 `1202_dry2`(업데이트가 돌던 때)는 Nav2만 띄워도 80~82 °C, `0x80008`(소프트 온도 제한)이 한 번 있었다([robot/pode2/logs/cpu_1202_dry2.csv.zst](robot/pode2/logs/cpu_1202_dry2.csv.zst)).
- **CPU 참고값(`1202_l1`, MPPI 부하, 새 빌드):** 보드 평균 70 %, Nav2 컨테이너 평균 1.10 코어, pode_fsm 평균 0.48 코어.
  TT-56이 요구하는 정지 · 주행, main 대 p12 비교는 아니다.
- **배터리 단위:** `battery/percent`가 99.29, 97.26, 94.97 → 0~100 단위 확인.
- **RViz:** overview 창은 `received_global_plan`(RPP가 냄)만 켜고 `/plan`은 꺼 둔다. MPPI는 `transformed_global_plan`, `optimal_trajectory`를 내므로 MPPI 판에서는 경로가 안 보였다. 로봇별 창은 `/plan`을 켠다.
- **stop.sh 경고:** 세 판 모두 `joint_state_publisher`가 20 s 안에 꺼지지 않아 실패로 나왔다. 매번 직후 ssh로 Nav2 · pode_fsm · launch · 기록기가 남지 않은 것을 확인했다.

## 다음 (시뮬 튜닝, 한 번에 하나씩)

1. 실물에서 본 두 현상을 시뮬에서 먼저 재현한다: 새 경로마다 끼어드는 제자리 회전, E-3 근처 멈춤. 시뮬은 실물보다 반응이 빠르므로(선속도 지연 실물 0.055~0.084 s, Gazebo 0.019~0.048 s) 재현이 안 되면 지연을 넣는다.
2. RotationShim: 매번 0.25 / 한 번만 0.25 / 매번 0.5 / 매번 0.785(Nav2 기본)를 따로 견준다. 안전망으로 남기되 큰 이탈만 잡는 값을 찾는다.
3. 그다음 MPPI 경로 추종 가중치(PathFollow · PathAlign · PathAngle)와 장애물 critic.
4. 실물에 다시 가져갈 때는 local costmap, `optimal_trajectory`, `transformed_global_plan`을 bag에 넣고, RViz overview에 MPPI 경로를 더한다.

## 파일

- `prereg.md` 측정 전 결정, `scripts/` 실행 스크립트, `runs/` 판 로그와 구간 기록(`run_1202_dry2.log`는 주행 없는 드라이런)
- `robot/pode2/<판>` 판 bag(scan, odom, cmd_vel, amcl_pose, particle_cloud, plan, plan_kept, tf, state), `robot/pode2/<판>_mppi` 계산 시간 bag.
  `.mcap`은 저장소 규칙상 `.mcap.zst`로만 들어 있다. 분석 전에 `zstd -d robot/pode2/*/*.mcap.zst`로 푼다
- `robot/pode2/logs/*.zst` launch 로그, CPU · 온도 CSV, 계산 시간 녹화기 로그(`zstd -d`로 푼다)
- `analysis/` 움직임 나누기와 판정 출력
