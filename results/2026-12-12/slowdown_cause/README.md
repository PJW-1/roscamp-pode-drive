# MPPI 장애물 옆 감속 원인 분석 도구 (2026-12-12)

12-10 실물 판에서 사용자가 본 "A3g가 장애물 옆을 지날 때 감속(멈칫)"이 CostCritic의 비용 때문인지 12-10 bag으로 확인한다. 판단 기준은 결과 전에 커밋한 `criteria.md`다. 로봇 · Gazebo는 쓰지 않는다. 결과는 아직 없다(bag 원본이 학원 PC에만 있음).

## 월요일(12-14) 학원 PC 명령

이 브랜치(`analysis/slowdown-cause-2026-12-12`)의 worktree 맨 위에서:

```bash
source /opt/ros/jazzy/setup.bash && python3 results/2026-12-12/slowdown_cause/slowdown_cause.py results/2026-12-10/mppi_a3_real/robot/1210_navfn_a3g_abba results/2026-12-10/mppi_a3_real/robot/1210_navfn_a3g_full
```

- 인자는 bag 폴더(metadata.yaml과 .mcap이 든 폴더)다. 12-10 README대로라면 bag은 학원 PC의 `results/2026-12-10/mppi_a3_real/robot/<TAG>/`(git 밖, `exp/mppi-a3-real-2026-12-10` worktree)와 `~/real_1210/bags/<TAG>/`에 있다. 이 worktree에 없으면 그 경로를 그대로 인자로 준다.
- 출력: `results/2026-12-12/slowdown_cause/out/report.md`(판정 줄 · 토픽 Hz · 표)와 `out/samples_<TAG>.csv`(표본마다 한 줄). `--out <폴더>`로 바꿀 수 있다. 같은 내용이 화면에도 나온다.
- 메모리: local costmap(160 × 160 칸, 2 Hz 설정)을 모두 올린다. 판 하나 약 500 s면 수십 MB다. global costmap은 읽지 않는다.
- 함께 볼 것: `ros2 bag info <bag 폴더>`의 `local_costmap/costmap` · `costmap_updates` 메시지 수(도구 표의 수와 같아야 한다).

## 1. bag에 local costmap이 있는가

**있다(토픽 구독 기록).** 근거(bag 기록 로그, 이 브랜치):

- `results/2026-12-10/mppi_a3_real/robot/bag_1210_navfn_a3g_abba.log:15` `Subscribed to topic '/pode2/local_costmap/costmap'`, `:16` `.../local_costmap/costmap_updates`
- `bag_1210_navfn_a3g_full.log:16` · `:17` 같은 두 토픽
- A3f 판도 같다: `bag_1210_navfn_a3f_abba.log:16` · `:17`, `bag_1210_navfn_a3f_once.log:15` · `:16`
- 12-10 판 기준 `criteria.md`의 "bag 더함" 줄(`BAG_COSTMAP=1`, 전역 · 지역 `costmap` · `costmap_updates`)과 12-10 README의 "bag costmap으로 다시 계산" 기록도 같은 방향이다.

**몇 Hz인지는 이 집 PC에서 확인하지 못했다.** bag 폴더(metadata.yaml 포함)는 git 밖이라 이 브랜치에 없다. 로그는 구독만 보여 주고 메시지 수는 없다. 설정값은 다음과 같다.

| 항목 | 값 | 출처 |
|---|---|---|
| local costmap publish_frequency | 2.0 Hz | `pode/pode_nav_config/params/nav2_params.yaml:314` |
| update_frequency(controller가 보는 갱신) | 5.0 Hz | 같은 파일 `:313` |
| always_send_full_costmap | true → 매번 full `costmap`을 내고 `costmap_updates`는 나오지 않을 것으로 본다 | `:348` |
| 틀 · 칸 · 창 | odom · 0.0125 m · 2 m(160 × 160) | `:315` · `:321` · `:319` |
| inflation | 반경 0.15 m, cost_scaling_factor 3.0 | `:345` · `:346` |

도구가 bag마다 local costmap 토픽의 메시지 수와 Hz(첫 ~ 끝 메시지)를 표 맨 위에 낸다. 월요일 출력에서 이 값을 이 절에 옮겨 적는다.

- 2 Hz면 표본(cmd_vel 약 30 Hz) 시각의 costmap은 최대 0.5 s 묵는다. controller는 5 Hz로 갱신된 costmap을 쓰므로 bag의 costmap은 controller가 본 것의 일부만 남긴 표본이다. 도구는 표본마다 costmap 나이를 낸다.
- costmap 토픽이 비어 있으면(구독만 하고 메시지 0) 라이다 scan과 진열대 지도로 local costmap을 다시 만들어야 한다. 그 길의 한계: inflation 파라미터(반경 0.15 · 기울기 3.0 · inscribed 0.040 m)를 설정 파일대로 가정해야 하고, obstacle_layer의 지움(raytrace)과 갱신 시각(5 Hz)을 흉내 내야 하며 scan과 odom의 시각 차, AMCL 지도 맞춤 오차(진열대 지도를 쓸 때)가 비용 단계(특히 0.040 m 두께의 253 띠)를 바꿀 수 있다. 이 도구는 그 길을 만들지 않았다.

## 2. 표본 정의 (`speed_vs_clearance.py`와 같게)

지시의 `clearance_speed.py`는 이 저장소에 없다. 같은 일을 하는 `results/2026-12-10/mppi_a3_real/scripts/speed_vs_clearance.py`의 정의를 쓴다.

- 표본 = `cmd_vel` 메시지 하나(bag 수신 시각), 주행 중 vx > 0.01.
- 라이다 최솟값 = 그 시각 직전 scan의 range_min ~ range_max 안 값 가운데 최솟값(전 방향). `export_motion_csv.py`의 `all` 칸과 같다. 구간 0.10 ≤ 값 < 0.15(`BINS`의 두째 칸). 단, 도구는 bag의 원시 값(시각 · 거리 · 속도)으로 고르고 `speed_vs_clearance.py`는 반올림한 CSV(시각 · 거리 소수 셋째, 속도 넷째 자리)로 고르므로, 경계(0.10 · 0.15 m 근처, 같은 ms의 scan)에 걸린 표본 몇 개는 12-10 표와 다를 수 있다.
- controller = 그 시각 직전 `controller_selector`.
- **더한 것:** goal 앞 0.3 m 제외. `speed_vs_clearance.py`에는 이 거름이 없다. goal은 그 시각 직전 `plan`의 끝점(map 틀), 로봇 자리는 tf map→odom(직전 값) ∘ odom 보간(`cell_summary.py`의 `Poses`와 같은 셈).
- 느린 = vx < 0.08, 빠른 = vx ≥ 0.08.

## 3. 시각마다 셈

| 셈 | 내용 | 판정에 씀 |
|---|---|---|
| (1) 몸 아래 최대 비용 | 몸 직사각형 x −0.080 ~ 0.040, y ±0.056 m(0.12 × 0.112 m, base_footprint 기준, local footprint 다각형을 덮음)을 odom 자세로 돌려 놓고, 중심이 그 안에 드는 칸과 로봇 중심 칸 가운데 최대 비용 | 아니오 |
| (2) 근사 궤적 비용 단계 | 그 시각 명령 (vx, wz)을 56걸음 × 0.05 s(= 2.8 s, `mppi_a3.yaml`의 `FollowPathMPPI_G_settle_A3_e_f_g` 블록 `time_steps` · `model_dt`를 실행 때 읽음) 그대로 굴린 점 가운데 2걸음마다(CostCritic `trajectory_point_step` 2) 28점의 중심 칸 비용을 254 / 253 / 1 ~ 252 / 0 / 모름으로 센다. **MPPI가 실제로 고른 궤적이 아니라 근사다.** | 예(253 · 254 비율) |
| (3) 깜빡임 | 표본 앞 2 s 안 연속한 costmap 두 장 사이에서, 로봇 0.3 m 안 같은 세계 칸이 254 ↔ 254 아님으로 바뀐 횟수의 합(rolling window가 옮겨가도 같은 세계 칸끼리 견줌) | 아니오(기록만) |

- 비용 되돌림: bag의 costmap은 OccupancyGrid라 Nav2 `Costmap2DPublisher`가 비용을 0 → 0, 253 → 99, 254 → 100, 255 → −1, 1 ~ 252 → 1 + 97(i − 1)/251로 바꿔 둔 값이다(`nav2_costmap_2d/src/costmap_2d_publisher.cpp` 95 ~ 103행, 태그 1.3.13). 단계는 정확히 되돌아오고 1 ~ 252 사이 값은 그 칸의 가장 작은 비용으로 근사한다.
- costmap 창 밖 점은 CostCritic처럼 255(모름)로 센다.

## 4. CostCritic(Nav2 Jazzy)과 같은 셈인가

읽은 소스: `ros-navigation/navigation2` 태그 **1.3.13**(커밋 f4108e5b1c2bce804a1aa0c7be6673a8eb4a1501, WSL에 깔린 `ros-jazzy-nav2-mppi-controller 1.3.13-1noble.20260921`과 같은 판). `jazzy` 브랜치 끝(362ed55e, 2026-12-10)의 `cost_critic.cpp`와 바이트까지 같다(diff 없음, 이 파일의 마지막 변경 커밋 803e7b81). WSL `/opt/ros/jazzy`에는 소스(.cpp)가 없어 GitHub에서 읽었다.

`nav2_mppi_controller/src/critics/cost_critic.cpp`:

| 줄 | 내용 |
|---|---|
| 26 · 29 · 30 · 32 · 34 | `consider_footprint`(기본 false) · `critical_cost`(300) · `near_collision_cost`(기본 253) · `near_goal_distance`(기본 0.5) · `trajectory_point_step`(2) |
| 37 | `weight_ /= 254.0f` |
| 151 ~ 154 | 로봇이 goal에서 `near_goal_distance` 안이면 `near_goal` |
| 159 ~ 165 | 궤적 점을 `trajectory_point_step`마다 고름, `traj_len = floor(time_steps / step)` |
| 178 ~ 188 | 점의 **중심 칸** 비용 `costmap->getCost(...)`. 창 밖이면 255, 1 미만이면 건너뜀 |
| 190 ~ 194 | `inCollision(...)`이면 그 궤적 비용 = `collision_cost`, 그만 셈 |
| 196 ~ 200 | 주석 "we collision check based on the footprint actual, but score based on the center-point cost regardless", `pose_cost >= near_collision_cost_`(253)이면 `critical_cost` 더함 |
| 201 ~ 202 | 아니고 `near_goal`이 아니면 중심 칸 비용을 그대로 더함 |
| 211 ~ 216 | 궤적마다 합 × `weight_ / traj_len`(power 1) |

`nav2_mppi_controller/include/nav2_mppi_controller/critics/cost_critic.hpp` 59 ~ 81행 `inCollision`: `consider_footprint`이고 중심 비용이 `possible_collision_cost_`(circumscribed 반경의 inflation 비용) 이상일 때만 `footprintCostAtPose`로 몸 모양 비용을 보고, LETHAL이면 부딪힘, INSCRIBED는 `consider_footprint`이면 부딪힘 아님.

**정리:** 중심 칸 비용이 253 이상이면 critical_cost(300)를 매기고, 몸 모양(footprint)은 부딪힘 판정에만 쓴다. A3g 블록은 `consider_footprint: true` · `critical_cost: 300` · `cost_weight: 1.0` · `near_goal_distance: 0.3` · `trajectory_point_step: 2`이고 `near_collision_cost`는 적지 않아 기본 253이다(`mppi_a3.yaml` 257 ~ 265행).

**도구와 다른 점:**

1. 궤적: CostCritic은 잡음을 넣은 500개 후보 궤적(현재 속도에서 가속 한계 안)을 매긴다. 도구는 내보낸 명령 하나를 일정하게 굴린 한 줄이다. 시작 자세도 다르다: controller는 DelayCompShim(0.055 s 지연 보상) 뒤 자세에서 굴리고, 도구는 cmd_vel 수신 시각의 odom 보간 자세에서 굴린다.
2. (1) 몸 셈: Nav2 `footprintCostAtPose`는 footprint **다각형의 변(둘레 선)** 위 칸만 보고, 그것도 중심 비용이 circumscribed 비용 이상일 때만 부른다. 도구의 (1)은 직사각형 **안 모든 칸**을 본다(기록만이라 판정과 무관). 이 자리의 circumscribed 반경은 다각형 뒤 모서리 0.0845 m라 대략 비용 252 · e^(−3 × (0.0845 − 0.040)) ≈ 220 이상에서 몸 모양 검사가 돈다(inscribed 0.040 m는 다각형 앞 변, 손셈 추정).
3. costmap: controller는 5 Hz로 갱신된 costmap을 쓰고, bag에는 2 Hz(설정) publish만 남는다.
4. goal 근처: CostCritic은 goal 0.3 m 안에서 1 ~ 252 비용을 더하지 않는다(critical은 더함). 도구는 그 표본을 아예 뺀다.
5. 비용 크기: 중간 값은 OccupancyGrid에서 되돌린 근사다. 단계(0 / 1 ~ 252 / 253 / 254 / 255)는 같다.

참고(손셈): weight 1.0이면 궤적 하나에 critical 점 하나가 300 / 254 / 28 ≈ 0.042, 모든 점이 비용 214(19 cm 틈 가운데 추정)면 214 / 254 ≈ 0.84를 더한다.

## 5. 시험

```bash
source /opt/ros/jazzy/setup.bash && python3 -m pytest -q results/2026-12-12/slowdown_cause/
```

ROS 없이 도는 셈 시험과, rosbag2 mcap 가짜 bag(`write_fake_bag`, 토픽 이름 · 타입은 12-10 bag과 같은 `/pode2/...`)을 만들어 도구 전체를 돌리는 시험이 있다. 시험하는 것: A3g 블록 값 읽기(56 · 0.05), 비용 단계 경계 252 / 253 / 254(publisher 바꿈표를 지나서도), 몸 직사각형 회전(뒤 7 cm 점이 180° 돌면 빠지고, 옆 7 cm 점이 90° 돌면 들어옴), 근사 궤적 점 수 28 · 2걸음 간격, costmap_updates 적용, 깜빡임 셈(창이 4칸 옮겨가도 같은 세계 칸), 표본 나눔(10 / 15 cm 경계, goal 0.3 m 경계, vx 0.08 경계, 멈춤), 판정 규칙(정확히 2배는 지지), 가짜 bag의 알려진 답(느린 표본 28점 가운데 253이 8점, 빠른 표본 5점, 깜빡임 0 · 1, 뺄 표본 셋 뺌, 판정 "지지 안 함", costmap Hz 1.82).

## 파일

- `criteria.md`: 판단 기준(결과 전에 커밋).
- `slowdown_cause.py`: 도구. `test_slowdown_cause.py`: 시험.
- `out/`: 월요일 출력(아직 없음).
