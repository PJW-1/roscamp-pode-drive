# 월요일(12-14) 시연용 nav 고르기 묶음

브랜치 `feat/demo-nav-1214`(origin/main a3b81e005에서). 시연 설정은 월요일 통과본으로 고정하고, 새 선택지는 모두 **기본 꺼짐**이다. 아무것도 주지 않으면 `make_params.py`가 만드는 파일은 main과 바이트까지 같고, start.sh가 launch에 넘기는 인자도 같다.
진짜 부딪힘 검사(비용 254, `collision_cost`)와 몸 모양 검사(`consider_footprint`)는 건드리지 않는다.

## 1. 한 줄로 고르기 (`tools/real_pode/start.sh`)

| 변수 | 값 | 하는 일 |
|---|---|---|
| `NAV_CTL` | 비움 · `rpp` | 지금과 같다(Nav2 goal = FollowPathGoal, RPP) |
| | `a3g` | `FollowPathMPPI_G_settle_A3_e_f_g`를 controller 목록 끝에 더하고 Nav2 goal을 그것으로 시작한다 |
| | `a3h1` | A3g와 `FollowPathMPPI_G_settle_A3_e_f_g_h1`을 **둘 다** 더한다(FollowPathGoal도 그대로). 처음 쓰는 controller는 `a3g`와 같은 A3g이고, A3h1 칸은 controller 선택 토픽으로 바꾼다(기록 칸용) |
| | `tb` | A3g와 `FollowPathMPPI_G_settle_A3_e_f_g_tb`(감속 회전 20° 2제곱, 사용자 12-13 15:40)를 **둘 다** 더하고 Nav2 goal을 TB로 시작한다. A3g로는 controller 선택 토픽으로 되돌린다(A3g와 견주는 칸용). `pode_turn_band`가 이 로봇에 빌드돼 있어야 하고, 없으면 start.sh가 띄우지 않고 1로 끝난다 |
| `MPPI_A3` | `g` | 12-10 도구(`run_a3.sh` · `wrappers/run_a3g.sh`)가 넘기는 이름. `NAV_CTL=a3g`와 같다. `NAV_CTL`과 함께 주면 거절. 비면 끔. `f` · `e`는 거절(이 키트에 없다) |
| `NAV_PLANNER` | 비움 · `navfn` | 지금과 같다(NavFn) |
| | `smac2d` | 전역 계획기 `GridBased`를 Smac 2D로 바꾼다(이름 GridBased는 그대로). 운반 로봇만 |
| `LOCAL_INFLATION` | 비움 | 파일 값(3.0, 0.15) 그대로 |
| | `<기울기>,<반지름>` | local costmap `inflation_layer`의 `cost_scaling_factor` · `inflation_radius` 두 키만 덮는다. 예: `100,0.0875` |
| `GLOBAL_INFLATION` | 비움 | 파일 값(15.0, 0.15) 그대로 |
| | `<기울기>,<반지름>` | global costmap `inflation_layer`의 `cost_scaling_factor` · `inflation_radius` 두 키만 덮는다. 예: `3,0.25`. 바뀌는 곳은 홀 Nav2 goal 구간뿐이다(통로는 관제 고정 경로). 재생 시험에서 합격한 값은 아직 없다(`results/2026-12-17/inflation`) |

```bash
NAV_CTL=a3g start.sh pode1 0.12 0.10 1.5708
NAV_CTL=a3h1 NAV_PLANNER=smac2d start.sh pode1 0.12 0.10 1.5708
NAV_CTL=tb start.sh pode1 0.12 0.10 1.5708
LOCAL_INFLATION=100,0.0875 start.sh pode1 0.12 0.10 1.5708
GLOBAL_INFLATION=3,0.25 start.sh pode1 0.12 0.10 1.5708
```

거절(echo 뒤 exit 2, 아무것도 띄우지 않음): 모르는 이름, `LOCAL_INFLATION` · `GLOBAL_INFLATION`의 숫자 아님 · 쉼표 개수 틀림 · 부호, `MPPI=1`과 `NAV_CTL`(값과 상관없이) · `MPPI_A3`, `RL_POLICY`나 `CLEANER=1`과 `NAV_CTL=a3g|a3h1|tb`, `CLEANER=1`과 `NAV_PLANNER=smac2d`, `NO_MOTION=1`과 다섯 모두.
`LOCAL_INFLATION`의 범위는 `make_params.py`가 보고, 거절하면 start.sh도 exit 2로 끝난다: 기울기 > 0, 반지름 ≥ local 발자국의 외접 반지름(0.0845 m), 그리고 외접 거리의 팽창 비용 `int(252 · exp(-기울기 · (0.0845 − 내접 0.040)))` ≥ 1(곧 기울기 ≤ 124). 어느 하나라도 어기면 MPPI CostCritic이 중심 비용 0인 점에서 발자국 검사를 건너뛰는 자리가 생긴다(exp/mppi-a3h-2026-12-11 `docs/mppi_a3h_criteria_2026-12-11.md` 3.3절 (라)). 이 계산은 연속 거리 근사이고 칸 이산화는 보지 않는다.
`GLOBAL_INFLATION`의 범위도 `make_params.py`가 본다: 기울기 > 0, 반지름 ≥ global 발자국의 내접 반지름(0.066 m = 0.056 + padding 0.01). NavFn은 점으로 길을 짜므로 내접 띠만 몸을 막고, MPPI CostCritic은 local만 읽으므로 local의 외접 규칙은 적용하지 않는다.
start.sh는 `make_params.py`가 값을 거절(코드 2)하면 이제 exit 2로 끝난다(main은 exit 1). 그래서 틀린 SPEED · RL 정책 이름도 exit 2가 된다.

## 2. 어떻게 이어지나

- `make_params.py --nav-ctl a3g|a3h1|tb --planner smac2d --local-inflation F,R --global-inflation F,R`: 줄 단위로 넣고 바꾸며 다른 줄은 그대로 둔다. 바꾼 뒤 YAML이 "원본 + 그 키"와 같은지 확인하고, 다르면 쓰지 않는다. 블록의 `vx_max`만 `--speed`(기본 0.12, 블록 값과 같음)로 바꾼다(12-10 키트의 `with_mppi_a3`와 같다).
- Nav2 goal을 고른 블록으로 시작하는 것은 launch 인자 `goal_controller`(`real_pode.launch.py` → `nav2.launch.py`)다. 비면 트리 그대로. 주면 `mppi_timed`와 같은 방법으로 트리 사본의 `ControllerSelector` 기본값만 바꾼다. 그 이름이 params의 `controller_plugins`에 없거나 `mppi_timed:=true`와 함께면 launch가 멈춘다.
- 블록 값: `pode/pode_nav_config/params/nav_ctl_blocks.yaml`(손으로 고치지 않는다).

## 3. 출처

| 무엇 | 출처 |
|---|---|
| A3g 블록 | `b4b50866` `pode/pode_nav_config/params/mppi_a3.yaml`의 `FollowPathMPPI_G_settle_A3_e_f_g`, 줄 그대로(exp/mppi-a3-real-2026-12-10). 12-15에 `angular_disengage_threshold`만 0.2 → 0.4로 바꿨다. 사슬 RotationShim → TimingShim → DelayCompShim → MPPI |
| A3h1 블록 | exp/mppi-a3h-2026-12-11(`3052b8da`) `sim/fleet_gz_sim/nav_overrides/mppi_a3h.yaml`의 `FollowPathMPPI_G_settle_A3_e_f_g_h1`, 줄 그대로. A3g와 `CostCritic.cost_weight`(1.0 → 0.5)만 다르다 |
| TB 블록 | 사용자 12-13 15:40 지시: A3g 블록 줄 그대로에서 RotationShim `angular_dist_threshold` 0.5 → 1.309, `primary_controller` → `pode_turn_band::TurnBandShim`, 그 안쪽 `turn_band_inner_controller: pode_timing_shim::TimingShim`, `turn_band_enabled: true` · `min_deg 20.0` · `shape 2.0`, 나머지 TB 숫자는 플러그인 기본값(max 75 · v_max 0.12 · v_min 0.03 · w 1.0 · check 1.0)을 실수로 적음. 꺾인 직선(knee)은 끔. 사슬 RotationShim → TurnBandShim → TimingShim → DelayCompShim → MPPI. 블록 이름은 시뮬 보기 판과 같다 |
| `pode/pode_turn_band` 패키지 | exp/turn-band-watch-1213 `776a04459`의 `pode/pode_turn_band` 그대로(곡선 지수 shape · 꺾인 직선 knee 포함, knee는 기본 꺼짐). `deploy.sh` 목록에 더했고 `md5_check.sh`도 커밋에 있으면 본다 |
| `pode/pode_delay_comp` 패키지 | exp/mppi-a3-real-2026-12-10 끝 `e1b30b50`에서 그대로(그 패키지를 마지막으로 바꾼 커밋 `3d32a5a3`. b4b50866 · a3h 브랜치의 것과 같다). `deploy.sh` 목록에 더했다 |
| Smac 2D 값 | exp/smac2d-2026-12-10(`e1a68fd2`) `pode/pode_nav_config/launch/pode_nav_params.py`의 `SMAC2D`와 `with_planner`(tolerance · allow_unknown은 NavFn 값을 이어 받음) |
| `bag_record.sh`의 `BAG_COSTMAP=1` · `BAG_MPPI_A3` · `BAG_IMU`와 그 시험 | `e1b30b50`의 `tools/real_pode/bag_record.sh` · `tools/test/test_bag_record.py` 그대로(마지막으로 바꾼 커밋 `b4b50866`, BAG_COSTMAP은 `a9305be9`). main의 두 파일은 갈라진 뒤 바뀌지 않아 더하기만이다 |
| `bag_record.sh`의 `BAG_MAX_BYTES` | 이 브랜치에서 새로 씀(사용자 12-12 지시 "월요일 bag은 `--max-bag-size 90000000`으로 잘라 녹화"). 기본 90000000이면 `ros2 bag record`에 `--max-bag-size 90000000`을 붙이고, 0이면 붙이지 않는다(옛 명령 줄). 숫자 아님 · 음수 · 빈 값 · 앞자리 0은 거절(exit 2). **기본 명령 줄이 바뀐다**: `-s mcap` 다음에 `--max-bag-size 90000000`이 들어간다(사용자 지시라 기본이 자르는 쪽) |

A3g 블록이 쓰는 다른 것: TimingShim 파라미터(`timed_controller` · `summary_period_s` · `slow_ms` · `summary_level`)는 main의 `pode_timing_shim`이 이미 받는다(그 패키지는 main과 12-10 브랜치가 같다). DelayCompShim 파라미터(`inner_controller` · `delay_comp_*`)는 들여온 패키지가 받는다. 플러그인 xml은 패키지 안 `delay_comp_plugin.xml`. RotationShim의 `angular_disengage_threshold`는 0.4 rad(23°)다. 12-10 실물 판 값은 0.2였는데, 12-15 실물 회전 넘김 시험 칸 A에서 넘침이 29.4° → 0.0°로 줄어 사용자가 0.4로 정했다(`test/rotation-1215` `results/2026-12-15/rotation/README.md`). A3h1 · TB 블록도 같은 값이다(A3g에서 정한 키만 다른 블록).

## 4. 12-10 키트와 같은가 (MPPI_A3=g 대 NAV_CTL=a3g)

12-10 키트(`e1b30b50`)에서 `make_params.py` 사본에 launch 단계 `with_avoidance` + `with_mppi_a3(g)`를 적용한 값과, 이 브랜치에서 `make_params.py --nav-ctl a3g` 사본에 `with_avoidance`를 적용한 값을 견줬다: controller 목록 · A3g 블록 · 파라미터 전체가 같다(다른 키 0개, 12-14 비교). 12-15에 `angular_disengage_threshold`를 0.4로 바꿔 지금은 이 키 하나만 다르다. 행동 트리는 두 키트 모두 `tree_with_goal_controller`로 같은 이름을 넣는다.

## 5. 로봇에서 필요한 것 (확인하지 않음)

- 배포(`deploy.sh`)하면 `pode_delay_comp`도 가고, 로봇에서 빌드해야 한다. a3g · a3h1에는 `nav2_mppi_controller`가 있어야 한다(12-10 실물 A3g 판에서 썼다).
- tb는 속도 0.12(start.sh 다섯째 인자를 비우거나 0.12)에서만 뜬다. 감속 회전 띠의 속도(`turn_band_v_max` 0.12)는 MPPI `vx_max`를 거치지 않고 바로 나가므로, 낮은 속도를 주면 띠가 그보다 빨리 달린다. 그래서 `make_params.py`가 다른 속도의 tb를 거절하고(끝 코드 2) start.sh는 아무것도 띄우지 않는다.
- tb는 `pode_turn_band`를 따로 빌드한다: `cd ~/nav2fleet_ws && colcon build --packages-skip pode_turn_band` 다음에 `MAKEFLAGS=-j1 colcon build --packages-select pode_turn_band --parallel-workers 1 --cmake-args -DBUILD_TESTING=OFF`. 둘째 빌드가 실패해도 첫째(나머지 패키지)와 `NAV_CTL=a3g`는 그대로다. 둘째가 실패한 로봇에는 옛 `pode_turn_band` 설치본이 남아 있을 수 있으므로 `NAV_CTL=tb`를 쓰지 않고 A3g로 간다(start.sh는 설치본이 있는지만 본다).
- 헤드리스 확인(12-13, PC WSL, 로봇 아님): `make_params.py --speed 0.12 --nav-ctl tb` 사본에 `with_avoidance`를 적용한 파일로 controller_server만 띄워 configure가 성공했고, 로그에 TurnBandShim이 `20.0~75.0 deg, v 0.120~0.030 m/s, shape p 2.00`으로, 안쪽이 TimingShim → DelayCompShim → MPPI로 만들어졌다.
- smac2d에는 `nav2_smac_planner`가 있어야 한다. 로봇에 깔려 있는지는 이 작업에서 보지 않았다.
- `BAG_MPPI_A3=g`는 A3g 블록의 `compute_ms` · `delay_comp_pred`만 담는다. A3h1 블록 토픽은 담지 않는다. 담는 `plan_keep/decision`은 main의 길 유지 노드가 내지 않는 토픽이라 비어 있다.
