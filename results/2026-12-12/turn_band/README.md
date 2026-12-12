# 감속 회전 구간 shim(디벨롭 D1) 판 준비 (2026-12-12)

- 설계 · 판 전 기준: `docs/turn_band_shim_2026-12-12.md`(시험 · 구현보다 먼저 커밋). 플러그인 `pode/pode_turn_band`(기본 꺼짐).
- **유효한 Gazebo 판은 없다.** 12-12 04:52와 04:55에 두 번 시도했지만 도구 결함 둘(도메인 범위, 덮어쓰기의 YAML 별칭)로 Nav2가 뜨지 못했고, 규칙대로 멈췄다(아래 두 절). 명령은 설계 문서 6절.
- 장면은 Gazebo에서 확인하지 않았다. A3g가 이 장면에서 가던 중 회전을 만들지 못하면 판정은 "판정 못 함"이다(기준 2.2절).

| 파일 | 하는 일 |
|---|---|
| `plan_tb.txt` | 칸 하나 `TB_drop`: A3g · TB 번갈아(ABBA) 각 5판 |
| `scenes/tb_drop.yaml` | 로봇이 x 0.62를 넘으면 카트가 통로 안으로 미끄러져 들어와 길이 남쪽으로 꺾이는 장면(12-10 "장애물 옮긴 바퀴" 흉내) |
| `scripts/run_tb.sh` | 집 PC WSL 빌드(칸 2) · 확인 · 사슬 · 판정 |
| `scripts/tb_check.py` | 판 전 확인: 덮어쓰기 A3g 블록 = `mppi_a3h.yaml` A3g, `_tb`는 네 줄만 다름, 설치본 플러그인 |
| `scripts/tb_judge.py` | 판정(기준 2절): 가던 중 제자리 회전 · 0.5 s 멈춤 · 닿음 · 몸 최소 거리 · 구간 시간 |
| `scripts/test_tb_tools.py` | 위 도구 시험(가짜 구간 기록, `python3 -m pytest -q results/2026-12-12/turn_band/scripts`) |

- 덮어쓰기: `sim/fleet_gz_sim/nav_overrides/mppi_turnband.yaml`(A3g + `FollowPathMPPI_G_settle_A3_e_f_g_tb`).
- 예상 시간: 10구간, 약 11분(설계 6절).

## 첫 판 시도 실패와 도구 고침 (12-12 04:52 ~ 04:53)

- 04:52:53 칸 1을 잡고 `TB_COMMIT=b4d8d0d0f bash run_tb.sh run`(도메인 기본 151)으로 시작했다. 두 시도 모두 Gazebo launch가 바로 거절했다:
  `[ERROR] [launch]: Caught exception in launch ...: Gazebo 시뮬을 띄우지 않는다: ROS_DOMAIN_ID='151': 43~101 사이로 정해야 한다`
  (원자료 `~/gz_runs/turn_band_2026-12-12_try1_domain151/aborted_TB_drop_045317/tb_drop/launch_1.out` 등). 사슬은 "did not finish twice: stop"으로 멈췄고, 판정은 유효 판 0이라 "판정 못 함"이었다.
- 원인(확정): 실행기 기본 도메인 151이 `sim/fleet_gz_sim/fleet_gz_sim/isolation.py:29`의 격리 검사 범위(43~101) 밖이다. 판 전 `run_tb.sh check`는 dry 계획만 읽고 launch를 띄우지 않아 이것을 잡지 못했다.
- 고침: `run_tb.sh` 기본 `TB_DOMAIN`을 92로 바꿨다. 판정 기준 · 장면 · 제품 코드는 그대로다. 12-11 22:00 세 창 공통 규칙(같은 실패 두 번이면 멈추되, 도구 결함으로 확정되고 고침이 기준 · 제품 코드를 건드리지 않으면 고친 뒤 한 번 다시 돈다)에 따라 한 번만 다시 돈다.

## 다시 돈 판도 실패: 덮어쓰기 파일의 YAML 별칭 (12-12 04:55 ~ 05:02) → Gazebo 멈춤

- 04:55:32 도메인 92로 한 번 다시 돌았다(커밋 6829075d8). 이번에는 Gazebo는 떴지만 Nav2 노드가 모두 시작하자마자 죽었다:
  `[controller_server-9] what(): failed to initialize rcl: Couldn't parse params file: '--params-file /tmp/launch_params_uhxgnpfq'. Error: Will not support aliasing at line 344`
  (map_server · amcl · bt_navigator · planner_server · behavior_server 모두 같음. 원자료 `~/gz_runs/turn_band_2026-12-12/sim/TB_drop/tb_drop/launch_1.out`).
- 원인(확정): `sim/fleet_gz_sim/nav_overrides/mppi_turnband.yaml`에 YAML 앵커 · 별칭(`critics: &id001` … `critics: *id001` 등 아홉 쌍)이 있었다. 이 파일을 만들 때 A3g 블록의 같은 객체를 두 블록에 넣고 `yaml.dump`해서 생긴 것이다. 별칭은 launch가 params를 다시 쓸 때도 남고, rcl은 별칭이 있는 params 파일을 거절한다. 판 전 `tb_check`는 YAML 값만 비교해서 이것을 잡지 못했다.
- 12-11 22:00 규칙의 "한 번 다시 돌기"를 이미 썼으므로 **Gazebo 판은 여기서 멈췄다**. 창 3이 05:02에 사슬(PGID 1574717 · 1575675)을 내리고 칸 1을 놓았다. 판정은 유효 판 0이라 "판정 못 함"이고, 이 브랜치의 판 결과는 없다.
- 고침(다음 판을 위해, 판정 기준 · 장면 · 제품 코드는 그대로):
  - 덮어쓰기를 별칭 없이 다시 썼다. 앞 주석 세 줄과 키 순서는 그대로이고, YAML로 읽은 값이 고치기 전과 같다(`yaml.safe_load` 비교).
  - `tb_check.alias_errors`를 더해 `override_errors`가 앵커 · 별칭을 오류로 낸다. 시험 둘을 먼저 썼고(고치기 전 2 실패), 고친 뒤 `test_tb_tools.py` 13 통과.
  - rcl로 직접 확인: `ros2 run demo_nodes_cpp talker --ros-args --params-file <파일>`이 옛 파일은 "Will not support aliasing at line 145"로 거절, 새 파일은 정상 실행.
- 다음에 돌리는 명령은 그대로다(`TB_COMMIT=<이 고침 SHA> bash run_tb.sh run`, 도메인 92, 칸 1, 약 11분). 돌릴지는 사용자가 정한다(같은 일에서 실패가 두 번 났기 때문).

### 고친 뒤 헤드리스 확인 (12-12 05:08 ~ 05:10, 칸 2, Gazebo 없음, 도메인 153)

- 네 계열 비교의 `headless_check.sh`와 같은 길로 확인했다: `launch_parts.sim_nav_params`(Gazebo launch가 쓰는 함수)로 시뮬 Nav2 설정에 덮어쓰기를 합친 뒤, `controller_server` 하나를 그 파일로 띄워 configure했다. 설치본은 `~/gg_build/turnband/install`이다.
- 옛 덮어쓰기(6829075d8): 합친 파일에 YAML 앵커 · 별칭 토큰이 18개 남았다. controller_server는 `Couldn't parse params file ... Will not support aliasing at line 463`으로 죽었다. Gazebo 판의 오류와 같다.
- 고친 덮어쓰기(8d280bfa5 이후): 별칭 토큰 0개, `unconfigured [1]` → configure `Transitioning successful` → `inactive [2]`. 로그: `Created controller : FollowPathMPPI_G_settle_A3_e_f_g_tb of type nav2_rotation_shim_controller::RotationShimController`, `Created internal controller for rotation shimming: FollowPathMPPI_G_settle_A3_e_f_g_tb of type pode_turn_band::TurnBandShim`.
- 확인하지 않은 것: activate와 실제 주행(costmap TF가 없음), Gazebo에서 Nav2 전체가 뜨는지. 확인 스크립트는 저장소에 넣지 않았다(창 3 scratchpad `w3_tb_headless.sh`). 띄운 controller_server는 도메인으로 골라 내렸고 남은 것은 없다.

## Gazebo 한 번 (12-12 13:11 ~ 13:21, 사용자 11:45 승인, 칸 1, 도메인 92)

- 사용자 12-12 11:45 지시 A: 도구 결함 두 고침(도메인 92, YAML 별칭 제거, fee38259d) 뒤 한 번 다시 돌리는 것을 승인. 판 전 기준(설계 문서 2절)은 그대로 두었다. 이번에도 실패하면 더 고치지 않고 멈추기로 했다. 월요일에는 쓰지 않는다.
- 판 전 확인(12:0x): `isolation.problems()` 통과(도메인 92), `run_tb.sh check`의 `check_setup: OK` · `tb_check: OK`. 설치본 `~/gg_build/turnband/install/.../nav_overrides/mppi_turnband.yaml`은 이 worktree 파일을 가리키는 링크이고 별칭 0개다. 앞 시도 기록은 `~/gz_runs/turn_band_2026-12-12_try2_alias`로 옮겼다.
- 명령: `TB_COMMIT=fee38259d GZ_WATCH_WIN_MB=2048 bash run_tb.sh run && bash run_tb.sh judge`. 13:11:19 칸 잡음 → 13:21:05 사슬 끝(rc 0). 칸 가드 pre ok · post clean. 원자료 `~/gz_runs/turn_band_2026-12-12`(WSL).
- `chain.log`의 "commit -dirty"는 사슬이 WSL git으로 커밋을 읽지 못해 빈 값이 찍힌 것이다(WSL git은 Windows worktree를 못 읽음). 돈 커밋은 `commits_tb.txt`의 fee38259d이고, 판 전 worktree에 바뀐 파일은 없었다.
- 유효 판: 두 controller 각 5판, 모두 실시간 비 1.000. 뺀 판 · 보충 판 없음.

### 판정: 미달 (`judge/summary.md`)

| 항목 | 판정 | TB | A3g |
|---|---|---|---|
| TB 성공 5/5(조임) | 채움 | 5/5 | 5/5 |
| 가던 중 제자리 회전 < A3g | 채움 | 14 | 25 |
| 0.5 s 넘는 멈춤 < A3g | **못 채움** | 7 | 2 |
| 닿음 0 | **못 채움** | 2 | (5) |
| 몸 최소 거리 ≥ A3g − 0.005 m | 채움 | 0.001 | 0.000 |
| 구간 시간 ≤ A3g | 채움 | 평균 29.89 s | 평균 37.69 s |

- 판별(sim 초): A3g 35.2 · 39.7 · 19.2 · 46.8 · 47.5, TB 43.9 · 34.1 · 18.9 · 19.8 · 32.8. 0.5 s 넘는 멈춤은 TB 0판 4 · 1판 2 · 3판 1, A3g는 4판 2뿐이다. 닿음(판정 지표: 몸과 장애물 면 거리 0.005 m 이하인 사건)은 TB 0판 · 4판 1씩, A3g는 0 · 1 · 4판 1씩, 3판 2다. 판별 몸 최소 거리는 A3g 0 · 1판 0.000 m, 3판 0.0038, 4판 0.0049, TB 0판 0.0008, 4판 0.0027 m다.
- 참고(판정 항목 아님, `judge/summary.json`의 판별 값 합): 제자리 회전 시간 합 TB 46.3 s · A3g 63.6 s, 멈춤 시간 합 TB 13.4 s · A3g 18.2 s. TB는 0.5 s 넘는 멈춤이 더 잦았지만 멈춘 시간의 합은 더 짧았다.
- 확인한 것: 이 장면에서 TB는 가던 중 제자리 회전 · 구간 시간 · 닿음이 A3g보다 적거나 짧았다. 그러나 판 전 기준의 "0.5 s 넘는 멈춤 < A3g"와 "닿음 0"을 채우지 못해 등급은 미달이다. A3g도 5판 중 4판에서 5 mm 안까지 다가갔고 그중 0 · 1판은 몸 최소 거리가 0.000 m였다. 이 장면(좁은 틈 costmap a1)은 기준 controller도 "닿음" 지표에 걸리는 장면이다.
- 추측: TB의 원호 검사가 감속 구간에서 회전 대신 멈춤을 고르는 때가 있어 0.5 s 넘는 멈춤이 늘었을 수 있다. 판 기록만으로는 확인하지 않았다.
- 사용자 지시대로 여기서 멈춘다. 기준 · 장면 · 코드는 바꾸지 않았고, 다시 돌리지 않는다. TB는 기본 꺼짐 그대로이며 실물에 넣지 않는다.
