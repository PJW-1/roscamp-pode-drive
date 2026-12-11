# 감속 회전 구간 shim(디벨롭 D1) 판 준비 (2026-12-12)

- 설계 · 판 전 기준: `docs/turn_band_shim_2026-12-12.md`(시험 · 구현보다 먼저 커밋). 플러그인 `pode/pode_turn_band`(기본 꺼짐).
- **판(Gazebo)은 돌리지 않았다.** 창 3이 집 PC 잠금 차례(3번)에 돌린다. 명령은 설계 문서 6절.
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
