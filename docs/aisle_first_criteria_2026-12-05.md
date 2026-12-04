# 통로 먼저(`aisle_first`) Gazebo 판정 기준 초안 (돌리기 전에 정함, 2026-12-05)

- 브랜치 `feat/aisle-first-robot-2026-12-05`(바탕 main `b5b850d8`). `aisle_first`를 `pode/pode_aisle_first` 패키지로 옮겨 실물 launch에도 넣은 브랜치다(기본 끔).
- 판은 이 브랜치의 마지막 커밋 이후 빌드로 돈다.
- 이 문서는 **초안**이다. 주 세션이 숫자를 고쳐 판을 돌리기 전에 확정 커밋한다. 확정한 뒤에는 결과를 보고 기준을 바꾸지 않는다.
- 계획 세션 지시: "RPP · MPPI(L1)로 `f_cart` · `h_block` 확인".
- 기준선: TT-55 카트 기준선(`exp/tt55-cart-baseline-2026-12-03`의 `results/2026-12-03/tt55_cart_baseline/README.md`). RPP만, `aisle_first` 끔으로 `f_cart` 10/10(14.3 ± 0.3 s, 접촉 0, 통로로 간 판 3), `h_block` 10/10(24.4 ± 0.9 s, 접촉 0, 모두 넓은 곳으로 돌아감)이다.
- 지난 시제품 결과(11-26, 5판씩, `docs/worklog_rl_tracks_2026-11-26.md` 8d절): RPP + `aisle_first`는 `f_cart` 5/5(통로 판 5/5, 20.9~51.4 s), `h_block` 2/5였다. 그 뒤 주행 중 판단을 goal 상태로 바꾸는 고침(fec28a85 등)이 들어갔고, 고친 뒤 RPP `h_block` 결과는 같은 문서 여덟째 묶음에 있다.

## 1. 무엇을 보나

1. `aisle_first`를 켜면 통로 안 정적 카트(`f_cart`)를 **통로 안으로** 지나가는가(RPP와 MPPI L1 각각).
2. 통로가 막혔을 때(`h_block`) **멈춘 뒤 우회로 넓은 곳을 돌아** 도착하는가.
3. 켠 값으로 치르는 것: 구간 시간, 접촉, 10 s 멈춤, 우회와 통로 사이를 오가는 판.
4. 옮긴 코드가 시제품과 같은 동작인가(끈 칸이 TT-55 기준선과 같은 수준인가).

이 판들에는 사람 기다림 신호(`people_wait`)를 내는 노드가 없다. 따라서 그 기능은 동작하지 않고, 결과는 시제품 규칙과 같은 규칙의 결과다.

사람 기다림 신호의 약속(TT-73과 정함): TT-73 노드는 켜져 있는 동안 `/<로봇>/people_wait`(`std_msgs/Bool`)를 5 Hz로 계속 내고 RELIABLE · VOLATILE이다. `aisle_first` 노드는 마지막 메시지가 `people_wait_timeout_s`(기본 2.0 s)보다 오래되면 false로 본다(true인 채 내는 쪽이 죽어도 진척 시간이 영영 멈추지 않게). 0 이하 값은 거절한다.

## 2. 칸과 판 수

| 칸 | controller | `aisle_first` | 장면 |
|---|---|---|---|
| 1 | RPP(`FollowPathGoal`) | 끔 | `f_cart` |
| 2 | RPP | 끔 | `h_block` |
| 3 | MPPI L1(`FollowPathMPPI_L1`) | 끔 | `f_cart` |
| 4 | MPPI L1 | 끔 | `h_block` |
| 5 | RPP | 켬 | `f_cart` |
| 6 | RPP | 켬 | `h_block` |
| 7 | MPPI L1 | 켬 | `f_cart` |
| 8 | MPPI L1 | 켬 | `h_block` |

- 칸마다 10판, 모두 80판. `run_bench.sh`는 장면 하나에 Gazebo 하나를 띄우고 두 controller를 ABBA 차례로 번갈아 돈다.
- 장면 정의: `docs/mppi_light_2026-11-27/gz_demo.yaml`(TT-55와 같은 파일). `f_cart` = 통로 안 카트 `demo_cart`(진열대 A 남쪽 면에서 2 cm, 남쪽으로 0.24 m 남음). `h_block` = `demo_cart` + 그 옆에 서 있는 사람 `stander`(몸 0.094 m가 못 지나감).
- MPPI L1: `sim/fleet_gz_sim/nav_overrides/mppi_levels_20hz.yaml`의 `FollowPathMPPI_L1`(batch 500, time_steps 56, model_dt 0.05, 20 Hz). main의 실물 측정 `mppi_timed`가 쓰는 L1 값(`pode/pode_nav_config/launch/pode_nav_params.py` `MPPI_L1`)과 같다. 이 overrides는 RPP 칸에도 함께 들어간다(controller 목록과 L0~L2 블록을 더할 뿐 RPP 값은 바꾸지 않는다).
- 길 유지(`plan_keep`)는 main 기본(켬) 그대로 둔다(TT-55도 켠 채였다).
- 라이다 잡음은 `run_bench.sh` 기본 0.003 m(TT-55와 같다).

## 3. 지표 (판마다)

| 지표 | 어디서 | 뜻 |
|---|---|---|
| 성공 | `report.py` `legs.csv` | Nav2 SUCCEEDED이면서 실제 위치가 goal에서 `arrive_m` 0.10 m 안 |
| 접촉 | `legs.csv` `collisions`, `body_min_m` | 몸 다각형과 장애물 면 거리가 `collision_m` 0.005 m 이하인 때가 한 번이라도 있으면 접촉 판 |
| 구간 시간 | `legs.csv` `time_s` | 출발점에서 goal까지 sim 초 |
| 실제 통로 판 | `legs.csv` `truth_in_band` | **실제 궤적**의 모든 점이 가운데 통로 띠(y 0.404~0.754) 안(`metrics.py` `in_band`). 출발점 O_IN(0.49, 0.625)과 goal M_E(1.645, 0.55)는 모두 띠 안이다 |
| 실제 넓은 곳 판 | `legs.csv` `truth_in_band` = False | 실제 궤적이 한 번이라도 띠 밖(넓은 곳)을 지났다 |
| 계획 통로 판 | `legs.csv` `plan_in_band` | 판 동안의 모든 전역 경로 점이 띠 안. 참고로만 적는다 |
| 판정 못 함 | `plan_in_band` 또는 `truth_in_band`가 빈 값(None) | 계획 기록이나 실제 궤적 기록이 없는 판. 통로 · 넓은 곳 어느 쪽에도 세지 않고 따로 적는다 |
| DETOUR 전환 수 | launch 로그 `launch_*.out` | 판의 벽시계 구간(leg JSON `wall_t0`~`wall_t1`) 안의 `aisle_first: detour on` 줄 수. 로그 앞머리 `[INFO] [<epoch 초>]`가 벽시계다 |
| 시작 모드 | launch 로그 | `wall_t0` 앞의 마지막 모드 줄이 `detour on`이면 우회 모드로 시작한 판 |
| 10 s 멈춤 | `legs.csv` `blocked` | 10 s 동안 실제 위치가 0.05 m보다 덜 움직인 사건 수(`blocked_window_s`, `blocked_move_m`) |
| 실시간 비 | `legs.csv` `rtf` | 0.9 미만이면 버린다(아래) |
| 달린 길 | `legs.csv` `path_m` | 실제 궤적의 길이(m) |

- `report.py`의 표 칸 "통로로 간 판"(`in_corridor`)은 계획과 실제가 **모두** 띠 안일 때만 참이다. 이 판정에서는 쓰지 않는다. TT-55 기준선(RPP, `aisle_first` 끔)의 `legs.csv`를 다시 세면 `f_cart`는 `truth_in_band` 10/10, `plan_in_band` 3/10, `in_corridor` 3/10이었고, `h_block`은 셋 모두 0/10이었다. 실제 통로 판은 `legs.csv`의 `truth_in_band` 칸을 직접 세어 낸다.
- 주의: TT-55에서 끈 RPP도 `f_cart` 실제 통로 판이 10/10이었다(카트 남쪽 0.24 m 틈을 띠 안에서 지나감). 그래서 `f_cart` 통과 기준만으로는 켬과 끔이 갈리지 않을 수 있다. 켬의 효과는 `h_block`과 계획 통로 판 수에서 본다.

## 4. 버리는 판과 보충

- TT-55와 같은 규칙: 실시간 비가 0.9 미만인 판은 버리고 같은 칸을 같은 수만큼 더 돈다. 첫 10판 표와 최종 표를 함께 적는다(버린 판이 실패 판이면 최종 표만으로는 좋아 보인다).
- `report.py`는 실시간 비가 낮은 판을 저절로 빼지 않는다. 또 `run_bench.sh`를 같은 출력 폴더에 다시 돌리면 반복 번호 0부터 다시 써서 앞 판 파일을 덮는다. 그래서 보충은 이렇게 한다.
  1. 첫 묶음의 `report/legs.csv`에서 `rtf` < 0.9인 판(장면, controller, repeat)을 `discarded.txt`에 손으로 적는다.
  2. 그 칸만 **다른 출력 폴더**로 돈다: `BENCH_CONTROLLERS=<그 controller 하나>`, `BENCH_REPEATS=<버린 수>`, 출력 `~/gz_runs/aisle_on_topup`(끈 묶음이면 `aisle_off_topup`). 다른 값은 첫 묶음과 같다.
  3. 최종 legs 폴더를 따로 만든다: 첫 묶음 `legs/*.json`에서 버린 판을 빼고 복사한 뒤, 보충 판을 반복 번호 10부터 고쳐 복사한다(파일 이름과 JSON의 `repeat` 둘 다). 아래 6절의 짧은 스크립트를 쓴다.
  4. 첫 묶음 legs 폴더로 첫 10판 표를, 최종 legs 폴더로 최종 표를 `report.py`로 낸다.
- 판을 시작할 때 실제 위치가 출발점에서 벗어나 옮긴 판(`replaced`)은 버리지 않고 적는다.
- 시작 모드가 우회인 판은 버리지 않고 따로 적으며, 통로 판 수에서 뺀다(새 goal 규칙이 있으므로 0을 기대한다).

## 5. 문턱 (초안, 주 세션이 확정)

### 5.1 끈 칸(1~4): 비교 바탕이 성립하는가

- 칸 1(RPP 끔 `f_cart`)과 칸 2(RPP 끔 `h_block`)가 아래를 모두 채우면 "기준선과 같은 수준"으로 적는다. 하나라도 못 채우면 장비 · 설정이 TT-55와 달라진 것으로 보고, 켠 칸의 판정은 하되 기준선과 견주지 않는다.
  - 성공 9/10 이상, 접촉 판 0.
  - 구간 시간 중앙값이 TT-55 기준선의 ±15 % 안(초안). TT-55 `final/legs.csv` 중앙값: `f_cart` 14.12 s, `h_block` 23.69 s.
  - 달린 길(`path_m`) 중앙값이 TT-55 기준선의 ±10 % 안(초안). TT-55 중앙값: `f_cart` 1.149 m, `h_block` 1.834 m.
  - 실제 통로 판 수가 TT-55와 2판 넘게 다르지 않다(초안). TT-55: `f_cart` 10/10, `h_block` 0/10.
- 칸 3 · 4(MPPI L1 끔)는 판정하지 않고 숫자만 적는다(MPPI L1의 카트 장면 기준선이 없으므로 이번이 첫 기준선이다).

### 5.2 켠 칸(5~8): controller마다 판정

- **`f_cart` 통로 통과**: 성공하고 실제 통로 판인 판이 8/10 이상, 성공 9/10 이상, 접촉 판 0. 통로에서 실패한 판은 8판에 넣지 않는다. 판정 못 함 판은 분모에 남기고 통과로 세지 않는다.
- **`h_block` 막히면 우회**: 성공 9/10 이상, 접촉 판 0, 성공 판 모두 DETOUR 전환이 1번 이상이고 실제 넓은 곳 판이다("우회 성공" = 성공 · 실제 넓은 곳 판 · DETOUR ≥ 1). 판정 못 함 판은 우회 성공으로 세지 않는다.
- **우회 비용**: 켠 `h_block`의 평균 구간 시간이 같은 controller의 끈 `h_block` 평균보다 15 s 넘게 길지 않다. 넘으면 "우회는 되지만 느리다"로 적는다.
- **오감**: DETOUR 전환이 3번 이상인 판이 칸마다 1판 이하. 2판 이상이면 "우회와 통로 사이를 오간다"로 적고 그 판들의 모드 줄을 붙인다.
- **10 s 멈춤**: 켠 칸의 10 s 멈춤 사건이 있는 판이 칸마다 2판 이하. 넘으면 그 판들의 멈춘 자리와 모드를 적는다.
- 두 controller 각각에 대해, `f_cart` 통로 통과와 `h_block` 막히면 우회를 모두 채우면 **"통로 먼저, 막히면 우회가 Gazebo에서 된다(<controller>)"**로 적는다. 하나만 채우면 채운 쪽과 못 채운 쪽을 나눠 적는다. 우회 비용 · 오감 · 10 s 멈춤은 판정 문장에 붙는 단서로 적는다.
- 10판씩이라 1판 차이는 판정을 뒤집는다. 실물에 켤지는 사용자가 정한다(이 판정만으로 켜지 않는다).

## 6. 실행 명령 (WSL, 주 세션)

빌드(이 브랜치, 필요한 패키지만):

```bash
source <ROS · 의존 작업 공간 env>
cd ~/gg_build/<빌드> && MAKEFLAGS=-j4 nice -n 10 colcon build \
  --base-paths /mnt/c/Users/pjw/ros2camp/wt/w5-aisle \
  --build-base ~/gg_build/<빌드>/build --install-base ~/gg_build/<빌드>/install \
  --packages-up-to fleet_gz_sim pode_aisle_first \
  --packages-skip pode_rl_controller pode_compute_bench --packages-skip-regex 'learning.*'
set +u; source ~/gg_build/<빌드>/install/setup.bash
```

판(끔 한 번, 켬 한 번. 각각 두 장면 × 두 controller × 10판). `run_bench.sh`가 장면마다 무거운 실행 잠금을 잡고 놓는다:

```bash
cd /mnt/c/Users/pjw/ros2camp/wt/w5-aisle
BENCH_DOMAIN=<도메인> BENCH_REPEATS=10 \
  BENCH_CONFIG=$PWD/docs/mppi_light_2026-11-27/gz_demo.yaml \
  BENCH_OVERRIDES=$PWD/sim/fleet_gz_sim/nav_overrides/mppi_levels_20hz.yaml \
  BENCH_CONTROLLERS='FollowPathGoal FollowPathMPPI_L1' \
  BENCH_LAUNCH_ARGS='aisle_first:=false' \
  tools/nav_bench/run_bench.sh ~/gz_runs/aisle_off f_cart h_block
BENCH_DOMAIN=<도메인> BENCH_REPEATS=10 \
  BENCH_CONFIG=$PWD/docs/mppi_light_2026-11-27/gz_demo.yaml \
  BENCH_OVERRIDES=$PWD/sim/fleet_gz_sim/nav_overrides/mppi_levels_20hz.yaml \
  BENCH_CONTROLLERS='FollowPathGoal FollowPathMPPI_L1' \
  BENCH_LAUNCH_ARGS='aisle_first:=true' \
  tools/nav_bench/run_bench.sh ~/gz_runs/aisle_on f_cart h_block
for d in aisle_off aisle_on; do
  python3 tools/nav_bench/report.py --config docs/mppi_light_2026-11-27/gz_demo.yaml \
    --legs ~/gz_runs/$d/legs --out ~/gz_runs/$d/report
done
```

- `<도메인>`은 숫자로 바꾼다(43~101). 변수는 명령 앞에 직접 붙여 그 명령의 환경으로만 넘긴다. `run_bench.sh`는 `BENCH_CONTROLLERS`를 따옴표 없이 `--controllers $BENCH_CONTROLLERS`로 펼치므로, 공백으로 나뉜 두 이름이 bench_node 인자 둘이 된다.
- 보충(4절)은 같은 꼴로 `BENCH_CONTROLLERS='<controller 하나>' BENCH_REPEATS=<버린 수>`, 출력 `~/gz_runs/aisle_on_topup`(또는 `aisle_off_topup`)으로 돈다. 최종 legs 폴더는 이 스크립트로 만든다(`discarded.txt`는 한 줄에 `장면 controller repeat`):

```bash
python3 - ~/gz_runs/aisle_on ~/gz_runs/aisle_on_topup ~/gz_runs/aisle_on_final <<'PY'
import json, pathlib, sys
first, topup, final = map(pathlib.Path, sys.argv[1:4])
drop = {tuple(l.split()) for l in (first / "discarded.txt").read_text().splitlines() if l.strip()}
(final / "legs").mkdir(parents=True, exist_ok=True)
for p in sorted((first / "legs").glob("*.json")):
    r = json.loads(p.read_text())
    if (r["scenario"], r["controller"], str(r["repeat"])) not in drop:
        (final / "legs" / p.name).write_text(json.dumps(r))
for p in sorted((topup / "legs").glob("*.json")):
    r = json.loads(p.read_text())
    r["repeat"] += 10
    (final / "legs" / f"{r['scenario']}_{r['controller']}_{r['repeat']}.json").write_text(json.dumps(r))
PY
```
- 빌드가 이 브랜치 것인지는 `launch_1.out`의 `aisle_first: Rules(...) ... people_wait people_wait` 첫 줄(새 노드만 낸다)로 확인한다. 켠 묶음에 이 줄이 없으면 그 묶음을 버린다.
- DETOUR 전환 수와 시작 모드는 장면 폴더(`~/gz_runs/aisle_on/<장면>/launch_*.out`)의 `aisle_first:` 줄을 판의 `wall_t0`~`wall_t1`(leg JSON)로 나눠 센다. 셈 스크립트는 결과 폴더에 같이 넣는다.

## 7. 예상 시간

- TT-55는 장면 셋 × 10판(한 controller)에 31분이었다(판당 약 1분, 출발점으로 돌아오는 시간 포함).
- 이번은 묶음마다 두 장면 × 두 controller × 10판 = 40판이다. 끈 묶음은 약 45분, 켠 묶음은 멈춘 뒤 우회하는 5 s와 느린 판(11-26 RPP `f_cart` 20.9~51.4 s)을 생각해 약 60분으로 본다. 장면 사이 잠금 쉼(180 s 이상)과 Gazebo 띄우기를 더해 **모두 2~2.5시간**이다. 실시간 비 보충이 생기면 늘어난다.

## 8. 결과를 적을 곳

- `results/2026-12-05/aisle_first_gz/README.md`: 조건(커밋, 빌드, 도메인, 시각), 첫 10판 표와 최종 표(칸 8개 × 3절 지표), 5절 판정 문장, 끈 칸과 TT-55 기준선의 비교, 버린 판 목록.
- 표 아래에 판별 DETOUR 줄(`modes.txt`, 11-26 시제품 결과와 같은 형식)을 둔다.
