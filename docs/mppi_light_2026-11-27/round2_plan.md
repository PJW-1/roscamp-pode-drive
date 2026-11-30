# MPPI 경량화 2차 실행 계획 (2026-11-30 밤, 집 PC)

보고서 `docs/report_2026-11-27_mppi_light.md` 5절의 2차 제안을 돈다. 이 문서는 판을 돌리기 전에 커밋한다. 판정 규칙은 결과를 보고 바꾸지 않는다.

## 1. 무엇을 돌리나

- 장면: `f_cart`(`docs/mppi_light_2026-11-27/gz_demo.yaml`), `c_moving`(`tools/nav_bench/scenarios.yaml`). Q2→E-3는 돌지 않는다.
- 판 수: 칸마다 `BENCH_REPEATS=10`. 순서는 1차와 같은 `run_order`(bench_node 기본).
- 묶음 A: overrides `sim/fleet_gz_sim/nav_overrides/mppi_levels_20hz.yaml`,
  `BENCH_CONTROLLERS="FollowPathGoal FollowPathMPPI_L0 FollowPathMPPI_L1 FollowPathMPPI_L2"`. 2장면 × 4 × 10 = 80판.
- 묶음 B: overrides `mppi_levels_10hz.yaml`, `BENCH_LAUNCH_ARGS="mppi_auto:=false"`, `BENCH_CONTROLLERS="FollowPathMPPI_L4"`. 2장면 × 1 × 10 = 20판.
  10 Hz RPP와 L3는 돌지 않는다(H5는 이번에 보지 않는다).
- 공통은 1차와 같다: 속도 상한 0.12, 라이다 잡음 0.003, 시뮬 AMCL, keeper 기본 켬, headless, `tools/nav_bench/run_bench.sh`.

## 2. 환경과 배치

- 집 PC: Windows + WSL2 Ubuntu, ROS 2 Jazzy, 16 스레드, WSL 메모리 15 GB. 1차는 학원 PC(12코어)였다. 실시간 비와 CPU %는 1차와 그대로 견주지 않는다.
- WSL 작업 공간 `~/gg_build/mppi_r2_1130`(이 브랜치를 clone해 전체 빌드).
- 두 판 동시: 도메인 71 · 72, `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, `ROS_DISCOVERY_SERVER` · `ROS_STATIC_PEERS` · `ROS_SUPER_CLIENT` · Fast DDS 프로파일 변수는 unset.
  잠금 폴더(`BENCH_LOCK`)는 판마다 따로 둔다.
  - 도메인 71: 묶음 A f_cart → 묶음 B f_cart → 묶음 B c_moving
  - 도메인 72: 묶음 A c_moving
  (두 줄의 길이를 비슷하게 맞추려는 배치이고, 칸의 내용은 위 1절과 같다.)
- 같은 WSL에서 청소 로봇 Gazebo 확인이 먼저 돈다. 큐는 `/home/pjw/gz_runs/cleaner_fw_1130.done`이 생긴 뒤 시작하고, 120분이 넘으면 그냥 시작해 그 사실을 로그와 보고서에 적는다.
- 칸 하나가 Nav2를 못 띄우거나 반복을 다 마치지 못하면 이유를 적고, 그 칸만 한 번 통째로 다시 돈다. 실시간 비가 낮은 판 때문에 다시 돌지는 않는다(1차와 다름).

## 3. 판정 (결과 전에 정함)

- 1판정: 보고서 3절 규칙을 그대로 쓴다(후보 L1 · L2 · L4 vs L0, 장면마다 모두).
  - 성공 판 수가 L0보다 1판 넘게 줄지 않는다(2판 이상 줄면 "같지 않다").
  - 접촉 판(몸 여유 0.005 m 이하가 한 번이라도 있는 판)이 L0보다 늘지 않는다.
  - 성공 판 시간 평균이 L0보다 2 SE(Welch) 넘게 나빠지지 않는다. 시간은 통로 판(계획 경로와 실제 궤적이 모두 띠 안)만 견주고,
    장면에 통로 판이 하나도 없으면 모든 판으로 견준다. 한쪽에 성공한 통로 판이 둘 미만이면 "판정 불가"("같다"로 세지 않음).
  - 성공 · 접촉은 모든 판으로 센다. 후보는 두 장면 모두 "같다"인 가장 가벼운 단계다.
  - 도구: `python3 docs/mppi_light_2026-11-27/verdict.py <A legs.csv ...> -- <B legs.csv ...>` → `verdict_r2.md`.
- 2판정: 같은 규칙에서 시간 비교의 "통로 판"을 실제 궤적만으로 정한 표(`--truth-band`, `truth_in_band`) → `verdict_r2_truth.md`,
  그리고 시간을 모든 판으로 견준 표(`--all-legs`) → `verdict_r2_all_legs.md`를 같이 낸다. 셋이 갈리면 셋 모두 적고, 1판정을 주 판정으로 둔다.
- 칸마다 실시간 비 0.9 미만 판 수를 적는다(판정 표의 열과 `table.md`의 열). 그런 판도 판정에서 빼지 않는다.
- L4(10 Hz) vs L0(20 Hz)의 차이에는 주기 차이와 MPPI 설정 차이가 섞여 있다(1차와 같음).
- 1차(칸마다 5판)와 합치지 않는다. PC가 달라서다. 1차와 견주는 것은 방향이 같은지만 본다.

## 4. 결과 전 예상

- L1은 두 장면 모두 L0와 같다(1차에서 어긴 규칙이 없었다). f_cart 통로 판이 10판에서도 부족하면 1판정은 다시 판정 불가일 수 있고, 2판정(실제 궤적)으로는 같다.
- L2는 c_moving에서 접촉이 늘어 같지 않을 수 있다(1차 다시 돈 칸 5 vs 3).
- L4는 정하지 못했다(1차 칸에 따라 갈림).

## 5. 남기는 것

- `results/2026-11-30/mppi_light_r2/<묶음>_<장면>/`: `table.md` · `legs.csv` · `compare.png` · `tracks.png` · `runs.txt`, 판정 `verdict_r2*.md`.
- 판별 원본 JSON과 launch 로그는 커밋하지 않는다.
- 보고서 6절 "2차 결과 (11-30 밤, 집 PC)".
