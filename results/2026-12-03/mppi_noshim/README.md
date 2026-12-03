# RotationShim 없는 G 칸 (`G_noshim`) — 준비 (2026-12-03 밤, 칸은 아직 돌지 않음)

- 기준: `docs/mppi_noshim_criteria_2026-12-03.md`(칸을 돌리기 전에 커밋). 판정 · 지표 정의 · 칸 구성은 그 문서가 정한다.
- 설정: `sim/fleet_gz_sim/nav_overrides/mppi_noshim.yaml`(`tools/nav_bench/mppi_tune.py ... G G_noshim L1_noshim`로 만든다).
- 이 폴더에는 아직 결과가 없다. 칸을 돈 뒤 `scripts/post_noshim.sh`가 `sim/`에 표와 판정을 쓴다.

## 1. 0b-7 G 칸이 어떻게 돌았나 (읽어서 정리)

- [확정] 칸 정의: `docs/mppi_0b6_time_rule_2026-12-03.md` 5.3절. 칸 `G_oe3`(L1 · G · RPP)와 `G_e3box`(L1 · G), 각 10판, `ODOM_HZ=30`.
- [확정] 실행: `results/2026-12-03/mppi_0b6/sim/run_G/lane_g.sh`. 연기 판 `G_smoke`(G 1판) → `g_valid.py`로 유효 조건 확인 → 75 s 쉼 → `tune_cell.sh G_oe3 ...` → 75 s → `tune_cell.sh G_e3box ...`.
- [확정] `tune_cell.sh`는 `run_bench.sh`를 부른다(`tools/nav_bench/tune_cell.sh:45-48`). `run_bench.sh`는 장면마다 잠금을 잡고 `ros2 launch fleet_gz_sim one_pode.launch.py`를 띄운 뒤 `bench_node.py`가 controller를 번갈아 돈다(`tools/nav_bench/run_bench.sh:41-90`).
- [확정] 칸 인자(`results/2026-12-03/mppi_0b6/sim/G_oe3/cell.txt`): 응답 노드 `v_delay=0.03,v_tau=0.065,w_delay=0.03,w_tau=0.072`, 각가속도 한계 20, odom 30 Hz, `mppi_0b6.yaml`, bag 토픽 정규식, `mppi_auto:=false`, 라이다 잡음 0.003(`run_bench.sh` 기본).
- [확정] `G` 블록: RotationShim → TimingShim(`timed_controller: pode_delay_comp::DelayCompShim`) → DelayCompShim(`inner_controller: MPPI`, d 0.055, τ 0.065, 나이 켬) → MPPI L1(`sim/fleet_gz_sim/nav_overrides/mppi_0b6.yaml:295-393`).
- [확정] 분석: `results/2026-12-03/mppi_0b6/sim/run_G/g_post.sh` → `b6_analyze.py --judge32`, `g_valid.py`, `pred_error.py`, `hesitation.py`.

## 2. 이 칸에서 새로 쓴 것

| 파일 | 내용 |
|---|---|
| `scripts/run_noshim.sh` | 칸 실행(`check` · `smoke` · `oe3` · `e3box` · `all` · `r1`) |
| `scripts/post_noshim.sh` | 유효 조건(`g_valid.py`) → `noshim_analyze.py` |
| `scripts/check_plugins.py` | 설정 파일(`--sim-merge`면 시뮬이 쓸 합친 controller_server 설정 전체)의 pluginlib 클래스가 설치본에 등록됐는지(12-03 새벽 `pode_timing_shim` 빠짐 사고 대비) |
| `noshim_metrics.py` | 기준 3절 지표(회전 조각, 90° 넘는 회전, 회전 끝 지나침, 앞 0.10 m 경로 방향 어긋남) |
| `noshim_analyze.py` | 칸 합치기(실시간 비 보충) · 표 · 4절 판정 |

- [확정] `real_plan/README.md` 9절의 "경로 대비 방향 어긋남" 계산은 저장소에 스크립트가 없었다(그 README가 그렇게 적었다). 그래서 `noshim_metrics.py`를 새로 만들었다. `phase_split.py`는 bag용이고 이 칸은 구간 기록만 쓰므로 문턱(출발 0.03 m, 끝 0.10 m)만 따랐다.
- [확정] 이 PC의 A4 `D1` 칸 구간 기록(`~/gz_runs/n3_a4/sim/D1`)에 분석 도구를 돌려 보았다(판정 아님, 도구 확인용). RPP는 90° 넘는 회전 끝 지나침 평균 2.4°, 어긋남 부호 바뀜 0 · 0.7 /구간, L1(RotationShim 있음)은 63.0° · 2.2 · 1.9 /구간이었다.
