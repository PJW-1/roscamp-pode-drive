# RotationShim 없는 G 칸 (`G_noshim`) — 결과 (2026-12-03 밤 ~ 12-04 새벽, 집 PC)

- 기준: `docs/mppi_noshim_criteria_2026-12-03.md`(칸을 돌리기 전에 커밋). 판정 · 지표 정의 · 칸 구성은 그 문서가 정한다.
- 설정: `sim/fleet_gz_sim/nav_overrides/mppi_noshim.yaml`(`tools/nav_bench/mppi_tune.py ... G G_noshim L1_noshim`로 만든다).
- 결과: `sim/summary.md`(표와 판정, `scripts/post_noshim.sh`가 만듦), `sim/summary.json`, `sim/reverse_fraction.txt`(`scripts/reverse_fraction.py`). 원자료(bag 포함)는 WSL `~/gz_runs/mppi_noshim_2026-12-03/`.

## 0. 결과 요약 (기준 4절 그대로)

- 칸: `NS_smoke` 23:39~23:44, `NS_oe3` 23:45~00:15, `NS_e3box` 00:16~01:07(12-04). 도메인 74, 브랜치 `exp/mppi-noshim-2026-12-03` `355e0b25`(기준 문서는 칸 전 `4b65db77`), 빌드 `~/gg_build/n4_noshim`(플러그인 15종 등록 확인). 실시간 비 0.9 미만 구간 0(버린 판 · 보충 칸 없음). 유효 조건은 두 칸 모두 채움.
- **`G_noshim` 판정: 미달.** 1 성공 못 채움(oe3 18/20, e3_box 10/20), 2 10 s 넘는 멈춤 못 채움(oe3 4, e3_box 11구간), 3 접촉 못 채움(e3_box 1구간), 4는 실패 구간 때문에 모름.
- `L1_noshim`(대조): **옛 실패 재현**(oe3 17/20, e3_box 13/20, 10 s 멈춤 4 · 9).
- 같은 칸의 `G`(RotationShim 있음)는 두 칸 모두 20/20, 접촉 0, 10 s 멈춤은 e3_box 1구간. oe3 구간 평균은 to_e3 11.3 · to_oout 10.5 s로 RPP(10.9 · 8.7 s)보다 0.3 · 1.8 s 길다(이 PC, 응답 노드 켬).

| 칸 | controller | 성공 | 끝 상태(실패) | 10 s 멈춤 | 접촉 | 후진 명령 비율 | 방향 어긋남 \|e\| 평균 rad (to_e3 · to_oout) |
|---|---|---|---|---|---|---|---|
| NS_oe3 | G_noshim | 0.405 | 0.404 | 0.570 | 0.416 | 4 | 0.489 | 0.210 |
| NS_oe3 | L1_noshim | 0.373 | 0.371 | 0.554 | 0.495 | 4 | 0.413 | 0.145 |
| NS_oe3 | G | 0.000 | 0.000 | 0.000 | 0.000 | 0 | 0.000 | 0.000 |
| NS_oe3 | RPP | 0.000 | 0.000 | 0.000 | 0.000 | 0 | 0.000 | 0.000 |
| NS_e3box | G_noshim | 0.239 | 0.237 | 0.557 | 0.756 | 11 | 0.315 | 0.350 |
| NS_e3box | L1_noshim | 0.302 | 0.300 | 0.562 | 0.677 | 9 | 0.391 | 0.295 |
| NS_e3box | G | 0.003 | 0.003 | 0.000 | 0.041 | 1 | 0.003 | 0.000 |
| NS_e3box | RPP | 0.000 | 0.000 | 0.000 | 0.000 | 0 | 0.000 | 0.000 |

- 후진 명령 비율은 구간 창 안 `/pode1/cmd_vel`의 `linear.x` < −0.005 비율이다(기준에 없는 숫자, 판정에 쓰지 않음). 방향 어긋남은 기준 3절 지표(가운데 토막, 앞 0.10 m)다. 나머지 숫자(90° 넘는 회전, 회전 끝 지나침, 주기 놓침, compute)는 `sim/summary.md`.
- [확정] RotationShim이 없으면 구간 창 안 `cmd_vel` 메시지의 24~41 %가 후진 명령이다(메시지 개수 비율이고 시간 가중 비율이 아니다). `G`와 RPP는 0~0.3 %다. 두 설정의 MPPI 값은 같다(`vx_min` −0.05, PreferForward 무게 5.0, `mppi_noshim.yaml`). 다른 것은 RotationShim 하나다.
- [추측] 큰 회전을 RotationShim이 맡지 않으면, MPPI가 제자리 회전 대신 뒤로 빠지며 도는 궤적을 고르고, 그동안 경로 방향과 크게 어긋난 채(평균 약 1.4~1.6 rad) 목표 쪽으로 붙지 못해 90 s 상한에 걸린다. 지연 보상(G_noshim 대 L1_noshim)으로는 이 꼴이 줄지 않았다. 가를 판: `vx_min` 0(후진 금지) 또는 PreferForward 무게를 올린 noshim 칸. 기준에 없던 새 칸이라 이번에는 돌지 않았다.

## 0.0.1 덧붙임 (12-04 아침, 판정 밖): 후진 비율 시간 가중 · 10 s 멈춤 뺌

사용자 지시: "후진 명령 24~41 %"를 10 s 넘게 선 구간을 뺀 시간 가중 비율로 다시 세어, 멈춘 동안 작게 떨린 명령이 부풀렸는지 본다. 스크립트 `scripts/reverse_time_weighted.py`(시험 `scripts/test_reverse_time_weighted.py`), 결과 `sim/reverse_time_weighted.json`.

| 칸 | controller | 메시지 비율 | 시간 가중 | 시간 가중(기준 멈춤 뺌) | 기준 멈춤이 구간 시간에서 차지한 몫 | 기준 멈춤이 있는 구간 수 | (비교) 시간 가중(odom 멈춤 뺌) | (비교) odom 멈춤 몫 |
|---|---|---|---|---|---|---|---|---|
| NS_oe3 | G_noshim | 0.405 | 0.404 | 0.563 | 0.408 | 4 | 0.489 | 0.210 |
| NS_oe3 | L1_noshim | 0.373 | 0.371 | 0.555 | 0.493 | 4 | 0.413 | 0.145 |
| NS_oe3 | G | 0.000 | 0.000 | 0.000 | 0.000 | 0 | 0.000 | 0.000 |
| NS_oe3 | RPP | 0.000 | 0.000 | 0.000 | 0.000 | 0 | 0.000 | 0.000 |
| NS_e3box | G_noshim | 0.239 | 0.237 | 0.542 | 0.746 | 11 | 0.315 | 0.350 |
| NS_e3box | L1_noshim | 0.302 | 0.300 | 0.542 | 0.661 | 9 | 0.391 | 0.295 |
| NS_e3box | G | 0.003 | 0.003 | 0.000 | 0.041 | 1 | 0.003 | 0.000 |
| NS_e3box | RPP | 0.000 | 0.000 | 0.000 | 0.000 | 0 | 0.000 | 0.000 |

- 시간 가중: 각 명령이 다음 명령까지 유지된 시간을 무게로 셌다. 유지 시간은 0.2 s와 구간 끝에서 자른다.
- 기준 멈춤: 기준 문서의 "10 s 넘는 멈춤"(BLOCKED, `stall_far_s`)과 같은 신호다. 구간 기록의 참값 위치가 어느 한 점에서 0.05 m 안에 10 s 이상 머문 구간들을 모두 찾아 겹치면 이은 것이다(제자리 회전과 작은 흔들림도 멈춤에 든다). 명령 유지 시간은 멈춤 경계에서 잘라, 멈춤과 겹친 몫만 뺀다. 기준 멈춤이 있는 구간 수는 0.0절 표의 10 s 멈춤 구간 수(oe3 4 · 4, e3_box 11 · 9 · G 1)와 같다.
- (비교) odom 멈춤: 12-04 아침 첫 판의 정의다. `/pode1/odom`이 |v| < 0.01 m/s, |w| < 0.05 rad/s로 10 s 넘게 이어진 구간이다. 제자리 회전이나 흔들림을 멈춤으로 보지 않아 기준과 다르다(e3_box G의 멈춤 1구간을 놓쳤다). Codex 검토로 기준 정의를 주 열로 바꾸고 경계 자르기를 고쳤다.
- [확정] 시간 가중 비율은 메시지 비율과 거의 같다(차이 0.003 이하).
- [확정] 기준 멈춤 구간을 빼면 noshim 두 controller의 후진 비율이 오른다(oe3 G_noshim 0.40 → 0.57, e3_box G_noshim 0.24 → 0.56). 따라서 10 s 넘는 멈춤 동안의 명령이 이 비율을 끌어올린 것은 아니다.
- [추측] 남은 후진 명령은 대부분 움직이거나 10 s 이하로 멈칫하는 동안 나왔다. 10 s 이하 멈춤은 빼지 않았으므로, 짧은 멈칫 동안의 떨림이 얼마나 섞였는지는 이 표로 가를 수 없다.
- [확정] noshim 두 controller는 구간 시간의 42~76 %를 기준 멈춤으로 보냈다(G는 e3_box 4 %, RPP 0).

## 0.1 내일(12-04) 실물에 올릴 것 제안

- `G_noshim`은 올리지 않는다(시뮬 미달, 접촉 1 · 10 s 멈춤 다수).
- settle(D, 학원)은 12-04 01시 현재 원격에 결과가 없다. 학원 결과가 시뮬 기준을 채우면 settle을, 아니면 이미 실물 확인 판을 돈 `G`를 RPP와 함께 시험 후보로 올리는 것을 제안한다. 근거와 한계를 함께 적는다: 이 PC에서 `G`는 oe3에서 RPP보다 0.3 · 1.8 s 길었지만 e3_box에 10 s 넘는 멈춤이 1구간 있었다. 12-03 실물 확인 판(판정 없음, 방향마다 3구간씩 6구간)에서 `G`는 RPP보다 구간 평균 4.1 s 느렸다(`results/2026-12-03/mppi_0b6/real_plan/README.md`). 시뮬 통과나 그 확인 판이 실물 성능을 입증한 것은 아니다.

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
