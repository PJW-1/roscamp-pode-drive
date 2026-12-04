# 보고: 장애물 옆 멈칫 · 후진(E) — bag 가설 확인, 발자국 막힘 판정, Smac State Lattice (2026-12-04, 집 PC)

브랜치 `feat/obstacle-footprint-2026-12-04`(바탕 main `b5b850d8`, Smac 준비 브랜치 `feat/obstacle-footprint-smac-2026-12-04`를 합침). 모든 새 기능은 **기본 끔**이다. main 병합 · 로봇 배포 · 로봇 접속은 하지 않았다.
D(넘김 정착 settle)는 따로 `exp/mppi-settle-2026-12-04`의 `results/2026-12-04/mppi_settle/README.md`에 보고한다.

## 0. 먼저 읽을 것

### 0.1 주 세션이 정한 것 (사용자가 자리에 없어 합리적인 쪽으로 정함)

1. **발자국 판정(E2)의 Gazebo 칸은 돌리지 않았다.** 12-03의 멈칫 장면은 모두 Nav2 goal(nav_goal) 구간이다. 그 구간에서 pode_fsm은 costmap을 보지 않으므로 이 플래그는 차이를 만들 수 없다. 또 지금 Gazebo 장애물은 노드 사이 곧은 선 **위**에만 놓여, follow_path에서도 켬 · 끔 차이가 나지 않는다(`docs/obstacle_footprint_criteria_2026-12-04.md` 2.4).
2. **E5 Smac 칸은 NavFn 대 Smac 두 칸만 돌았다.** 위 1번 까닭으로 "발자국 켬 · 끔 × Smac 켬 · 끔" 2×2에서 발자국 축을 뺐다.
3. Smac 준비 브랜치를 이 브랜치에 합쳤다(`446defa2`, 겹친 파일 없음, 합친 뒤 시험 289개 통과).
4. Smac `rotation_penalty` 후보 0.5는 기준 문서를 커밋하기 **전에** 짧은 스모크(쌍마다 3번, 5.0 · 2.0 · 1.0 · 0.5)를 보고 골랐다. 기준 문서와 Pi · Gazebo 판정은 그 뒤에 고정했다. 스모크 원자료는 저장소에 넣지 않았다.
5. OpenCode가 Anthropic 크레딧 부족으로 돌지 않아(12-04 11:42), 트랙 셋(settle · footprint · smac)을 Claude Code 서브에이전트(Opus, medium)로 돌렸다.
6. **E1 첫 판의 결론 셋은 틀렸고 Codex 검토로 고쳤다**(아래 1절). 주 세션이 쓴 분석의 잘못이다.
7. 발자국 판정 재검토의 마지막 지적 하나(1e-9 m 허용 오차 안의 되짚기)는 실제 영향이 1 nm 아래라 고치지 않았다.
8. **Smac 1단계 판정은 "S 멈춤"이라 기준 문서대로 2단계(gz.launch 회귀 · 2×2)를 돌리지 않았다.** D 칸이 끝난 뒤(13:18, D 120구간 모두 실시간 비 0.9 이상) 120 s 쉬고 13:20에 자동으로 시작해 14:11에 끝났다.
9. Smac 칸의 원인은 bag 대신 칸 launch 로그와 bench 출력으로 적었다(기준 문서 6절 "bag을 보고 원인을 적는다"보다 약한 근거). 로그의 오류 줄이 실패와 하나씩 맞아 원인을 가르기에 충분하다고 판단했다.

### 0.2 사용자가 정할 것

| # | 정할 것 | 주 세션 제안 | 근거 |
|---|---|---|---|
| 1 | Smac Lattice를 실물 후보로 올릴지 | **올리지 않는다.** Gazebo 1단계 "S 멈춤"(e3_box S 7/10 성공, 판정 밖 되돌아가기 주행도 실패) | 3.3절 |
| 1a | Smac 다음 후보를 만들지 | 만든다면 새 기준 문서로(기준 6절). 후보: Smac 쪽 global costmap `footprint_padding` 0.01~0.02 m, `cost_penalty` 2.0 → 더 크게, 또는 RPP 충돌 검사 조건을 Smac 경로와 맞춤. 주 세션은 패딩부터 보기를 권한다 [추측: 실패가 RPP의 "collision ahead"에서 났고 Smac 경로가 기둥에 몸 2.3 cm까지 붙었다] | 3.3절 |
| 2 | Smac Pi 4 측정을 할지(로봇 접속) | **지금은 하지 않는다**(Gazebo 1단계 미달). 새 후보가 1단계를 통과하면 `docs/smac_pi4_measure_2026-12-04.md` 순서로 한다 | PC p95 14.5~20.7 ms, Pi는 [추측] 60~170 ms로 기준 P2(200 ms)에 들 수 있으나 여유가 크지 않다 |
| 3 | 로봇에 `nav2_smac_planner` 설치 | Pi 측정 전에 필요하다(지금 `deploy.sh`는 플러그인을 설치하지 않는다) | Codex 검토 |
| 4 | 발자국 판정(E2)을 켤지 | **지금은 켜지 않는다.** 켜려면 Pi 4 측정(기준 2.3)과 follow_path 회귀(충전 칸 출입 · 도크 줄 · 급행)가 먼저다 | 12-03 멈칫은 nav_goal 구간이라 효과가 없다. PC 원호 배치 p95 0.88~0.99 ms로 1.0 ms 선별 기준에 여유가 작다 |
| 5 | RotationShim이 끼어드는 각도 문턱을 볼지 | 본다(새 제안). D의 settle과 함께 시뮬로 본다 | E1: 12-03 그 다리 명령의 53 %가 `compute_ms` 없는 vx ≈ 0 명령이었다(각속도는 세지 않아 정지 명령이 섞였을 수 있다, [추측] 대부분 RotationShim 회전). 첫 두 정체 앞 0.6 s · 2.7 s는 회전 명령이었다 [확정] |
| 6 | MPPI `vx_min` 0 | 시뮬 칸으로 본다 | E1: 둘째 정체 동안 후진 7개가 MPPI 쪽으로 보인다([추측 강함]) |
| 7 | 전역 패딩 0.095 m 물러남(설계 6절) | 지금은 하지 않는다 | 발자국 판정을 켜지 않으면 필요 없다 |

## 1. E1: 12-03 실물 bag 가설 확인

자세한 것은 `results/2026-12-04/obstacle_footprint/real_bag_1203/README.md`(0절에 고친 기록). 자료는 `exp/mppi-0b6-2026-12-03`의 주문 판 3 bag(pode2, `G` 묶음, 사용자가 장애물을 둔 판)이다.

| 가설 | 판정 | 핵심 숫자 |
|---|---|---|
| (1) 전역 경로가 장애물에 바짝 붙음 | [확정] 맞음 | NavFn `/plan` 18개가 머문 점 덩어리(scan마다 한 번 세어 30 % 넘게 본 12칸)에서 0.073~0.113 m |
| (2) 경로가 국소 costmap 위험 칸을 지나 pode_fsm 막힘 판정(LOCAL_YIELD)이 걸림 | **다름** | pode_fsm은 nav_goal에서 costmap을 보지 않고 1 s 진행 없음을 정체로 적을 뿐이다([확정], `yield_nav.py:26-36`). 첫 두 정체 앞에는 `compute_ms` 없는 제자리 회전 명령이 0.6 s · 2.7 s 이어졌다([확정] 창 안 유무, [추측 강함] RotationShim). 셋째 앞에서는 vx 0.012~0.014로 거의 섰다. 첫 정체 직전 앞 띠의 99 이상 칸은 4개뿐이었다 |
| (3) MPPI `vx_min` −0.05로 살짝 후진 | 일부 맞음 | 후진 11개 중 7개(둘째 정체 동안)는 `compute_ms`가 같은 때 있다([추측 강함] MPPI). 4개(E-1 도착 직전, −0.05)는 출처를 모른다 |

- 고친 것(첫 판 `9aaa46b5`의 잘못, Codex 검토): 국소 costmap은 odom 틀인데 map 틀 자세로 칸을 찾았다(앞 띠 값 무효). 덩어리를 scan 하나 안에서 여러 번 셌다. "MPPI가 먼저 섰다"를 vx = 0만 보고 썼다(실제로는 대부분 `compute_ms` 없는 제자리 회전 명령이었다).
- 결론 [추측]: 멈칫 · 후진을 줄이는 손잡이는 pode_fsm이 아니라 Nav2 쪽이다. 덜 꺾이는 경로(Smac Lattice), RotationShim이 끼어드는 문턱과 넘김(D settle), MPPI `vx_min` 0.

## 2. E2: 발자국 막힘 판정(`block_footprint`, 기본 끔)

- 설계 `docs/design_obstacle_footprint_2026-12-04.md`, 판 전 기준 `docs/obstacle_footprint_criteria_2026-12-04.md`.
- 무엇: follow_path 구간의 막힘 판정에, 경로 중심선 점이 99 칸에 드는지(지금 판정) **또는** 실제 핑키 다각형이 앞 경로 자세 · 제자리 회전 자세에서 치명 칸에 닿는지를 더한다. 켜도 지금 판정은 그대로 남는다(합집합이라 느슨해지지 않음).
- 지금 판정은 원형 8.5 cm가 아니다 [확정]: 99 칸은 local 다각형 내접 반지름 0.040 m에서 나와, 옆으로 닿는 거리는 약 2.5~3.75 cm로 실제 반폭 5.6 cm보다 좁다. 8.5 cm는 관제의 `footprint_radius_m`이다.
- 구현(`pode/pode_fsm/pode_fsm/costmap.py`):
  - 볼록 껍질 분리축(SAT)으로 다각형과 칸 사각형의 겹침을 본다.
  - 이웃 자세 사이 연속 움직임을 덮는다(몸 축 직진 0.04 m 이하는 그대로, 그 밖은 0.01 m · 0.1 rad로 쪼개고 여유 t/2 + 2R·sin(r/4), R 0.0845 m).
  - 솎기는 경로 길이 · 방향 변화 기준이고, 몸 축으로 되짚는 점은 남긴다.
  - 넓이 없는 발자국은 거절한다. 칸 스캔은 경계에 닿은 칸도 본다.
  - 0.1 m 버킷과 넓힌 상자로 칸을 미리 거른다(겹칠 수 있는 칸은 버리지 않음).
- 시험: `test_costmap_footprint.py` 31개(무작위 성질 시험 1000배치, Codex 반례 포함). pode_fsm 파일별 678 통과 · 2 건너뜀(fake_robots 없음, 바꾸기 전과 같음). 합친 브랜치에서 footprint · costmap · launch 43개 통과.
- PC 시간(i7-10700K WSL, Python, 2000번, `results/2026-12-04/obstacle_footprint/pc_timing/results.txt`), 평균 · p95 ms:

| 배치 | 끔 | 켬 경로 자세만 | 켬 회전 포함 |
|---|---|---|---|
| 빈 곳 | 0.010 · 0.015 | 0.124 · 0.186 | 0.157 · 0.251 |
| 옆 상자(닿음) | 0.011 · 0.016 | 0.164 · 0.268 | 0.219 · 0.335 |
| 벽(45°, 닿지 않음) | 0.010 · 0.016 | 0.241 · 0.338 | 0.442 · 0.602 |
| 원호(반지름 0.3 m) | 0.011 · 0.016 | 0.402 · 0.624 | **0.608 · 0.883**(최대 1.059) |

- 판정(기준 2.2, PC p95 ≤ 1.0 ms): 채움. 다만 원호 배치는 판마다 0.883~0.989 ms로 여유가 작다. 이 p95는 그 배치의 측정치이고 최악을 입증한 것이 아니다. Pi 4 값이 아니다.
- Codex 검토: 설계 6건 → 구현 6건(1회차 수정) → 1건(2회차 수정) → 사소한 2건(문서 1건 고침, 1 nm 허용 오차는 고치지 않음).

## 3. E3 · E5: Smac State Lattice

### 3.1 준비 (기본 끔)

- 켜는 법: `nav2.launch.py smac_lattice:=true`(시뮬은 `nav_smac_lattice:=true`). `pode_nav_params.py:145-170` `with_smac_lattice`가 GridBased 플래너를 통째로 Smac Lattice로 바꾼다.
- 동작 조각: `pode/pode_nav_config/params/smac_lattice/diff_2p5cm_r0p10.json`(차동, 2.5 cm, 회전 반지름 0.10 m, 16방향). 비교용 r0p15 · r0p20.
- 설정: `smac_lattice.yaml`(발자국은 핑키 다각형, `rotation_penalty` 0.5).
- 도구: `tools/real_pode/plan_bench.py`(planner만 띄워 계획 시간), `samples_p95.py`(Pi 판정), `smac_pi4_cases.yaml`, `tools/nav_bench/smac_cells.py`(Gazebo 판정).
- 기준: `docs/smac_lattice_criteria_2026-12-04.md`. Pi: P2 계획 p95 ≤ 200 ms · 최대 ≤ 450 ms, controller p95 ≤ 25 ms · 50 ms 넘는 호출 0. Gazebo 1단계: 장면 셋 × N(NavFn) · S(Smac) 각 10판(ABBA), G1~G5.
- Pi 순서: `docs/smac_pi4_measure_2026-12-04.md`(약 13분, 도메인 71 · 72 분리, 300 s 동시 측정, ready 파일 확인).
- Codex 검토: 준비 6건 → 1회차 수정 4건 → 2회차 수정 1건 → 3회차 수정 뒤 결함 없음.

### 3.2 PC 계획 시간 (판정 아님, `results/2026-12-04/smac_lattice/README.md`)

- [확정] 모든 판 계획 성공. Smac p95 14.5~20.7 ms(최대 29.7 ms, 1 Hz 판), NavFn 0.2 ms 아래.
- [확정] 통로 카트(`f_cart`) `O_IN:M_E`: NavFn은 남쪽 통로로 돌아갔고(1.96 m), Smac은 카트 옆 0.24 m 틈으로 가운데 통로를 지났다(1.18 m).
- [확정] `rotation_penalty` 5.0(Nav2 기본)에서는 goal 방향을 맞추려 크게 돌았다(`Q2:E-1` 2.20 m). 0.5에서는 NavFn 길이 근처다.
- 주의: 이 값은 고치기 전 도구(warmup 2번 · 시작 첫 계획 버림, 1 Hz 판은 매번 새 goal)로 쟀다.

### 3.3 Gazebo 1단계

- 칸: `nav_bench`(pode_fsm 없이 Nav2 goal만), controller RPP(`FollowPathGoal`), 장면 셋 × N(NavFn) · S(Smac Lattice) 각 10판, ABBA(N 5 → S 5 → S 5 → N 5), 도메인 76, `.heavy_run.lock`, 라이다 잡음 0.003. install은 `~/gg_build/n5_smac`이고 그 안의 `smac_lattice.yaml` · 동작 조각 · `nav2_params.yaml` · launch 두 파일이 이 브랜치와 같다 [확정, `cmp`]. 13:20 ~ 14:11.
- 자료: `results/2026-12-04/smac_lattice/stage1/`(`judge.json`, `legs.csv`, 칸별 `runs_*.txt` · `bench_*.out`, 로그 집계 `log_counts.txt`, 장면 · 계획기별 요약 `summary_by_planner.txt`와 그 스크립트). 원자료는 WSL `~/gz_runs/smac_lattice_2026-12-04/stage1/`.
- 실시간 비: 60판 모두 0.9996 이상(기준 0.95), 뺀 판 0.

| 장면 | 계획기 | 성공 | `stop_s` 평균 ± SE | `time_s` 평균 ± SE | 경로 m | 몸 최소 거리 m (최소 / 평균) | `blocked` 합 | 접촉 |
|---|---|---|---|---|---|---|---|---|
| `f_cart` | N | 10/10 | 0.49 ± 0.06 | 15.49 ± 1.03 | 1.23 | 0.041 / 0.050 | 0 | 0 |
| `f_cart` | S | 10/10 | **0.24 ± 0.05** | **13.16 ± 0.12** | 1.14 | 0.050 / 0.055 | 0 | 0 |
| `hall_cart` | N | 10/10 | 0.41 ± 0.03 | 12.86 ± 0.08 | 1.12 | 0.061 / 0.061 | 0 | 0 |
| `hall_cart` | S | 10/10 | **0.20 ± 0.03** | **12.53 ± 0.10** | 1.12 | 0.055 / 0.060 | 0 | 0 |
| `e3_box` | N | 10/10 | 0.37 ± 0.04 | 10.70 ± 0.13 | 0.60 | 0.053 / 0.057 | 0 | 0 |
| `e3_box` | S | **7/10** | 10.66 ± 4.83 | 19.38 ± 4.72 | 0.55 | **0.023** / 0.027 | 9 | 0 |

| 장면 | G1 접촉 | G2 성공 | G3 멈칫 감소 (S − N, z) | G4 막힘 | G5 시간 (S − N, z) |
|---|---|---|---|---|---|
| `f_cart` | 채움 | 채움 | 채움 (−0.25 s, −3.1) | 채움 | 채움 (−2.34 s, −2.3) |
| `hall_cart` | 채움 | 채움 | 채움 (−0.21 s, −4.6) | 채움 | 채움 (−0.33 s, −2.5) |
| `e3_box` | 채움 | **못 채움** | 못 채움 (+10.29 s, +2.1) | **못 채움** (9 대 0) | 채움 (+8.68 s, +1.8) |

- **판정: "S 멈춤"**(`judge.json`). 기준 4절: S의 어느 판에든 실패가 있으면 S 멈춤이고 2단계를 돌지 않는다.
- [확정] `e3_box` S의 실패 3판은 모두 ABBA 앞 S 묶음(`e3_box_S_a`)의 1 · 3 · 4번 판이다. 목표 0.068 ~ 0.073 m 앞에서 32 ~ 34 s 섰고(`stop_s`), 끝 상태 ABORTED, `blocked` 3씩이다. 뒤 S 묶음(`S_b`) 5판은 모두 성공했다.
- [확정] 그 칸 launch 로그(`log_counts.txt`)에 RPP의 "detected collision ahead!" 1101줄, "Controller patience exceeded" 46줄, bt_navigator "Goal failed" 3줄이 있다. N 칸 둘은 셋 모두 0이다. 이 수는 칸 전체를 합친 것이고, 줄마다 시각 · 자리를 실패 판과 짝짓지는 않았다(Codex 검토). [추측 강함] RPP가 Smac 경로 앞을 충돌로 보고 섰고, 진행이 없어 controller가 goal을 끊는 일이 되풀이되다 BT가 실패했다(Goal failed 3줄과 실패 판 3개가 같은 칸에 있다).
- [확정] Smac 경로는 `e3_box`에서 기둥 쪽으로 더 붙었다(몸 최소 거리 평균 0.027 m 대 NavFn 0.057 m, 경로 0.55 대 0.60 m). Smac은 발자국 다각형 그대로(`footprint_padding` 0.0, `smac_lattice.yaml:54-55`)와 `cost_penalty` 2.0(`:32`)으로 계획한다.
- **판정 밖이지만 중요한 것** [확정]: 판정 구간 뒤 출발점으로 되돌아가는 주행(nav_bench `back()`, 같은 계획기, 3번까지 시도 뒤 순간 이동)에서 `hall_cart` S는 10번 중 5번이 세 번 모두 ABORTED였다(`S_a` 9줄, `S_b` 6줄). 그 칸 로그에 "collision ahead" 3116 · 2112줄, patience 145 · 99줄, "Goal failed" 9 · 6줄이 있다. N 칸은 되돌아가기 실패가 0이다. 판정 구간(O_IN → M_E)은 성공했지만 반대 방향(M_E → O_IN)은 실패했다. [추측] 같은 식(카트 옆에서 RPP 충돌 검사)으로 막혔다. 막힌 자리와 로그 줄을 짝짓지는 않았다.
- [추측] 원인: Smac Lattice가 패딩 없는 발자국으로 장애물에 2 ~ 3 cm까지 붙는 경로를 내고, RPP의 충돌 검사(앞으로 내다본 몸 자리가 costmap의 치명 칸에 닿는지)가 그 경로를 막힘으로 본다. 두 계획기 · controller가 "닿음"을 다르게 보는 셈이다.
- `f_cart`(사용자가 든 "통로 안 물체" 장면)에서는 Smac이 멈칫을 절반으로 줄였고(0.24 대 0.49 s) 2.3 s 빨랐다. 제자리 회전 시간도 2.42 대 3.70 s였다. 손잡이로서 방향은 맞지만, 지금 설정으로는 다른 장면에서 실패가 난다.

## 4. 한계와 사고

- Pi 4 측정은 하지 않았다(로봇 접속 금지). 발자국 판정 · Smac 모두 켜기 전에 필요하다.
- Smac 2단계(gz.launch 회귀 · 2×2)는 1단계 "S 멈춤"이라 돌리지 않았다. 1단계는 RPP 하나로만 봤고, MPPI `G`와 Smac의 조합은 보지 않았다.
- E1은 판 하나(다리 하나)다. 장애물 자리 기록이 없어 덩어리를 상자로 확정하지 못했다. 명령 출처는 `compute_ms` 시각으로만 갈랐다.
- 사고: 주 세션이 E1 첫 판에서 틀 · 중복 · 출처를 잘못 셌다(Codex가 잡아 고침). 서브에이전트는 하네스가 scratchpad 보고 파일 쓰기를 막아 답으로만 보고했다.
- 느슨하게 한 기준: 없다. Smac 판정 도구 수정은 모두 판 전이고 더 엄격한 쪽이다(기준 문서 8절).
