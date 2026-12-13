# D3 · D4 A3g + Lattice Gazebo 판 (2026-12-13, 창 3)

사용자 12-13 18:30 지시 D3 · D4: 몸 모양을 보는 계획기(Lattice)를 A3g와 함께 Gazebo에서 본다. D3은 화면을 켠 보기 판이고, D4는 C와 같은 여섯 장면 × 5판 정식 판이다. **결과는 디벨롭 기록이다(월요일 기본은 NavFn).**

이 README의 1 ~ 2절은 판을 하나도 돌기 전에 쓰고 커밋한다. 결과를 본 뒤에는 1 ~ 2절을 바꾸지 않는다. 바꿔야 하면 4절에 판 전 · 판 뒤를 나눠 적는다.

## 1. 무엇을 돌리나

- **계획기:** `pode_goal_relax::GoalRelaxPlanner`(exp/goal-relax-1213 d30b18f4e)가 D2에서 고른 L1 Lattice(`results/2026-12-13/lattice_headless/chosen_lattice.yaml`, exp/lattice-redo-1213)를 감싼다.
  - `relax_heading: true`: goal 방향 대신 출발 → 도착 방향으로 계획하고, 받은 길 마지막 자세에 원래 goal 방향을 다시 적는다.
  - `keep_heading_points`: E-1 (0.12, 0.24) · E-2 (0.38, 0.24) · E-3 (0.64, 0.24)는 원래 방향으로 계획한다(반경 0.05 m, D2의 g2 규칙과 같음).
  - Lattice 값: 조각 `diff_r005_res001.json`(회전 반경 0.05, 해상도 0.01, 16방향, 제자리 회전 조각 포함), `rotation_penalty` 0.5, `analytic_expansion_max_length` 0.0, 후진 없음, `tolerance` 0.05, `smooth_path` true.
  - 전역 costmap: 14점 실물 몸 다각형 + `footprint_padding` 0.005(D2와 같음). Lattice 충돌 검사가 이 footprint를 쓴다.
- **controller:** A3g(`FollowPathMPPI_G_settle_A3_e_f_g`). 블록은 12-12 `a3g_navfn.yaml` 그대로이고 C의 NavFn · Smac 2D 칸과 같다(`d_check.py`가 확인).
- **조건:** C와 같다. `nav_map_variant:=a1 wheel_shape:=real sim_amcl:=real`, 응답 모델 · 각가속도 20 · odom 30 Hz(v2_chain.sh), 집 PC 도메인 94, localhost만.
- **트리:** C 판 브랜치(exp/a3g-smac2d-real-1213 43de1dd93)에 exp/goal-relax-1213과 exp/lattice-redo-1213을 합친 것(exp/lattice-gz-1213). 설치본 `~/gg_build/latgz`(BUILD_TESTING OFF, 시험용 가짜 플러그인 없음).
- **덮어쓰기:** `overrides/a3g_lattice.yaml`은 `scripts/make_override.py`가 만든다(고치지 말고 다시 만든다).

### D3 보기 판

- 장면: `scenes/tb_pre.yaml`(pre 카트 장면, O_IN → M_E, 통로 안 (0.90, 0.645)에 카트, exp/turn-band-watch-1213 것에서 controller만 A3g 하나로 줄임)과 12-12 `e3q2_cart_aisle.yaml`(통로 카트 장면, E-3 → Q2).
- 각 2판, 화면 켬(`gui:=true rviz:=true`). 띄우기 전에 사용자에게 알린다(사용자 지시).
- 판정은 하지 않는다. 화면과 기록에서 본 것만 적는다: 길 모양(S자), 끝 회전, 카트 · 벽 닿음, 멈춤.

### D4 정식 판

- 장면: C(= 12-12)와 같은 여섯 장면(`e3q2_cart_aisle`, `me_q2`, `e3q2_cart_side`, `oo_oi`, `oi_me`, `tb_drop`), 장면마다 A3g + Lattice 5판(`plan_d4.txt`).
- NavFn 비교 칸은 **C 판의 `__navfn` 칸을 그대로 쓴다**(같은 트리 바탕 · 같은 조건 · 같은 controller). 다시 돌지 않는다. C 판이 끝나지 않았거나 C의 NavFn 칸이 무효면 D4 판정은 하지 않는다. `run.sh judge`가 판정 전에 C의 `__navfn` 칸 여섯이 모두 끝났는지(DONE 또는 조기 종료 EARLY_STOP)와 C 조건 표(C 설치본으로 다시 냄)에 어긋난 칸이 없는지 보고, 아니면 끝 코드 3으로 끝난다. C의 NavFn 보충 판(`<칸>_r1`)이 있으면 그것도 함께 링크한다.

## 2. 판 전 기준

### 2.1 판정(D4)

- C와 같은 항목, 같은 문턱이다: 12-12 `results/2026-12-12/a3g_smac2d/criteria.md` 4 ~ 6절과 `scripts/judge.py` 그대로이고, 비교 설정만 Smac 2D 칸 대신 Lattice 칸이다(`scripts/judge_lattice.py`, 보고 글의 'Smac 2D'를 'Lattice'로 바꿔 씀).
  1. 안전: 장면 여섯 모두 Lattice 칸이 실패 없이 NavFn 칸만큼 안전하다(몸 최소 거리 Lattice ≥ NavFn − 0.005 m 등, judge.py `safety`).
  2. 가던 중 제자리 회전 합 Lattice < NavFn.
  3. 장면별 평균 구간 시간 합 Lattice ≤ NavFn.
- 무효 판 · 다시 돌기 · 조기 종료는 12-12 criteria.md 4절 그대로다. 실시간 비(RTF)가 0.9보다 낮은 판은 무효다. 보충은 그 칸의 모자란 수만큼 `<칸>_r1` 줄을 든 계획 파일을 만들어 `LG_PLAN=<파일> bash run.sh d4`로 돈다(줄 모양은 plan_d4.txt와 같고 칸 이름과 판수만 다름). `_r1`을 돌고도 모자라면 그 칸은 판정에 쓸 수 없다(아래 판정 불가 규칙). `run.sh judge`는 링크하는 칸(보충 칸 포함)이 모두 끝나지(DONE 또는 EARLY_STOP) 않았으면 판정하지 않는다.
- 셋을 모두 채우면 "Lattice 후보(디벨롭 기록)", 어긴 항목이 하나라도 확정되면 다른 항목을 판정할 수 없더라도 "후보 아님"이다. 어긴 항목은 없는데 유효 판이 모자라거나 `compute_ms` · 카트 궤적이 없는 유효 판이 있는 등 12-12 criteria.md 6절의 경우로 판정할 수 없는 항목이 남으면 "판정 불가"다(judge.py 끝 코드 2). 우선순위는 judge.py 그대로다. 어느 쪽이든 월요일 기본은 NavFn이고, 바꿀지는 사용자 결정이다.

### 2.2 판 전 확인(`run.sh check`)

- 12-12 `check.py`(설치본 · 모델 · 장면 · 12-12 덮어쓰기), C의 `cond_check.py`(바퀴 실물 폭 · 시뮬 AMCL 실물 값 기본), `d_check.py`(1절 계획기 · footprint · A3g 블록 · 조각 해상도 0.01 · 가짜 플러그인 없음), 두 계획 파일의 `v2_chain.sh --dry`.

### 2.3 판 중 조건 기록

- C와 같은 기록기(`a3g_smac2d_real/scripts/record_conditions.py`)를 `scripts/d_conditions.py`로 쓴다(칸 이름 `__lattice`의 계획기 = GoalRelaxPlanner). 판 중에는 launch가 넘긴 시뮬 Nav2 설정 파일을 복사만 하고, bag에 `/pode1/robot_description`을 담는다.
- `run.sh judge`는 조건 표에 어긋난 칸(계획기 · 바퀴 · AMCL)이 있으면 판정 없이 끝 코드 3으로 끝난다. 그 칸 폴더를 옮기고 같은 이름으로 5판을 다시 돈다.
- C 판 3회차 검토에서 남은 기록기 한계 셋(같은 pid 재사용, 쓰는 중 복사, 못 읽은 칸이 판정을 막지 않음)은 D에도 같다. 판 뒤에 복사본마다 시각과 원본을 손으로 대조하고, 못 읽은 칸이 있으면 그 칸은 "조건 확인 못 함"으로 따로 적는다.

### 2.4 한계

- D2 관문 미달 갈래다: D2 헤드리스에서 L1은 실패 호출 2(W → M_E, 여섯 장면에는 W 출발이 없음)와 S자 합 11로 관문을 채우지 못했다. 사용자 지시(불합격은 기록하고 다음 일은 계속)대로 D3 · D4를 돈다.
- 길 끝 방향은 goal relax가 다시 적은 방향을 A3g(RotationShim `rotate_to_goal_heading`)가 제자리에서 맞춘다. 이 끝 회전 자리의 몸 여유는 전역 계획 충돌 검사에 들어가지 않는다(D1 메모 G1의 한계).
- D2 그림에서 L1 길이 E-n goal 2 ~ 4 cm 앞에서 끝나는 다리가 많았다(`tolerance` 0.05). Gazebo 장면의 goal에서도 같은 일이 생길 수 있고, 도착 판정은 장면의 `arrive_m` 0.10 그대로다.

## 3. 돌리기

```bash
# Git Bash에서 커밋을 구해 WSL 스크립트에 넘긴다
LG_COMMIT=$(git -C C:/Users/pjw/ros2camp/wt/latgz-1213 rev-parse --short HEAD)
bash results/2026-12-13/lattice_gz/scripts/run.sh build   # 칸 2
bash results/2026-12-13/lattice_gz/scripts/run.sh check
LG_COMMIT=... bash results/2026-12-13/lattice_gz/scripts/run.sh d3   # 칸 1, 화면 켬(사용자에게 먼저 알림)
LG_COMMIT=... bash results/2026-12-13/lattice_gz/scripts/run.sh d4   # 칸 1
bash results/2026-12-13/lattice_gz/scripts/run.sh judge
```

Gazebo 칸 1 차례(모든 창 같음): 창 3 실물 폭 바퀴 확인 → 창 1 clean_avoid 기본 띠 판 → 창 3 C → 창 1 돌아가기 고침 판 → **창 3 D(라티스)** → 창 2 마지막 H4.

## 4. 기준 바꾼 기록

- 판 전(12-13 23:1x, Codex 판 전 검토 반영, 판은 아직 없음): `run.sh judge`에 C 칸 완료 · C 조건 확인을 넣음, D4 보충 판 경로(`LG_PLAN`)를 정함, `d_check.py`가 README 1절 값(계획기 값 · footprint 좌표 · padding · 조각 값)을 따로 적어 비교함, summary.json의 사유 글도 Lattice로 바꿈, 판정 불가를 적음. 2회차 검토 반영: 링크하는 칸(보충 칸 포함)이 모두 끝나야(DONE 또는 조기 종료 EARLY_STOP) 판정, `--out=경로` 꼴도 처리, d_check 값 비교에 자료형을 넣음, 판정 불가와 후보 아님의 우선순위를 judge.py대로 적음. 모두 조임이다.

## 5. 결과

판: 12-14 01:28:04 ~ 01:53:40, 칸 1, 도메인 94, 묶음 `010a7f024`(`LG_COMMIT`). D3 2칸(01:28 ~ 01:32, 화면 켬) · D4 6칸(01:32 ~ 01:53) 모두 rc 0, `DONE`. 판정 01:53:56 ~ 01:54:25(칸 2, nice 19). 원문: `judge/summary.md` · `summary.json`(D4 판정), `judge/conditions.md`(D4 조건표), `judge/c_conditions.md`(NavFn 비교 칸을 가져온 C 판 조건표), `judge/d3_table.md`(D3 기록 표). 원자료 WSL `~/gz_runs/lattice_gz_2026-12-13`.

### 5.1 D4 판정: **후보 아님** (judge 끝 코드 1)

| 기준 | 판정 | Lattice | NavFn(C 판 칸) |
|---|---|---|---|
| 1. 안전(장면 여섯) | **못 채움** | e3q2_cart_aisle 실패 1판, oo_oi 10 s 멈춤 1번 | - |
| 2. 가던 중 제자리 회전 합 Lattice < NavFn | **못 채움** | 29 | 11 |
| 3. 장면별 평균 구간 시간 합 Lattice ≤ NavFn | 채움 | 81.96 s | 82.73 s |

- 1번 실패 1판: e3q2_cart_aisle 판 2가 5.5 s에 ABORTED. 출발 자세 (0.77, 0.24)에서 계획기가 `"Start occupied"`를 냈다(`d4/sim/e3q2_cart_aisle__lattice/e3q2_cart_aisle/launch_1.out` 156행, bench.out 11행). 관측은 여기까지다. [추측] 라티스는 14점 몸 다각형 + padding 0.005로 출발 자세를 검사하므로, 카트 옆 1 ~ 2 cm 자리(그 판 몸 최소 0.013 m)에서 다각형이 치명 · 팽창 칸에 걸렸을 것이다. 그때 계획기가 본 비용 지도와 걸린 칸은 기록하지 않아 확인하지 못했다. D2 헤드리스의 W→M_E 실패와는 "출발 점유 오류"라는 점까지만 같다(D2의 원인도 [추측]). NavFn 비교 칸(C 판)은 같은 장면 5판이 모두 성공했다. 다만 Lattice가 막힌 그 자세 · 그 비용 지도에서 NavFn을 시험한 것은 아니라, NavFn이 왜 실패하지 않았는지(중심 한 칸으로 계획하는 차이인지)는 [추측]이다. 같은 칸에서 판 사이 출발점으로 돌아가는 다리도 다섯 번 중 세 번(판 0 · 2 · 3 뒤, 출발 (0.82, 0.27) · (0.88, …) · (0.77, …)) 같은 `"Start occupied"`로 길을 못 냈다(launch_1.out 109 · 216 · 249행).
- 1번 10 s 멈춤: oo_oi 판 2(12.90 s, 회전 시간 8.44 s). 같은 장면의 NavFn 칸에도 10 s 멈춤 1번(판 1, 15.15 s, 회전 10.40 s)이 있지만, 기준은 Lattice 칸만 본다(12-12 criteria.md 6절).
- 1번의 거리 여유는 여섯 장면 모두 채웠다. 카트 거리는 세 카트 장면 모두 Lattice가 NavFn 이상이다(e3q2_cart_aisle 0.013 / 0.011, e3q2_cart_side 0.027 / 0.019, tb_drop 0.014 / 0.013 m). 접촉 · 5 mm 사건 · collision ahead는 모두 0.
- 2번 회전 장면별(Lattice / NavFn): e3q2_cart_aisle 2 / 0, me_q2 8 / 7, e3q2_cart_side 3 / 1, oo_oi 4 / 1, oi_me 1 / 0, tb_drop 11 / 2. 여섯 장면 모두 Lattice가 많고, 차이 18 가운데 절반(9)이 tb_drop에서 나왔다.
- 3번은 0.77 s(0.9 %) 차이로 채웠다. 장면별로는 me_q2(8.28 / 9.69) · e3q2_cart_side(13.89 / 15.49)가 빠르고, e3q2_cart_aisle(17.91 / 15.68, 성공 4판 평균)이 느리며, 나머지 셋은 0.1 s 안이다.
- 0.5 s 멈춤(기록만): Lattice 8 · NavFn 7.

### 5.2 D3 보기 판(판정 아님, `judge/d3_table.md`)

| 칸 | 판 | 결과 | 시간 s | 가던 중 회전 | 몸 최소 m | 카트 m | 실시간 비 |
|---|---|---|---|---|---|---|---|
| tb_pre__lattice | 0 · 1 | 성공 · 성공 | 15.82 · 13.66 | 0 · 0 | 0.015 · 0.029 | 0.015 · 0.044 | 1.000 · 1.000 |
| e3q2_cart_aisle__lattice | 0 · 1 | 성공 · 성공 | 15.63 · 11.94 | 0 · 0 | 0.024 · 0.009 | 0.035 · 0.009 | 1.000 · 1.000 |

- 네 판 모두 성공, 접촉 · 10 s 멈춤 · 가던 중 회전 0. e3q2_cart_aisle 판 1의 카트 거리 0.009 m가 D3 · D4 통틀어 가장 가깝다(5 mm 사건 아님).
- 화면을 켠 판도 실시간 비 1.000이었다.

### 5.3 판 기록 확인

- 실시간 비: D4 Lattice 30판 0.999 ~ 1.000, NavFn 비교 30판(C 판) 0.999 ~ 1.000. 무효 0, `_r1` 보충 없음.
- 조건표: D4 여섯 칸 모두 계획기 `GoalRelaxPlanner` · 바퀴 0.112 m · AMCL 실물 값, 못 읽은 것 0(`judge/conditions.md`). C 판 조건표도 어긋남 0(`judge/c_conditions.md`).
- 기록기 한계(2.3절) 손 대조: 복사본 8개(D3 2 · D4 6)를 `/tmp` 원본과 `cmp`로 견줘 모두 같았다. 원본은 모두 그 칸 시작 몇 초 뒤에 쓰였다(예: tb_drop 칸 시작 01:49:17, 원본 01:49:20). 복사본마다 안쪽 계획기 `nav2_smac_planner::SmacPlannerLattice`, 조각 `diff_r005_res001.json`, AMCL z_hit 0.5를 확인했다. 조건표는 바깥 플러그인 이름만 보므로 안쪽 계획기 · 조각은 이 손 대조로 확인한 것이다.
- 판 뒤 도구 고침(판정 값과 무관, 12-14 02:04 커밋, Codex 판 뒤 검토): `d3_table.py`가 12-12 판정기의 5판 보충 규칙(`<칸>_r1`)을 2판 보기 칸에 쓰던 것 → 2판 기준으로 읽고 `_r1` 폴더가 있으면 거절(`test_d3_table.py`). `judge_lattice.py`가 가져올 때 공유 `judge` 모듈 값을 바꿔, 한 pytest 실행에서 12-12 `test_judge.py`와 함께 돌면 그쪽 17개가 실패하던 것 → 자기 사본으로 읽음(`test_judge_lattice.py`). 세 폴더 시험 32개 통과. 2회차(`dec9b48bf`): 예외 때 되돌리기 · LABEL · report · 거꾸로 가져오기 시험을 더함(35개 통과, 고침을 되돌리면 새 시험이 실패함을 확인). Codex 3회차(마지막) 남은 지적 하나는 고치지 않았다: `test_judge_lattice.py`의 하위 프로세스 시험은 저장소 경로를 코드 문자열에 넣으므로 경로에 작은따옴표가 있으면 거짓으로 실패한다(지금 경로에는 없음, 동작 결함 아님). D4 판정 원문은 고치기 전 도구로 낸 것이라, 12-14 02:41 고친 도구(`97231cee3`)로 칸 2에서 다시 냈다: `judge/`의 conditions.md · c_conditions.md · summary.md · summary.json이 git diff 없이 같고(끝 코드 1, 후보 아님 그대로), D3 표의 판 줄 넷도 `d3_table.md`와 같다.
- 띄우기 실패 0. bench 기록의 "back to the start: ABORTED"(판 사이 출발점으로 돌아가는 RPP 다리)는 판이 아니고, 그때마다 bench가 출발점으로 옮겨(reset) 다음 판을 돌았다.

### 5.4 읽는 법과 다음

- 결과는 디벨롭 기록이다. 월요일 기본은 NavFn이고, 이 판정으로 바뀌는 것은 없다(사용자 12-13 18:30 D4).
- 라티스를 더 본다면 먼저 출발 점유 오류의 원인을 확인한다: 실패 순간의 전역 비용 지도와 출발 자세 다각형이 걸린 칸을 기록하는 판(예: bag에 global_costmap을 넣고 그 시각 다각형을 다시 검사). 원인이 확인되기 전에는 고침을 정하지 않는다.
- 검토할 고침 후보(정한 것 아님, 충돌 검사를 느슨하게 하는 쪽이라 안전 확인이 먼저다): 출발 자세만 다른 모양으로 검사하거나, 막힌 출발 자세 대신 가까운 빈 자세에서 시작하는 감싸개. 어느 쪽이든 실제 몸 전체가 놓인 출발 자세가 충돌하지 않는지, 가상 출발점까지 몸이 지나갈 수 있는지를 따로 보장해야 하고, 판 전 기준을 새로 적고 다시 돈다.
