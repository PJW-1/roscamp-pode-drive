# Smac 발자국 여유(padding 0.02 m) 판정 기준 (2026-12-04, 판 전에 고정)

Smac Lattice 1단계(`docs/smac_lattice_criteria_2026-12-04.md`)는 **"S 멈춤"**이었다. `e3_box`에서 Smac 경로가 기둥에 몸 0.023 m까지 붙어 RPP 충돌 검사에 막혔고(7/10), `hall_cart`에서는 되돌아가기 주행이 10번 중 5번 세 번 모두 실패했다(`docs/report_obstacle_2026-12-04.md` 3.3절).
사용자 방향은 "실제 발자국 + AMCL 오차만큼의 여유"다. 이 문서는 그 후보(Smac을 쓸 때만 global costmap `footprint_padding` 0.02 m)를 NavFn과 견주는 기준이다.

이 문서와 설정 · 시험 · 실행 스크립트는 Gazebo 판을 돌리기 전에 커밋한다. **결과를 본 뒤 기준 · 장면 · 판 수 · 문턱을 바꾸지 않는다.** 바꿀 일이 생기면 새 문서로 쓰고, 이미 돈 판은 이 기준으로 판정한 결과를 그대로 남긴다.

## 0. 여유의 근거: 실물 AMCL 오차

- 11-24(SLAM 지도): Q2 2.4 cm, O_IN 1.7 cm(평면 거리, `results/2026-11-24/measure_2026-11-24.md:13`).
- 11-26(도면 1 cm 지도, pode2, 줄자): Q2 3.5 cm · 2.4 cm, O_IN 1.9 cm(`results/2026-11-26/measure_2026-11-26.md:9`, 표 `:25-27`).
- 후보 0.02 m는 사용자가 정한 값이다. 기록된 최대(3.5 cm)보다 작고, 대부분의 측정(1.7~2.4 cm) 근처다. Nav2 `padFootprint`는 꼭짓점마다 x · y에 따로 더하므로(아래 1절) 대각 방향으로는 약 2.8 cm 넓어진다.

## 1. padding이 Jazzy에서 들어가는 길 (원본 확인)

설치판은 `ros-jazzy-nav2-smac-planner` · `ros-jazzy-nav2-costmap-2d` 1.3.13이다. `.cpp`는 설치되지 않으므로 navigation2 태그 `1.3.13` 원본을 읽었다. 줄 번호는 그 태그 기준이다.

| 단계 | 원본 | 하는 일 |
|---|---|---|
| 발자국 늘리기 | `nav2_costmap_2d/src/costmap_2d_ros.cpp:479-490` `setRobotFootprint`, `src/footprint.cpp:145-153` `padFootprint` | 꼭짓점마다 `x += sign(x)·p`, `y += sign(y)·p`. 늘린 발자국(`padded_footprint_`)을 `layered_costmap_->setFootprint`에 넘긴다 |
| 내접 · 외접 반지름 | `src/layered_costmap.cpp:282-298` | 늘린 발자국으로 내접 · 외접 반지름을 다시 셈하고 층마다 `onFootprintChanged` |
| inflation | `plugins/inflation_layer.cpp:169-177`, 설치 헤더 `inflation_layer.hpp:150-160` `computeCost` | 내접 반지름 안은 `INSCRIBED`(253), 밖은 `252·exp(-15·(d − 내접))`(global `cost_scaling_factor` 15.0, `nav2_params.yaml:385`). inflation 반지름 0.15 m(`:386`)는 그대로 |
| Smac 발자국 | `nav2_smac_planner/src/smac_planner_lattice.cpp:193-197`(configure), `:304-307`(계획마다) | `costmap_ros->getRobotFootprint()`(늘린 것), `getUseRadius()`, `findCircumscribedCost()`로 충돌 검사기를 맞춘다 |
| 가능 충돌 비용 | `include/nav2_smac_planner/utils.hpp:76-99` | 외접 반지름에서의 inflation 비용. inflation 반지름이 외접보다 작으면 0(빠른 길 끔) |
| Smac 충돌 검사 | `src/collision_checker.cpp:121-160` | 가운데 칸 비용 < 가능 충돌 비용이면 통과. 가운데가 `INSCRIBED` · `LETHAL`이면 충돌. 그 밖에는 늘린 다각형 테두리 칸 중 `LETHAL`(254) 이상이 있으면 충돌 |
| 비용 벌점 | `src/node_lattice.cpp:299-324` `getTraversalCost` | 이동 비용에 `cost_penalty`(2.0) × 칸 비용/252, 제자리 회전은 `rotation_penalty`(0.5) × (1 + `cost_penalty` × 칸 비용/252) |
| 경로 검사 서비스 | `nav2_planner/src/planner_server.cpp:654-723` `isPathValid` | 다각형이면 늘린 발자국으로 `LETHAL`만 본다. 이 저장소 코드에는 부르는 곳이 없다(`is_path_valid` grep 0) |
| RPP 충돌 검사 | `nav2_regulated_pure_pursuit_controller/src/collision_checker.cpp:143-152` | controller의 costmap(local costmap) 발자국으로 본다. global padding과 관계없다 |

- `cost_travel_multiplier`는 Smac 2D의 키이고 Lattice 원본(`smac_planner_lattice.cpp` · `node_lattice.cpp`)에는 없다. Lattice에서 칸 비용은 위의 `cost_penalty`로만 들어간다.
- 회전 반경: 동작 조각 파일(`diff_2p5cm_r0p10.json`, 반지름 0.10 m)은 padding과 관계없다. 다만 제자리 회전과 호 위 자세마다 늘린 발자국으로 검사하므로, 회전에 필요한 둘레가 넓어진다.

몸 다각형(`nav2_params.yaml:323`, 회전 중심 base_footprint)에 넣은 값(위 공식으로 셈):

| | 앞 · 뒤 · 옆 끝(m) | 내접 반지름 | 외접 반지름 | 가능 충돌 비용 |
|---|---|---|---|---|
| padding 0.0(1단계 S) | 0.040 · −0.076 · ±0.056 | 0.040 | 0.0845 | 129 |
| padding 0.02(이 판 S) | 0.060 · −0.096 · ±0.076 | 0.060 | 0.1116 | 116 |

- inflation 반지름 0.15 m가 외접 0.1116 m보다 커서 Smac의 빠른 길(가능 충돌 비용)은 그대로 쓴다.
- 장애물에서 0.040~0.060 m 사이 칸이 `INSCRIBED`가 되어 Smac 가운데 칸 검사에서 막히고, 그 밖의 칸 비용도 `exp(15 × 0.02)` ≈ 1.35배가 된다(252 상한). `cost_penalty`를 거쳐 Smac이 장애물 가까운 칸을 더 피한다.
- [추측] 1단계 실패는 Smac이 늘리지 않은 다각형으로 장애물 2~3 cm까지 붙은 경로를 내고, RPP가 local costmap에서 그 앞을 치명으로 본 것이었다. padding은 Smac 경로를 치명 칸에서 2 cm(대각 약 2.8 cm) 더 떼어 놓는다. 이것이 RPP 막힘을 없애는지는 이 판으로 본다.

## 2. 바꾸는 것과 바꾸지 않는 것

- 바꾸는 것: `nav2.launch.py smac_lattice:=true`일 때 새 인자 `smac_footprint_padding`(m, 0~0.05)을 주면 global costmap `footprint_padding`만 그 값이 된다(`pode_nav_params.py` `smac_padding_of` · `with_smac_lattice`). 시뮬은 `one_pode.launch.py nav_smac_padding:=0.02`.
- 바꾸지 않는 것: 인자 기본은 비어 있고 이때 Smac 후보 값(0.0, `smac_lattice.yaml`)이 그대로다. NavFn 줄(N)의 global padding 0.01, local costmap 발자국 · padding 0.0, RPP 충돌 검사는 그대로다. Smac 없이 이 인자를 주면 launch가 멈춘다(N에 잘못 걸리지 않게).
- 시험: `pode/pode_nav_config/test/test_nav_config.py`(함수), `test_nav2_launch.py`(launch를 펼쳐 planner_server의 global costmap · controller_server의 local costmap 파라미터 파일 값), `sim/fleet_gz_sim/test/test_one_pode_wiring.py`(시뮬 인자가 nav2.launch.py까지).

## 3. 이름

- **N**: NavFn(main 기본). **S**: Smac Lattice 후보 + `smac_footprint_padding` 0.02(그 밖은 1단계 S와 같음).
- 멈칫(`stop_s`), 막힘(`blocked`), 접촉(`collisions`), 2 SE, rtf는 1단계 기준 0 · 4절과 같은 정의다(`tools/nav_bench/metrics.py`, `smac_cells.py` `compare`).
- **되돌아가기**: 판정 구간 뒤 출발점으로 돌아가는 Nav2 goal(nav_bench `back()`, 같은 계획기, 최대 3번 시도 뒤 순간 이동). 이번 판부터 시도마다 `legs/backs.jsonl`에 끝 상태를 남긴다.
- **끝 자세 오차**: 판정 구간 끝의 Gazebo 참값 자세와 goal의 평면 거리(`end_err_m`)와 방향 차(`end_yaw_err_deg`).

## 4. Gazebo 판 (nav_bench, pode_fsm 없이 Nav2 goal만)

- controller는 `FollowPathGoal`(RPP) 하나, 라이다 잡음 0.003, 도메인 77, 잠금 `~/ros2camp/.heavy_run.lock`(nav_bench `run_bench.sh`가 칸마다 잡고 놓는다), headless(`gui:=false rviz:=false`).
- 장면 다섯, 칸 둘(N · S), **장면마다 칸마다 유효 판 10판**:
  - 1단계와 같은 셋(설정 파일도 같다, `results/2026-12-04/smac_lattice/gz/`): `f_cart`, `hall_cart`(O_IN → M_E, 카트), `e3_box`(O_OUT → E-3, 기둥 둘).
  - 도킹 회귀 둘(새 설정 `results/2026-12-04/smac_padding/gz/`, 장애물 없음): `e2_dock` O_OUT(0.18, 0.62, −90°) → E-2(0.38, 0.24, 90°), `e3_dock` O_IN(0.49, 0.625, 110°) → E-3(0.64, 0.24, 90°). E-2 · E-3은 충전 칸 입구이고, 칸막이 둘레 keepout(`fleet_map_v7.yaml` `keepout_extra`) 사이에 북쪽을 보고 선다. 늘린 발자국은 옆으로 0.076 m라 이 자리에서 가장 먼저 막힐 수 있다.
- 순서: 장면마다 N 5판 → S 5판 → S 5판 → N 5판(ABBA).
- 실시간 비: rtf가 **0.95 이상으로 확인되지 않은 판**(0.95 미만이거나 모름)은 판정 판 수에서 버리고, 스크립트가 그 장면의 ABBA 네 칸 뒤에 모자란 만큼 같은 계획기 칸을 더 돈다(칸 `<장면>_<N|S>_c1`, 최대 3번). 3번 뒤에도 모자라면 그 장면은 "판정 못 함"이다. 유효 판이 10판을 넘으면 판 수 · 평균(G3~G5, D3)에는 칸 순서(a, b, c1, …)대로 처음 10판만 쓴다. 스크립트는 앞 실행의 칸이 남은 폴더로는 시작하지 않는다(판과 되돌아가기 기록이 섞이지 않게).
- **접촉 · 실패 · 되돌아가기 실패는 버린 판까지 S의 모든 판에서 본다**(1단계 커밋 `28c59cbd`의 규칙 그대로).

## 5. 판정 항목 (S가, 장면마다)

| # | 항목 | 장면 | 통과 |
|---|---|---|---|
| G1 | 접촉 | 다섯 모두 | S의 모든 판(버린 판 포함) `collisions` 0 |
| G2 | 성공 | 장애물 셋 | S 유효 10/10 `ok`, 그리고 S의 모든 판에 실패 0 |
| G3 | 멈칫 감소 | 장애물 셋 | `f_cart` · `hall_cart`: S `stop_s` 평균이 N보다 작고 차이가 2 SE를 넘는다. `e3_box`: S가 N보다 2 SE 넘게 크지 않다 |
| G4 | 막힘 | 장애물 셋 | S `blocked` 합(유효 판)이 N 이하 |
| G5 | 시간 | 장애물 셋 | S `time_s` 평균이 N보다 2 SE 넘게 길지 않다 |
| B1 | 되돌아가기 | 다섯 모두 | S의 모든 판(버린 판 포함)의 되돌아가기 시도 중 SUCCEEDED가 아닌 것 0(N 수는 적기만 한다). 되돌아가기 기록이 없는 S 판이 있으면 판정하지 않는다 |
| D1 | 도킹 자리 도착 | 도킹 둘 | S 유효 10/10 `ok`(SUCCEEDED이고 참값 끝 거리 0.10 m 이하), 그리고 S의 모든 판에 실패 0 |
| D2 | 허용치 안 정지 | 도킹 둘 | 참값 끝 자세가 Nav2 goal checker 허용치(xy 0.05 m, yaw 0.12 rad = 6.9°) 밖인 판 수가 S ≤ N(유효 판과 버린 판 모두) |
| D3 | 끝 자세 정밀도 | 도킹 둘 | S의 `end_err_m` 평균과 `end_yaw_err_deg` 평균이 각각 N보다 2 SE 넘게 크지 않다(유효 판) |

- 판정 도구: `tools/nav_bench/smac_pad_cells.py judge`(장애물 셋은 1단계 `smac_cells.judge`를 그대로 부른다). 시험 `tools/test/test_smac_pad_cells.py`.
- 최종 판정(이 순서로):
  1. S의 어느 장면 어느 판에든 접촉(G1), 실패(G2 · D1), 되돌아가기 실패(B1)가 하나라도 있으면 **"S 멈춤"**.
  2. 그 밖에 N · S 유효 판이 10판에 모자라거나(도킹 장면은 끝 자세가 없는 유효 판이 있어도), 되돌아가기 기록이 빠진 S 판이 있는 장면이 있으면 **"판정 못 함"**.
  3. 장애물 셋 모두 G4 · G5, `e3_box` G3, 도킹 둘 모두 D2 · D3을 채우고 `f_cart` · `hall_cart` 중 적어도 하나에서 G3을 채우면 **"통과"**.
  4. 나머지는 **"통과 못 함"**(효과 없음 또는 도킹 회귀. 어느 항목인지 적는다).

## 6. 문턱의 출처

- 1단계에서 그대로 가져온 것: 장면 셋과 설정, 10판, ABBA, rtf 0.95, G1~G5와 2 SE 규칙, 버린 판까지 보는 접촉 · 실패, 최종 판정 순서.
- 새로 정한 것과 근거:
  - B1 0번: 1단계에서 N의 되돌아가기 실패는 세 장면 모두 0이었다(보고서 3.3절). 실물에서 Nav2 goal 실패는 관제 재시도 · 정지로 이어지므로 판정 구간과 같은 "실패 0"(G2)을 쓴다.
  - D1: G2와 같은 규칙, 같은 `arrive_m` 0.10(1단계 설정과 같음).
  - D2 허용치: Nav2가 "섰다"고 보는 값 그대로(`nav2_params.yaml` `general_goal_checker` xy 0.05 · yaw 0.12, 시험이 두 값을 맞춘다). Nav2는 AMCL 추정으로 보고 판정은 참값으로 보므로, 시뮬 위치 추정 오차가 두 계획기에 같이 들어간다. 그래서 절대 0이 아니라 N과 판 수를 견준다.
  - D3: G3 · G5와 같은 2 SE 규칙.
- 실시간 비: 작업 지시에는 "0.9 미만 버림"으로 적혀 있었으나, 1단계 기준(4절)과 판정 도구는 0.95다. 1단계 규칙을 그대로 두라는 지시에 맞춰 0.95를 쓴다(더 엄격한 쪽).

## 7. 결과로 정하는 것

| 결과 | 다음 |
|---|---|
| "S 멈춤" | 접촉 · 실패 판의 칸 로그와 bag을 보고 원인을 적는다. padding 값을 바꾼 새 후보는 새 기준 문서로 |
| "통과 못 함"(도킹 D2 · D3) | E-2 · E-3 예외(그 자리만 비용을 낮추는 마스크, 마지막 조각을 FollowPath로 등, `docs/design_obstacle_footprint_2026-12-04.md` 6절)를 사용자와 정한다 |
| "통과 못 함"(G3 · G4 · G5) | 멈칫은 planner 여유로 줄지 않는다고 적고 발자국 막힘 판정 트랙 결과로 넘어간다 |
| "통과" | 1단계 기준 5절의 2단계(gz.launch 회귀 · 2×2)와 Pi 4 측정(2 · 3절)을 사용자에게 제안한다. 기본값 변경은 그 뒤 사용자 결정 |

## 8. 실행과 시간 어림

- 준비(돌리지 않음): `results/2026-12-04/smac_padding/gz/run_pad_cells.sh`. 기본 `DRY=1`은 명령만 찍는다. 실제 판은 이 브랜치를 빌드한 install로
  `DRY=0 INSTALL=<install> bash results/2026-12-04/smac_padding/gz/run_pad_cells.sh`(원자료 `~/gz_runs/smac_padding_2026-12-04/`, 칸 `cells/`, 기록 `runs.txt` · `rtf.txt`, 판정 `judge/`).
- 시간: 1단계 칸(5판 + Gazebo 띄우기)은 N 2.7~3.9분, S 2.7~5.0분, 되돌아가기 실패가 쌓인 칸(`hall_cart` S)은 6.8~8.3분이었고 12칸에 51분(칸 평균 4.25분)이었다(`results/2026-12-04/smac_lattice/stage1/runs_*.txt`). 이번은 20칸이라 실패가 없으면 약 1시간 10분, 1단계 평균이면 약 1시간 25분, 보충 칸은 하나에 약 2~3분을 더한다. 잠금을 다른 세션이 쥐고 있으면 그만큼 기다린다(칸마다 최대 8시간).

## 9. 한계

- nav_bench는 Nav2 goal만 본다. E-n에서 충전 칸으로 드는 후진, pode_fsm · 관제와 같이 도는 회귀(1단계 기준 5절 R1~R4)는 이 판에 없다.
- 되돌아가기 구간은 끝 상태만 남긴다(참값 궤적 · 접촉은 기록하지 않는다).
- 도킹 장면은 출발점 하나씩이다. 관제가 E-n으로 보내는 다른 방향은 보지 않는다.
- PC 시뮬 값이다. Pi 4 계획 시간은 padding으로 달라질 수 있으나 이 판에서 재지 않는다.

## 10. 판 전 바꾼 기록

어느 판도 돌리기 전, 2026-12-04 Codex 검토(`8819e754`)를 받아 고쳤다.

- 4 · 5절: 10판을 넘는 유효 판을 버린 뒤 접촉 · 실패를 보던 것을, 판 수 · 평균만 처음 10판으로 하고 접촉 · 실패 · D2 판 수는 모든 판에서 보게 했다.
- 5절: 되돌아가기 기록이 없는 S 판이 있어도 B1을 통과로 치던 것을 "판정하지 않음"(최종 "판정 못 함")으로 바꿨다.
- 5절: 끝 자세가 없는 도킹 판에서 판정 도구가 예외로 멈추던 것을 고쳤다(그 판은 실패, 유효 판이면 판 수 부족).
- 8절: 같은 원자료 폴더로 다시 돌리면 앞 실행의 기록이 섞이던 것을, 스크립트가 시작하지 않게 했다.
- 1절: `isPathValid` 끝 줄을 고쳤다(718 → 723). 검토가 제시한 다른 줄 번호(`getTraversalCost` 275-318, `isPathValid` 610-672)는 태그 `1.3.13` 원본과 맞지 않아 따르지 않았다(받은 원본에서 `getTraversalCost`는 299행, `isPathValid`는 654행에서 시작).
