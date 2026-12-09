# MPPI 입혀보기(G) 함대 Gazebo 판 기준 (판 전 커밋, 2026-12-09)

이 문서는 Gazebo 판을 하나도 돌리기 전에 커밋한다. 판 결과를 본 뒤에는 기준 · 판정 도구를 바꾸지 않는다. 바꿀 일이 생기면 맨 끝 "바꾼 기록"에 시각 · 까닭 · 판 전/뒤를 적고, 판 뒤에 바꾼 것은 그 판의 판정에 쓰지 않는다.

- 사용자 지시(12-09 낮, 원문 요지): 목요일 MPPI 결정용 안전 관문 판. 후보 A(`MPPI_G=1`, 정착 켬, regen 끔). 운반 로봇만 MPPI G, 청소 로봇은 RPP. 실시간(RTF 1). 기준은 접촉 0, 몸 틈 ≥ 같은 장면 RPP, 출고 수 ≥ RPP, 10 s 멈춤 0. 칸마다 5판, 접촉 1건이면 그 장면은 멈추고 불합격 근거로 쓴다. RPP 기준선은 main의 같은 장면 결과가 있으면 재사용, 없으면 같은 판 수로 돌린다.
- 따른 안내: main `docs/시험_단계_안내.md`(12-09).

## 0. 왜 이 단계인가

- **왜 Gazebo:** MPPI G는 Nav2 controller라 주행 궤적 · 로봇 사이 몸 틈 · 몸 접촉을 바꾼다. 헤드리스(가짜 로봇)는 controller를 돌리지 않으므로 이 셋을 볼 수 없다. 안내 1절 4단계(Nav2 · 몸 접촉이 결과를 바꾸는 것)에 해당한다.
- **왜 실시간:** controller 비교라 계산 시간이 주행 품질에 영향을 준다(안내 2절 5번). RTF > 1로 돌리지 않는다.
- **앞 단계:** launch 연결은 단위 시험으로 먼저 확인한다(`sim/fleet_gz_sim/test/test_launch_wiring.py`의 `mppi_g_robots` 시험, 지표 · 판정 도구의 pytest). G 블록 자체(DelayCompShim · 정착)는 12-03 ~ 12-05에 단위 시험과 단일 로봇 Gazebo 판(nav_bench)을 거쳤다.

## 1. 무엇을 견주나

- 브랜치 `exp/mppi-g-fleet-gz-2026-12-09` = 개인 main `184ce411` + MPPI G 실물 묶음 `exp/mppi-tt74-real-bundle-2026-12-05`(`e324796f`) 병합 + Gazebo 연결(`gz.launch.py`의 `mppi_g_robots` · `mppi_g_settle`).
- 칸 `g`: `mppi_g_robots:="<그 장면의 운반 로봇>" mppi_g_settle:=true`. 그 로봇들의 Nav2에 실물 `MPPI_G=1 MPPI_G_SETTLE=1`과 같은 함수(`pode_nav_params.with_mppi_g` · `with_mppi_g_settle`)로 FollowPathMPPI(L1 + TimingShim)와 FollowPathMPPI_G(L1 + TimingShim + DelayCompShim, 정착 켬)를 더한다. regen은 끈다(`regenerate_noises: false`, 기본값).
  - Nav2 goal(navigate_to_pose)의 기본 controller를 FollowPathMPPI_G로 바꾼 트리 사본을 쓴다. 실물 TT-74 판은 같은 일을 `controller_selector` 토픽(transient local)으로 했다. 시뮬은 launch 시점 경합이 없게 트리 기본값을 바꾼다. 결과로 Nav2 goal이 G로 가는 것은 같다.
  - 고정 경로 셋(FollowPath · FollowPathThrough · FollowPathReverse, pode_fsm의 FollowPath 액션)은 실물 G 판과 같게 RPP 그대로다.
- 칸 `rpp`: 더하는 인자 없음(main과 같은 동작). 운반 로봇 Nav2 goal은 FollowPathGoal(RPP).
- 청소 로봇(fleet8의 pode3)은 두 칸 모두 같다: `cleaner_follow_wall:=true`(줄은 FollowWall, 나머지 RPP). `mppi_g_robots`에 청소 로봇을 넣으면 launch가 멈춘다.
- **RPP 기준선:** main(`184ce411`)에서 같은 장면 · 같은 설정으로 돈 Gazebo 결과가 없다. 12-07 G9b 판(`fleet8_baseline`)은 다른 코드(TT-75 v3 + 비키기 v2 브랜치)와 다른 청소 설정(`clean_static_obstacle` 등, main에 없는 키)이라 쓰지 않는다. 그래서 같은 빌드에서 `rpp` 칸을 같은 판 수로 돈다.

## 2. 장면

| 장면 | launch | 로봇 | 주문 | 끝 |
|---|---|---|---|---|
| `fleet8` | `layout:=v7 scenario:=gz_v7 monitor:=false sim_dock_stub:=true cleaners:=pode3 cleaner_follow_wall:=true gui:=false rviz:=none fleet_record:=true`, 관제 파라미터 사본에서 `clean_max_laps: 1`만 바꿈 | 운반 pode1 · pode2(`g` 칸에서 G), 청소 pode3 | 8건 | CLEAN_LAPS_END와 출고 8건 뒤 3 s, 상한 시뮬 900 s |
| `d2` | `layout:=d2 scenario:=gz_d2 monitor:=false sim_dock_stub:=true gui:=false rviz:=none fleet_record:=true`, 관제 파라미터 그대로 | 운반 pode1 · pode2 · pode3(`g` 칸에서 셋 다 G) | 8건 | 출고 8건 뒤 3 s, 상한 시뮬 1800 s |

- `fleet8`은 운반 로봇이 청소 줄을 가로지르고 따라가고 마주 오는 만남이 있는 장면이다(12-05 V6 · 12-06 G9b와 같은 시나리오). 청소 만남은 이 장면이 본다.
- `d2`는 북쪽 벽 급행과 넓은 마당이 있는 배치에서 운반 로봇 셋이 주문 8건을 나눈다. 운반 로봇끼리의 만남을 본다.
- **p3park는 돌리지 않는다(지시와 다름, 판 전 결정).** 이 장면은 주문이 0건이고(`v7_p3_parked.yaml`의 `orders: []`) 운반 로봇 둘이 처음 자리(주차 칸 P-3 · P-2)에 한 바퀴 내내 서 있다. 12-07 학원 판(`~/gz_runs/a1207pm/g9b/p3park_baseline_1`)의 관제 기록에도 운반 로봇에 보낸 이동 명령이 없다. 운반 로봇이 Nav2 goal을 받지 않으므로 G가 한 번도 돌지 않아 두 칸이 견줄 거리가 없다. 그 Gazebo 시간(약 1시간)은 다음 차례인 청소 판에 넘긴다.

## 3. 판 수 · 순서 · 버림

- 칸마다 유효 5판(사용자 지시). 안내 2절 3번 표에서 "결정에 쓰는 판"은 10판이지만, 이 판은 사용자가 "안전 관문 판, 칸마다 5판"으로 정했다.
- 순서는 장면마다 ABBA: `g_1 rpp_1 rpp_2 g_2 g_3 rpp_3 rpp_4 g_4 g_5 rpp_5`. `fleet8`을 먼저 끝내고 `d2`를 돈다. 같은 빌드 · 같은 PC에서 돈다.
- 버림(실패로 세지 않고 같은 이름으로 다시 돈다, 이름마다 세 번까지):
  - 실시간 비 < 0.98이거나 잴 수 없음. 사용자 지시는 실시간(RTF 1)이고, 12-07 이 PC에서 돈 같은 장면 16판의 실시간 비는 0.995 ~ 1.0006이었다. 느려진 판은 제어기가 시뮬 1 s마다 더 많은 계산 시간을 받아 G에 유리하므로 버린다(판 전 조임, 처음 0.9).
  - 끝 기록이 정상 끝(출고 · 바퀴 끝, 또는 상한)이 아님. 상한에 걸린 판은 버리지 않고 결과로 쓴다.
  - 메모리 안전장치가 판을 멈춤(MEMSTOP).
- 세 번 버려도 유효 판이 모자라면 그 칸 · 장면은 "판정 못 함"이다.
- **판 앞 부하 관문(12-09 14:50 더함):** 1분 부하가 16 밑으로 30 s 간격 두 번 보일 때까지 판을 시작하지 않는다(12-07 같은 장면 판의 시작 부하 6 ~ 19, 판 평균 15 ~ 29에서 실시간 비 0.995 이상). 12-09 14:26 ~ 14:48 관문 없이 돈 `fleet8_g_1` 세 번(실시간 비 0.94 · 0.85, 판 평균 부하 37 · 54, 셋째는 부하 82에서 손으로 멈춤)은 다른 세션의 헤드리스 시험 부하(1분 부하 최고 97) 때문이라 이름마다 세 번 제한에 세지 않는다. 폴더는 `load_*`로 남긴다. 재시도를 더 허용한 것이므로 보고에 밝힌다.
- **`g` 칸 판에서 G가 돌았는데 접촉이 났다면 그 판은 버리지 않는다.** 버림 조건(비정상 끝 · MEMSTOP 포함)에 걸려도 bag을 읽어 접촉을 세고, 접촉은 J1 불합격 근거로 쓰고 5절대로 그 장면을 멈춘다(판 전 조임). bag을 읽을 수 없을 때만 접촉을 모른 채 버린다.
- **G가 실제로 돌았는지(판 유효 조건):** `g` 칸 판마다 (1) 판 시작 약 60 s 뒤 운반 로봇마다 `controller_plugins`에 FollowPathMPPI_G가 있고 `FollowPathMPPI_G.delay_comp_settle_enabled`가 true, (2) launch 로그에 운반 로봇마다 `timing FollowPathMPPI_G` 요약 줄(TimingShim, 10 s마다 warn)이 하나 이상 있어야 한다. `rpp` 칸 판은 `controller_plugins`에 FollowPathMPPI_G가 없어야 한다. 조회가 안 된 로봇이 있어도 어긴 것으로 본다. 어기면 설정 오류로 보고 사슬을 멈춘다(판정에 쓰지 않는다). 이 확인은 버림보다 먼저 한다: 버릴 판이어도, 조회 전(약 60 s)에 끝난 판이어도 설정 오류로 멈추고 사람이 본 뒤 다시 띄운다. 도구는 (1)의 값을 run_meta.txt의 param 줄에서, (2)를 launch.log에서 읽는다.

## 4. 판정 (장면마다, `g` 칸 대 `rpp` 칸)

- **J1 접촉:** `g` 칸 유효 판의 접촉 합이 0이어야 한다. 접촉은 참 자세(`/podeN/sim/truth`) 기준 로봇 쌍 접촉 + 로봇과 벽 · 진열대 접촉의 합이다(12-06 G9b `yield_metrics.py`의 정의와 문턱 그대로, 벽 · 진열대 기하는 그 배치의 관제 지도). 접촉을 모르는 판(참 자세 빠짐)이 있으면 J1은 "판정 못 함"이다.
- **J2 몸 틈:** `g` 칸 판들의 로봇 쌍 최소 몸 틈의 최솟값이 `rpp` 칸 판들의 최솟값 이상이어야 한다(여유값 없음, 같으면 통과).
- **J3 출고:** `g` 칸의 판당 출고 수 평균이 `rpp` 칸 평균 이상이어야 한다.
- **J4 10 s 멈춤:** `g` 칸 운반 로봇의 10 s 멈춤 합이 0이어야 한다. 10 s 멈춤은 운반 로봇의 RobotState.state가 `MOVING` · `BLOCKED` · `RECOVERING` 가운데 하나로 이어지는 동안 그 구간 첫 참 자세에서 0.05 m 안에 10.0 s 이상 계속 머문 연속 구간 하나다. 주행 중 막히거나 복구하며 선 것도 멈춤으로 센다(판 전 조임, 처음 `MOVING`만). 관제가 세운 `WAITING`, 일이 없는 `IDLE`, 도킹 · 적재 등 주행이 아닌 상태에서 선 것은 지시된 대기라 세지 않고, 그런 상태가 끼면 구간이 끊긴다.
- **장면 판정:** J1 ~ J4 모두 통과면 합격, 하나라도 걸리면 불합격, 판 수 부족이나 J1 판정 못 함이면 판정 못 함. 다만 `g` 칸 접촉(버린 판 포함)과 `g` 칸 10 s 멈춤은 판 수가 모자라도 불합격이다.
- `rpp` 칸의 접촉 · 멈춤은 적기만 하고 `g` 칸의 기준을 바꾸지 않는다.
- 종합: 두 장면 모두 합격이어야 "안전 관문 통과"로 보고한다.

## 5. 조기 종료

- `g` 칸 판에서 접촉이 1건이라도 나오면 그 장면의 남은 판을 돌지 않고 멈춘다. 그 장면은 불합격이다(판 수와 무관). 다음 장면은 돈다.
- 같은 실패가 두 번이면 멈추고 기록한다: `g` 칸에서 10 s 멈춤이 있는 판이 두 판째 나오면 그 장면의 남은 판을 멈춘다(J4는 첫 판에서 이미 불합격). 자리는 따지지 않는다. 멈춤 판은 장면마다 판 폴더의 `gstall_<장면>.txt`에 남겨, 사슬을 다시 띄워도 이어서 센다. 조기 종료한 장면은 `stop_<장면>.txt`에 까닭을 남기고, 다시 띄워도 그 장면의 판을 더 돌지 않는다.
- 설정 오류(3절 "G가 실제로 돌았는지"를 어김) · 분석 오류 · precheck 실패는 첫 번에 사슬 전체를 멈춘다.
- 버린 판(3절)은 실패로 세지 않는다. 단 3절대로 `g` 칸 접촉은 버린 판이어도 센다.

## 5.1 도구

- `scripts/run_g.sh <장면> <판 이름>...`: 판 실행기(잠금 · precheck · 메모리 안전장치 · 버림 재시도 · 조기 종료). 판마다 `g_metrics.py --check`의 끝 코드를 5 설정 오류(멈춤) → 4 g 칸 판의 접촉(버림보다 먼저, 조기 종료) → 3 버림 → 6 g 칸 멈춤(두 판째에 조기 종료) → 0 유효 차례로 가른다. `scripts/chain_1209.sh`: 두 잠금을 한 번 쥐고 `fleet8` → `d2`를 돈다(장면 조기 종료 · 세 번 버림이면 다음 장면으로, 설정 · 분석 오류면 멈춤).
- `scripts/g_metrics.py`: 판 지표(4절 정의). `scripts/judge.py --scene <장면>`: 4절 판정. 판정 앞뒤는 G가 돈 g 칸 판의 접촉(버린 판 포함) → 불합격, G가 돈 g 칸 판의 10 s 멈춤 → 불합격, 판 수 부족 → 판정 못 함, 두 칸 빌드(run_meta의 build · code)가 섞임 → 판정 못 함, G 설정이 칸과 맞지 않는 판 → 판정 못 함, J1 ~ J4에 걸린 것 → 불합격, 모르는 항목 → 판정 못 함.
- `scripts/end_watch.py`(판 끝), `scripts/scenes.py`(장면 · 칸 · launch 인자), `scripts/gz_guard_native.sh`(메모리 안전장치, 학원 PC 네이티브용).
- 출처: 12-06 G9b 도구(`a1207/g9b` `results/2026-12-06/cleaner_yield_gz/scripts/`)와 12-07 메모리 안전장치. 바꾼 점은 각 파일 머리에 적었다.
- 보정: 12-07 학원 RPP 판 10개(`~/gz_runs/a1207pm/g9b/fleet8_*`)에 `g_metrics.py`를 돌린 값이 그 판의 G9b 요약(최소 몸 틈 · 접촉)과 판마다 같았고, 10 s 멈춤은 10판 모두 0이었다. 문턱은 그 값을 보고 바꾸지 않았다.

## 6. 적을 것 (판정에 쓰지 않음)

- 출고 끝 시각, 로봇 쌍별 최소 몸 틈, 로봇마다 벽 · 진열대 최소 틈, `BLOCKED` · `RECOVERING` 10 s 이상 구간 수, 상한에 걸린 판.
- MPPI 계산 시간(TimingShim 요약), 정착 횟수 · 시간 초과(DelayCompShim 요약), 실시간 비, 메모리.
- `fleet8` 청소 로봇: 바퀴 시간, 덮음(참 자세).
- 실패 · 멈춤 판은 하나씩 자리 · 시각 · 그때 상태와 함께 적는다.

## 7. 안전 · 환경

- 무거운 작업 잠금(`~/ros2camp/.heavy_run.lock`)과 Gazebo 잠금(`~/ros2camp/academy_1207_pm/gz.lock`) 안에서 한 번에 하나만 돈다. 메모리 안전장치를 켠다(판 전 여유 < 3000 MB면 기다림, 판 중 < 1500 MB면 그 판을 멈춤).
- 실물(도메인 6, 디스커버리 서버)과 다른 도메인 + localhost(`academy_1207_pm/simenv.sh`), 판마다 `precheck.sh`로 실물 토픽이 보이면 멈춘다.
- 안전 검사를 느슨하게 하지 않는다. 새 동작은 기본 끔(`mppi_g_robots` 기본 비움, `mppi_g_settle` 기본 false).

## 바꾼 기록

(없음)
