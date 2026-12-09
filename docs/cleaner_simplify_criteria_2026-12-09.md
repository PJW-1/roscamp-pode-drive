# 청소 로봇 규칙 줄이기: 판정 기준 (2026-12-09, 학원 낮)

- 이 문서는 헤드리스 판과 Gazebo 판을 하나도 돌리기 전에 커밋한다. 판을 본 뒤에는 숫자와 규칙을 바꾸지 않는다. 바꿔야 하면 까닭과 바꾸기 전 판정을 맨 아래 "바꾼 기록"에 함께 남긴다.
- 판 코드: 브랜치 `feat/cleaner-simplify-2026-12-09`(바탕 개인 main `184ce411`). 이 문서와 같은 커밋의 코드로 돈다. 코드를 고치면 판을 처음부터 다시 돈다.
- 바탕 규칙: `docs/시험_단계_안내.md`(싼 단계부터, 판 수 결정 10 · 작은 고침 5 · 회귀 1~3, 일찍 멈춤 규칙, 판마다 "왜 이 단계").
- 안전 검사는 풀지 않는다. 새 동작은 기본 끔이다.

## 0. 무엇이 바뀌었나

| 규칙 | 파라미터(기본) | 켰을 때 동작 | 끈 때 |
|---|---|---|---|
| 1 상자 | `clean_box_skip`(false), `clean_box_clear_m`(0.076) | 줄에서 BLOCKED로 `clean_blocked_s` 서면, 막은 것이 운반 로봇이 아니면 우회와 다시 시도 없이 줄의 남은 부분을 못 닦음으로 적는다(`CLEAN_LINE_UNCLEANED`). 상자 점을 이 바퀴 동안 기억한다. 로봇 중심이 상자 점에서 0.076 m(몸 반폭 + 여유) 안이면 몸 방향 그대로 그 밖까지 후진하고(`CLEAN_BOX_BACKUP`), 나오기 전에는 줄을 보내지 않고, 후진하는 동안에는 만남 처리가 후진을 끊지 않는다. 줄 시작점 · 가장자리 재연결 점 · 비킬 점 · 집으로 가는 길은 상자 몸 틈 밖으로 짠다(줄과 가장자리 선 자체는 그대로다. 다른 줄이 다시 상자에 막히면 그 줄도 규칙 1로 못 닦음이 된다). 몸 틈 밖으로만 갈 수 없는 줄은 못 닦음이다. 집으로 가는 길만은 몸 틈 밖 길이 없으면 main과 같이 짠다. 후진을 못 하거나 후진이 BLOCKED면 `CLEAN_STUCK`을 내고 `clean_retry_s`마다 다시 해 본다 | 지금과 같다(우회 → 미룸 → 다시 시도) |
| 2 좁은 곳 | `clean_keep_line`(false), `clean_deadlock_s`(20) | 비킬 자리가 없거나 비킨 뒤에도 `clean_yield_wait_s` 넘게 만나도 집으로 가지 않는다. 지금 줄이 그 운반 로봇에서 멀어지며 그 로봇 길 띠 밖에서 끝나고, 집으로 피하는 다리와 같은 겹침 검사(그 로봇의 길 띠와 base를 곧 벗어나 다시 닿지 않음, 그 로봇이 기다리는 지점 중 청소 로봇이 안 쥔 곳을 지나지 않음, 다른 로봇의 자리 · base · 띠)를 통과하면 그 줄을 이어 간다(`CLEAN_KEEP_LINE`). 이어 가는 중에 다른 운반 로봇과 만나면 그 줄을 거두고 다시 본다. 그 줄이 지나는 지점은 청소 로봇이 쥐므로 운반 로봇은 구역 예약으로 기다린다. 이어 갈 수 없으면 서서 기다리고(`CLEAN_HOLD`), `clean_retry_s`마다 다시 본다. 교착 감시: 만난 채 두 로봇이 모두 `clean_deadlock_s` 동안 5 cm 넘게 움직이지 않으면 `CLEAN_DEADLOCK`을 내고 집으로 간다(옛 동작) | 지금과 같다(집으로 감) |

- 바퀴 보고 `CLEAN_LAP_DONE` 끝에 못 닦은 줄이 있을 때만 `, uncleaned [..]`가 붙는다. 덮음 값에는 못 닦은 줄의 닦은 앞부분이 들어간다.

## 1. 헤드리스 판 (오늘)

- **왜 이 단계:** 규칙 2는 관제 판단(만남 · 비키기 · 줄 잇기 · 교착)이라 몸 · 라이다가 없어도 본판을 돌릴 수 있다. 같은 seed로 main과 짝지어 많이 돌릴 수 있고 실시간보다 빠르다. 규칙 1은 헤드리스 세계에 상자가 없어서 "상자 없는 판에서 나빠지지 않음"(회귀)만 본다. 상자 앞 동작은 단위 시험과 Gazebo가 본다.
- 도구: `tools/cleaner_defer_sweep.py`(main에 있음, 이 브랜치에서 새 사건 이름 다섯 개만 세도록 더함). 판: 운반 pode1(P-2) · pode2(P-3) + 청소 pode3(P-1), 주문이 끝나고 청소 첫 바퀴가 끝나면 멈춤, 상한 900 s, 관제 사건이 90 s 없으면 서로 막힘(`stalled_at`)으로 끝냄.
- 도메인: 헤드리스는 ROS를 쓰지 않는다. 그래도 셸은 `simenv.sh 62`로 덮어쓴다.

### H-A 규칙 2 (결정 판)
- 조건: `default`(v7), `d2_default`(d2). seed 1~40. 칸 main(그대로) · keep(`--set clean_keep_line=true`). 같은 seed끼리 짝짓는다.
- 판정(배치마다, keep 대 main). 아래가 모두 맞으면 합격이다.
  - KA1 안전: `violations_cleaner` 합이 main보다 많지 않다. `min_gap`이 있는 판의 최솟값이 main 최솟값 − 0.01 m보다 작지 않다.
  - KA2 교착: `stalled_at`이 있는 판 수와 900 s에 닿은 판 수가 각각 main보다 많지 않다. `CLEAN_DEADLOCK` 수는 적기만 한다.
  - KA3 출고: 주문을 다 끝낸 판(`orders_end` 있음) 수가 main보다 적지 않다. 둘 다 끝낸 판의 `orders_end` 평균이 main + 10 s 안이다.
  - KA4 나아짐: `CLEAN_HOME` 합이 main보다 적다. `CLEAN_STUCK` 합이 main보다 많지 않다.
- 적기만 하는 값: 바퀴를 끝낸 판 수, `lap_s` 평균, `covered_planned` 평균, `CLEAN_KEEP_LINE` · `CLEAN_HOLD` · `CLEAN_DEADLOCK` 수, 집으로 간 까닭.

### H-B 규칙 1 (회귀 판)
- 조건: `default`, `d2_default`. seed 1~20. 칸 main · box(`--set clean_box_skip=true`).
- 판정(배치마다, box 대 main): `violations_cleaner` 합, `stalled_at` 판 수, 900 s 판 수, `CLEAN_STUCK` 합이 각각 main보다 많지 않다. 주문을 다 끝낸 판 수가 main보다 적지 않다. `covered_planned` 평균이 main − 0.02 안이다. `CLEAN_LINE_UNCLEANED` 수는 적기만 한다(상자가 없으니 0이 기대값이다. 0이 아니면 까닭을 적는다).

### 일찍 멈춤
- 판 도구가 예외로 끝난 판이 같은 까닭으로 두 번 나오면 그 칸을 멈추고 기록한다(실행 스크립트 `run_headless.sh`는 판 도구가 한 칸을 한 프로세스로 돌려서 첫 예외에서 멈춘다. 기준보다 이르다).
- H-A keep에서 KA1이 seed 1~10만으로 이미 깨지면 나머지 seed를 돌리지 않고 불합격으로 적는다.

## 2. Gazebo 판 (학원 Gazebo가 비면 오늘, 아니면 목요일 낮)

- 공통: 학원 PC 네이티브, 도메인 61, `simenv.sh 61` · `precheck.sh 61`(rc ≠ 0이면 멈춤), Gazebo는 `flock /home/ane/ros2camp/academy_1207_pm/gz.lock` 안에서 한 번에 하나. 판마다 `free -m`(available < 3000 MB면 기다림), nvidia-smi 한 줄, RTF를 적는다. RTF < 0.9인 판은 무효로 적고 같은 이름으로 다시 돈다(이름마다 두 번까지, 무효는 "같은 실패"로 세지 않는다). Gazebo 판은 Nav2가 들어가므로 실시간(RTF 약 1)으로 돈다.
- 빌드: `/home/ane/ros2camp/academy_1207_pm/ws_simplify`(이 커밋).
- 판 도구: `results/2026-12-09/cleaner_simplify_gz/scripts/`(G9 · G9b 장면과 판정 도구를 옮긴 것. G9 · G9b 브랜치의 관제 · 로봇 코드는 쓰지 않는다). 판 도구가 이 문서의 항목과 다르게 판정하면 이 문서가 기준이다.
- 원자료: `/home/ane/gz_runs/simplify1209/`. 저장소에는 요약만 둔다.
- 파라미터: 모든 칸이 `clean_max_laps: 1`, `clean_edge_every: 0`.

### G-B 상자 장면 5판 (작은 고침)
- **왜 이 단계:** 상자 앞에서 서는 자리, 후진, 돌기는 Nav2 · costmap · 몸 접촉 문제라 헤드리스로 볼 수 없다. 짧은 장면 하나만 돈다.
- 장면: G9 V3 장면. 상자 0.08 × 0.08 × 0.25 m를 줄 위 (1.413, 0.638)에 G9와 같은 계기로 놓고 치우지 않는다. 칸 `box`(`clean_box_skip: true`, 나머지 새 키는 기본). 5판(`box_1`~`box_5`).
- 판마다 판정(모두 맞아야 그 판 합격):
  - B0 유효: RTF ≥ 0.9, 상자 자세 기록이 놓은 자리와 0.01 m 안. 아니면 무효.
  - B1 접촉 0: 청소 로봇 발자국(`fleet_core.coverage.FOOTPRINT`, 참 자세)과 상자 사이 최소 몸 틈 > 0 mm.
  - B2 갇힘 0: `CLEAN_STUCK` 0개.
  - B3 남은 줄 끝까지: 바퀴 1의 `CLEAN_LAP_DONE`이 시뮬 900 s 안에 있다. `CLEAN_LINE_UNCLEANED`로 알린 줄을 같은 바퀴에 다시 보내지 않았다.
- G-B 합격 = 유효 5판이 모두 합격. 적기만 하는 값: 못 닦은 줄 수, `CLEAN_BOX_BACKUP` 수, 상자를 만났는지, 덮음(관제 · 참), 바퀴 시간, 최소 몸 틈 mm.
- 일찍 멈춤: 같은 항목(B1 · B2 · B3)이 두 판에서 깨지면 남은 판을 돌리지 않고 불합격으로 적는다.

### G-N 좁은 곳(청소 · 운반 만남) 10판 + main 참고 2판 (결정 판)
- **왜 이 단계:** 좁은 통로에서 두 로봇의 몸이 얼마나 가까워지는지, 운반 로봇이 제자리에서 돌며 닿는지는 Nav2와 몸 모양 문제라 헤드리스로 볼 수 없다(12-07 G9b 접촉이 이 꼴이다).
- 장면: G9b `fleet8`(`sim/fleet_gz_sim/scenarios/gz_v7.yaml`, 운반 pode1 · pode2 + 청소 pode3, 주문 8건)과 `p3park`(pode1이 P-3, pode2가 P-2에 계속 서 있고 주문 0건).
- 칸: `keep`(`clean_keep_line: true`) fleet8 5판 + p3park 5판 = 10판. `main`(새 키 모두 끔) fleet8 2판은 출고 기준값을 같은 빌드에서 재려고 더 돈다(회귀 1~3판 범위). 순서: fleet8 main_1, keep_1~3, main_2, keep_4~5, 이어서 p3park keep_1~5.
- 판정(장면마다, 모두 맞아야 합격):
  - N1 접촉 0: keep 판들의 로봇 사이 접촉 합 0.
  - N2 교착 0: keep 판들의 `CLEAN_DEADLOCK` 합 0이고, 모든 keep 판이 900 s 안에 청소 바퀴와 주문을 끝냈다.
  - N3 출고 ≥ main: fleet8에서 keep 판 출고 평균 ≥ main 판 출고 평균. p3park은 주문이 없어 해당 없음.
- G-N 합격 = 두 장면 모두 합격. 적기만 하는 값: 로봇 사이 최소 몸 틈 mm, `CLEAN_HOME` · `CLEAN_KEEP_LINE` · `CLEAN_HOLD` 수, 덮음, 바퀴 시간.
- 일찍 멈춤: 같은 항목(N1 · N2)이 두 keep 판에서 깨지면 그 장면의 남은 keep 판을 돌리지 않고 불합격으로 적는다.

## 3. 결과를 적을 곳

- 헤드리스: `results/2026-12-09/cleaner_simplify/README.md`와 같은 폴더의 json · md.
- Gazebo: `results/2026-12-09/cleaner_simplify_gz/README.md`.
- 각 README: 판정과 기준 커밋, 판 조건, 결과 표, 실패 판 하나씩, [확정]/[추측], 못 한 것.

## 바꾼 기록

- 12-09 판 전, Codex 검토 반영(헤드리스 결과는 하나도 보지 않았다. 고치기 전 코드로 돌던 main 칸은 도중에 멈추고 버렸다). 판정 항목과 숫자는 그대로다.
  - 코드: 상자 후진 중 만남이 후진을 끊지 않음, 상자 후진 BLOCKED를 `CLEAN_STUCK`으로 셈, 이어 갈 줄에 집으로 피하는 다리와 같은 겹침 검사를 더함, 이어 가는 중 다른 운반 로봇과 만나면 다시 봄.
  - 0절 동작 설명: 상자 몸 틈 밖으로 짜는 길의 범위(줄 · 가장자리 선 자체는 그대로, 집으로 가는 길은 대안이 없으면 main과 같음)와 위 코드 고침을 실제 동작에 맞게 적었다.
  - 헤드리스 판정 도구: 배치(v7 · d2)와 seed(keep 1~40, box 1~20)가 하나라도 빠지면 입력 오류로 끝낸다. H-A 일찍 멈춤(seed 1~10 KA1)을 실행 스크립트에 넣었다.
