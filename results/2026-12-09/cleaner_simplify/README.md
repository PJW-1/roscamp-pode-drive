# 청소 로봇 규칙 줄이기: 헤드리스 판 결과 (2026-12-09, 학원 낮)

- 기준: `docs/cleaner_simplify_criteria_2026-12-09.md` 1절. 판 전에 커밋했다(`6f88a597`). 판 전 검토 반영 두 번(`8b452a9c`, `70e3ffb3`)은 같은 문서의 "바꾼 기록"에 남겼고, 판정 항목과 숫자는 바꾸지 않았다.
- 판 코드: `70e3ffb3`(브랜치 `feat/cleaner-simplify-2026-12-09`, 바탕 개인 main `184ce411`). 실행: `bash results/2026-12-09/cleaner_simplify/scripts/run_headless.sh 4`, 13:21~13:27, 기록은 `run.log`.
- 도구: `tools/cleaner_defer_sweep.py`(조건 `default` = v7, `d2_default` = d2, 운반 pode1 · pode2 + 청소 pode3, 상한 900 s, 관제 사건이 90 s 없으면 서로 막힘). 판정: `scripts/headless_judge.py`.

## 판정

| 판 | 판정 | 한 줄 |
|---|---|---|
| H-A 규칙 2(`clean_keep_line`) | **불합격(일찍 멈춤)** | keep seed 1~10에서 v7 KA1 최소 거리가 깨졌다: keep 0.1514 m < main 0.1649 − 0.01 = 0.1549 m. 기준대로 seed 11~40은 돌리지 않았다. d2는 KA1 통과 |
| H-B 규칙 1(`clean_box_skip`) | **합격** | v7 · d2 각 seed 1~20, 모든 값이 main과 같다(헤드리스 세계에 상자가 없어 규칙이 한 번도 걸리지 않음. 기대값대로 `CLEAN_LINE_UNCLEANED` 0) |

## H-A 결과 (keep seed 1~10 대 main 같은 seed)

| 사실 | v7 main | v7 keep | d2 main | d2 keep |
|---|---|---|---|---|
| `violations_cleaner` 합 | 0 | 0 | 0 | 0 |
| 최소 거리(중심, m) | 0.1649 | **0.1514** | 0.1631 | 0.1575 |
| 서로 막힘 · 900 s 판 | 0 · 0 | 0 · 0 | 0 · 0 | 0 · 0 |
| 주문 끝낸 판 | 10 | 10 | 10 | 10 |
| `CLEAN_HOME` 합 | 18 | 1 | 11 | 0 |
| `CLEAN_STUCK` 합 | 2 | 0 | 6 | 0 |
| `CLEAN_KEEP_LINE` 합 | 0 | **0** | 0 | **0** |
| `CLEAN_HOLD` 합 | 0 | 21 | 0 | 14 |
| `CLEAN_DEADLOCK` 합 | 0 | 1 | 0 | 0 |
| 바퀴 시간 평균(s) | 306.9 | 286.7 | 459.9 | 379.6 |
| 덮음 평균 | 0.875 | 0.896 | 0.843 | 0.861 |

전체 표: `judge_keep_early.md`, 원자료 `main.json` · `keep_a.json`.

### 실패 판: v7 seed 3 (keep 0.1514 m, main 0.2198 m)

다시 돌린 기록: `replay_v7_s3_keep.txt`, `replay_v7_s3_main.txt`(`scripts/replay_closest.py`, 판 기록과 같은 값이 나온다).

- [확정] 45.8 s부터 청소 로봇은 줄 위가 아니라 줄 2를 기다리며 서 있었다(`CLEAN_LINE_WAIT line 2: O_IN is held by pode2`).
- [확정] 51.2 s에 pode1이 `OUT_DOCK+HALL to Q2`를 받아 청소 로봇 자리 옆을 지나는 길로 나섰다. 비킬 자리가 없었고, 줄 위가 아니라서 이을 줄도 없었다. 그래서 `CLEAN_HOLD holds for pode1: stands in pode1's way (no place out of its way; not on a line)`로 그 자리에 섰다.
- [확정] 58.9 s에 pode1이 0.151 m(중심 거리)까지 붙어 지나갔다. 청소 로봇은 `clean_retry_s` 뒤인 61.2 s에야 다시 비켰다.
- [확정] main은 같은 꼴에서 집으로 가거나(`CLEAN_HOME ... no place out of its way`) 비켰고, 가장 가까운 거리는 0.2198 m였다.
- [확정] keep 20판(v7 · d2 각 10) 모두 `CLEAN_KEEP_LINE`이 0번이었다. 만남은 대부분 청소 로봇이 줄 사이에 서 있을 때 일어났다. 그래서 규칙 2는 "줄을 이어 가서 띠를 벗어남"이 아니라 "운반 로봇 길 위에 서 있음"으로만 동작했다.
- [추측] 운반 로봇이 구역 예약으로 기다리려면, 서 있는 청소 로봇이 운반 로봇 길의 지점을 쥐고 있어야 한다. 이 판에서는 청소 로봇이 선 자리 근처에 운반 로봇 길의 지점이 없어서 예약이 운반 로봇을 막지 못했다.

## H-B 결과 (box seed 1~20 대 main)

| 사실 | v7 main | v7 box | d2 main | d2 box |
|---|---|---|---|---|
| 위반 · 서로 막힘 · 900 s | 0 · 0 · 0 | 0 · 0 · 0 | 0 · 0 · 0 | 0 · 0 · 0 |
| `CLEAN_STUCK` 합 | 3 | 3 | 12 | 12 |
| 주문 끝낸 판 | 20 | 20 | 20 | 20 |
| 덮음 평균 | 0.8662 | 0.8662 | 0.8556 | 0.8556 |
| `CLEAN_LINE_UNCLEANED` · `CLEAN_BOX_BACKUP` | 0 · 0 | 0 · 0 | 0 · 0 | 0 · 0 |

전체 표: `judge_box.md`, 원자료 `box.json`.

## 못 한 것과 다음

- H-A keep seed 11~40: 일찍 멈춤으로 돌리지 않았다.
- Gazebo G-N(규칙 2, 좁은 곳 10판): 더 싼 단계(헤드리스 H-A)가 불합격이라 돌리지 않는다(`docs/시험_단계_안내.md`). 규칙 2를 고친 뒤 헤드리스부터 다시 돈다.
- Gazebo G-B(규칙 1, 상자 5판): 학원 Gazebo가 비면 돈다. 오늘 비지 않으면 목요일 낮에 돈다. 결과는 `results/2026-12-09/cleaner_simplify_gz/README.md`.
- 규칙 2를 고치려면 정할 것이 있다: 줄 사이에 서 있고 비킬 자리도 없을 때 무엇을 할지. (가) main처럼 집으로 간다(사용자 지시 "집으로 가지 않는다"와 어긋남), (나) 운반 로봇 길에서 가장 가까운 지점을 쥐어 운반 로봇을 구역 예약으로 세운다(지시의 "운반 로봇은 구역 예약으로 기다린다"에 가까움), (다) 지금처럼 선다(이번 판에서 불합격).

## 규칙 2를 (나)로 고친 뒤 다시 돈 판 (12-09 오후)

기준(1절)과 숫자는 그대로다. 바꾼 기록은 기준 문서 끝에 판 전에 적었다. 판은 일꾼 2개(MPPI Gazebo와 함께 쓰므로), 세 번째 판은 heavy lock 안에서 돌았다.

| 판 | 코드 | 결과 폴더 | H-A | 한 줄 |
|---|---|---|---|---|
| 둘째 | d2a4a66e | `../cleaner_simplify_r2/` | **불합격** | KA1~KA3 통과, KA4 깨짐(집으로 d2 40 vs 40, v7 50 vs 50). 시험 칸이 판마다 main과 같고 `CLEAN_HOLD` 0: 만남 때 운반 로봇이 이미 청소 로봇 곁 구간을 받아 쥘 지점이 없었다("already holds the way past it") |
| 셋째 | 8991f8eb | `../cleaner_simplify_r3/` | **불합격(일찍 멈춤)** | 운반 로봇이 구간을 받기 직전에 지점을 먼저 쥐게 한 한 번 고침 뒤. v7 seed 1~10 KA1 위반 1(main 0, seed 7 `I8_NODE pode3`). `CLEAN_HOLD` d2 14 · v7 4가 걸렸지만 집으로는 d2 14(main 11) · v7 18(main 18)로 줄지 않았고 v7 `CLEAN_DEADLOCK` 1 |

H-B(규칙 1)는 두 판 모두 다시 합격(main과 같음).

결론: 사용자 지시("두 번째도 불합격이면 규칙 2는 접고 main 동작 유지")대로 규칙 2를 접었다. `clean_keep_line` 기본 끔이라 기본 동작은 main과 같다. Gazebo G-N은 돌리지 않는다.

셋째 판 KA1 위반의 자리(v7 seed 7을 heavy lock 안에서 다시 돌려 사건으로 확인): 52.2 s에 청소 로봇이 자기 4번 줄 다리도 쥐고 있던 O_OUT을 미리 쥐어 pode1을 O에 세웠다. 53.1 s에 만남이 나 쥘 지점이 없어 집으로 가면서, 지점을 놓는 처리(`_clean_hold_drop`)가 goal이 이미 거둬진 뒤라 O_OUT을 바로 놓았다. 53.2 s에 pode1이 그 구간을 받았고, 청소 로봇은 pode1이 쥔 지점 위에 서 있었다(`I8_NODE pode3`). 규칙 2를 접었으므로 고치지 않는다.

멈춘 판: 검토 지적으로 코드를 고치느라 둘째 판 전에 두 번(15:13, 15:21) main 칸 도중에 멈췄다. 그 판의 결과는 쓰지 않았다.
