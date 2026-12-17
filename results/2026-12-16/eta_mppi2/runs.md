# D8 MPPI ETA 값 다시 재기: 더한 판과 자르는 규칙 (분석 전에 커밋, 2026-12-16)

- 도구 · 기준: `results/2026-12-14/eta_mppi/`의 `eta_mppi.py`와 `criteria.md`를 **바꾸지 않고** 그대로 쓴다. 판정은 `criteria.md` 3절이다.
- 단계: 로그 재생(실물 관제 기록). 재려는 것이 실물 A3g 주행이 쓴 시간이라 기록 재생이 가장 싼 단계다.
- 판마다 그 판을 돌린 관제 커밋의 `pc/fleet_core` · `tools/replay.py`로 재생한다. "same as recorded"가 아니면 그 판은 뺀다.

## 1. 판

| 판 | 기록 | 관제 커밋 | 커밋을 확인한 곳 | 운반 | 쓰나 |
|---|---|---|---|---|---|
| s3 · s5_a3g · s7_a3g | `2026-12-14/eta_mppi/inputs/` | 39ef22a21 · 470f1d030 · d2c7a43f3 | 12-14 criteria | pode1 · pode3 | 씀(12-14와 같음) |
| s8 | `2026-12-14/real_s8_integrated/fleet/fleet_1214_s8_run1.jsonl` | cc2f23fdd | README "판 구성"(fleet_core를 이 커밋으로 덧씌움) | pode3 | 씀 |
| s3drive | `origin/feat/cpu-lean-2026-12-15`의 `perf_step3/robot/try2_drive/` | af59d561a | `run_1215_s3drive.log` | pode3 | **안 씀**: 움직임 0, 조각 0 |
| s3drive2 | 같은 가지 1de0838f2의 `perf_step3/robot/void_drive2/` (사본 `inputs/s3drive2/`) | 509f8603e | `run_1215_s3drive2.log` | pode3 | 씀. 무효 까닭은 출고대 마커 찾기와 사용자가 멈춘 것이라 ETA 조각과 상관없다 |
| na3 · na4 | `2026-12-16/real_1216/fleet/` (자른 사본 `inputs/cut/`) | 8fa6877a0 · 0bb503055 | `commit_1216_<판>.txt` | pode3 | 접촉 앞만 씀. 무효 까닭은 급행(고정 경로)에서 진열대에 걸린 것이다 |
| na5 | 같음 | 9d27ed3b3 | 같음 | pode3 | 접촉 앞만 씀. 멈춘 까닭은 WORK 도킹 뒤 벽에 걸린 것이다 |
| na6 | 같음 | 1cf2cd13d | 같음 | pode1 | 접촉 앞만 씀 |

`perf_step3` 폴더가 이 가지에는 서 있기 기록만 있다. 12-15 주행 기록은 `feat/cpu-lean-2026-12-15`에만 있어 거기서 가져왔다.

## 2. 자르는 때 (접촉 · 정지 뒤 조각 빼기)

`cut_record.py`가 입력 시각이 자르는 때를 넘는 첫 줄부터 버린다. 자른 때 달리던 조각은 끝 사건이 없어 저절로 빠진다.

| 판 | 자르는 때(KST) | 까닭 |
|---|---|---|
| s8 | 자르지 않음 | 접촉 보고 없음. 사용자가 장애물을 옮긴 20:23 뒤의 nav_goal 조각은 하나도 끝나지 않았다(끝 사건 없음) |
| s3drive2 | 자르지 않음 | 마지막 nav_goal 조각이 18:38:51에 끝났고 정지는 18:40:07이다 |
| na3 | 16:34:44 | pode3 접촉(README) |
| na4 | 16:48:57 | pode3 접촉(README) |
| na5 | 17:56:55 | pode3이 벽에 걸린 둘째 WORK 도킹의 시작 |
| na6 | 18:37:07 | 청소 로봇 pode2의 접촉(라이다 추정 시각). 닿은 것은 운반 로봇이 아니지만 지시대로 그 뒤를 모두 뺀다 |

- na5에서 청소 로봇이 부딪혔다는 사용자 말은 시각을 모른다. 운반 로봇 조각만 쓰므로 자르지 않고 여기에 적는다.

## 3. 판 조건 차이 (값에 섞임)

- 12-15부터 A3g의 회전 → MPPI 넘김 각이 0.2 → 0.4 rad로 바뀌었고 CPU 줄이기 스위치가 켜졌다.
- na 판의 운반 로봇은 `AISLE_FIRST=0 KEEP_TIMED=1 PLAN_FAIL_RETRY=1`, na5 · na6은 `RPP_CENTER=1`도 켰다(고정 경로에만 닿음).
- 그래서 판마다 값을 함께 적는다. 판을 이 까닭으로 빼지는 않는다.

## 4. 참고 계산 (판정에 안 씀)

na6을 자르지 않은 기록으로도 한 번 돌려 조각 수와 판정이 달라지는지만 적는다.
