# 청소 로봇 줄 앞 기다림 두 스위치 확인 (12-14)

- 까닭: 12-14 실물 판에서 청소 로봇이 운반 로봇이 쥔 지점 때문에 3단계 55 s, 5단계 판 1 54 s, 판 2 122 s를 서 있었다
  (`results/2026-12-14/real_s5/README.md`, `clean_waits.txt`). 사용자 12-14 17시 결정: ① · ② 모두 고친다.
- 바꾼 것(기본 끔): `pc/fleet_core/fleet_core/traffic/zone/cleaning.py` `_clean_line` · `_clean_ahead` · `_parked_blocker` · `_clean_skip`,
  파라미터 `clean_wait_near_m`(0 = 끔), `clean_skip_parked`(false).
  - ① `clean_wait_near_m`: 다음 줄을 막는 지점을 쥔 운반 로봇이 그 지점에서 이 거리보다 멀면, 서지 않고 뒤의 빈 줄 하나를 먼저 보낸다
    (`CLEAN_LINE_AHEAD`). 막힌 줄은 맨 앞에 남는다. 빈 줄이 없으면 전처럼 기다린다. 가까우면(이 거리 안) 전처럼 기다린다.
  - ② `clean_skip_parked`: 줄을 막는 운반 로봇이 주문 없이 주차해 있으면(PARKED, 주차 칸 위, 경로 · goal · 배차 · 호출 없음)
    기다리지 않고 이 바퀴에서 그 줄을 바로 넘긴다(`CLEAN_LINE_SKIPPED ... at once`). 다음 바퀴가 있으면 그 줄부터 다시 본다.
  - 겹침 검사(누가 쥔 지점, 옆에 선 로봇, base, 띠)는 그대로다. 안전 검사를 풀지 않는다.
  - 가장자리 다리와 집 다리는 바꾸지 않았다.

## 판 전 기준 (이 커밋에서 정하고, 결과를 본 뒤 바꾸지 않는다)

단계: 관제 판단만 바꾸므로 단위 시험 → 기록 재생 → 헤드리스(`docs/시험_단계_안내.md` 1 · 2절). Gazebo는 쓰지 않는다
(Nav2 · 몸 접촉이 바뀌는 고침이 아니다). 실물은 로봇이 비고 충전된 뒤 사용자 말로 따로 정한다.

1. 단위 시험: `test/test_zone_clean_wait_holder.py` 전부 통과, fleet_core 전체 시험에서 새 실패 0.
2. 기록 재생(`replay_switch.py`, 기록 `~/iponic_runs/transport_cleaner/`):
   - 스위치 끔: `fleet_1214_s5_rpp2.jsonl` · `fleet_1214_s5_a3g.jsonl` · `fleet_1214_s3.jsonl` 모두 "기록과 같다"(tools/replay.py와 같은 비교).
   - `clean_wait_near_m=0.5`, 판 1(`rpp2`): 처음 달라지는 판단이 16:03:42 무렵 청소 로봇의 줄 9 기다림 자리이고, `CLEAN_LINE_AHEAD`가 나온다.
   - `clean_skip_parked=true`, 판 2(`a3g`): 처음 달라지는 판단이 16:13:09 ~ 16:13:21 사이이고, 줄 15가 `CLEAN_LINE_SKIPPED ... (pode1 is parked)`로 넘어간다.
3. 헤드리스(`tools/cleaner_defer_sweep.py`, v7, 운반 pode1 P-2 · pode2 P-3 + 청소 pode3 P-1, seed 1 ~ 5, 작은 고침이라 칸마다 5판):
   - A = `-c no_cleaner default --set clean_route_legs=true`(실물 판과 같은 집 다리), B = A + `clean_wait_near_m=0.5` + `clean_skip_parked=true`.
   - B가 모두 맞아야 통과:
     1. 주문 못 끝낸 판 0, 첫 바퀴 못 끝낸 판 0, 멈춘 판 0.
     2. 위반(`violations`, `violations_cleaner`) 0. 로봇 사이 최소 거리는 A보다 0.02 m 넘게 작지 않다.
     3. `CLEAN_STUCK` 합이 A보다 많지 않다.
     4. 첫 바퀴 평균 시간이 A보다 짧다.
     5. 운반 지연 평균(같은 seed 청소 없음 판 대비)이 A보다 5 s 넘게 길지 않다.
     6. 덮은 비율(받은 위치) 평균이 A보다 0.02 넘게 낮지 않다.
   - 기록만: `CLEAN_LINE_WAIT` · `CLEAN_LINE_AHEAD` · `CLEAN_LINE_SKIPPED` 수, 미룸 수, 끝낸 줄 수.
   - 멈춤 규칙: B의 앞 3판이 같은 기준으로 모두 떨어지면 멈추고 기록한다. 같은 실패가 두 번이면 그 항목은 멈추고 기록한다.

## 결과 (12-14 17시, 판 전 기준대로 매김)

1. 단위 시험: `test_zone_clean_wait_holder.py` 21개 통과(Codex 지적으로 "먼저 보낸 줄도 같은 겹침 검사를 거치고 그 지점을 쥔다" 시험을 더함).
   fleet_core 전체 시험(`184d67bd2` 코드): 2,522 통과, 5 xfailed(예상된 실패 5개 그대로), 새 실패 0. **통과**.
2. 기록 재생(`replay_result.txt`):
   - 스위치 끔: 판 1 `rpp2` · 판 2 `a3g`는 "기록과 같다". 3단계 `s3`는 6209번째 줄(13:01:51, 청소 로봇 `CLEAN_STUCK` "cannot go home")에서 달라져 **기준 미달**이다.
     이번 고침 전 코드(`c6c2f642`, `tools/replay.py`)로 재생해도 같은 줄에서 달라지므로, 이 차이는 두 스위치가 아니라 그 전 커밋에서 생겼다.
     그 경고는 집 다리 고침(`31da241d` ~ `cdc4fcb0`)에서 일부러 더한 것이다("집 다리가 clean_stuck_s 넘게 안 나가면 피난이 아니어도 `CLEAN_STUCK`", 스위치와 무관).
     판 전 기준에 이 예상된 차이를 빼 두지 않은 것은 기준을 쓸 때의 실수다. 판정은 바꾸지 않고 미달로 둔다.
   - ① `clean_wait_near_m=0.5`, 판 1: "기록과 같다"라서 **기준 미달**이다(16:03:42에 `CLEAN_LINE_AHEAD`가 나오지 않음).
     재생 중 그 순간의 줄별 까닭: 16:03:42에는 남은 줄 9 ~ 13이 모두 pode3가 쥔 Q2 · E-3에 막혀 먼저 보낼 빈 줄이 없었다.
     16:04:03에는 줄 12 · 13이 비었지만, 줄 10을 막은 pode3가 Q1에서 0.09 m(W 도킹 중)라 "가까운 주인"으로 보고 기다렸다.
     그래서 ①은 오늘 실물 판 1의 기다림을 줄이지 못했을 것이다.
   - ② `clean_skip_parked=true`, 판 2: 16:13:09에 처음 달라지고 줄 15가 `CLEAN_LINE_SKIPPED line 15 gives up this lap at once: E-3 is held by pode1 (pode1 is parked)`로 넘어간다. **통과**.
3. 헤드리스 5판(`sweep_A.md` · `sweep_B.md`, json 같은 이름):

| 기준 | A(스위치 끔) | B(두 스위치 켬) | 판정 |
|---|---|---|---|
| 1 못 끝낸 주문 · 바퀴, 멈춘 판 | 0 · 0 · 없음 | 0 · 0 · 없음 | 통과 |
| 2 위반 · 최소 거리(m) | 0(0) · 0.200 | 0(0) · 0.168 | **미달**(0.032 m 작음) |
| 3 `CLEAN_STUCK` | 0 | 0 | 통과 |
| 4 첫 바퀴 평균(s) | 347.1 | 236.5 | 통과 |
| 5 운반 지연 평균(s) | 4.0 | 4.8 | 통과 |
| 6 덮은 비율 평균 | 0.919 | 0.947 | 통과 |

   - 기록만: 미룸 A 1 ~ 10 → B 1 ~ 3, 그중 '남이 쥔 지점' 28 → 7, `CLEAN_LINE_WAIT` 59 → 28.
   - B seed 4의 0.168 m(`min_gap_trace.py 4 ...`): 153.9 s에 청소 로봇이 줄 옆으로 붙어 비키는 중(`CLEAN_YIELD tucks in for pode2 at (1.186, 0.258)`)이었고
     pode2가 (1.19, 0.09)로 지나갔다. 그 앞 12 s에 `CLEAN_LINE_AHEAD` · 바로 넘김 사건은 없다.
   - 판정 뒤에 더 돌린 seed 6 ~ 15(판정에 쓰지 않는다, `extra_A.*` · `extra_B.*`): A도 10판 중 4판이 0.17 m 아래(최소 0.164 m), B는 2판(최소 0.164 m)이다.
     첫 바퀴 평균 A 299.0 s → B 245.7 s, 지연 4.7 → 5.0 s, 덮은 비율 0.957 → 0.963, 위반 · STUCK 0.
4. 판정: 기준 1 · 3-1 · 3-3 ~ 3-6은 통과, 기준 2(재생 ① · 3단계 재생)와 3-2(최소 거리)가 미달이다. 두 스위치는 기본 끔 그대로 두고 병합하지 않는다. 사용자가 정한다.
   - Codex 지적 중 고치지 않은 것: 공유 구역 밖을 지나는 줄(R1)은 기다려도 못 가므로 전처럼 바로 미룬다. 고장 중인 주차 로봇은 복구로 움직일 수 있어 ②를 걸지 않는다(설명만 더함).

## 판 뒤 더 돌린 칸: ②만 켬 (`sweep_C.*`, 판정 뒤, 같은 기준으로 기록)

- C = A + `clean_skip_parked=true`. 기준 3-1 ~ 3-6을 모두 채운다: 못 끝낸 주문 · 바퀴 0, 위반 0, 최소 거리 0.200 m(A와 seed마다 같음), STUCK 0,
  첫 바퀴 평균 347.1 → 243.4 s, 지연 평균 4.0 s(같음), 덮은 비율 0.919 → 0.920. 미룸 중 '남이 쥔 지점' 28 → 10, `CLEAN_LINE_WAIT` 59 → 33.
- 그래서 B의 최소 거리 미달은 ①에서 왔다. 판 뒤 칸이라 B의 판정은 바꾸지 않는다.

## 판 뒤 기록: 7단계 실물 기록에 ①을 켜고 재생 (12-14 19시, 판정 아님)

- `replay_switch.py fleet_1214_s7_a3g.jsonl clean_wait_near_m=0.5`: 17:23:58에 처음 달라진다.
  기록은 `CLEAN_LINE_WAIT line 14: Q2 is held by pode1`(그 뒤 20.9 s 섬)이고, ①을 켜면 `CLEAN_LINE_AHEAD line 15 before line 14: Q2 is held by pode1, pode1 1.27 m from Q2`로 줄 15를 먼저 보낸다.
- 그 뒤는 기록된 로봇 움직임이 새 명령을 따르지 않으므로 재생으로 알 수 없다.
- 그래서 5단계 판 1에서는 판단을 바꾸지 못했지만, 7단계 판에서는 한 번 바꿨을 것이다. 헤드리스 최소 거리 미달(위 3절)은 그대로다.

## 다시 판: ① · ② 둘 다 켬 대 끔, 헤드리스 seed 10개씩 (12-14 19시, 판 전 기준)

사용자 결정(19시): "① · ② 둘 다 켜는 방향, 먼저 헤드리스 다시 판, 그다음 실물 한 판".

- 칸: A = `-c no_cleaner default --set clean_route_legs=true`(끔), B = A + `clean_wait_near_m=0.5` + `clean_skip_parked=true`(둘 다 켬). 둘 다 seed 16 ~ 25(오늘 쓰지 않은 seed), `--jobs 4`.
  결과 파일 `rerun_A.*` · `rerun_B.*`. 덧씌운 코드는 이 가지 `d2c7a43f`와 같은 fleet_core.
- B가 모두 채워야 통과(앞 판과 같은 1 · 3 ~ 6, 2만 바꿈):
  1. 못 끝낸 주문 0, 못 끝낸 바퀴 0, 멈춘 판 0.
  2. 위반 0 · 청소 위반 0, 그리고 **B의 최소 거리(10판 중 최솟값)가 A의 최소 거리(10판 중 최솟값)보다 작지 않다**(앞 판의 "A보다 0.02 m 넘게 작지 않다"보다 엄격하다).
  3. `CLEAN_STUCK` 합 ≤ A.
  4. 첫 바퀴 평균이 A보다 짧다.
  5. 운반 지연 평균이 A보다 5 s 넘게 길지 않다.
  6. 덮은 비율(받은 위치) 평균이 A보다 0.02 넘게 작지 않다.
- 기록만: `CLEAN_LINE_WAIT` · `CLEAN_LINE_AHEAD` · `CLEAN_LINE_SKIPPED` 수, 미룸, 끝낸 줄, 0.17 m 아래로 내려간 판 수.
- 같은 실패 두 번이면 그 항목은 멈추고 기록한다. 통과하면 실물 한 판(둘 다 켬, 청소를 주문보다 늦게 시작)으로 간다. 미달이면 실물로 가지 않고 보고한다.
- 왜 헤드리스인가: ① · ②는 관제 판단만 바꾼다. Gazebo는 이 판단에 더할 것이 없다.
