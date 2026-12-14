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
