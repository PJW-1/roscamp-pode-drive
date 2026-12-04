# 청소 로봇 정적 장애물 v2: 관제 행동 (Jira TT-75, 2026-12-05)

12-03 설계(`docs/design_cleaner_static_obstacle_2026-12-03.md`)의 3.1 · 3.2절 관제 행동을 계획 세션 지시대로 바꾼다. 감지 · 감속 · 정지 · BLOCKED 보고(로봇 쪽, 같은 문서 2절 · 3.3절 · 4.1절)는 바꾸지 않는다. 로봇 쪽 끼임 감지는 다른 트랙이 고친다.

바탕은 `feat/cleaner-static-v2-2026-12-05`(`77f5ffc6`)다. 줄 번호는 이 브랜치의 `pc/fleet_core/fleet_core/traffic/zone/cleaning.py` 기준이다.

## 0. 지시와 범위

- 지시: "앞 짧은 띠에 점 → 섬(관제가 아는 동료 로봇 자리는 뺌) → 몇 초 기다려 사라지면 이어 감 → 그대로면 그 줄 남은 부분 건너뛰고 관제에 알림 · 못 덮은 칸 → 바퀴 끝에 한 번 다시 시도."
- 앞 셋(띠 · 섬 · 사라지면 이어 감)은 로봇(FollowWall static_watch)과 12-03 관제가 이미 한다. 이 문서는 뒤 셋(남은 부분 건너뛰기 · 알림 · 바퀴 끝 한 번 다시 시도)과 동료 로봇 빼기의 관제 몫이다.
- 새 동작은 새 플래그 `clean_obstacle_skip_rest`(기본 끔)로 켠다. `clean_static_obstacle`을 함께 켜야 한다(혼자 켜면 파라미터 검사가 거절한다, `params.py` `__post_init__`). 끄면 12-03 동작(`clean_static_obstacle`만 켬)이나 main 동작(둘 다 끔) 그대로다.

## 1. 12-03 동작과 다른 점

| 항목 | 12-03(`clean_static_obstacle`만) | v2(`clean_obstacle_skip_rest`도 켬) |
|---|---|---|
| 줄 다리가 장애물 앞에서 기다림 | `clean_obstacle_wait_s` | 같다. 새 동작에서 쓸 값으로 5 s를 제안한다(2.2절) |
| 기다림이 지나면 | 그 줄 전체를 미룬다(`CLEAN_LINE_DEFERRED`) | 진행점까지는 덮은 것으로 세고, 진행점부터 줄 끝까지를 "못 덮은 칸"으로 남긴 뒤 다음 줄로 간다. 미루지 않는다 |
| 다시 시도 | 큐가 비면 미룬 줄을 다시 넣는다. 한 바퀴에 `clean_defer_limit`(3)번까지, 넘으면 다음 바퀴 맨 앞으로 넘긴다 | 그 바퀴의 줄(미룬 줄 포함)이 모두 끝나면 남은 부분마다 다시 간다. 장애물로 다시 가는 것은 한 번이고(다시 막히면 그 바퀴에서 포기), 동료 로봇 · 경로 불가 미룸은 기존 한도대로다. 다음 바퀴로 넘기지 않는다 |
| 알림 | `CLEAN_OBSTACLE`: 줄, 점, 기다린 초, 미룬 횟수 | `CLEAN_OBSTACLE`: 줄, 점, 기다린 초, 건너뛴 구간(줄 위 거리와 두 끝 좌표), 못 덮은 칸 수. 다시 시도 시작은 `CLEAN_OBSTACLE_RETRY`, 다시 막히면 `CLEAN_OBSTACLE`에 `retry failed`와 칸 수 |
| 바퀴 끝 요약 | 그대로 | `CLEAN_LAP_DONE` 끝에 `obstacles left N cells uncovered: <부분 이름들>`. 덮은 비율에 덮은 앞부분을 넣는다 |
| 가장자리 다리 | 미루고 물러난다. 한도 3번 | 미루고 물러나는 흐름은 같다. 장애물로 다시 가는 것은 한 번만이고, 다시 막히면 그 바퀴에서 포기한다 |
| 동료 로봇 | 보고 점 둘레 `near_m` 안에 운반 로봇이 있으면 2 s 뒤 미룸 | 같다(시험으로 못 박음) |

## 2. 행동

### 2.1 줄 다리: 남은 부분 건너뛰기

1. 감지 · 정지 · BLOCKED 보고는 로봇이 한다. 관제는 BLOCKED 뒤 `clean_blocked_s`(2 s)를 지나 운반 로봇 탓이 아님을 보면(`_obstacle_wait`) `clean_obstacle_wait_s`까지 기다린다. 그 안에 로봇이 스스로 이어 가면(BLOCKED가 풀리거나 진행점이 `PROGRESS_M` 0.02 m 넘게 나아감) 셈이 끝나고 아무것도 건너뛰지 않는다(12-03과 같음).
2. 기다림이 지나면 goal을 거둔다. 장애물 점을 바퀴 동안 기억하는 것은 12-03과 같다(점을 싣지 않은 보고는 기억하지 않음).
3. 진행점 s: 로봇이 줄 위(줄에서 `arrival_tolerance_m`/2 안)에 서 있으면 줄 시작에서 잰 거리, 줄 밖(줄로 가는 길 위)이면 0이다. 줄이 미뤄지거나 비키기로 거둘 때 진행점부터 다시 넣는 기존 계산(`_clean_requeue`)을 함수 `_line_s`로 떼어 같이 쓴다. 다만 건너뛰기에서는 그 줄 다리를 보낸 뒤 로봇이 줄 시작점에서 `arrival_tolerance_m` 안에 한 번이라도 들어왔을 때만(`job.line_reached`, 다리를 보낼 때 지우고 보고마다 봄) 이 값을 쓰고, 아니면 0으로 본다. 줄 시작점으로 가는 길이 그 줄 축을 따라 지나가다 막히면(예: 다시 시도 줄에 줄 끝 쪽에서 다가가다 섬) 청소하지 않은 앞부분을 덮었다고 세거나 끝 가까이에서 줄을 끝낸 것으로 치지 않게 하려는 것이다(12-05 Codex 검토). `line_reached`는 그 다리가 살아 있을 때(`goal_id`가 있을 때)만 갱신한다. 거둔 뒤 재개 전에 시작점에 들어온 것은 세지 않는다(12-05 Codex 2회차). `_clean_requeue`도 켬이면 줄 다리에서 `line_reached`가 아닐 때 진행점을 0으로 본다(줄 끝 가까이 축 위에서 거둬져 줄 전체를 `done`에 넣지 않게, 12-05 Codex 2회차). 끈 상태와 `clean_static_obstacle`만 켬의 계산은 그대로다.
4. 앞부분(줄 시작 ~ s)은 `job.parts`에 넣어 바퀴 끝 덮은 비율에 넣는다. s가 0이면 넣지 않는다. 비키기 등으로 줄을 거두어 진행점부터로 줄일 때(`_clean_requeue`)도 켬이면 지나온 앞부분을 `job.parts`에 넣는다(줄 다리는 줄 시작점에 닿은 뒤일 때만 진행점이 0보다 크다, 우회 다리는 우회를 시작한 진행점까지). 줄인 줄은 `done`에 들어가도 앞부분이 빠지기 때문이다. 끈 상태의 같은 빠짐은 원래 있던 것이라 그대로 둔다(결과 README 5절).
5. 남은 부분(s ~ 줄 끝)은 `Rest`(이름, 두 끝, 칸 수)로 `job.rests`에 넣는다. 남은 길이가 격자 한 칸(0.025 m)보다 짧으면 그 줄을 끝낸 것으로 본다(`CLEAN_LINE_DONE`, 기존 `_clean_requeue`와 같은 문턱).
6. 장애물 점은 보통 진행점보다 앞이다(로봇이 몸 앞면 약 3 cm 앞에서 선다). 그래도 못 덮은 칸은 장애물 점이 아니라 진행점부터 센다. 진행점과 장애물 사이도 덮이지 않았기 때문이다.
7. 그 줄은 미루지도 포기하지도 않는다(`waiting` · `skipped`에 넣지 않음, `CLEAN_LINE_DEFERRED` · `CLEAN_LINE_SKIPPED` 사건 없음). 다만 줄 시작점에 닿기 전에 막히면 진행점이 0이라 줄 전체가 남은 부분이 되고, 다시 시도도 같은 자리에서 막히면 그 줄은 이 바퀴에 전혀 덮이지 않는다(헤드리스 통로 seed 1 줄 7). 다음 tick에 큐의 다음 줄로 간다. 다음 줄의 길은 12-03처럼 기억한 점에서 `clean_obstacle_reach_m` 밖으로 돌고, 그 둘레를 지나는 줄은 12-03처럼 통째로 미룬다(이 부분은 바꾸지 않았다. 2.4절).

### 2.2 기다림 값

- `clean_obstacle_wait_s`를 그대로 쓴다. 파라미터 기본값(10 s)은 바꾸지 않았다.
- v2를 켤 때 쓸 값으로 **5 s**를 제안한다. 지시가 "몇 초"이고, 사람이 지나가며 잠깐 서는 경우(12-03 설계 3.1절의 10 s 근거)는 남은 부분 다시 시도가 덮는다. 헤드리스 판(4절)과 아래 설정 예는 5 s를 쓴다.

```yaml
clean_static_obstacle: true
clean_obstacle_skip_rest: true
clean_obstacle_wait_s: 5.0
```

### 2.3 바퀴 끝 한 번 다시 시도

- 때: 줄 큐와 미룬 줄이 모두 빈 첫 순간(`_clean_line`). 가장자리 한 바퀴 · 다음 바퀴로 잇기 · 집으로 가기보다 먼저다.
- 하는 일(`_clean_retry_rests`): 남은 부분마다 짧은 줄을 `job.segs` 뒤에 붙이고 큐에 넣는다(지난 바퀴 빈틈 `CLEAN_GAP`을 짧은 줄로 붙이는 것과 같은 꼴). 새 줄 번호 → `Rest`를 `job.retry`에 적는다. 기억한 장애물 점을 지운다(실제로 가서 다시 본다). 사건 `CLEAN_OBSTACLE_RETRY`(INFO).
- 다시 시도 줄이 끝까지 가면 보통 줄처럼 `CLEAN_LINE_DONE`이다.
- 다시 시도 줄이 다시 오래 막히면 같은 남은 부분 건너뛰기를 하되 `job.rests`가 아니라 `job.lost`에 넣고 `retry failed`를 낸다. 그래서 장애물로 다시 가는 것은 바퀴마다 한 번이다.
- 다시 시도 줄도 동료 로봇 · 경로 불가 · goal 실패로 미뤄지면 보통 줄처럼 `clean_defer_limit`(3)번까지 미루고 다시 보낸다(기존 흐름, 바꾸지 않음). 시험 `test_a_retry_line_failing_for_other_reasons_is_sent_up_to_the_deferral_limit`가 실제 보내기 횟수 4(처음 1 + 미룸 3)를 확인한다. 한도를 넘어 포기되면(`CLEAN_LINE_SKIPPED`) 그 줄도 `job.lost`에 넣는다.
- 다음 바퀴로 넘기지 않는다: 포기한 줄을 다음 바퀴 맨 앞에 두는 `_clean_carry_lap`과 그 조건, 피난 뒤 남은 줄 판단에서 다시 시도 줄을 뺀다(`_carried`). 끄면 `job.retry`가 비어 있어 기존과 같다.
- 한 바퀴의 기록(`rests` · `parts` · `retry` · `lost` · `edge_retry` · `edge_rests`)은 바퀴를 시작할 때 비운다(`_rest_reset`).

### 2.4 바꾸지 않은 것과 까닭

- 기억한 점 둘레를 지나는 줄은 12-03처럼 통째로 미룬다(`CLEAN_OBSTACLE` `near obstacle at ...`). 그 줄을 장애물 앞까지만 보내면 더 덮을 수 있지만, 줄을 나누는 새 경우가 생기고 지시에 없다. 미룬 줄은 큐가 빌 때 점 기억을 지우고 실제로 다시 가므로(12-03), 장애물이 그대로면 그때 남은 부분 건너뛰기를 한다.
- 우회(`_clean_detour`)는 켬일 때 쓰지 않는 12-03 결정을 그대로 둔다.

### 2.5 가장자리 다리

- 미룬 뒤 지나온 선을 따라 다리 시작(재연결 점)까지 물러나는 흐름(`_clean_edge_off`)을 그대로 쓴다. 가장자리 다리는 다시 갈 때 처음부터 간다(벽을 따라가는 다리라 중간에서 붙기 어렵다, 기존과 같음). 그래서 "남은 부분만"은 줄 다리에만 쓴다.
- 처음 장애물로 막히면 `_edge_defer`로 미루고(`CLEAN_LINE_DEFERRED edge k`), `job.edge_retry`에 적고, `CLEAN_OBSTACLE`에 지금 자리부터 다리 끝까지의 칸 수와 `retries once when the edge legs are done`을 낸다.
- 가장자리 큐가 비면 미룬 다리를 다시 넣는다(12-03과 같음, 점 기억을 지움).
- 다시 장애물로 막히면 `edge_skipped`에 넣어 그 바퀴에서 포기하고 `retry failed, gives up this lap`과 칸 수를 낸다. 물러나기는 그대로 한다(가장자리 선 위에 서 있으므로).
- 처음 막혔을 때 이미 다른 까닭으로 한도만큼 미뤄져 있었으면 `_edge_defer`가 포기하고, `skipped after N deferrals`와 칸 수를 낸다.
- 처음 막혀 남긴 나머지는 다시 시도를 기다리는 동안 `job.edge_rests`에 둔다. 그 다리가 어떤 까닭으로든(장애물로 다시 막힘, 경로 불가 · 동료 로봇으로 한도를 넘김) 그 바퀴에서 포기되면 `job.lost`에 한 번만 넣는다. 그래서 바퀴 끝 `obstacles left`에서 빠지지 않는다.
- 가장자리는 원래 다음 바퀴로 넘기지 않는다(`_edge_reset`).

### 2.6 동료 로봇 빼기

- 보고 점 둘레 `near_m` 안에 관제가 아는 운반 로봇이 있으면 정적 장애물로 세지 않고 12-03의 운반 로봇 흐름(2 s 뒤 미룸, `CLEAN_OBSTACLE` 없음, 점 기억 없음)을 쓴다(`_obstacle_wait`, 이미 있음). v2에서도 같다는 것을 시험 `test_a_transport_in_the_way_keeps_the_two_second_deferral`(v2 파일)로 못 박았다.
- 로봇이 서는 것(안전)은 로봇 쪽 판단이라 바꾸지 않는다.

## 3. 사건

| 이름 | 등급 | 낼 때 | 예 |
|---|---|---|---|
| `CLEAN_OBSTACLE` | WARN | 줄 남은 부분 건너뛰기 | `line 6: obstacle at (1.37, 0.64) for 5 s, skips the rest (0.25-0.55 m of the line, (1.120, 0.638)-(1.420, 0.638)), 52 cells left, retries once at the end of the lap` |
| `CLEAN_OBSTACLE` | WARN | 다시 시도 줄이 다시 막힘 | `line 14 (retry of line 6): obstacle at (...) for 5 s, retry failed (...), 50 cells left uncovered this lap` |
| `CLEAN_OBSTACLE` | WARN | 가장자리 다리 처음 · 다시 막힘 | `edge 1: obstacle at (...) for 5 s, 40 cells left from (x, y), retries once when the edge legs are done` / `edge 1: ..., retry failed, gives up this lap, 40 cells left uncovered this lap` |
| `CLEAN_OBSTACLE_RETRY` | INFO | 바퀴 끝 다시 시도 시작 | `lap 1: retries 1 parts left by obstacles once: line 6 as line 14` |
| `CLEAN_LAP_DONE` | INFO | 바퀴 끝(켬일 때만 끝에 덧붙임) | `..., at P-1, obstacles left 50 cells uncovered: line 14 (retry of line 6)` |

- 칸: 2.5 cm 바닥 칸(`CleanGrid.floor`, HALL 안 · 진열대 밖) 가운데 그 꺾은선을 청소 폭(0.112 m)으로 쓸 때 드는 칸 수다(`CleanPlan.cells`). 가장자리 다리도 같은 셈이다. 부분 하나의 알림(`CLEAN_OBSTACLE`의 `N cells left`)은 같은 칸을 다른 줄이 덮었는지 빼지 않는다.
- 바퀴 끝 `obstacles left N cells`는 부분 칸의 단순 합이 아니다. 남긴 부분들의 칸 합집합에서 그 바퀴에 덮은 칸(끝낸 줄 + 덮은 앞부분 `parts`)을 뺀 수다(`CleanPlan.left_cells`, 같은 `cov.covered_by`). 줄 간격(0.10 m)이 청소 폭(0.112 m)보다 좁아 부분끼리, 또 옆 줄과 칸이 겹치기 때문이다. 끝낸 가장자리 다리가 덮은 칸은 빼지 않는다(덮은 비율 셈과 같은 집합).
- 끈 상태에서는 어느 사건 글도 바뀌지 않는다(바퀴 끝 덧붙임도 켬일 때만).

## 4. 시험과 헤드리스 결과

결과는 `results/2026-12-05/cleaner_static_v2/README.md`에 둔다.

- 단위 시험: `pc/fleet_core/test/test_zone_clean_static_v2.py` 12개(남은 부분 건너뛰기, 앞부분 덮음 셈, 줄 밖에서 막힘, 점 없는 보고, 기다림 안에 이어 감, 바퀴 끝 다시 시도 성공 · 실패, 미룸 한도로 포기한 다시 시도 줄, 동료 로봇 빼기, 가장자리 다리, `clean_static_obstacle`만 켬). 구현 전에 12개 모두 실패하는 것을 확인했다. `pc/fleet_core` 전체 2028 통과, 7 xfail.
- 12-05 Codex 검토 고침(결과 README 5절): 진행점은 줄 시작점에 닿은 뒤에만 센다, 다시 넣은 줄의 앞부분을 `parts`에 넣는다, 장애물로 미룬 가장자리 나머지를 다른 까닭으로 포기해도 `lost`에 넣는다, 바퀴 끝 남은 칸은 합집합 − 덮은 칸이다. 새 시험 9개(고치기 전 6개 실패), v2 파일 21개.
- 헤드리스: 둘 다 끔은 main `b5b850d8`과 80판 같고, `clean_static_obstacle`만 켬은 바탕 `77f5ffc6`과 12-04 판 45개가 같다(고친 뒤 다시 확인). 켬(기다림 5 s)에서 상자가 남는 판의 덮은 비율은 통로 0.867(12-03 동작과 같음), 넓은 곳 0.800(12-03 0.773)이고 바퀴는 31~40 s 짧다. 고치기 전 통로 0.940은 줄 시작점에 닿지 않은 진행점을 센 값이었다. 치운 판은 상자 없는 판과 같은 0.986이다.
- 한계 [확정]: 진행점이 0인 곳(줄 시작점이나 줄로 가는 길)에서 막히면 줄 전체가 남은 부분이 된다. 점을 싣지 않은 보고는 점을 기억하지 않으므로 옆 줄도 같은 자리에서 다시 막힐 수 있다(헤드리스 넓은 곳 seed 7, 덮은 비율 0.785).
