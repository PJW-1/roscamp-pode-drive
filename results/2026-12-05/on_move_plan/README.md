# on_move_plan: 지금 주문이 아닌 경로가 현재 경로를 덮어쓰던 결함 (12-05)

## 결함 [확정]

`traffic/zone/order_answers.py`의 `on_move_plan(robot, order_id, seq_id, points)`는 점이 2개 이상이면 `order_id`와 `seq_id`를 보지 않고 `m.plan`을 새 경로로 바꿨다(고치기 전 54~60행). 호출 경로는 `manager.py:161` → (`plan_problem`으로 모양만 검사) → `traffic/api.py:51`이다. 모양 검사는 주문 · 조각이 지금 그 로봇의 것인지 보지 않는다.

- 모르는 주문(로봇에 `move_order`가 없거나 `order_id`가 다름) 또는 지난 · 아직 안 보낸 조각(`seq_id`가 `move_order.cuts[:given]`에 없음)의 경로가 오면, 맞게 저장돼 있던 현재 경로가 지워지고 그 경로가 들어갔다.
- 읽는 쪽 `_nav_plan`은 `(plan.order_id, plan.seq) == (mo.id, cut[0])`가 아니면 쓰지 않는다. 그래서 틀린 경로로 띠를 그리지는 않았다. 대신 덮어쓰기 때문에 맞는 경로가 사라져, 다음 맞는 보고가 올 때까지(또는 `clean_plan_max_age_s`까지) 청소 비키기(H4)가 곧은 선 띠로 되돌아갔다. 곧은 선 띠는 12-02 Gazebo에서 청소 로봇을 통로 안으로 보낸 그 띠다.
- 로봇이 주문 없이 서 있을 때(`move_order` 없음)에도 경로가 쌓였다.
- 로그: 버려진 경로에 대한 사건이 없어서 현장에서 보이지 않았다.

기존 시험 `test_a_plan_of_another_order_or_segment_is_not_used`는 틀린 경로만 단독으로 보내 "띠가 곧은 선"인 것만 확인해서 이 덮어쓰기를 잡지 못했다.

## 재현 시험 (고치기 전에 실패)

`pc/fleet_core/test/test_zone_clean_plan.py`에 3개를 더했다. 고치기 전 실행: 7 실패(파라미터 포함).

| 시험 | 내용 |
|---|---|
| `test_a_plan_of_another_order_or_segment_does_not_replace_the_current_one` (5 파라미터) | 맞는 경로를 받은 뒤 모르는 주문 `pode1-899`, 다른 로봇의 주문 `pode2-900`, 지난 조각 `SEQ-1`, 다음 조각 `SEQ+1`, 먼 조각 `SEQ+9`의 경로를 보낸다. `pode1.plan`이 그대로이고 띠도 그대로여야 한다 |
| `test_a_plan_is_not_kept_while_the_robot_has_no_such_order` | `move_order`가 없을 때와, 아직 보내지 않은 조각의 경로는 저장하지 않는다 |
| `test_a_dropped_plan_is_logged_once_per_cause` | 같은 (주문, 조각)의 경로를 5번 버려도 `MOVE_PLAN_STALE` 한 건. 다른 (주문, 조각)이면 새로 한 건. 맞는 경로는 로그가 없다 |

## 고침

- `order_answers.py` `on_move_plan`: 점이 2개 이상일 때 `move_order`가 있고 `order_id == move_order.id`이고 `seq_id`가 보낸 조각(`cuts[:given]`)에 있을 때만 받는다. 아니면 버린다.
- 버릴 때 WARN `MOVE_PLAN_STALE`을 낸다. 같은 (주문, 조각)은 로봇마다 한 번만 낸다(`Robot.plan_dropped`). 맞는 경로를 받으면 기록을 지운다. 그래서 로봇이 같은 틀린 경로를 계속 내보내도 로그는 한 줄이다.
- `robots.py` `Robot.plan_dropped` 필드 추가.
- 빈 경로(그 조각이 끝났다는 알림)는 전과 같다: 저장된 경로와 (주문, 조각)이 같을 때만 지운다. 맞지 않으면 조용히 무시한다.
- 시험 보조 `_manager()`(관제 입구 시험)는 로봇에 맞는 `move_order`를 미리 놓는다. 이 시험은 "주문 없이도 저장된다"를 전제로 쓰여 있었다.
- 정상 경로는 그대로다. 기존 청소 비키기 시험 30개가 그대로 통과한다.

## 시험 수치

| 명령 | 결과 |
|---|---|
| `pytest test/test_zone_clean_plan.py` (고치기 전, 새 시험만 추가) | 7 실패, 30 통과 |
| `pytest test/test_zone_clean_plan.py` (고친 뒤) | 37 통과 |
| `pc/fleet_core` 전체 (고친 뒤, 보조 `_manager` 고치기 전 한 번) | 1999 통과, 1 실패(`test_the_manager_records_a_plan_and_hands_it_to_the_traffic_core`, 위 보조 때문), 7 xfail |
| `pc/fleet_core` 전체 (고친 뒤 최종) | 2000 통과, 7 xfail (`PYTHONUTF8=1`, 3분 29초) |
| `pc/fleet_manager` 전체 (WSL, 도메인 88, `flock ~/.fleet_manager_tests.lock`, 빌드 `~/gg_build/w5_small`) | 350 통과, 10 skip. 같은 명령의 첫 실행은 `Fatal Python error`로 끝났다(꼬리만 봐서 원인 모름). 다시 돌리니 통과했다. 이 변경과의 관계는 모른다(바탕 main에서 다시 돌려 보지 않았다) [추측]: 같은 시각에 이 PC의 다른 시험이 CPU를 쓰고 있었다 |
| `sim/fake_robots` `test_world_move_plan.py` (WSL) | 3 통과 |

Windows에서 `test_tuck.py`가 cp949 때문에 읽기 실패한다(`PYTHONUTF8=1`로 돌리면 통과). 이 변경과 무관하다.

## 팀 저장소 PR #37

팀 저장소 PR #37(contract 1.6 MovePlan, H4)에도 같은 `on_move_plan` 코드가 있다 [확정: 12-04 동기화 세션 보고, 이 PC에서 PR 코드는 열어 보지 않았다]. 그쪽 반영은 이 작업의 범위가 아니다. 주 세션 · 사용자가 이 브랜치의 `order_answers.py` · `robots.py` 변경과 시험 3개를 옮길지 정한다.
