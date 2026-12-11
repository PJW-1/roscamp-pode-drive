# RQ-F1 재시작 복구 — Codex 검토 정리 (2026-12-11)

브랜치 `feat/fleet-restart-recovery-2026-12-11`, 기준 2c49c205. 검토는 세 번이다(`~/codex-review.md`,
gpt-6.1-terra xhigh, 읽기만).

| 차례 | 시각 | 범위 | 결과 |
|---|---|---|---|
| 1차 | 12-11 03:28 | 2c49c205..13d50d56 (+ 시험 고침 14774bef) | 확정 7건 |
| 2차 | 12-11 03:32 | 1차 고침 f3e6f67d | 확정 2건 |
| 3차 | 12-11 03:36 | f3e6f67d..dcc7e8a0 | 결함 없음 |

"확인"은 지적한 내용이 코드에서도 맞는지 정리하는 사람이 다시 읽어 본 결과다. 고친 커밋은
`git show <커밋>`의 diff와 같이 추가된 시험 이름으로 확인했다.

## 1차 (7건)

| # | 지적 (한 줄) | 확인 | 처리 |
|---|---|---|---|
| 1-1 [P1] | 주문판과 복구 목록을 대조하지 않는다. 기준 주문판 고르기, 주문판을 받은 뒤 요청한 목록인지 확인, 주문판에는 있고 목록에는 없는 id 끝 처리가 없어서 끝난 건이 다시 배정될 수 있다 (`fleet_manager_node.py` `_open_trips_answered`) | 맞음. 첫 성공 목록을 바로 넣고 배정을 연다 | **안 고침.** RQ-F1 5번(F-1) 주문판 대조 방식은 사용자/팀이 정할 일이라 열린 질문으로 남김 |
| 1-2 [P1] | 되살린 HELD가 끝나기 전에 그 로봇을 [다시 투입]할 수 있다. `health.py` `reinstate_refusal`은 바구니 확인 대기면 보류가 남았는지 보지 않는다 | 맞음. `test_restart_recovery.py:81` 시험은 HELD가 살아 있는데도 투입 성공을 기대한다 | **안 고침.** RQ-F1 6번 "보류가 끝난 뒤에만 다시 투입"은 보류를 푸는 관리자 처리(C-01 ② 묶음)가 아직 없어 사용자 결정 거리로 남김 |
| 1-3 [P1] | 목록으로 되살린 재배정 대기(`_parked`)와 결품 수(`_carry_missing`)를, 아직 그 id가 없는 오래된 주문판이 지운다 (`orchestrator.py` 주문판 정리) | 맞음 | **f3e6f67d에서 고침.** `_listed` 집합을 두고, 주문판에서 한 번 볼 때까지 정리에서 뺀다. 시험 `test_a_board_without_the_listed_trips_does_not_drop_their_recovery` |
| 1-4 [P1] | 코어가 목록을 거절해도(중복 id 등) 노드는 복구를 끝내고 배정을 연다 | 맞음 | **f3e6f67d에서 고침.** `FleetManager.on_open_trips`가 bool을 돌려주고, 거절이면 노드가 `OpenTripsCall.refused()`로 다시 부르며 배정을 닫아 둔다. 시험 `test_on_open_trips_says_whether_it_took_the_list`, `test_a_list_the_core_refused_is_called_again` |
| 1-5 [P2] | 3초를 넘겨 온 답도 만료 검사보다 먼저 꺼내지면 성공으로 받는다 (`open_trips.py` `answer`) | 맞음 | **f3e6f67d에서 고침.** `answer()`가 보낸 뒤 지난 시간을 보고 한도를 넘었으면 STALE로 버리고 다시 부른다. 시험 `test_an_answer_that_comes_after_the_limit_is_thrown_away_even_before_expire` |
| 1-6 [P2] | HELD를 되살릴 때 `placed` · `missing`(과 `items`)을 버리고 로봇과 사유만 `_revived`에 둔다 | 맞음 (`orchestrator.py` `self._revived[trip_id] = (robot, t["reason"])`) | **안 고침.** HELD 건의 수량을 어디서 어떻게 쓸지(보류 처리 설계, C-01 ②)가 정해지지 않아 열린 질문으로 남김 |
| 1-7 [P2] | 오래 실패하면 `2 ** step`이 계속 커져 약 1,024번째에 `OverflowError`로 복구 루프가 멈춘다 | 맞음 | **f3e6f67d에서 고침.** 간격이 상한(10 s)에 닿으면 `_step`을 더 키우지 않는다. 시험 `test_the_interval_stays_capped_after_many_failures` |

1차 덧붙임(번호 없음): `test_mode_wiring.py`의 헬퍼가 복구 게이트를 직접 지우므로 그 파일은 복구 게이트를
검증하지 못한다. 목록을 기다리는 동안 주문판과 로봇을 넣는 복구 시험이 필요하다고 했다. 게이트가 열리는
경로는 `test_restart_recovery_node.py`(목록을 받아 배정이 열림, 늦은 답, DB_ERROR, 답 없음, epoch 불일치)가
다룬다. "목록을 기다리는 동안 들어온 주문판에서 HELD가 묶이지 않는다"는 순서를 노드 수준에서 따로 본 시험은 없다.
코어 수준에서는 `test_a_held_trip_is_never_bound_even_when_it_leaves_and_comes_back_to_the_board`가 있다.

## 2차 (2건)

| # | 지적 (한 줄) | 확인 | 처리 |
|---|---|---|---|
| 2-1 [P1] | 목록으로 되살린 재배정 대기를, 주문판에 나오기 전에 `abort_trip`(또는 전량 결품 `resume_fill`)으로 끝내면 `_final` 표시를 id 없는 주문판이 지운다. 그 뒤 주문판에 id가 나오면 다시 배정될 수 있다 | 맞음 (`self._final &= on_board`) | **dcc7e8a0에서 고침.** `self._final &= keep`(on_board ∪ _listed). 시험 `test_a_restored_paused_trip_aborted_before_the_board_shows_it_is_not_dispatched_later` |
| 2-2 [P2] | 목록을 받을 때 이미 주문판에서 본 id도 `_listed`에 넣어서, 그 뒤 주문판에서 빠져도 `_parked` · `_carry_missing`이 정리되지 않는다 | 맞음 | **dcc7e8a0에서 고침.** 목록을 받을 때 지금 주문판에 있는 id는 `_listed`에 넣지 않는다(`{trip_id} - seen`). 시험 `test_a_listed_trip_already_seen_on_the_board_is_pruned_once_it_leaves` |

2차에서 "결함 없음"이라고 한 곳: 목록 거절 때 게이트를 닫아 두고 다시 부르기, 답 한도를 넘긴 답 버리기,
간격 상한. 바뀐 시험에서 판정을 느슨하게 한 곳도 없다고 했다.

## 3차

결함 없음. 남긴 말: 추가된 회귀 시험은 `abort_trip` 경로만 다루고, `resume_fill`로 전량을 보충 불가 처리하는
같은 순서는 직접 시험하지 않는다(코드상으로는 같은 `_final` 경로라 처리된다고 판단). **시험은 추가하지 않음.**

## 남은 것

- 고치지 않은 지적 3건(1-1, 1-2, 1-6)은 모두 RQ-F1 5번 · 6번 · 4번(placed 유지)의 사용자/팀 결정 거리다.
  PR 본문 초안(`pr_body_draft.md`)의 "팀에 묻는 것"에 넣었다.
- 3차 남긴 말(`resume_fill` 순서 시험)은 결함 지적이 아니어서 시험을 추가하지 않았다.
