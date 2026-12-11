# RQ-F1 fleet 쪽: 팀 #64 · #65와 우리 구현 비교 (2026-12-11)

- 팀: #64 `team/feat/sprint6-c01-fleet` = 2a5af0510(#63 `feat/sprint6-c01-core` cdea79529 포함),
  #65 `feat/sprint6-c01-mode-reset` = 3fc45dac4, 넷을 합친 시험 판 `team/test/it-1212` = 02e6cf69c.
  기준 팀 dev d5016ddbb.
- 우리: `feat/fleet-restart-recovery-2026-12-11` = dcc7e8a0(기준 2c49c205). 보내지 않기로 함(12-11 19:20).
- 표기: **[확인]** 코드를 읽었거나 돌려 본 것(file:line 또는 명령 출력), **[추측]** 읽기에서 미루어 본 것.
  팀 쪽 줄 번호는 따로 적지 않으면 `team/feat/sprint6-c01-fleet` 기준이다. 우리 쪽은 dcc7e8a0 기준이다.

## 1. 우리 RQ-F1 점검표 7항목과 #64 처리

| # | 항목 | 우리(dcc7e8a0) | #64 | 비교 |
|---|---|---|---|---|
| 1 | BASKET_CHECK를 따로 들고 status_view에서 합치기 | `robots.py` `basket_check` 칸, `calls.py:166` 호출 자격에서 뺌, `views.py:73-77` fault NONE · 사유 없음일 때만 BASKET_CHECK | `robots.py:185` 칸, `calls.py:166-168` 호출 자격에서 뺌, `views.py:77-80` 고장 · 통신 사유가 없을 때만 BASKET_CHECK, `views.py:55` robot_view에 `basket_check`도 냄 | **같음 [확인].** 팀은 더해서 `calls.py:159`(258400e69)에서 배정이 닫혔거나 확인 대기면 `_redirect`를 건너뛴다. 이것이 아래 3절 ①의 원인이다 |
| 2 | `/fleet/reinstate` 넓히기 | `health.py:112-123`: 바구니 확인 대기면 구역 · OUT_OF_SERVICE 조건 없이 받음. 움직이는 중인지 · 보류가 남았는지는 보지 않음 | `health.py:129-147` `basket_check_refusal`(표시 없음 · 고장 · 통신 · 지도에 없음 · 움직이는 중이면 거절, 움직이는 중은 `basket_check_moving`), `manager.py:307-339` 두 길(격리 길 · 확인 대기 길), `manager.py:352-387` 검사 순서. 되살린 보류가 남으면 거절(`manager.py:368`) | **팀이 더 엄격하고 완전 [확인].** 우리가 열린 질문으로 남긴 "보류가 끝난 뒤에만 다시 투입(RQ-F1 6번)"을 팀은 넣었다. 판 run3 C8에서 실제로 거절되는 것을 봤다(4절) |
| 3 | RECEIVED 건의 Pode는 빈 로봇 | `manager.py:341-357`: HELD 건 Pode만 확인 대기, RECEIVED 건 robot_id는 걸지 않음 | `fleet_manager_node.py:1137-1179` `_finish_recovery`: HELD 건이 이름 댄 운반 Pode + **첫 위치가 대기 · 충전 자리 밖이거나 없는 운반 Pode**(F-18, `open_trips.py:126` `outside_rest_spot`)를 확인 대기로. RECEIVED 건 robot_id는 보지 않음 | **RECEIVED Pode를 따로 걸지 않는 점은 같음 [확인].** 다만 팀은 F-18(12-09 정함)대로 자리로 가른다. RECEIVED 건의 Pode가 작업대 · 통로에 있었으면 팀에서는 확인 대기가 된다. 우리는 F-18을 넣지 않았다 |
| 4 | ReportTrip 답 reason을 읽고 STALE_EPOCH면 ERROR 사건 | `adapters.py:409` 세 값, `fleet_manager_node.py:945` STALE_EPOCH면 ERROR `STALE_EPOCH` 사건 | `adapters.py:431-432` 두 값(result만, reason을 읽지 않음). LATE_REPORT 끝 보고는 WARN 로그만(`fleet_manager_node.py:999-1003`) | **팀은 안 함 [확인].** 그런데 요청 문서 16판 사람용 179행(8번)은 "fleet이 고칠 것은 없습니다"라고 한다. 따라서 팀 쪽 누락이 아니라 우리가 문서보다 더 한 것이다 [확인] |
| 5 | HELD의 LATE_REPORT를 central에 넘기지 않음 | `report_queue.py:198` 끝 상태 · HELD 모두 안 넘김 | `report_queue.py:255-261` 끝 상태의 LATE_REPORT만 안 넘기고 HELD는 넘김(지금 규칙 그대로) | **다름 [확인].** 문서 179행은 "끝 보고면 지금 규칙을 따른다"고만 하고 HELD는 말하지 않는다. 팀은 기존 동작을 지켰다. 어느 쪽이 맞는지는 팀 결정 거리다 [추측] |
| 6 | list_open_trips로 되살리기 | `open_trips.py:19` OpenTripsCall(1→10 s, ±20 %, 3 s 한도, 늦은 답 버림 `:58`), `manager.on_open_trips` → `orchestrator.on_open_trips:240`(HELD는 `_revived`에 로봇 · 사유만, FILLING_PAUSE 로봇 없음은 `_parked`, RECEIVED missing은 `_carry_missing`), 코어가 거절하면 다시 부름 | `open_trips.py:35-124` ListCaller(같은 간격 식, 주문판을 본 뒤에만 부르고 부를 때의 주문판 id를 묶음), `manager.py:431` `recover_trips(board_ids, trips)` → `recovery.py:57-96` `on_recover`(HELD는 `_DetachedHold`에 items · placed · missing까지, F-1: 주문판에 있고 목록에 없으면 끝난 건 `:95`), 첫 위치를 `startup_wait_s`까지 기다림(`fleet_manager_node.py:1098-1106`), 코어가 거절하면 닫은 채 다시 부르지 않음(Ruling F11) | **팀이 더 완전 [확인].** 우리가 열어 둔 F-1 대조와 HELD 수량 보존을 팀은 넣었다. 늦은 답 처리는 3절 ③ 참고 |
| 7 | board_trips_stub 옵션 다섯 시험 | `test_restart_recovery_node.py:120-162`(목록 파일 · 3 s 넘는 지연 · 짧은 지연 · DB_ERROR · 답 없음 · epoch 불일치) | `test_node_recovery_stub.py:169-216`(open_trips HELD → 확인 대기, list_delay+list_reject, list_no_reply, list_wrong_epoch, 빈 목록, 파일 없이 주문판 따라 하기). 대역 자체도 robot_id · reason · placed · missing 칸을 읽는다(`board_trips_stub.py:54-75`, 5823bfb64) | **둘 다 다섯 옵션을 다룸 [확인].** 팀은 대역이 HELD의 robot_id를 낼 수 있게 고쳐서 확인 대기까지 끝에서 끝으로 본다. 우리 대역(2c49c205의 `board_trips_stub.py:54`)은 robot_id를 늘 비워서 그것이 안 됐다 |

## 2. 한쪽에만 있는 것

### 우리에게만 있는 것
- STALE_EPOCH ERROR 사건, HELD LATE_REPORT를 central에 넘기지 않기(1절 4 · 5) [확인]. 문서는 4번을 요구하지 않는다 [확인].
- 늦은 목록 답을 받는 순간에 경과 시간을 다시 본다(`open_trips.py:58`). 팀은 만료 검사(`_step_recovery`)에만
  기대는데, 틱에서 받은 편지함을 먼저 비운다(`fleet_manager_node.py:862` `_drain` → `:874` `_step_recovery`).
  그래서 3초를 막 넘긴 답이 만료 처리 전에 꺼내지면 받아들인다 [확인: 코드 읽기, 돌려 보지는 않음]. 영향은 작다고 본다:
  팀은 부를 때의 주문판을 묶어 F-1을 가르므로, 몇백 ms 늦은 목록이 틀린 판정을 낼 여지가 작다 [추측].
- 코어가 목록을 거절하면 다시 부른다. 팀은 닫은 채 둔다(Ruling F11, 다시 켜야 풀림). 둘 다 의도된 정책이다 [확인].

### 팀에게만 있는 것 [모두 확인: 위 줄 번호]
- F-1 주문판 대조(`recovery.py:95`), 목록 전에 주문판을 기다림, 부를 때의 주문판 id를 묶음.
- F-18 자리 판정(`outside_rest_spot`), 첫 위치를 `startup_wait_s`까지 기다림, LOCALIZING 위치 건너뜀(`fleet_manager_node.py:436-441`).
- 되살린 보류가 끝나기 전 [다시 투입] 거절(`manager.py:368`), 움직이는 중 거절(NOT_STOPPED).
- HELD의 items · placed · missing 보존(`_DetachedHold`)과 떨어진 보류 버튼(force_ship · force_partial · requeue_trip, #63).
- 모드 전환 때 같은 복구 길을 다시 탐(#65, `fleet_manager_node.py:550-600` on it-1212).
- 작업대 · 출고대에 선 Pode를 복구 중 그 자리에 둠(258400e69, F-37). 이것과 F-29가 함께 3절 ①의 동작을 낸다(의도된 동작).

## 3. 팀 쪽에서 빠졌거나 틀린 것, 정책으로 물을 것

| # | 내용 | 표기 | 근거 |
|---|---|---|---|
| ① | **결함 아님, 정책 질문.** 배정이 닫히면(모드 전환 · 복구) 호출이 거두어진 뒤에도, 작업대로 가던(TO_WORK, 도크 구역 못 잡음) Pode가 대기 자리로 돌아가지 않는다. 도크가 비면 작업대 도크(W)까지 들어간다. 이는 문서에 적힌 의도다: F-29 "배정이 닫힌 동안 교통 층은 Pode를 다음 목적지로 돌리지 않으므로(F-37), 이미 작업대로 오던 Pode는 그대로 와서 주문 없이 섭니다"(요청 문서 사람용 357행), 설계 4-3(`docs/superpowers/specs/2026-12-10-sprint6-c01-recovery-design.md:67`). 문서와 다른 점 하나: 재현에서는 W에 서지 않고 도착하자마자 대기 자리로 물러난다(`drive.py:162-169` `_arrive`, 열린 호출이 없으면 TO_PARK) | [확인] 재현 · 문서 | `calls.py:157-160`(258400e69). 재현 `repro/output_it1212.txt` q1 · q1_real. 258400e69 직전 calls.py로는 바로 P-1로 돌아간다(`repro/output_baseline.txt`) |
| ①' | 배정이 닫혔는데 열린 호출이 남아 있으면, 위 Pode가 도크에 들어가 그 호출을 받아 끝낸다(`DispatchResult` 성공) | [확인] 교통 층 직접 입력으로 재현. 실제 길에서는 주문 코어가 닫힐 때 호출을 거두므로(`orchestrator.py:223-228` on it-1212) 일어나기 어렵다 [추측] | q1_closed_only |
| ② | 바구니 확인 대기 Pode가 작업대(W)에 선 채 배정이 열리면, 다른 Pode가 같은 작업대로 불려 W_Q에서 기다린다. 재현에서는 150초 동안 기다렸고(`DOCK_QUEUED`, 사건은 INFO뿐, WARN 없음), 그 뒤 [다시 투입]하자 들어갔다. 더 긴 시간이나 다른 풀림 길은 재현하지 않았다 | [확인] 재현(150초 범위) | 선택기는 도크를 누가 차지했는지 보지 않는다(`selector.py:25-28`, `calls.py:166-171`). 작업대 Pode를 그 자리에 두는 것은 258400e69 · F-37의 의도다. 재현 q2 |
| ②' | 그 대기 동안 `/fleet/robots`의 r2 `wait_robots`가 비어 있다(막은 Pode가 r1인데 보이지 않음) | [확인] 재현 출력 | q2 `wait_zone='WORK_DOCK' wait_robots=()` |
| ③ | 늦은 목록 답 경계(2절 첫 묶음) | [확인] 코드 읽기 | `open_trips.py:97-109`(answer에 시간 검사 없음), `fleet_manager_node.py:862 · 874` |

①과 ②가 이어질 수 있다 [추측]: 모드 전환 중 ①로 작업대 쪽에 와 있던 Pode는, 전환 뒤 첫 위치가 대기 자리 밖이면
확인 대기가 된다(F-18). 그 자리가 작업대라면 ②처럼 작업대를 막는다. 이 사슬은 돌려 보지 않았다.
① 재현의 `q1_real`은 담던 Pode를 `send_out`으로 직접 내보내 도크를 비웠다. 실제 모드 전환 리셋에서 도크가 이렇게
비는지는 재현하지 않았다 [추측]. baseline(258400e69 직전 calls.py)은 이 동작의 원인을 가르는 대조로만 쓴다.

## 4. 판 1회 (test/it-1212, 헤드리스)

`restart_run/RESULT.md` 참고. 기준(`restart_run/criteria.md`)은 판 전에 커밋했다(5f8c6e4a1).

- run1 · run2: 판 무효(도구 잘못: fleet 파라미터 넘기기). run1은 덤프의 `null` 값으로 fleet B가 죽었고, run2는 덤프가 노드를 못 찾아
  fleet B가 기본 지도로 떴다.
- **run3: PASS(C0 ~ C9 모두)** [확인 `restart_run/run3/verdict.txt`]. HELD O-001은 묶이지 않음, RECEIVED O-002는 pode2가 되살린 뒤
  +8.8 s에 받아 SHIPPED, pode1 · pode3은 BASKET_CHECK, pode1 [다시 투입] 받아들임 → O-004를 받아 SHIPPED,
  pode3 [다시 투입]은 `ORDER_STATE pode3 still has a revived hold, finish it first`로 거절.
