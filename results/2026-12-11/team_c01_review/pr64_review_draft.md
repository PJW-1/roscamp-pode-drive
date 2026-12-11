# #64 리뷰 의견 초안

재시작 복구 fleet 쪽 구현 잘 봤습니다. F-1 주문판 대조, F-18 자리 판정, 되살린 보류가 남았을 때 [다시 투입]
거절, HELD 수량 보존까지 들어가 있어서 요청 문서의 RQ-F1을 거의 다 덮는다고 봤습니다. test/it-1212(02e6cf69c)에서
가짜 스택으로 재시작 복구를 끝에서 끝으로 한 번 돌렸고, 정해 둔 기준을 모두 통과했습니다(맨 아래 "판 1회").

아래는 교통 층(`calls.py` · `health.py` · `robots.py` · `views.py`)을 한 줄씩 읽고 fleet_core만으로 재현해 본
결과입니다. 심각한 순서로 적었습니다. 재현 스크립트는 빌드 없이 소스로 돌고, 팀 시험 도우미
(`test_manager.make` · `finish`)를 씁니다.
- `repro/repro_traffic.py` · `repro/run_repro.sh` · `repro/output_it1212.txt` · `repro/output_baseline.txt`
  (baseline = it-1212의 fleet_core에서 `calls.py`만 258400e69 직전 것으로 바꾼 판)

---

## 1. 작업대에 선 바구니 확인 대기 Pode가 있으면, 다른 Pode가 같은 작업대로 불려 W_Q에서 기다립니다 (확인됨, 재현)

**위치**: `pc/fleet_core/fleet_core/traffic/zone/calls.py:166-171`(후보 자격) · `traffic/selector.py:25-28`
(도크까지 거리로만 고름). 둘 다 작업대 도크를 누가 차지했는지 보지 않습니다. 확인 대기 Pode를 작업대에
그대로 두는 것은 F-37(258400e69)의 의도이고, 이 의견도 그것을 바꾸자는 것이 아닙니다.

**무슨 일이 생기나**: 재시작(또는 모드 전환) 뒤 작업대(W)에 선 Pode는 바구니 확인 대기가 되어 W와 WORK_DOCK
구역을 쥔 채 섭니다. 배정이 열리고 열린 호출이 오면 선택기가 다른 Pode를 고르고, 그 Pode는
`DOCK_QUEUED WORK is busy, waits at W_Q`로 W_Q에 섭니다. 재현에서는 150초 동안 그대로였고, 그동안 사건은 INFO뿐이었습니다.
`/fleet/robots`에서도 기다리는 Pode의 `wait_robots`가 비어 있어서, 관리 화면만으로는 누가 막는지 알기 어렵습니다.
150초 뒤 [다시 투입]하자 들어갔습니다. 더 긴 시간이나 다른 풀림 길은 확인하지 않았습니다.

**재현** (`run_repro.sh`, 경우 `q2`): r1을 W, r2를 P-2에 놓습니다. `set_dispatch_gate({"recovery"})` → 틱 다섯 번 →
`set_basket_check("r1", True)` → `set_dispatch_gate(set())` → 열린 호출 하나 → r2만 움직이며 150초.

- r1: `phase=IDLE node=W held=['WORK_DOCK'] basket_check=True fault_reason=BASKET_CHECK`
- r2: `phase=TO_WORK node=W_Q held=['HALL'] wait_zone='WORK_DOCK' wait_robots=()`. 150초 동안 사건은
  `ZONE_GRANTED` · `DOCK_QUEUED` · `ORDER_SENT` · `SEGMENT_DONE` · `BASE_END_WAIT` 한 번씩(모두 INFO)
- `reinstate("r1", "EMPTY")` 뒤 r1이 P-2로 물러나고 r2가 `AT_STATION`

**제안:**
- 확인 대기 Pode가 작업대 도크를 쥐고 있으면, 그 작업대 호출에 다른 Pode를 고르지 않으면 좋겠습니다(호출은 그대로 둠).
  입구(W_Q)에서 기다리는 Pode가 통로를 막아, 그 작업대와 상관없는 다른 Pode까지 멈출 수 있기 때문입니다.
- 함께, 그 호출이 오래 멈춰 있으면 WARN 사건을 하나 내 주면 좋겠습니다(예: "WORK is held by pode1 waiting for a basket check").
  그러면 운영자가 [다시 투입]할 때라는 것을 압니다.
- 어느 쪽이든 기다리는 Pode의 `wait_robots`에 막은 Pode가 보이면 좋겠습니다. 지금 비는 까닭은 대기 칸 Pode가 도크에 대한
  want를 등록하지 않아서로 보입니다(추측).

---

## 2. 목록 답 3초 경계 (확인됨, 코드 읽기만)

**위치**: `pc/fleet_manager/fleet_manager/open_trips.py:97-109`(`answer`에 시간 검사 없음),
`fleet_manager_node.py:862`(`_drain`) → `:874`(`_step_recovery` 안의 `expire`)

틱에서 받은 편지함을 먼저 비우고 만료 검사를 나중에 합니다. 그래서 3초를 막 넘겨 도착한 답이 만료 처리보다 먼저
꺼내지면 받아들입니다. 부를 때의 주문판을 묶어 F-1을 가르므로 실제 해는 작다고 봅니다(추측).
`answer()`에서 `now - 보낸 시각 >= reply_limit_s`이면 실패로 세는 한 줄로 막을 수 있습니다.

---

## 3. 확인 부탁: 배정이 닫힌 동안 작업대로 오던 Pode (결함 아님, 문서와 동작이 조금 다름)

F-29 · F-37(요청 문서 16판 사람용 357 · 363행, 설계 4-3)에 따르면, 배정이 닫힌 동안 교통 층은 Pode를 다음 목적지로
돌리지 않습니다. 그래서 이미 작업대로 오던 Pode는 "그대로 와서 주문 없이 섭니다". 재현해 보니 그대로 오는 것까지는 문서와 같았습니다.
다만 서지는 않았습니다.

- 경우 `q1_real`(주문 둘, 한 대는 W에서 담는 중, 한 대는 W_Q에서 대기 → `set_dispatch_gate({"mode"})`로 주문 코어가 호출을 거둠 →
  담던 Pode를 출고대로 보냄): 대기하던 Pode가 `ZONE_GRANTED HALL+J_W+WORK_DOCK to W` → `SEGMENT_DONE ... to W`로 W까지 들어온 뒤,
  곧바로 `ZONE_GRANTED WORK_DOCK+J_W+HALL to P-2` → `RETREAT_START`로 대기 자리로 물러납니다. 열린 호출이 없으면
  `drive.py:162-169` `_arrive`가 TO_PARK로 돌리기 때문입니다.
- 258400e69 직전 `calls.py`로는 W에 들어오지 않고 바로 P-1로 갑니다(대조).
- 재현은 담던 Pode를 `send_out`으로 직접 내보내 도크를 비웠습니다. 실제 모드 전환 리셋에서도 도크가 이렇게 비는지는 확인하지 않았습니다.

여쭤보고 싶은 것은 두 가지입니다. (1) 닫힌 동안 작업대 도크까지 "들어왔다가 나가는" 지금 동작이 의도인지, 문서처럼 "서는"
쪽이 의도인지. (2) 모드 전환 중 이렇게 작업대 쪽에 와 있던 Pode가 전환 뒤 첫 위치가 대기 자리 밖이면 확인 대기가 되고(F-18),
1번처럼 작업대를 막을 수 있는지(이 사슬은 돌려 보지 않았습니다, 추측).

덧붙임(확인됨, 교통 층 직접 입력으로만): 닫힌 동안 열린 호출이 남아 있으면 이 Pode가 도크까지 들어가 그 호출을 받아 끝냅니다
(`DispatchResult(goal 1001, success=True, r1)`, 경우 `q1_closed_only`). 주문 코어가 닫힐 때 호출을 거두므로
(`orchestrator.py:223-228`) 실제 길에서는 일어나기 어렵다고 봅니다(추측).

---

## 참고 (결함 아님)

- 대역이 HELD의 robot_id · placed를 내도록 고친 덕분에(5823bfb64) 재시작 복구를 끝에서 끝으로 돌려 볼 수 있었습니다.
- ReportTrip `LATE_REPORT / STALE_EPOCH`: 요청 문서 16판(사람용 179행)에 "fleet이 고칠 것은 없습니다"라고 되어 있어서,
  지금처럼 reason을 읽지 않는 것이 맞다고 봅니다. 다만 HELD 보고가 LATE_REPORT를 받았을 때도 central에 넘기는 것
  (`report_queue.py:255-261`)이 의도인지 한 번 확인 부탁드립니다. DB에는 반영되지 않은 HELD입니다.

## 판 1회 (test/it-1212 헤드리스, 기준을 먼저 커밋)

가짜 스택(`pc.launch.py use_fake:=true fake_bridge:=false bridge_stub:=false`)과 `board_trips_stub`으로 돌렸습니다.
순서: fleet A(목록 답 없음, 배정 닫힘) → fleet A만 멈춤 → 대역을 `--open-trips`(O-001 HELD pode3, O-002 RECEIVED)로 다시 띄움 →
새 fleet_manager → 약 100초에 [다시 투입] pode1 · pode3. pode1은 출고 대기 자리(O_Q)에서 시작합니다.

결과 PASS(기준 10개 모두):
- `recovered epoch 1: 2 open trips, basket check ['pode1', 'pode3'], dispatch opens`
- 되살린 뒤 `/fleet/robots`: pode1 · pode3 NONE/BASKET_CHECK, pode2 NONE/-
- O-001(HELD)은 판 내내 할당 · 보고 없음. O-002는 되살린 뒤 8.8초에 pode2가 받아 SHIPPED
- pode1 [다시 투입] 받아들임 → `ROBOT_REINSTATED` → O-004를 받아 SHIPPED
- pode3 [다시 투입]은 `ORDER_STATE: pode3 still has a revived hold, finish it first`로 거절, 판 끝까지 할당 없음

판 도구와 기록은 `restart_run/`에 있습니다(`criteria.md`, `run.sh`, `judge.py`, `run3/verdict.txt`). 앞선 두 판은 제 도구의 파라미터 넘기기
잘못으로 무효였고, 팀 코드 문제는 아니었습니다.
