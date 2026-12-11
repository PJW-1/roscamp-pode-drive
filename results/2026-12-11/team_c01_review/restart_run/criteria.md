# 재시작 복구 헤드리스 판 1회 — 판 전 합격 기준 (test/it-1212 02e6cf69c)

판을 돌리기 전에 쓰고 커밋한다. 판이 끝난 뒤 기준을 바꾸지 않는다. Gazebo는 쓰지 않는다.

## 무엇을 돌리나

- 코드: test/it-1212(02e6cf69c, #63 · #64 · #65 · #66 합친 판)의 WSL 빌드본 `~/gg_build/it1212/src`.
  팀 코드는 고치지 않는다. 쓰는 것은 launch 인자 · 대역 옵션 · 시나리오 YAML · 판 스크립트뿐이다.
- 가짜 스택: `pc.launch.py use_fake:=true fake_bridge:=false bridge_stub:=false scenario:=<이 폴더의 YAML>`.
  가짜 central · 가짜 Pode 셋 · 가짜 팔이 뜬다. 브리지 자리는 따로 띄우는 `board_trips_stub` 하나다
  (fake_bridge_node를 끄는 까닭: 같은 `/bridge/list_open_trips` · `/bridge/hello` 서버가 둘이 되지 않게).
- `ROS_DOMAIN_ID=43`, `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, `nice -n 10`.

## 순서

1. **A 단계(재시작 전 fleet)**: 대역 A를 `--list-no-reply`로 띄운다. 그래서 fleet A는 목록을 받지 못해 배정이
   닫힌 채 돈다(RECOVERY_WAIT). 이렇게 두는 까닭은, 대역의 열린 목록이 판 동안 바뀌지 않는 파일이기 때문이다.
   fleet A가 일을 하면 목록과 실제 상태가 어긋난다.
2. fleet A의 파라미터를 `ros2 param dump`로 받아 두고 fleet_manager 프로세스만 멈춘다(launch의 나머지는 그대로).
   대역 A도 멈춘다.
3. **B 단계(새 fleet)**: 대역 B를 `--open-trips open_trips.json`으로 띄우고, 같은 파라미터로 새 fleet_manager를
   `ros2 run`으로 띄운다. 목록은 둘이다.
   - O-001: HELD, 사유 FLEET_RESTART, robot_id pode3, items {A: 1, C: 1}, placed {A: 1}
   - O-002: RECEIVED, items {B: 1}
   가짜 central 주문판에도 O-001 · O-002가 있다(시나리오 at_s 0). O-003 · O-004는 at_s 150에 온다.
4. Pode 시작 자리: pode1 = O_Q(출고 대기 자리, 대기 · 충전 자리 밖), pode2 = P-2, pode3 = P-3.
5. 시작 뒤 약 100초(벽시계)에 운영자 자리에서 `/fleet/reinstate`를 부른다: pode1 EMPTY, 이어서 pode3 EMPTY.
6. O-003 · O-004가 들어온 뒤 pode1이 일을 받는지 본다. 판은 시작 뒤 330초에 끝내고, 띄운 것을 모두 멈춘다.

## 합격 기준 (모두 맞아야 PASS)

판정은 `judge.py`가 기록 파일(fleet B 로그, 대역 B 로그, 기록 노드의 `events.jsonl` · `robots.jsonl` ·
`assignments.jsonl`, 운영자 호출 결과 `reinstate.jsonl`)만 읽고 내린다.

| # | 기준 | 근거 |
|---|---|---|
| C0 | fleet A는 목록을 받지 못해 배정이 닫힌 채였고(로그에 `RECOVERY_WAIT`), 멈춘 뒤 fleet B가 떴다 | fleet A · B 로그 |
| C1 | fleet B가 Hello로 받은 epoch로 `list_open_trips`를 불러 되살렸다: 로그 `recovered epoch <n>: 2 open trips` 한 줄, 대역 B 로그에 같은 epoch의 hello | fleet B · 대역 B 로그 |
| C2 | 바구니 확인 대기가 정확히 {pode1, pode3}에 걸렸다(pode1은 대기 자리 밖, pode3은 HELD 건 Pode). 되살린 뒤 처음 받은 `/fleet/robots`에서 pode1 · pode3이 fault NONE · fault_reason BASKET_CHECK이고, pode2는 BASKET_CHECK가 아니다 | fleet B 로그의 `basket check [...]`, robots.jsonl |
| C3 | HELD는 HELD로 남는다: B 단계 내내 O-001이 어느 Pode의 할당에도 나오지 않고, 대역 B에 O-001의 report_trip이 없다 | assignments.jsonl, 대역 B 로그 |
| C4 | RECEIVED는 다시 배정된다: O-002가 pode2에 할당되고(되살린 뒤 90초 안), 대역 B에 `report_trip O-002 SHIPPED`가 있다 | assignments.jsonl, 대역 B 로그 |
| C5 | pode1은 [다시 투입] 전에는 할당을 받지 않는다 | assignments.jsonl, reinstate.jsonl 시각 |
| C6 | pode1 [다시 투입](EMPTY)이 accepted=true로 받아들여지고, 그 뒤 `/fleet/robots`의 pode1 fault_reason이 BASKET_CHECK가 아니다. 사건 ROBOT_REINSTATED(pode1)가 있다 | reinstate.jsonl, robots.jsonl, events.jsonl |
| C7 | pode1이 다시 일한다: [다시 투입] 뒤 pode1에 O-003 또는 O-004가 할당되고, 판 끝까지 대역 B에 그 주문의 `report_trip ... SHIPPED`가 있다 | assignments.jsonl, 대역 B 로그 |
| C8 | pode3 [다시 투입]은 되살린 보류(O-001)가 남아 있어 거절된다(accepted=false, 까닭에 `revived hold`). pode3은 판 끝까지 할당을 받지 않는다 | reinstate.jsonl, assignments.jsonl |
| C9 | fleet B 프로세스가 판 끝까지 살아 있다(멈춤은 판 스크립트가 보낸 신호로만) | 판 스크립트 기록 |

## 정하지 않은 것 · 주의

- 가짜 central은 O-001(HELD)을 끝내지 못하므로 시나리오 모니터의 PASS/FAIL은 쓰지 않는다(기준 밖).
- 같은 실패가 두 번 나면 멈추고 보고한다. 기준을 고쳐 다시 돌리지 않는다.
- A 단계 fleet은 일을 하지 않는다(위 1번의 까닭). "일하던 fleet이 멈춘 뒤"의 목록은 파일로 흉내 낸다.
  이것은 팀 대역의 한계이며(목록이 실제 보고를 따라가지 않음, `board_trips_stub.py`), 판 결과 보고에 적는다.
