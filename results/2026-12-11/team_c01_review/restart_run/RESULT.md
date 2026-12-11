# 재시작 복구 헤드리스 판 결과 (test/it-1212 02e6cf69c, 12-11 저녁)

기준: `criteria.md`(판 전에 커밋, 5f8c6e4a1). 기준은 바꾸지 않았다. 판정은 `judge.py`, 판마다 `runN/verdict.txt`.

| 판 | 판정 | 무엇이 문제였나 |
|---|---|---|
| run1 | FAIL (판 무효) | **도구 잘못.** fleet B가 켜지자마자 죽음: `ros2 param dump`가 launch가 주지 않은 파라미터를 `lookahead_s: null`로 내고, 다시 넣으니 `ValueError: could not convert string to float: 'null'`(`order_goals.py:13`). 판 도중에 `run.sh`를 고쳐 bash가 줄을 다시 읽었고, 그래서 +330 s에 [다시 투입]이 한 번 더 불렸다. run1 기록은 +100 s 뒤로는 믿지 않는다 |
| run2 | FAIL (판 무효) | **도구 잘못.** 이번에는 `ros2 param dump`가 `Node not found`. 빈 파라미터로 뜬 fleet B가 기본 지도(v7: Q2 · W_F · E-2)를 써서, d2 위의 가짜 Pode와 맞지 않았다(O-002 묶이지 않음). 그래도 C1(판정기 정규식 고친 뒤) · C2 · C3 · C5 · C6 · C8 · C9는 맞았다 |
| run3 | **PASS** | 파라미터를 덤프 대신 launch가 준 값(robots pode1..3, map_file d2, use_sim_time true, 나머지 빈 글)으로 직접 넣음 |

판정기 고침 한 가지: 대역은 `hello <request.node> ...`로 적고 fleet은 node 이름을 `fleet`으로 보낸다. 그래서 C1의
정규식을 `hello fleet_manager`에서 `hello \S+`로 고쳤다(run2 다시 판정 때). 기준 문장(같은 epoch의 hello)은 그대로다.

## run3 근거 (verdict.txt에서)

- C1: `recovered epoch 1: 2 open trips, basket check ['pode1', 'pode3'], dispatch opens`, 대역 B `hello fleet ... epoch=1`
- C2: 되살린 뒤 첫 `/fleet/robots`: pode1 NONE/BASKET_CHECK, pode2 NONE/-, pode3 NONE/BASKET_CHECK
- C3: O-001 할당 0, 대역 B의 O-001 report_trip 0
- C4: O-002가 되살린 뒤 +8.8 s에 pode2로, `report_trip O-002 SHIPPED`
- C5 · C6: [다시 투입] 전 pode1 할당 없음. `reinstate pode1 EMPTY` accepted=true, 뒤 상태 NONE/-, 사건 `ROBOT_REINSTATED basket check cleared, basket EMPTY, keeps its route`
- C7: pode1이 O-004를 받아 `report_trip O-004 SHIPPED`
- C8: `reinstate pode3 EMPTY` → accepted=false, ORDER_STATE `pode3 still has a revived hold, finish it first`, pode3 할당 0
- C9: fleet B가 330 s까지 살아 있음. 끝낸 뒤 이 판이 띄운 프로세스 그룹에 남은 프로세스 0

## 한계

- 대역의 열린 목록은 파일이라 판 중 보고를 따라가지 않는다. 그래서 A 단계 fleet은 일하지 않게 했다
  (`--list-no-reply`). "일하던 fleet이 멈춘 뒤"는 파일 목록으로 흉내 냈다.
- 가짜 central은 HELD O-001을 끝내지 못하므로 시나리오 모니터 판정은 쓰지 않았다.
- 판은 1회 PASS다. 반복해서 돌리지 않았다.
