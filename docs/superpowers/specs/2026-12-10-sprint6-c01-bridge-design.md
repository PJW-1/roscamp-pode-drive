# C-01 fleet 재시작 복구 ① 브리지 — 설계

- 상태: 초안 (2026-12-10, 사용자 검토 대기)
- 범위: 로드맵 C-01(줄 A)의 첫 묶음. 브리지 목록 서버 `list_open_trips`, `Hello`의 재시작 처리, 브리지 대역(`board_trips_stub.py`), 관련 문서.
- 근거:
  - 로드맵 C-01 · 줄 A (`reports/스프린트_6회차/주문-운영-로드맵.md`)
  - fleet 개발 요청 14판 RQ-F1 · 4장 (`reports/스프린트_6회차/개발요청_fleet_시험모드_재시작복구_2026-12-07_사람용.md`)
  - 착수 준비 조사 (`.superpowers/sdd/parallel/fleet-restart-readiness.md`, 저장소에 올리지 않는 작업 파일)
- 브랜치: `feat/sprint6-c01-bridge` = PR #58 head `0933b59` + C-08(`feat/sprint6-c08-bridge`) 합침. C-08이 같은 `core/hello.py`를 고치므로 그 위에서 한다.

## 1. 왜

fleet이 다시 켜지면 fleet은 브리지에 `Hello`를 하고, 새 세대 번호로 끝나지 않은 운반 건 목록을 받아 복구한다(RQ-F1, IR-71). 지금 브리지는 이 흐름의 두 곳이 정해진 결정과 다르거나 비어 있다.

- `Hello`는 새 `boot_id`가 오면 진행 중(ASSIGNED · FILLING · FILLING_PAUSE · TRANSPORTING)인 건을 모두 `HELD(FLEET_RESTART)`로 바꾼다(`core/hello.py` `_hold_active`). 그런데:
  - F-14 ①(12-09 정함)은 배정됨을 보류가 아니라 접수됨으로 되돌려 다시 배정하라고 한다.
  - 로봇 없는 담기 일시 중지(재배정 대기, Phody 문서 7-3 · H-6)는 재시작 보류로 바꾸지 않아야 한다(fleet 요청 4장, C-04 설계가 이 줄로 미룸).
- `/bridge/list_open_trips`는 contract · `.srv`에만 있고 서버가 없다. fleet 쪽 RQ-F1(③ 묶음)은 이 서버나 대역이 있어야 시험할 수 있다.

이 묶음이 먼저 들어가야 ② 주문 코어 되살리기와 ③ fleet RQ-F1을 대역 위에서 병렬로 진행할 수 있다.

## 2. 목표 · 비목표

목표

- `list_open_trips` 서버: 세대 번호를 확인한 뒤 끝나지 않은 운반 건을 돌려준다.
- `Hello`: 재시작 때 상태별로 처리한다(F-14 ①, 재배정 대기 유지).
- 대역 `board_trips_stub.py`: `list_open_trips`와 fleet 복구 시험용 옵션을 갖춘다.
- 결정 기록과 명세 · 규칙 문구를 정해진 대로 고친다(아래 6장).

비목표 (다른 묶음)

- 주문 코어 되살리기, F-1 판정, F-14 버튼 처리(`force_ship` · `requeue_trip` · `force_partial`을 로봇 없는 보류에 넓히기): ② 묶음.
- fleet 목록 클라이언트 · 다시 부르기 · 바구니 확인 대기 · [다시 투입] 넓히기: ③ 묶음.
- 관리자 화면 · 관리 명령([강제 출고 처리] · [접수됨으로 되돌림] · [다시 투입]), 확인 대기 Pode 표시: ④ 묶음.
- 모드 전환 리셋(RQ-F7)과 대역의 모드 옵션(`--no-mode` · `--switch-mode` · 가짜 `/central/state`): ⑤ 묶음.
- contract 변경: 없음. `ListOpenTrips` · `OpenTrip`은 그대로 쓴다.

반대 목표 (이렇게 되면 실패)

- 세대 번호가 다른 fleet(죽은 세션의 늦은 요청)에게 목록을 주는 것.
- 재배정 대기 건이 재시작 한 번으로 보류가 되어 관리자 조치를 다시 요구하는 것.
- central용 `list_board_trips`의 동작이 바뀌는 것(central은 `epoch=0`을 보냄).

## 3. 정해진 것 (이 묶음이 따르는 결정)

| 번호 | 내용 | 출처 |
|---|---|---|
| F-14 ① | 재시작 때 배정됨 건은 브리지 `Hello`가 접수됨으로 되돌려 다시 배정 | 12-09 2차 회신, fleet 요청 5-2 |
| F-14 ② · ③ | 운반 중 · 담는 중 · 로봇 있는 일시 중지는 보류(`FLEET_RESTART`)로 둠. 버튼 처리는 ② · ④ 묶음 | 같음 |
| 재배정 대기 유지 | `Hello`가 로봇 없는 `FILLING_PAUSE`를 재시작 보류로 바꾸지 않음 | fleet 요청 4장 · RQ-F1 4번 |
| F-11 | 세대 번호 불일치는 `accepted=false`, 사유 `INVALID_REQUEST`. fleet은 ERROR 로그 · 배정 닫음 · 같은 간격으로 다시 부름 | 12-09, contract `reason_codes` |
| 목록 내용 | `list_board_trips`와 같은 조건(끝나지 않은 건 · 보류 포함 · central 미전달 포함, 한 스냅샷), 접수 순 | fleet 요청 4장, `ListOpenTrips.srv` |
| 제안 5 (12-10 사용자 정함) | 불일치 때 두 번호는 답이 아니라 브리지 로그에 남김(`ListOpenTrips` 답에 `detail` 칸이 없음, contract 변경 없음) | 이 세션 |
| 제안 2 (12-10 사용자 정함) | 재시작으로 되살린 보류의 0개는 [접수됨으로 되돌림](RECEIVED). 관리자 버튼 0개 = 재배정 대기(H-6)의 예외. 처리는 ② 묶음, 이 묶음은 Q-04 결정 기록만 | 이 세션 |
| 제안 4 (12-10 사용자 정함) | Q-17은 "끄지 않음"으로 닫음. 복구 중 온 명령은 주문 코어가 `NOT_READY`로 거절(처리는 ② 묶음) | 이 세션 |

## 4. 접근안

| 안 | 내용 | 판단 |
|---|---|---|
| **가 (고름)** | `core/board_trips.py`의 목록 읽기(`_read`)를 함께 쓰고, 세대 번호 확인을 더한 입구 함수 하나를 둔다. 서버는 `bridge_node.py`의 `self._services`에 한 줄 | 조회가 하나라 central 주문판과 fleet 목록의 내용이 어긋날 수 없다 |
| 나 | 목록 서버를 새 모듈로 따로 만든다(조회 복사) | 같은 SQL이 둘로 갈라져 한쪽만 고쳐질 위험. 버림 |
| 다 | `list_board_trips`에 세대 번호 확인을 넣는다 | central은 세대 번호가 없어(`epoch=0`) 둘을 가를 수 없음. 버림 |

## 5. 설계

### 5-1. 목록 서버 `list_open_trips`

- 입구: `core/board_trips.py`에 `list_open_trips(pool, epoch, deadline) -> BoardTripsOut`(이름은 계획에서 확정). 기존 `list_board_trips`와 같은 `run_tx_guarded` · `DB_ERROR` 처리.
- 한 트랜잭션(REPEATABLE READ, 지금 `_read`와 같은 스냅샷) 안에서:
  1. `bridge_session`에서 `node = 'fleet'`의 `epoch`를 읽는다. `ListOpenTrips` 요청에는 node 칸이 없으므로 fleet으로 고정한다(`core/hello.py`의 `NODE`와 같은 값).
  2. 줄이 없거나 요청 `epoch`와 다르면 `accepted=false`, `reason="INVALID_REQUEST"`, 빈 목록. 브리지 로그 WARN 한 줄: 받은 번호와 지금 번호(세션이 없으면 "없음").
  3. 같으면 지금 `_read`의 결과를 그대로 돌려준다.
- 같은 스냅샷에서 비교하므로 "번호는 맞았는데 목록은 다음 세션 것"이 섞이지 않는다. 스냅샷을 잡은 뒤 커밋된 새 `Hello`는 이 답에 보이지 않고, 그 fleet의 다음 요청에서 불일치로 걸린다(제 판단: 받아들일 만함. 새 `Hello`는 다른 fleet 인스턴스에서만 오고, 그 경우 옛 fleet은 이미 죽은 것).
- 서버: `ros/bridge_node.py`에 `contract.name("list_open_trips")` 서버를 더한다. `MutuallyExclusiveCallbackGroup`, 예외 때 `DB_ERROR`로 답하고 traceback 로그. `list_board_trips` 서버 · 함수는 바꾸지 않는다.
- 세대 번호 0: `epoch`는 1부터라 0은 늘 불일치다. central이 실수로 이 서버를 불러도 목록을 받지 못한다(의도된 동작).

### 5-2. `Hello`의 재시작 처리

`_hold_active`(첫 세션 · 새 `boot_id` 두 경우 모두)를 상태별로 나눈다. 잠금 순서(`bridge_session` → 주문(`order_id` 순) → `trip`(`trip_id` 순))와 "새 주문이 안 나올 때까지 후보를 다시 읽기"는 그대로 둔다.

| 지금 상태 | 로봇 | 바꿀 것 | 이력 |
|---|---|---|---|
| ASSIGNED | 있음 | RECEIVED, `robot_id` 비움 | ASSIGNED → RECEIVED, 사유 `FLEET_RESTART`, actor SYSTEM, robot_id는 원래 로봇 |
| FILLING_PAUSE | 없음 (재배정 대기) | 그대로 (잠그지도 바꾸지도 않음) | 없음 |
| FILLING · FILLING_PAUSE(로봇 있음) · TRANSPORTING | — | HELD (지금과 같음) | 지금과 같음, 사유 `FLEET_RESTART` |

- 바꾸는 모든 건(RECEIVED로 되돌린 건 포함)은 보고 번호를 `(새 epoch, 0)`으로 둔다. 죽은 fleet의 옛 보고가 DUPLICATE로 걸러지게 하는 지금 규칙과 같다.
- 주문 요약은 지금처럼 잠근 주문마다 `recompute_order_summary`로 다시 셈한다(모든 건이 RECEIVED면 주문도 RECEIVED).
- 되돌린 건은 central에 다시 넘기지 않는다. central 주문판에는 상태 칸이 없어 그 건이 그대로 남고, 새 fleet이 일반 주문처럼 다시 묶는다. `trip_dispatch`는 건드리지 않는다.
- 후보 조건: 지금 `status = ANY(ACTIVE)`에서 "로봇 없는 FILLING_PAUSE"를 뺀다.
- 로그: 지금 WARN 한 줄을 셋으로 나눠 적는다(보류 n개, 접수됨으로 되돌림 m개, 재배정 대기 유지 k개, epoch). 하나도 없으면 로그를 내지 않는다(지금과 같음).

### 5-3. 대역 `board_trips_stub.py`

fleet RQ-F1(③)이 진짜 브리지 · DB 없이 복구 흐름을 시험하는 데 쓴다. 지금 대역은 central용 `list_board_trips`와 `boot_id`별 세대 번호를 주는 `Hello`를 가진다.

- `list_open_trips` 서버를 더한다. 대역이 가진 지금 세대 번호와 요청 번호를 비교하는 규칙은 5-1과 같다.
- 시험 옵션(이름은 계획에서 확정, fleet 요청 4장 "브리지 대역"):

| 옵션 | 동작 |
|---|---|
| 목록 지연 (초) | 답하기 전에 기다림. fleet의 3초 한도 · 늦은 답 버리기 시험 |
| N번 거절 | 처음 N번은 `accepted=false`, `DB_ERROR`. fleet의 다시 부르기(INFO) 시험 |
| 응답 없음 | 답하지 않음(fleet 한도보다 오래 기다림). 받지 못함을 빈 목록으로 보지 않는지 시험 |
| 세대 번호 불일치 | 늘 `INVALID_REQUEST`. fleet의 ERROR 로그 · 배정 닫은 채 다시 부르기 시험 |
| 목록 따로 주기 | `list_open_trips`가 돌려줄 건(보류 · 재배정 대기 · 끝난 건 빠짐 등)을 `--trips`(주문판용)와 다른 파일로 줌 |

- 모드 관련 옵션은 ⑤ 묶음에서 더한다.

### 5-4. 바꾸지 않는 것

- `list_board_trips`(central용)의 조건과 답.
- `reports.py`의 `LATE_REPORT` 판정. 끝 보고 `LATE_REPORT`를 central에 보내지 않는 일은 C-05에서 끝남.
- contract · `.srv` · `.msg`.

## 6. 문서

| 파일 | 고칠 것 |
|---|---|
| `docs/설계/인터페이스_명세.md` | 170행 `list_open_trips` 줄(세대 번호 확인, 불일치는 `INVALID_REQUEST`, 두 번호는 브리지 로그), 346행 주석, 648행 "fleet 재시작" 흐름(상태별 처리 F-14, 버튼은 `force_ship` · `requeue_trip` · `force_partial`), 판 · 이력 |
| `docs/설계/통신_규칙.md` | IR-71의 "직전 epoch에서 진행 중이던 운반 건을 보류로 쓴다"를 F-14대로(배정됨 → 접수됨, 재배정 대기 그대로, 나머지 보류). 판 · 이력 |
| `docs/설계/설계_검토_사항.md` | Q-04를 결정으로(F-14 상태별, 0개는 [접수됨으로 되돌림] = H-6의 예외, 12-10). Q-17을 결정 "끄지 않음"으로(복구 중 명령은 주문 코어가 `NOT_READY`). 표 · 판 · 이력 |
| fleet 개발 요청 사람용 · AI용 | 4장 "브리지 목록 서버"의 `detail` 문구를 "두 번호는 브리지 로그"로. RQ-F1 2번 "진행 중이던 운반 건을 `HELD`로"를 F-14대로. 15판, 판 기록 |
| `pc/service_bridge/README.md` | `list_open_trips` 서버와 대역 옵션 |
| `docs/설계/백엔드_검토_목록.md` | Q-04 · Q-17을 옮겨 적은 줄과 "다음 주 논의" 줄을 위 결정과 같게 |

로드맵(`reports/스프린트_6회차/주문-운영-로드맵.md`)의 U-06 · C-01 줄도 Q-04 결정으로 문구가 바뀐다. 다른 작업이 이 파일을 고치는 중이라 이 묶음에서는 고치지 않고, 로드맵을 갱신할 때(C-18) 함께 고친다.

fleet 개발 요청 4장 · RQ-F1 2번은 박정욱 님이 받은 요청이라, 바꾼 사실을 PR 설명에 적어 알린다.

기능 목록 SCR-22(운반 중 → [이어서 진행])는 F-14 ②와 어긋나지만 원본이 Google 시트라 사용자에게 수정을 요청한다(이 묶음에서 파일을 고치지 않음).

## 7. 시험

- `list_open_trips`(DB 시험):
  - 세대 번호가 맞으면 `list_board_trips`와 같은 건 · 순서 · 칸을 돌려준다.
  - 번호가 다르면 `accepted=false`, `INVALID_REQUEST`, 빈 목록, WARN 한 줄에 두 번호.
  - 세션이 없으면 불일치와 같이 답한다. 번호 0도 불일치.
- `Hello`(DB 시험, 첫 세션과 새 `boot_id` 둘 다):
  - 배정됨 → 접수됨, `robot_id` 비움, 이력 사유 `FLEET_RESTART` · 원래 로봇, 번호 `(epoch, 0)`.
  - 로봇 없는 담기 일시 중지는 상태 · 로봇 · 번호 · 이력이 그대로.
  - 담는 중 · 로봇 있는 일시 중지 · 운반 중은 지금처럼 보류.
  - 한 주문에 섞인 경우(배정됨 하나 + 운반 중 하나) 주문 요약이 맞게 다시 셈된다.
  - 같은 `boot_id`로 다시 보낸 `Hello`는 아무것도 바꾸지 않는다(지금 시험 유지).
  - 되돌린 건의 옛 epoch 보고는 DUPLICATE로 걸러진다.
- 대역: 각 옵션이 정한 답을 내는지(지연 · N번 거절 · 응답 없음 · 불일치 · 따로 준 목록).
- 기존 시험(`list_board_trips`, C-04 재배정 대기, C-08 Hello 로그) 그대로 통과.

## 8. 합격 기준

1. fleet이 새 세대 번호로 `list_open_trips`를 부르면 central 주문판과 같은 내용의 목록을 받는다.
2. 다른 번호로 부르면 `INVALID_REQUEST`로 거절되고, 브리지 로그에서 두 번호를 볼 수 있다.
3. fleet 재시작 뒤 배정됨 건은 접수됨이 되어 다시 배정될 수 있고, 재배정 대기 건은 그대로 남는다.
4. 담는 중 · 운반 중 건은 지금처럼 `HELD(FLEET_RESTART)`가 된다.
5. 대역만으로 fleet 쪽이 다섯 가지 실패 상황을 재현할 수 있다.
6. contract는 바뀌지 않고, 명세 · IR-71 · Q-04 · Q-17 · fleet 요청 문서가 코드와 맞는다.
7. 브리지 시험 전부 통과.

## 9. 짓는 사람에게 남긴 것

- 입구 함수 · 대역 옵션의 정확한 이름.
- `_hold_active`를 한 함수 안에서 갈래로 나눌지, 상태별 작은 함수로 나눌지.
- 대역의 "응답 없음"을 어떻게 흉내 낼지(긴 대기 등). 대역 실행기가 다른 요청을 막지 않게.
