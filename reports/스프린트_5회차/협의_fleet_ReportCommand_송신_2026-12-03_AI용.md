# 협의 · 확인 요청 (AI용): fleet `ReportCommand` 송신, `TODO(TT-27)`, 로드맵 #7

- 날짜: 2026-12-03. 보내는 사람: 주문·운영 관제 담당. 받는 사람: fleet(Pode(AMR) 주행 관제) 담당 박정욱 님과 그 담당이 쓰는 AI
- 사람용: [협의_fleet_ReportCommand_송신_2026-12-03_사람용.md](협의_fleet_ReportCommand_송신_2026-12-03_사람용.md) (같은 내용, 짧게)
- 설계 원본: `docs/superpowers/specs/2026-12-03-sprint5-abort-script-design.md` 4.4(송신) · 5장(협의)
- 근거: #5 설계 Q2, 통신 규칙 IR-60(`docs/설계/통신_규칙.md`), `interfaces/fleet_interfaces/srv/ReportCommand.srv`, contract `report_command`(`/bridge/report_command`, `not_in_fake: true`)
- 브랜치:
  - **작업 브랜치 `feat/sprint5-admin-commands`** (주문·운영 관제 담당). PR-2에 로드맵 #5와 #7을 함께 담습니다.
  - 구현은 이 브랜치에서 하고, **`dev` 병합 전에 박정욱 님 확인**을 받습니다. 해당 줄은 이미 고쳐 두었습니다. 되돌리길 원하시면 알려 주세요. 박정욱 님 검토는 GitHub PR에서 요청합니다(2026-12-03 사용자 결정).
  - 줄 번호는 이 브랜치 `1e994fd`(고치기 전) 기준입니다. 고친 뒤 실제 위치는 `git diff 1e994fd..HEAD -U0`으로 봅니다.
- 인터페이스: 이 문서의 어떤 변경도 contract · `.srv`를 바꾸지 않습니다(IR-90).

## 1. 왜

`FleetManagerNode.report_command()`는 결과를 `self.command_reports`(`deque`)와 로그에만 남기고, 브리지로 보내는 곳에 `TODO(TT-27)`가 있다. 브리지가 결과를 못 받아 화면 · 스크립트가 "처리됨"을 모른다.

## 2. 바꾸는 줄 (이 표에 적은 곳만 고친다)

파일: `pc/fleet_manager/fleet_manager/fleet_manager_node.py`

| 줄(현재) | 위치 | 바꿈 |
|---|---|---|
| 46-59 | `from fleet_interfaces.srv import (...)` | `ReportCommand`를 `Reinstate`와 `ReportOrder` 사이(알파벳 순)에 추가 |
| 84 | `from fleet_manager.report_queue import HELLO, NOT_READY, ORDER, TRIP, ReportQueue, Send` | `COMMAND`, `CommandReport` 추가 (알파벳 순 유지) |
| 102-106 | `_REQUEST = {...}` | `COMMAND: adapters.report_command_request,` 한 줄. 위 주석(101행)의 payload 설명에 `COMMAND는 CommandReport` 덧붙임 |
| 261-265 | `FleetManagerNode.__init__`의 `self._report_clients = {...}` (260행 주석 "순서 HELLO · TRIP · ORDER"도 COMMAND 반영) | `COMMAND: self.create_client(ReportCommand, name("report_command"), callback_group=inbox),` 두 줄(한 줄이 길어 괄호로 나눔) |
| 788-793 | `_report_answered`(780행)의 `try:` 안 `if send.kind == HELLO ... elif TRIP ... else` | `elif send.kind == COMMAND: accepted = adapters.report_command_accepted(response)`를 `TRIP` 갈래 뒤, `else` 앞에 추가. `reason`은 `""` 그대로 |
| 798-805 | `if send.kind == ORDER:` 블록 | 바꾸지 않음. `COMMAND`는 이미 이 블록을 건너뛴다(`kind == ORDER`일 때만) |
| 924-930 | `report_command(self, request_id, command, target, result, reason="", detail="")` | 927행 `# TODO(TT-27): ...`을 지우고, `self.command_reports.append(...)`(928행)와 로그(929-930행)는 그대로 둔 채, 그 뒤에 `self._reports.add_command(CommandReport(request_id, command, target, result, reason, detail, self._now()))` 추가 |
| (주석만, 2026-12-03 보완) | `COMMAND_REPORTS_KEPT` 끝 주석, `_REQUEST` 위 주석, `_report_clients` 위 주석, `_report_answered`의 `COMMAND` 갈래, `report_command()` docstring | 코드 동작은 그대로. 받는 쪽, Hello 뒤 · IR-41 한도 밖 · IR-40 값, 브리지 `accepted=false`는 DB 오류 · 브리지 내부 예외뿐이라 다시 보냄, 부르는 곳 · 잠정 뒤 최종 결과 · stamp 고정 · 빈 `request_id`를 적음. "브리지 송신기를 잇기 전" 같은 옛 글을 지금 동작으로 고침 |

파일: `pc/fleet_manager/fleet_manager/adapters.py`

| 줄(현재) | 위치 | 바꿈 |
|---|---|---|
| 23 | `from fleet_interfaces.srv import CheckClear, Hello, ReportOrder, ReportTrip, TripCommand` | `ReportCommand` 추가 (알파벳 순: `Hello, ReportCommand, ReportOrder`). 줄이 길어지면 괄호로 나눔 |
| 361-362 (`report_trip_accepted` 아래) | 새 함수 두 개 | `report_command_request(report) -> ReportCommand.Request`(칸 `request_id · command · target · result · reason · detail`, `stamp=to_time(report.stamp)`), `report_command_accepted(response) -> bool`(`bool(response.accepted)`) |

합계: 실제 변경은 두 파일에서 추가 45줄 · 삭제 5줄(import 줄 나눔 포함). adapters 새 함수는 설계 4.4의 "함수 하나"보다 하나 많은 둘(`report_command_request`, `report_command_accepted`)이며, 응답 해석을 `report_trip_accepted`와 같은 모양으로 맞추려는 의도된 작은 확장이다. 위 표 밖은 고치지 않는다. 같은 줄을 고치고 있으면 알려 달라.

확인 명령(줄 번호 대조):
```
grep -n "TODO(TT-27)\|_report_clients = {\|^_REQUEST = {\|def _report_answered\|def report_command" pc/fleet_manager/fleet_manager/fleet_manager_node.py
grep -n "^from fleet_interfaces.srv\|def report_trip_request\|def report_trip_accepted" pc/fleet_manager/fleet_manager/adapters.py
```

## 3. 큐 규칙 (`report_queue.py`, 주문·운영 관제 담당 파일)

`ReportTrip`과 같다.
- 종류 `COMMAND = "command"`, 칸 키 `(COMMAND, request_id)`. 요청 칸 `CommandReport(request_id, command, target, result, reason, detail, stamp)`는 ROS 타입이 아닌 dataclass.
- Hello와 epoch를 받기 전에는 보내지 않는다(IR-22).
- 답 없음 · 한도 넘김 · `accepted=false` → 1 → 2 → 4 → 8 → 10 s(±20%)로 포기 없이 다시 보낸다. `accepted=true`면 칸을 지운다.
- 답을 기다리는 수 상한(IR-41)에 **세지 않는다.** 까닭: 결과는 드물고(사람이 누를 때만), 같이 세면 밀린 `ReportTrip` 뒤에서 기다리다 fleet 결과 한도 30 s와 스크립트 대기 45 s를 넘길 수 있다(설계자 판단).
- 같은 `request_id`에 기다리는 것이 있으면 최신으로 바꿔 끼운다(`UNCONFIRMED` 뒤 끝 상태). 한 번에 하나만 보낸다.
- `report_n`을 늘리지 않고 `ReportTrip`을 먼저 보내지 않는다.
- 빈 `request_id`는 큐에 넣지 않는다(손으로 부른 명령은 브리지에 행이 없어 늦은 결과 알림만 쌓임). `deque`에는 남는다.
- `stamp`는 `report_command`가 불린 때(`self._now()`)이고 다시 보낼 때도 그대로다(IR-42).

## 4. 시험

큐(`pc/fleet_manager/test/test_report_queue.py`, 7개):
`test_command_waits_for_epoch`, `test_command_is_resent_after_false_or_no_answer_and_dropped_after_true`, `test_final_after_unconfirmed_is_not_lost`, `test_waiting_unconfirmed_is_replaced_by_final`, `test_command_is_not_counted_in_the_in_flight_limit`, `test_command_does_not_bump_report_n`, `test_empty_request_id_is_not_queued`.

노드(`pc/fleet_manager/test/test_report_flush.py`, 4개): `test_command_result_goes_to_the_bridge_after_hello`, `test_command_result_is_sent_again_after_a_false_answer`, `test_command_result_without_request_id_is_kept_locally_only`, `test_command_result_is_not_sent_again_after_an_accepted_answer`. `report_node()`에 `COMMAND: _ReportClient()`와 `command_reports=deque()`를 더한다.

요청 칸(`pc/fleet_manager/test/test_order_report_adapters.py`, 1개): `test_report_command_request_fields`(`stamp` 12.5 → sec 12, nanosec 500_000_000).

실행(ROS 환경, `colcon build --packages-up-to fleet_manager` 뒤):
```
cd pc/fleet_manager && python3 -m pytest test/test_report_queue.py test/test_report_flush.py test/test_order_report_adapters.py -q -p no:cacheprovider
cd pc/fleet_manager && python3 -m pytest -q -p no:cacheprovider
```
기존 `test_node_admin.py`는 `command_reports` deque를 쓰므로 그대로 통과해야 한다(deque는 유지).

## 5. 되돌리는 법

노드 · adapters 변경은 커밋 하나(`feat(fleet_manager): 관리 명령 결과를 브리지에 ReportCommand로 보냄, TODO(TT-27) (로드맵 #7)`)다. 되돌리면 `deque`와 로그만 남는 지금 동작이다. 큐의 `COMMAND` 종류는 따로 두어도 쓰는 곳이 없다.

## 6. 대역 · 가짜 실행

`report_command`는 contract에서 `not_in_fake: true`다. 브리지 대역(PR-1)이 답한다. 대역 없이 가짜 로봇만 띄우면 Hello가 없어 보내지 않고 쌓이기만 한다(지금 `ReportTrip`과 같음).

## 답하는 형식

```
확인함 — 변경 괜찮음
확인함 — <줄>은 이렇게 해 주세요: <이유>
충돌 있음 — <브랜치 · 파일 · 줄>
```
기한: `dev` 병합 전까지.
