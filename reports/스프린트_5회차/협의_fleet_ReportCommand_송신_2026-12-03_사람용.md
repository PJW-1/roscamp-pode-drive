# 협의 · 확인 요청: fleet(Pode(AMR) 주행 관제) 담당 님께, `ReportCommand` 송신

- 날짜: 2026-12-03
- 보내는 사람: 주문·운영 관제 담당
- 받는 사람: fleet(Pode(AMR) 주행 관제) 담당 박정욱 님
- 브랜치:
  - **작업 브랜치 `feat/sprint5-admin-commands`** (주문·운영 관제 담당). 로드맵 #5(PR-2)에 #7을 함께 담습니다.
  - 구현은 이 브랜치에서 함께 진행합니다. **`dev`에 병합하기 전에** 아래 두 파일의 변경을 확인해 주세요.
  - 해당 줄은 이미 고쳐 두었습니다. 되돌리길 원하시면 알려 주세요.
  - 박정욱 님 검토는 GitHub PR에서 요청합니다(2026-12-03 사용자 결정).
  - 원격에 올라가면 따로 알려 드립니다.
- AI용(파일 · 줄 단위 상세): [협의_fleet_ReportCommand_송신_2026-12-03_AI용.md](협의_fleet_ReportCommand_송신_2026-12-03_AI용.md)
- 설계 원본: `docs/superpowers/specs/2026-12-03-sprint5-abort-script-design.md` 4.4 · 5장

## 무엇을 부탁드리나

관리 명령(잠금, 일시정지, 일부 출고 등)의 결과를 fleet이 브리지로 보내도록, 박정욱 님 파일 두 개를 **45줄 추가 · 5줄 삭제**(import를 여러 줄로 나눈 몫 포함) 고쳤습니다.
- `pc/fleet_manager/fleet_manager/fleet_manager_node.py`
- `pc/fleet_manager/fleet_manager/adapters.py`

## 왜

- 지금 `report_command()`는 결과를 메모리 목록(`deque`)과 로그에만 남깁니다. 코드에 `TODO(TT-27)`가 있습니다.
- 그래서 관리자 화면과 강제 종료 스크립트가 "처리됨"을 알 수 없습니다.
- #5 설계 Q2와 통신 규칙 IR-60이 정한 일을 채우는 것입니다.

## 바꾸는 곳

| 어디 | 무엇 |
|---|---|
| `fleet_manager_node.py` import | `ReportCommand`, `COMMAND`, `CommandReport` 추가 |
| `_REQUEST` | `COMMAND` 줄 하나 |
| `_report_clients` | `COMMAND` 클라이언트 하나 (`/bridge/report_command`) |
| `_report_answered` | `COMMAND` 갈래 (지금은 `HELLO`를 먼저 처리하고 `HELLO` · `TRIP`이 아니면 모두 `ORDER`로 처리해서 갈라야 함) |
| `report_command()` | `TODO(TT-27)`를 `self._reports.add_command(...)`로. `deque`와 로그는 그대로 |
| `adapters.py` | 요청 만드는 함수 하나, 답 읽는 함수 하나 |
| 주석 (2026-12-03 보완) | 위에서 바꾼 곳마다 왜 그렇게 하는지 주석을 더했습니다(보내는 규칙, 브리지 답의 뜻, 같은 번호로 결과가 두 번 오는 경우). 코드 동작은 바뀌지 않습니다 |

인터페이스(contract · `.srv`)는 바뀌지 않습니다.

## 보내는 규칙 (`ReportTrip`과 같음)

- 브리지 인사(Hello)가 끝난 뒤에만 보냅니다.
- 답이 없거나 `accepted=false`이면 포기하지 않고 같은 간격(1 → 2 → 4 → 8 → 10초)으로 다시 보냅니다.
- 동시에 답을 기다리는 수의 한도에는 **세지 않습니다.** 관리 명령 결과는 드물고, 밀린 `ReportTrip` 뒤에서 기다리면 결과 한도(30초)와 스크립트 대기(45초)를 넘길 수 있기 때문입니다.
- `request_id`가 비어 있으면(손으로 `ros2 service call` 한 경우) 보내지 않습니다. 브리지에 행이 없어 늦은 결과 알림만 쌓이기 때문입니다.
- 큐 코드(`report_queue.py`)는 제 파일이라 제가 고칩니다.

## 시험과 되돌리는 법

- 새 시험 11개: 큐 7개(`test_report_queue.py`), 노드 3개(`test_report_flush.py`), 요청 칸 1개(`test_order_report_adapters.py`). 이름은 AI용 문서에 있습니다.
- 기존 시험(`test_node_admin.py` 포함)은 그대로 통과해야 합니다.
- 되돌리는 법: 이 변경은 커밋 하나입니다. 되돌리면 지금처럼 `deque`에만 남는 동작이 됩니다.

## 부탁

- 위 표의 변경이 괜찮은지, 박정욱 님 쪽에서 막히는 점이 있는지 `dev` 병합 전에 알려 주세요.
- 같은 줄을 박정욱 님 브랜치에서 고치고 계시면 충돌할 수 있어, 그 경우도 알려 주세요.
