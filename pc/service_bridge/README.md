# service_bridge

주문 흐름의 서비스 브리지. fleet의 `Hello` · `ReportTrip` · `ReportCommand` 서버(보고를 DB 주문 상태에, 관리 명령 결과를 `admin_action`에 반영)이고, central이 켜질 때 주문판을 다시 세우는 `/bridge/list_board_trips`(`ListOpenTrips`) 서버입니다. 네 서버는 DB 첫 연결이 된 뒤에 열립니다. `/system/mode`를 발행하고, `/central/state`(central 단계 · `boot_id`)를 구독합니다. central이 `RUNNING`이고 그 값을 3초 안에 받았을 때만 운반 건을 보냅니다. `/fleet/robots`(관리자 화면 로봇 상태)도 구독합니다. 2단계부터 같은 프로세스에서 주문 접수 웹(`POST /api/orders`, `GET /api/snapshot`, `/ws/customer` · `/ws/admin`)을 열고, 접수한 운반 건을 브리지가 직접 central에 `SubmitTrip`으로 넘깁니다.

- `service_bridge/core/`: ROS 없는 판단 코드(DB 트랜잭션, 상태 전이, 재시도). `pytest`만으로 시험합니다.
- `service_bridge/ros/`: rclpy 노드와 어댑터.
- `service_bridge/web/`: FastAPI 앱(REST · WS · LISTEN 사건 전달). ROS를 부르지 않습니다.
- `service_bridge/web/static/`: 고객 · 관리자 화면 파일. 웹이 `/`에 내줍니다(고객 `/customer/`, 관리자 `/admin/`, 주소에 `?account=<id>`). 화면 시험은 `web/static/test/run_headless.sh`.
- `service_bridge/main.py`: `bridge` 진입점. 웹(uvicorn)은 메인 스레드, 노드 실행기는 뒷 스레드에서 돕니다.
- `service_bridge/ros/command_sender.py`: 관리 명령을 fleet(`/fleet/force_partial` · `/fleet/fault_resolved`)으로 보내는 타이머(아래 "관리 명령").
- `service_bridge/tools/`: 시험 도구(`setup_db`, `submit_trip`, `fake_fleet`, `order`, `ws_watch`).

central 쪽 `SubmitTrip` 처리는 `pc/central`에 있습니다.

## 실행 · 시험

웹 · 브리지 · central을 함께 띄우는 순서와 주의 사항은 [1차 연동 실행 안내](../../docs/1차_연동_실행_안내.html)(HTML 한 장, 명령의 원본은 이 README와 개발 규칙)에 모았습니다.

환경 준비(가상환경, `source` 순서, 도메인)와 명령은 [`docs/개발_규칙.md`](../../docs/개발_규칙.md)의 "주문 처리(브리지) 개발 환경"을 따릅니다. 여기에는 옮겨 적지 않습니다. 이 패키지의 실행은 `ros2 run` 대신 가상환경을 켠 터미널에서 `python -m`으로 합니다(`ros2 run`으로는 psycopg를 못 찾음, 까닭은 같은 절).

브리지 · central을 띄우는 터미널마다 먼저 `tools/net/net_ds.sh`를 `source`합니다(실물 망은 `iponic_real`, 혼자 시험은 `iponic_local`). 브리지는 `python -m`으로 띄우므로 가상환경을 켠 뒤 같은 터미널에서 합니다. 운영 구성에서 브리지를 컨테이너에 넣을 때는 host 망을 씁니다([디스커버리 서버 안내](../../docs/설계/디스커버리_서버_안내.md) 4절 9항).

| 하는 일 | 명령 |
|---|---|
| 브리지(웹 포함) | `python -m service_bridge.main --ros-args -p mode:=NORMAL` (`TEST`면 주문 503 `MAINTENANCE`) |
| central | `ros2 run central central` (브리지와 함께, 또는 `board_trips_stub`(DB 없는 브리지 대역: 목록 · `Hello` · `ReportTrip` · `ReportCommand`에 답함)과 함께. 목록 서비스와 `/system/mode`가 보여야 실행 중이 됨. 주의: `board_trips_stub`은 진짜 브리지와 같은 도메인에서 띄우지 말 것) |
| 시험 DB 만들기 (이름이 `_test`로 끝날 때만) | `python -m service_bridge.tools.setup_db` |
| 주문 보내기 | `python -m service_bridge.tools.order --account 1 --items 3:2,5:1 [--key <UUID>] [--url http://localhost:8000]` (202면 0으로 끝남) |
| WS 보기 | `python -m service_bridge.tools.ws_watch --account 1` 또는 `--admin` (한 줄에 메시지 하나, JSON) |
| 운반 건 직접 넘기기 | `python -m service_bridge.tools.submit_trip --items mentos:1,mygummy:1` (central만 손으로 볼 때는 `board_trips_stub`과 함께: `python -m service_bridge.tools.board_trips_stub [--trips FILE.json]`. 2단계부터는 브리지가 직접 넘기므로 브리지와 같이 쓰면 같은 건을 두고 겹칠 수 있음) |
| 개발자 강제 종료 (로드맵 #7) | `python3 pc/service_bridge/service_bridge/tools/abort_trip.py --account <관리자 계정> [--url http://<브리지 PC>:8000]` |
| fleet 대역 | `python -m service_bridge.tools.fake_fleet` |
| core 시험 | `~/venv/iponic/bin/python -m pytest pc/service_bridge/test -q` |
| central 시험 | `colcon test --packages-select central` |

웹 주소는 환경 변수 `IPONIC_WEB_HOST`(기본 `0.0.0.0`) · `IPONIC_WEB_PORT`(기본 `8000`), DB는 `IPONIC_DB_DSN`(기본값 없음. 처음 한 번 `tools/db/setup_db_secrets.sh`를 돌린 뒤 `export IPONIC_DB_DSN=service=ifp_test`). 끌 때는 Ctrl+C 한 번(uvicorn이 신호를 받고, 웹을 닫은 뒤 노드 · 풀을 차례로 닫음).

손으로 한 바퀴: 브리지(`mode:=NORMAL`) · `central` · `fake_fleet`을 켜고, `ws_watch --account <tester id>`를 켠 뒤 `order --account <tester id> --items <mentos의 product_id>:2`를 부릅니다. `ws_watch`에 `접수됨` → `준비 중` → `출고 중` → `출고 완료`가 보이면 됩니다. id는 `setup_db`가 출력합니다.

## 관제 fleet과 붙일 때

`fake_fleet`은 관제의 `fleet_manager_node`를 대신하므로 진짜 fleet과 같이 켜지 않습니다. `sim/fake_robots` 런치도 `fake_central:=false`로 띄웁니다(central은 `pc/central`의 것을 씀).

## 관리 명령 (로드맵 #5)

- 경로(웹): `POST /api/admin/commands/{command}`(`force_partial` · `fault_resolved`만 열림, 그 밖은 404 `UNKNOWN_COMMAND`)와 `GET /api/admin/commands/{request_id}`. POST는 `Idempotency-Key` 헤더(UUID)가 필수이고 그 값이 그대로 `request_id`다. 본문은 `{account_id, trip_id 또는 robot_id, via(button · script), confirm}`. 같은 키로 다시 보내면 같은 답을 주고 아무것도 다시 쓰지 않는다. 202는 `admin_action` 줄을 `SENT`로 커밋했다는 뜻이고, 결과는 `GET`이나 WS `command_result`로 본다. 요청 · 응답 칸은 [인터페이스 명세](../../docs/설계/인터페이스_명세.md) 3.1.
- 보내기(`ros/command_sender.py`): DB는 1초마다 읽고(웹이 접수 뒤 깨우면 바로), 응답 시간 초과 · 다시 보내기는 0.1초 타이머가 놓치지 않게 본다. 같은 `request_id`로 한 번에 2 s 응답을 기다리고 5번까지 다시 보내며(IR-40), 접수 뒤 15 s(보내기 창) 안에서만 보낸다. 응답이 없으면 결과 모름(`UNCONFIRMED`) + 알림 `COMMAND_UNCONFIRMED`, 서비스가 한 번도 준비되지 않았으면 거절(`REJECTED`). 브리지가 켜질 때 창이 지난 `SENT` 줄은 결과 모름으로 쓸어 내고 창 안의 줄은 이어서 보낸다. fleet은 처리가 끝나면 `ReportCommand`로 결과를 보내고(로드맵 #7), 화면은 이 결과까지(`ACCEPTED` 등) 본다. fleet이 답하지 못하면 포기 없이 다시 보낸다.
- 관리자 화면: 실제 서버에서는 `http://localhost:8000/admin/?account=<account_id>`로 연다. 관리 명령은 `ADMIN` · `DEV` 계정만 보내고(그 밖은 403), 보류(HELD) 운반 건 카드에 [일부 출고 강제 처리], 팔 카드에 [장애 처리 완료] 버튼이 뜬다. 가짜 데이터로는 `/admin/?demo=held`(보류 카드 장면).
- 한계: fleet이 다시 켜지면 `RequestCache`(256건 · 600 s)가 사라진다(SB-17). `FLEET_RESTART` · `ROBOT_FAULT` 보류는 `force_partial`이 받지 않는다(#16 · #15).

### 개발자 강제 종료 스크립트 (로드맵 #7)

Phody 앱이 담다가 죽어 앱의 버튼을 못 쓸 때, 담는 중(FILLING) · 보류(HELD) 운반 건을 일부 출고로 강제 처리합니다(`force_partial`, `via=script`). 브리지 웹 API만 부르고 표준 라이브러리만 쓰므로 브리지 venv · ROS가 없는 PC에서도 `python3 <경로>`로 돕니다(`python -m service_bridge.tools.abort_trip`도 됨).

- 주소: `--url` → `IPONIC_WEB_URL` → `http://localhost:8000`. 계정: `--account` → `IPONIC_ADMIN_ACCOUNT`(관리자 화면 주소의 `?account=` 값, `ADMIN` · `DEV`만 통과).
  - 브리지 PC: `python3 pc/service_bridge/service_bridge/tools/abort_trip.py --account 3` (주소 기본값)
  - fleet PC: `python3 abort_trip.py --url http://<브리지 PC>:8000 --account 3`
- 흐름: 목록에서 번호를 고르고(`--trip <id>`면 건너뜀), 팔이 멈추고 작업 구역이 빈 것을 눈으로 확인한 뒤 멈춘 단계를 고르고 사유(5글자 이상)를 적습니다. 빈 입력(Enter)이면 보내지 않고 끝납니다. `--trip`과 `--stage`를 함께 주면 묻지 않고(`--note` 필수, `confirm.method=flag`) 시험 · 자동화에 씁니다. `--status <request_id>`는 보내지 않고 결과만 다시 읽습니다. 결과를 기다리는 시간은 `--wait <초>`(기본 45).
- 단계 값(Phody 앱 이름 기준, 신초희 님 확인 대기):

| 번호 | 값 | 뜻 |
|---|---|---|
| 1 | `CAPTURE` | 인식(캡처 · 물체 찾기) |
| 2 | `PLAN` | 접근 계획(IK · 경로) |
| 3 | `FINE` | 미세조정 |
| 4 | `EXECUTE` | 집기 실행(접근 · 하강 · 집기) |
| 5 | `TO_BASKET` | 바구니로 이동 |
| 6 | `PLACE` | 바구니에 놓기 |
| 7 | `RETURN` | 복귀(놓은 뒤 · 실패 뒤) |
| 8 | `UNKNOWN` | 모름 |

- 종료 코드: 0 처리됨(`final_result=ACCEPTED`), 1 거절 · 보내지 않음 · 입력 오류, 2 사용법 오류(계정 없음 등), 3 결과 모름(`UNCONFIRMED` · `TIMEOUT` · 45 s 안에 안 참 · 보냈는지 못 읽음). 3이면 줄에 나온 `다시 확인: … --status <request_id>`를 씁니다. 망 오류 · 503은 같은 `Idempotency-Key`로 1 s 간격 5번 다시 보내므로 두 번 실행되지 않습니다.
- 한계: 확인(눈으로 봄 · 단계 · 사유)은 스크립트에만 있습니다. 웹은 `confirm`을 보지 않고 그대로 저장하므로 API를 직접 부르면 확인 없이도 보낼 수 있습니다.
- 기록 보기(단계별 횟수): `SELECT payload->'confirm'->>'stage', count(*) FROM admin_action WHERE payload->>'via' = 'script' GROUP BY 1;`

## 설계 · 계획

- 설계: [`docs/superpowers/specs/2026-11-25-bridge-slice1-design.md`](../../docs/superpowers/specs/2026-11-25-bridge-slice1-design.md)
- 관리 명령(#5) 설계: [`docs/superpowers/specs/2026-12-02-sprint5-admin-commands-design.md`](../../docs/superpowers/specs/2026-12-02-sprint5-admin-commands-design.md)
- 계획: [`docs/superpowers/plans/2026-11-25-bridge-slice1.md`](../../docs/superpowers/plans/2026-11-25-bridge-slice1.md)
- 주문 DB: [`design/db/README.md`](../../design/db/README.md)

## 화면 (고객 · 관리자 주문 화면)

- 파일 위치: `pc/service_bridge/service_bridge/web/static/` (`common/` 공용 모듈 · `customer/` 고객 주문 · `admin/` 관리자 상태 · `test/` 시험 페이지 · `img/` 상품 그림). 설계는 [`docs/superpowers/specs/2026-11-26-order-screens-design.md`](../../docs/superpowers/specs/2026-11-26-order-screens-design.md)입니다.
- 관리자 화면(`static/admin`) 위쪽 모드 표시 옆에 central 단계(연결 중 · 주문판 갱신 중 · 실행 중 · 연결 안 됨)를 보입니다. 브리지가 받은 `/central/state`를 WS `work_state`로 전합니다.
- 가짜 데이터로 띄우기 (서버 없이, `static/` 폴더를 그대로 웹 뿌리로 씀):

```bash
python3 -m http.server 8765 -d pc/service_bridge/service_bridge/web/static
```

| 주소 | 내용 |
|---|---|
| `http://localhost:8765/customer/?demo=normal` | 고객 주문 화면 (가짜 데이터) |
| `http://localhost:8765/admin/?demo=normal` | 관리자 상태 화면 (가짜 데이터) |
| `http://localhost:8765/test/` | 순수 함수 시험 페이지 (`결과: 통과 N · 실패 0`) |

- 시험 페이지를 headless chromium으로 한 번에 돌리기: `bash pc/service_bridge/service_bridge/web/static/test/run_headless.sh` (실패 0이면 종료 코드 0).
  - 위 명령은 모두 저장소 루트에서 실행합니다.
  - `run_headless.sh`는 `/snap/bin/chromium`이 있어야 돕니다.
- 장면 이름 (`?demo=<이름>`): `normal` · `stock` · `busy` · `maintenance` · `reconnect` · `race` · `many`.
  - 고객 화면은 일곱 장면을 모두 씁니다.
  - 관리자 화면은 `normal` · `maintenance` · `reconnect` · `many` · `held`(보류 카드 · 관리 명령 버튼 흐름)만 씁니다. 나머지는 `normal`로 떨어집니다.
- 실제 서버 주소: `http://localhost:8000/customer/?account=<account_id 숫자>` (관리자는 `/admin/`). 브리지의 웹이 `static/`을 `/`에 마운트해 내줍니다(N-07). `/`는 고객 화면으로 넘어갑니다.
