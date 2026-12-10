# 청소 로봇 첫 주문까지 기다리기 (`clean_wait_first_order`, 12-04)

## 왜

12-04 팀 통합 시험에서 관제를 띄우면 청소 로봇이 곧바로 한 바퀴를 돌았다(17:08:44 시작, 17:13:36 끝). 주문은 그보다 35분 뒤(17:48)에 들어와서, 청소와 운반이 함께 도는 장면을 볼 수 없었다. 사용자 요청: "청소 로봇은 일시정지해 두고 첫 주문이 들어올 때 작동하게".

## 바꾼 것

| 자리 | 내용 |
|---|---|
| `common/params.py`, `data/fleet_params.yaml` | `clean_wait_first_order: bool`(기본 false, 키 없는 옛 파일도 false) |
| `traffic/api.py` | `TrafficApi.on_work_seen(has_work)` 추가. 교통 층은 주문 쪽 이름을 쓰지 않으므로(`test_fms_boundary`) 주문 목록 대신 참/거짓만 받는다 |
| `traffic/zone/base.py`, `calls.py` | `_work_seen`: 주문판에 주문이 한 번이라도 보이면 true, 다시 false가 되지 않는다 |
| `manager.py` | `on_order_board`가 `traffic.on_work_seen(bool(주문 목록))`을 부른다 |
| `traffic/zone/cleaning.py` | `_clean_start_lap`: 옵션이 켜져 있고 첫 주문을 못 봤으면 바퀴를 시작하지 않는다. 처음 한 번 `CLEAN_WAIT_ORDER`(INFO) |
| `docs/청소_로봇.md` | 동작과 사건 코드 |

동작 규칙

- 첫 주문이 보이면 다음 tick에 바퀴를 시작한다. 나머지 시작 조건(RUN, 모두 자리 잡음, 집이나 격자 위)은 그대로다.
- 첫 주문을 본 뒤에는 주문판이 비어도 다시 기다리지 않는다(`clean_max_laps`대로 돈다).
- STOP 중에 첫 주문이 와도 시작하지 않고, RUN이 되면 시작한다.
- 관제를 다시 띄우면 처음부터 다시 기다린다.

## 시험

- 새 시험 7개: `test_zone_cleaning.py` 5개(기다림 · 첫 주문에 시작, 주문판이 비어도 기억, STOP 중에는 안 함, 기본 끔, FleetManager가 주문판을 넘김), `test_params_validate.py` 2개(기본 false, 옛 파일 false). 구현 전에 7개 모두 실패하는 것을 확인했다.
- 시험 1개 추가(Codex 검토 제안): 검증에서 버린 주문판(같은 주문 두 번)은 첫 주문으로 치지 않는다. 관제가 앞 주문판을 그대로 두므로 `bool(앞 주문판)`을 넘기는 지금 구현은 통과하고, `bool(받은 주문판)`으로 바꾸면 실패하는 것을 확인했다.
- `test_zone_cleaning.py` · `test_params_validate.py` · `test_traffic_api.py` · `test_fms_boundary.py`: 493 통과(추가 시험 포함).
- fleet_core 전체: 2001 통과, 7 xfail(기존). 시험 1개를 더한 뒤 2002 통과, 7 xfail. 처음 이름(`on_orders(orders)`)은 `test_fms_boundary`(교통 층에 주문 쪽 이름 금지)에 걸려 `on_work_seen(has_work)`로 바꿨다.
- 실물 · Gazebo에서는 아직 돌려 보지 않았다.
- 팀 저장소 시험 브랜치 `test/it-1205`(7a83c7b6)에 같은 기능과 시험을 옮겼다. 12-05 팀 통합 시험은 그 브랜치로 한다.

## 쓰는 법

관제 파라미터 파일에 두 줄을 둔다.

```yaml
clean_max_laps: 1
clean_wait_first_order: true
```
