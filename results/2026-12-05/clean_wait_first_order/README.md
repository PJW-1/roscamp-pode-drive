# 청소 첫 주문 기다림(`clean_wait_first_order`) 병합 판단 자료 (12-05)

학원 세션 브랜치 `feat/clean-wait-first-order-2026-12-04` 끝 `70898042` 위에 이 브랜치(`feat/clean-wait-first-order-2026-12-05`)를 만들어 확인한 결과다. 병합은 하지 않았다. 병합 결정은 사용자 몫이다. 앞 보고는 `results/2026-12-04/clean_wait_first_order/README.md`다.

## 1. 바뀐 줄 요약 (main `b5b850d8` 대비, 코드 · 설정만)

| 파일 | 줄 | 내용 |
|---|---|---|
| `pc/fleet_core/fleet_core/common/params.py` | +4 | `clean_wait_first_order: bool = False`. `OPTIONAL`에 넣어 키 없는 옛 파일도 받는다 |
| `pc/fleet_core/fleet_core/data/fleet_params.yaml` | +1 | `clean_wait_first_order: false` |
| `pc/fleet_core/fleet_core/manager.py` | +1 | `on_order_board`가 run_mode를 받은 뒤 `traffic.on_work_seen(bool(self._board))` |
| `pc/fleet_core/fleet_core/traffic/api.py` | +3 | `TrafficApi.on_work_seen(has_work)` |
| `pc/fleet_core/fleet_core/traffic/zone/base.py` | +1 | `_work_seen = False` |
| `pc/fleet_core/fleet_core/traffic/zone/calls.py` | +4 | `on_work_seen`: 참이면 `_work_seen = True`(되돌아가지 않음) |
| `pc/fleet_core/fleet_core/traffic/zone/cleaning.py` | +7 | `_clean_start_lap`: 옵션이 켜져 있고 `_work_seen`이 아니면 `CLEAN_WAIT_ORDER`(INFO, 한 번)를 내고 바퀴를 시작하지 않는다 |
| `docs/청소_로봇.md` | +4 −1 | 동작과 사건 코드 |

`_work_seen`은 `bool(self._board)`다. `self._board`는 검증을 통과한 가장 최근 주문판이라, 검증에서 버린 주문판은 `_board`를 바꾸지 않는다. run_mode가 잘못된 주문판은 `on_order_board`가 그 앞에서 돌아가므로 `on_work_seen`도 부르지 않는다.

## 2. 기본 끔 증거

| 확인 | 결과 |
|---|---|
| 기본값 | `FleetParams.clean_wait_first_order = False`, `fleet_params.yaml`은 `false`. 시험 `test_the_shipped_file_does_not_wait_for_the_first_order` |
| 키 없는 옛 파일 | `OPTIONAL`이라 허용되고 false. 시험 `test_an_old_file_without_clean_wait_first_order_does_not_wait` |
| 파라미터 검증 | 기존 `test_params_validate.py`의 bool 키 전체 검사(`f.type == "bool"` 파라미터)가 새 키를 자동으로 덮는다(bool이 아닌 값 거부) |
| 끈 상태 주문판이 비어도 바퀴 시작 | 시험 `test_without_clean_wait_first_order_the_lap_starts_with_an_empty_board` |
| 끈 상태 헤드리스 판이 main과 같은가 | 같다. `tools/cleaner_defer_sweep.run_one` 판(Git Bash에서 main과 이 브랜치 각각의 저장소 루트를 현재 폴더로 두고 `PYTHONUTF8=1 python tools/cleaner_defer_sweep.py -c default alone --seeds 1 2 3 4 5 6 7 8 9 10 --jobs 3 --json <결과 폴더>/sweep/main.json --md <결과 폴더>/sweep/main.md`(브랜치는 `branch.*`). 원본은 `sweep/`에 있고 저장소 루트에서 `python -I results/2026-12-05/clean_wait_first_order/sweep/compare.py results/2026-12-05/clean_wait_first_order/sweep`로 30판 일치를 다시 볼 수 있다(판 수 · 필드가 하나라도 다르면 끝 코드 1). 이 브랜치 판은 위치 확인 정리(`_clean_placed`) 뒤 코드로 다시 돌렸다. 조건 `no_cleaner`가 자동으로 더해져 30판)을 main(`b5b850d8`, 작업 폴더 `wt/w5-cleanwait-main`)과 이 브랜치에서 돌려 json의 `runs` 30개를 비교했다. 판마다 `t_end` · `orders_end` · `guard_stops` · `stalled_at` · `min_gap` · `violations` · `i5_standing` · 운반 막힘 · 양보 사건 수 · `move_plans`까지 모두 같았고, `rows` 표도 같았다(차이 0판) |

판 표(두 쪽 같음): 청소 혼자(alone) 14/14줄, 덮은 비율 0.998, 첫 바퀴 110.5 s. default 12~14/14줄, 덮은 비율 0.983, 첫 바퀴 268.2 s, 지연 평균/최대 1.7/11.7 s, 최소 거리 0.165 m, 위반 0. 같은 판은 기본이 꺼져 있어 `on_work_seen`이 불려도 `_work_seen`을 보는 곳이 없으므로 같은 결과가 나온다. 이 판은 `ZoneWorld.step()`(`sim/fake_robots/fake_robots/world/world.py:170`)이 단계마다 `FleetManager.on_order_board(run_mode, 주문판)`을 부르므로 새 경로(`on_work_seen`)를 거친다. 다만 `alone`은 주문이 없고 기능이 꺼져 있어서 기다림은 일어나지 않는다. 켠 상태의 헤드리스 판은 돌리지 않았다.

## 3. 시험 수치

| 명령 | 결과 |
|---|---|
| `pc/fleet_core` 전체, 학원 브랜치 끝 `70898042` (`PYTHONUTF8=1 python -m pytest -q`) | 2002 통과, 7 xfail(학원 보고와 같음) |
| `pc/fleet_core` 전체, 시험 3개를 더한 뒤 | 2005 통과, 7 xfail (4분 18초). 관련 4개 파일(`test_zone_cleaning` · `test_params_validate` · `test_traffic_api` · `test_fms_boundary`)은 496 통과(앞 493 + 3) |

시험이 덮는 경계(켠 상태)

| 경계 | 시험 | 앞부터 있었나 |
|---|---|---|
| 주문 전에는 기다림(바퀴 · 이동 없음, `CLEAN_WAIT_ORDER` 한 번) | `test_with_clean_wait_first_order_the_lap_waits_for_the_first_order` | 있음 |
| 첫 주문이 보이면 바퀴 시작 | 같은 시험, `test_the_manager_hands_the_order_board_to_the_first_order_wait` | 있음 |
| 빈 주문판 알림은 기다림을 풀지 않음 | 같은 시험(`on_work_seen(False)`) | 있음 |
| 한 번 본 뒤 주문판이 비어도 다시 기다리지 않음 | `test_the_first_order_is_remembered_after_the_board_empties` | 있음 |
| STOP 중 첫 주문은 시작하지 않고 RUN이면 시작 | `test_the_first_order_does_not_start_a_lap_under_stop` | 있음 |
| 검증에서 버린 주문판(같은 주문 두 번)은 첫 주문이 아님 | `test_a_rejected_order_board_does_not_end_the_first_order_wait` | 있음(70898042) |
| 관제 재시작 때 첫 주문판에 열린 주문이 있으면 기다림 없이 바로 출발 | `test_a_restart_that_finds_an_open_order_starts_the_lap_at_once` | 이번에 더함 |
| run_mode가 잘못된 주문판은 첫 주문이 아님 | `test_an_order_board_with_a_bad_run_mode_does_not_end_the_first_order_wait` | 이번에 더함 |
| 새 관제는 앞 관제가 첫 주문을 봤어도 처음부터 다시 기다림(기억은 프로세스 안) | `test_a_new_manager_waits_again_even_after_an_earlier_one_saw_an_order` | 이번에 더함 |

더한 시험 3개는 구현을 바꾸지 않고 현재 동작을 고정한 것이라 처음부터 통과한다(실패 확인 대상이 아님). 코드는 바꾸지 않았다.

## 4. 남은 위험

1. [확정] 12-04 5차 판에서 "주문 전 기다림"은 실물에서 보지 못했다. 열린 옛 주문(HELD `O-20261204-0002-1`)이 첫 주문판에 이미 있어서 `CLEAN_WAIT_ORDER`가 나오지 않았고, 단위 시험으로만 확인했다. 실물 · Gazebo 확인이 없다.
2. [확정] 열린 옛 주문이 주문판에 남아 있으면 이 기능은 아무 일도 하지 않는다(관제를 띄우자마자 청소 시작). `_work_seen`은 "주문판에 무엇이든 있음"이고 주문 상태(HELD · 끝난 주문)를 가르지 않는다. 쓰려면 시작 점검표의 "central 주문판 먼저 비우기"(팀 `test/it-1205` 가이드)가 필수다.
3. [확정] 관제를 다시 띄우면 처음부터 다시 기다린다. 주문 처리 중에 관제만 재시작하고 주문판이 비어 있으면 청소는 새 주문까지 서 있다. 주문판에 열린 주문이 있으면 곧바로 출발한다(위 시험).
4. [확정, 12-05 검토에서 고침] 처음 구현은 기다림이 위치 확인보다 앞이라, 집도 청소 격자도 아닌 곳에 선 청소 로봇에게 `CLEAN_NOT_HOME` 대신 "집에서 기다린다"(`CLEAN_WAIT_ORDER`)를 알렸다. 위치 확인을 `_clean_placed`로 빼서 기다림 앞에서도 부른다. 끈 상태의 판단 순서는 그대로다(run_mode 기다림 → 바퀴 끝 → 위치 → 시작). 시험 `test_off_home_the_cleaner_says_not_home_with_or_without_the_first_order_wait`(고치기 전 켠 상태에서 실패 확인, 끈 상태는 앞부터 통과).
5. [추측] `/central/orders`가 늦게 들어오는(central이 늦게 뜨는) 판에서는 주문판이 오기까지 청소가 서 있다. `clean_wait_run_mode`(켜면 첫 운영 상태까지 기다림)와 함께 쓰면 두 조건이 모두 필요하다. 둘의 상호 작용 시험은 없다(각 조건이 독립된 `if`라 서로 막지 않는다는 것은 코드로만 확인).
6. [확정] 팀 저장소에는 같은 기능이 `test/it-1205`(`7a83c7b6`)에 따로 있다. 병합하면 두 저장소 구현이 같은 줄로 맞는지(그쪽은 시험 하나 더 있음) 확인해야 한다.

## 5. 병합할지 판단에 쓸 사실

- 기본이 꺼져 있고 끈 상태의 헤드리스 30판 결과가 main과 모두 같다. 운영 중인 기본 동작은 바뀌지 않는다.
- 코드 변경은 +21 −1줄, 파일 7개(코드 · 설정, 시험 · 문서 제외). 교통 층 API에 메서드 하나가 늘었다(`on_work_seen`).
- 켠 상태는 단위 시험 · 관제 입구 시험만 있다. 실물에서는 "첫 주문에 같이 출발"만 봤다.
- 쓸모는 12-05 통합 시험처럼 청소와 운반이 같이 도는 장면을 보고 싶을 때다. 그 시험 가이드가 판 전에 central 주문판을 비우므로(위험 2) 켜 둘 수 있다.
- 병합하려면 이 브랜치(`feat/clean-wait-first-order-2026-12-05`)나 학원 브랜치(`70898042`) 중 하나를 main에 병합하면 된다. 이 브랜치가 학원 브랜치 위에 시험 3개와 이 문서를 더한 것이다.
