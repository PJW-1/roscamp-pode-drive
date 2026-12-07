# 도킹 받아들이기 도구 dock_check (12-07)

도킹 노드(`/podeN/dock` 액션 서버)가 약속대로 동작하는지 관제 쪽에서 한 번에 확인한다.
규칙의 원문은 `spec_vision_dock_1207.md`의 "도킹 3절"(R10 취소, R11 조용함, R12 진행 알림, 4.0-2, 4.0-3).

## 사용법

```
python3 tools/real_pode/dock_check.py --robot pode1 --dock WORK [--cancel-after 2]
```

- 도메인 · 디스커버리 설정은 셸 환경을 그대로 쓴다(도구 안에서 바꾸지 않음). 실물에서는 `source tools/real_pode/pc_env.sh` 뒤에 돌린다.
- 그 밖의 인자: `--timeout`(결과 대기, 기본 120 s), `--wait-s`(서버를 세기 전 그래프 대기, 기본 4 s), `--quiet-s`(결과 뒤 cmd_vel 관찰, 기본 5 s, 5 s 미만은 거절).
- 항목마다 `PASS <항목>: ...` / `FAIL <항목>: ...` 한 줄. 하나라도 FAIL이면 종료 코드 1, 모두 PASS면 0.
- 서버가 1개가 아니거나, 목표가 거절되거나, 시간 안에 결과가 안 오면 FAIL로 찍고 끝낸다. 끝날 때 목표가 남아 있으면 취소한다.
- `cmd_vel` 구독은 목표를 보내기 전에 만들고, 받을 때마다 단조 시각을 적는다. 결과 도착 시각부터 `--quiet-s` 안에 온 것만 세며, 창 끝까지 관찰하지 못하면 FAIL이다.
- 목표 응답이 10 s 안에 없으면 5 s 더 기다려, 늦게 받아들여졌으면 취소하고 FAIL로 끝낸다.

## 항목

| 항목 | 모드 | PASS 조건 |
|---|---|---|
| 서버 | 항상 | `/podeN/dock` Dock 서버가 노드 1개(노드 이름을 찍음) |
| 목표 | 항상 | 목표가 받아들여짐 |
| 피드백 | 기본 | phase를 1개 이상 받음(받은 차례대로 찍음) |
| 결과 | 기본 | 상태 SUCCEEDED, success=true (error_x_cm, error_y_cm, error_yaw_deg를 찍음) |
| 취소 | `--cancel-after N` | 목표를 받고 N 초 뒤 취소 → 응답 코드 ERROR_NONE이고 goals_canceling에 내 goal_id가 있음, 상태 CANCELED, success=false |
| 조용함 | 항상 | 결과 도착 시각부터 5 s(이상) 동안 `/podeN/cmd_vel` 0개, 창을 끝까지 관찰함 |

## 대역 `real_dock_wait`로 돌린 결과

시험 환경: 도메인 65, localhost 한정. 대역은 `ros2 run fake_robots real_dock_wait_node`(robots=pode1, scenario real_two_orders, map v7)이고, `/pode1/state`로 WORK 도크 자세를 0.1 s마다 낸다.

```
$ python3 tools/real_pode/dock_check.py --robot pode1 --dock WORK
PASS 서버: 1개, 노드 /real_dock_wait
PASS 목표: dock_id=WORK 받아들여짐
  phase: APPROACH
  phase: ALIGN
  phase: DONE
PASS 피드백: APPROACH -> ALIGN -> DONE
PASS 결과: 상태 SUCCEEDED, success=True, error_x_cm=0.0, error_y_cm=0.0, error_yaw_deg=0.0
PASS 조용함: 결과 뒤 5 s 동안 cmd_vel 0개 (0개여야 함)
exit=0

$ python3 tools/real_pode/dock_check.py --robot pode1 --dock WORK --cancel-after 2
PASS 서버: 1개, 노드 /real_dock_wait
PASS 목표: dock_id=WORK 받아들여짐
  phase: ALIGN
  취소 보냄 (응답 코드 0)
PASS 취소: 취소 응답 코드 0, goals_canceling에 내 목표 있음, 상태 CANCELED, success=False (받아들임 · 목록에 있음 · CANCELED · success=false여야 함)
PASS 조용함: 결과 뒤 5 s 동안 cmd_vel 0개 (0개여야 함)
exit=0
```

대역은 취소를 받아들이고 CANCELED, success=false로 끝냈다. 대역 때문에 실패한 항목은 없었고, 대역에서 고친 것도 없다.
대역의 phase는 APPROACH, ALIGN, DONE이다. 실제 도킹 노드의 phase 이름은 SEARCH … SETTLE이며 도구는 이름을 가리지 않는다.

## 일부러 실패시킨 시험

시험 파일 안의 작은 가짜 서버로 도구가 실패를 잡는지 확인했다.

```
$ (결과 뒤 cmd_vel을 내는 가짜 서버) dock_check.py --robot pode1 --dock WORK --quiet-s 5
PASS 서버: 1개, 노드 /noisy_dock
PASS 목표: dock_id=WORK 받아들여짐
  phase: MOVE
PASS 피드백: MOVE
PASS 결과: 상태 SUCCEEDED, success=True, error_x_cm=0.0, error_y_cm=0.0, error_yaw_deg=0.0
FAIL 조용함: 결과 뒤 5 s 동안 cmd_vel 3개 (0개여야 함)
exit=1

$ (서버 둘) dock_check.py --robot pode1 --dock WORK
FAIL 서버: 2개 (1개여야 함) ['/noisy_dock', '/quiet_dock']
exit=1

$ (서버 없음) dock_check.py --robot pode9 --dock WORK
FAIL 서버: 0개 (1개여야 함) []
exit=1
```

## 시험

- `tools/test/test_dock_check.py`: 판정 함수 단위 시험(서버 0 · 2개, 결과 뒤 cmd_vel 1개, 취소 뒤 success=true, 정상), 대역 통과(일반 · 취소), 가짜 서버 실패(조용함 · 서버 둘 · 서버 없음 · 늦게 받아들여진 목표 취소), `--quiet-s` 5 미만 거절, 취소 응답의 goals_canceling 확인.
- `tools/test/test_script_help.py`에 `real_pode/dock_check.py` 도움말 시험 추가.
- ROS 시험은 `DOCK_CHECK_TEST_DOMAIN`(기본 65)의 격리 도메인에서 돈다. ROS가 없으면 건너뛴다.

## 남은 것

- 실제 도킹 노드(`/podeN/dock_server`)로는 아직 돌리지 않았다. 넘겨받으면 위 명령으로 돌린다.
