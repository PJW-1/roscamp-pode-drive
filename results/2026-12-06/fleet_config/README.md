# N14 관제 설정 정리 (2026-12-06)

## 바뀐 것
1. **팔마다 swap 제한 시간.** 새 선택 키 `swap_timeout_by_arm`(팔 서버 이름 -> 초, 예 `{arm_ship: 60.0}`)을 넣었다. `pc/fleet_core/fleet_core/arm/jobs.py`의 `check_timeouts`가 swap 작업의 서버(`arm_ship`) 이름으로 이 표를 먼저 찾고, 없으면 지금까지처럼 `swap_timeout_s` 하나를 쓴다. 채우기(fill) 제한 시간 `fill_timeout_s`는 건드리지 않았다. 키가 없는 옛 파일도 읽힌다(OPTIONAL). 값은 이름이 문자열이고 시간이 0보다 큰 유한 숫자여야 하며, 아니면 `load_params`가 `swap_timeout_by_arm`을 말하며 거부한다.
2. **실물 제안 설정 파일** `pc/fleet_core/fleet_core/data/fleet_params_real.yaml`을 새로 만들었다. 기본 파일과 `battery_low_pct` 한 줄(과 주석)만 다르다. `test_params_real.py`가 이를 고정한다.
3. 시험: `test_arm_jobs.py`(팔 덮어쓰기 3개), `test_params_validate.py`(검사 9개), `test_params_real.py`(2개).

## 기본값은 그대로다
- `fleet_params.yaml`은 한 글자도 바꾸지 않았다. `swap_timeout_s: 60.0`, `battery_low_pct: 0.0`이 그대로다. [확정] `test_the_default_file_keeps_the_battery_cut_off_off`와 `test_a_swap_uses_the_global_limit_when_no_arm_override_is_set`가 고정한다.
- 덮어쓰기 표를 주지 않으면 동작이 전과 같다(표는 기본 빈 표).

## 실물 설정 파일은 어느 것인가
- [확정] 실물 전용 파일이 원래는 없었다. 실물 관제도 시뮬과 같은 `fleet_params.yaml`을 읽는다: `pc.launch.py:69`가 `params_file`(기본 빈 값, `pc.launch.py:110`)을 노드에 주고, `fleet_manager_node.py:149`가 `load_params(값 or None)`을 부르며, 비면 `params.py:186`이 `DEFAULT_PARAMS`(`data/fleet_params.yaml`)를 쓴다. 가상 로봇 쪽도 같다(`sim/fake_robots/fake_robots/common.py:57`).
- 그래서 제안값을 둘 자리로 `fleet_params_real.yaml`을 새로 만들었다. 실물에서 `pc.launch.py ... params_file:=<저장소>/pc/fleet_core/fleet_core/data/fleet_params_real.yaml`로 줄 때만 쓰이고, 주지 않으면 아무것도 바뀌지 않는다. 기본 launch는 고치지 않았다. 사용자가 실물 시작 절차에 이 인자를 넣을지 정해야 한다.

## 제안과 이유
### arm_ship swap 제한 시간: 제안 없음
- "Phony README"(동작 하나 최대 45 s, 두 단계)를 저장소에서 찾지 못했다. 찾은 범위: 저장소 전체의 `Phony`(문서 3개와 `ArmState.msg`의 이름 표기뿐), `arm/`(arm_control, arm_vision), `iponic.repos`(pinky_pro 하나뿐), `docs/`, `tools/`. 팀 저장소는 규칙상 열지 않았다. [확정]
- 근거가 없어 숫자를 만들지 않았다. 참고로 만약 README가 맞다면 단순 계산은 45 s x 2단계 = 90 s이고 현재 60 s는 그보다 짧다 [추측: 두 단계가 순서대로 최대 시간을 쓴다고 가정]. 그러나 "최대"가 한 동작인지 한 단계인지도 확인하지 못했으므로 값은 정하지 않는다. README를 받으면 `fleet_params_real.yaml` 끝의 주석 예시 `swap_timeout_by_arm: {arm_ship: ...}`를 켜면 된다. 여유는 `robot_timeout_settle_s`(30 s)와 별개로 정해야 한다: 제한 시간이 지나면 고장이 아니라 "결과 모름"으로 취소하고 30 s 기다린다.

### 배터리 하한: `battery_low_pct` 20.0 (실물 파일에만)
- 동작 [확정]: `traffic/zone/progress.py:_note_battery`는 보고 배터리가 0보다 크고 `battery_low_pct` 이하이면 로봇에 충전 표시(`charge=True`)를 달고 `ROBOT_BATTERY_LOW`(WARN)를 남긴다. `battery_charged_pct`(80) 이상이 되면 표시를 지우고 `ROBOT_CHARGED`를 남긴다(20~80 사이에서는 변화 없음). 표시가 있는 로봇은 `calls.py:123`에서 새 호출 후보가 아니다(이미 호출을 받아 도크로 가는 중인 로봇만 예외). 값 0 이하이거나 배터리 0 이하(모르는 값)면 아무 것도 안 한다. 시험: `test_zone_plumbing.py`의 배터리 세 개.
- 12-04에 5 %인 로봇이 출고 호출을 받은 것은 기본 0(끔) 때문으로 보인다 [추측: 그날 기록을 다시 열지 않았다. 기본값과 코드로는 설명된다].
- 20 %는 [추측]이다. 핑키 방전 곡선 실측이 없어 시험과 Gazebo 시나리오(`gz_v7_random.yaml`)가 쓰는 값을 골랐다. 80 %(`battery_charged_pct`)와 이어 폭 60 %p라 경계에서 깜빡이지 않는다.
- 주의 [확정]: 이 기능은 로봇을 충전기로 보내지 않는다. 하한 이하 로봇은 서 있는 자리에서 호출만 못 받고, 사람이 충전해 80 %를 넘겨야 다시 받는다(설정 주석의 "충전 자리로 간다"는 코드와 맞지 않아 실물 파일에서 고쳐 썼다. 기본 파일의 그 주석은 건드리지 않았다). 운반 로봇이 둘뿐이라 한 대가 빠지면 처리량이 반이 된다. 배터리 토픽 단위(0~100)는 STATUS.md 12-02 항목의 확인 절차를 먼저 한다.

## 되돌리는 법
- 실물 파일을 안 쓰기: `params_file:=` 인자를 빼면 기본 `fleet_params.yaml`(끔)로 돌아간다. [확정]
- 실물 파일 안에서 끄기: `pc/fleet_core/fleet_core/data/fleet_params_real.yaml`의 한 줄
  `battery_low_pct: 20.0` 을 `battery_low_pct: 0.0` 으로 바꾼다(`test_params_real.py`의 `CHANGED`도 맞춰 지운다).
- 팔 덮어쓰기: 표를 비우거나 줄을 지우면 전과 같다. 코드 되돌리기는 이 브랜치의 커밋 되돌리기.

## 확인
- `cd pc/fleet_core; PYTHONPATH=. python -m pytest test -q` 결과는 보고에 적었다.
