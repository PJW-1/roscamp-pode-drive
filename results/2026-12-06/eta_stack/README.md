# ETA 쌓기: 출발 보정 잇기 · 후보 1(WORK 줄 미리 출발) · ETA 창구 헤드리스 결과 (2026-12-06)

브랜치 `feat/eta-stack-2026-12-06`, 바탕은 후보 3 브랜치 `feat/eta-plan-wait-2026-12-05`(`44f0b8bf`).
판은 헤드리스(가짜 로봇, `ZoneWorld`)만 돌렸다. Gazebo · 실물 판은 돌리지 않았다. 새 스위치는 모두 기본 끔이고 이 결과로 기본값을 바꾸지 않았다.

## 0. 후보 이름의 출처

- 후보 1 · 2 · 3은 Drive 문서 `1201-동결저장소_nav2fleet_다음_작업_순서_2026-11-24`(Google 문서 id `1I5aOPEBfb1SfDZZ5qpJ2PAu324dZVTBcBhNxzJ-x3uY`)의 순서 표 8~10번과 "후보 원문 (11-19 판에서 옮김)" 절이다. [확정] 읽어서 확인했다.
  - 순서 9 "후보 1 → WORK 줄: ETA로 미리 출발": B가 WORK로 가는데 앞 로봇 A가 Q2를 쥐고 있으면 B는 출발하지 못하고 주차 standby로 간다. B가 Q2까지 걸리는 시간이 A가 Q2를 비우는 시간 + 여유보다 길면 B를 바로 출발시키고, 가까이 왔는데 A가 아직 Q2를 쥐었으면 HALL에서 잠깐 세운다.
  - 순서 10 "후보 2 → WORK 줄: 먼저 도착할 로봇에게 Q2 넘기기(swap)": A가 Q2를 쥔 채 막히거나 느릴 때 도착 예정 시각으로 비교해 B가 확실히 앞서면 Q2 holder를 B로 바꾼다. "후보 1 다음에, sim에서 필요가 보일 때"라고 적혀 있다.
  - 순서 8 "후보 3 → 경로 비용의 고정 추정값을 ETA로"가 12-05의 `eta_from_plan` · `queue_spot_wait` 브랜치다.
- ETA 6 출발 보정값은 `feat/eta-speed-model-2026-12-05`(`bd3e554f`)의 `results/2026-12-05/eta_speed_model/README.md` 4.4절 제안이다: `eta_depart_s` 0.2, `eta_depart_turn_rps` 0.9, 순항 비율 1.0 그대로. 주말 보고서(`docs/home_weekend_2026-12-06.md`) 4절 1번이 "depart_s를 관제 ETA에 잇는 한 줄은 N4 병합 뒤에 넣기를 권한다"고 적었다.

## 1. 스위치

| 스위치 | 기본 | 하는 일 | 자리 |
|---|---|---|---|
| `eta_depart_s`, `eta_depart_turn_rps` | 0, 0(끔) | 관제 ETA `_eta_left_s`에 서 있는 로봇만 출발 시간(`routes.depart_s` = 고정 시간 + 첫 조각 방향으로 돌 각 / 각속도)을 더한다. 서 있음 = 받은 이동이 없음(goal 없음) 또는 base 끝에서 기다림(`mo.waiting`), 그리고 남은 첫 조각 시작점 `nav_goal_tolerance_m` 안. 끊김 때 base 끝 시간(`_left_s`, `_hold_base`)에는 더하지 않는다 | `leg_eta.py` `_depart_left_s`. 파라미터 자리는 `feat/eta-speed-model`의 `1f0ca228` · `c81bc33f`를 가져왔다 |
| `work_early`, `work_early_margin_s` | false, 2.0 s | 후보 1. 줄 스테이션(v7 WORK, 줄 `[Q1, Q2]`)으로 가는 로봇이 줄에 서지 않았고 꼬리 자리 Q2를 남이 쥐어 갈 자리가 없을 때, Q2를 쥔 로봇이 지나가며 비울 ETA(`_frees_in`, 후보 3과 같은 함수) + 여유가 내가 Q2에 닿을 ETA(`_eta_left_s`, ARRIVE, 출발 보정을 켰으면 그것 포함)보다 짧으면 Q2 앞에서 끝나는 가장 먼 조각 끝까지만 먼저 잡아 출발한다. Q2 노드는 지금 규칙(`_take`)대로 비어야 잡는다. 그 전에 base 끝에 닿으면 그 노드에서 선다(BASE_END_WAIT, 대기 그래프 `_wants`에 Q2를 바라는 것으로 들어간다). 조건이 안 맞으면 이 후보는 대기 기록 없이 넘어가 지금 후보(빈 자리, 제자리 대기, 주차)로 간다 | `work_early.py`, `turns.py` `_candidates`, `goals.py` `_grab` |

- d2 지도의 WORK는 줄 스테이션이 아니라(`queue: [W_Q]`, `line` 없음) `work_early`가 닿지 않는다. 줄 아닌 스테이션의 비슷한 기다림은 후보 3의 `queue_spot_wait`다.
- 후보 원문의 "fallback: 주차 칸을 '칸에서 Q2까지' 비용까지 더해 고르기"는 넣지 않았다.
- 후보 2(swap)는 하지 않았다. 7절.

## 2. 다른 기능이 부르는 ETA 창구

```python
ZoneTraffic.eta_to_point(robot: str, x: float, y: float, reach_m: float = 0.1) -> float | None
```

- 뜻: `robot`이 지금 route를 따라 점 `(x, y)`의 `reach_m` 안에 처음 들 때까지 남은 **주행** 시간(s). 이미 반지름 안이면 0. 구역 · 노드 · 도크를 기다리는 시간은 넣지 않는다.
- 계산: 그 edge 시작까지는 관제 ETA `_eta_left_s(m, route, i, ARRIVE)`(그래서 `eta_from_plan` · 출발 보정 스위치를 그대로 따른다), edge 안에서는 edge 선(nav_goal은 두 끝을 잇는 곧은 선)을 따라 반지름 원에 처음 드는 곳까지의 거리를 `eta_speed`로 나눠 더한다(점의 수선 발까지가 아니다: 곧은 길 1 m 앞 점, 반지름 0.1이면 0.9 m). 로봇이 있는 edge는 지금 조각(받은 cut)의 모든 edge 꺾은선에 투영해 찾고(`route.done`은 조각이 끝나야 넘어가므로), 그 자리 앞쪽만 찾는다. 이미 지나 반지름 밖에 있는 점은 `None`이다. 조각 안 뒤 edge를 달리는 중이면 뒤 edge의 시간은 `_eta_left_s` 대신 로봇 자리부터 edge 길이로 잰다(Codex 2회차 지적). 12-06 Codex 1회차 지적 3으로 고쳤다(처음에는 수선 발까지 재고, 수선 발을 지나 반지름 밖이면 0을 낼 수 있었다).
- `None`: 로봇이 없음 · 쓸 수 없음(격리 · 끊김) · route 없음(서 있음, 주차) · route가 낡음 · 남은 route가 점의 `reach_m` 안을 지나지 않음.
- 읽기만 한다. 시험 `test_the_eta_query_does_not_change_the_run`이 30 s 동안 매 tick 불러도 사건이 같음을 본다. [확정]
- 청소 로봇 시간 기반 만남("운반 로봇이 겹치는 점에 T s 안에 닿을 때만 비킨다")은 `t.eta_to_point(name, x, y, reach) is not None and ... <= T`로 부르면 된다. 운반 로봇이 route 없이 서 있으면 `None`이므로 "서 있는 로봇"은 따로 다뤄야 한다. [추측] 그쪽 설계에 맞는지는 그 작업에서 정한다.
- 자리: `pc/fleet_core/fleet_core/traffic/zone/eta_query.py`.

## 3. 판 조건

- 판 도구는 후보 3의 `results/2026-12-05/eta_plan_wait/run_compare.py` · `analyze.py`를 이 폴더로 복사해 `WORK_EARLY` 수를 더하고 갈래 이름을 바꿨다. 조건 · seed · 판 끝 · 표본 방식은 같다.
- 조건 4개(`default`, `no_cleaner`, `d2_default`, `d2_no_cleaner`) × seed 1~20 × 갈래 4개 = 320판. 코드는 `08c47542`(ETA 창구 `8804a622`를 넣기 전)다.
- 갈래: `off`(모두 끔), `dep`(`eta_depart_s=0.2 eta_depart_turn_rps=0.9`), `early`(`work_early=true`), `early_dep`(둘 다).
- 명령(저장소 뿌리, Git Bash, Windows Python 3.12): `bash results/2026-12-06/eta_stack/run_all.sh`. 표: `PYTHONUTF8=1 python results/2026-12-06/eta_stack/analyze.py results/2026-12-06/eta_stack/runs results/2026-12-05/eta_plan_wait/runs/runs_off.json > tables.md`.
  후보 3 판은 WSL Python에서 돌았고 이 판은 Windows Python에서 돌았다. 그래도 아래 R1처럼 사건 해시가 80판 모두 같다.
- 원본: `runs/runs_<갈래>.json`, 전체 표: `tables.md`.

## 4. 결과

### 4.1 회귀(끈 상태가 후보 3과 같은가)

- 이 브랜치 `off` 대 후보 3 `runs_off.json`: **80 / 80판 사건 해시 · `orders_end` · 멈춤 시각이 같다.** [확정]
- `dep` 대 `off`: 80 / 80판 사건 해시가 같다(아래 4.3). `early` · `early_dep` 대 `off`: d2 40판은 사건 해시가 같고 v7 40판은 모두 다르다(`WORK_EARLY`가 생기므로). [확정]

### 4.2 안전 · 주문 완료 시간

| 갈래 | 판 | 주문 끝난 판 | 멈춤 | 900 s 넘김 | 실패 사건 | 불변식 위반 | WORK_EARLY |
|---|---|---|---|---|---|---|---|
| off | 80 | 80 | 0 | 0 | 0 | 1 | 0 |
| dep | 80 | 80 | 0 | 0 | 0 | 1 | 0 |
| early | 80 | 80 | 0 | 0 | 0 | 1 | 105 |
| early_dep | 80 | 80 | 0 | 0 | 0 | 1 | 105 |

- 불변식 위반 1건은 네 갈래 모두 `d2_default` seed 4의 `I5_STANDING`이고 후보 3 README 4절의 그 판이다(main에도 있음). `early`는 d2에 닿지 않는다.

주문 완료 시간(짝지은 seed, 켬 − off, s):

| 갈래 | 조건 | 짝 | off 평균 | 차이 평균 | 표준오차 | 2 SE 안? | 판정(2 % 기준) |
|---|---|---|---|---|---|---|---|
| dep | 넷 모두 | 20씩 | – | 0.0 | 0.0 | – | 같음(판이 같다) |
| early | default | 20 | 203.7 | +0.6 | 3.5 | 예 | 같음, 차이 확인 못 함 |
| early | no_cleaner | 20 | 194.5 | +0.0 | 0.3 | 예 | 같음, 차이 확인 못 함 |
| early | d2 둘 | 20씩 | 242.2 · 246.7 | 0.0 | 0.0 | – | 같음(판이 같다) |
| early_dep | | | | early와 80 / 80판 같은 값 | | | |

- `early` 판별 차이: no_cleaner는 −2.1 ~ +1.1 s, default는 −27.2 ~ +29.2 s다. default의 큰 흔들림은 첫 `WORK_EARLY`(판 시작 15 s 무렵) 뒤 사건 차례가 갈라지고 청소 로봇과의 만남(비키기 · 접기)이 달라져 생긴다. [확정] seed 4 사건열을 비교해 봤다(15.8 s에서 갈라진 뒤 105 s에 pode1이 O_OUT에서 E-3 · Q2를 7 s 기다리는 동안 청소 로봇이 pode1 길에 접어 듦). 평균으로는 이득도 손해도 보이지 않는다.

### 4.3 ETA 오차(예측 − 실제, s)

| 갈래 | 묶음 | 표본 | 평균 오차 | MAE | 90 % |
|---|---|---|---|---|---|
| off | nav_goal 전체 | 26181 | −3.196 | 3.202 | 6.150 |
| off | 경로 0.1 m 넘게 김 | 1277 | −6.300 | 6.300 | 8.800 |
| off | 고정 경로 | 24950 | −0.702 | 0.753 | 2.300 |
| dep | (세 묶음 모두 off와 같은 값) | | | | |
| early | nav_goal 전체 | 26227 | −3.216 | 3.221 | 6.150 |
| early | 경로 0.1 m 넘게 김 | 1277 | −6.327 | 6.327 | 8.850 |
| early | 고정 경로 | 24872 | −0.690 | 0.740 | 2.250 |
| early_dep | (early와 같은 값) | | | | |

- 판정(5 % 기준): dep 대 off, early 대 off, early_dep 대 early 모두 nav_goal 전체 · 긴 경로 묶음 "같음". early의 작은 차이는 판이 갈라져 표본이 바뀐 것이다(표본 수가 다르다).
- **출발 보정은 헤드리스에서 ETA 값도 판도 바꾸지 못했다.** 까닭:
  1. 판 도구는 "지금 받은 조각이 있는" 로봇만 표본으로 잰다(`current_cut`). base 끝에서 기다리는 로봇은 그 조각을 다 끝내 받은 조각이 없고, goal 없이 서 있는 로봇도 없다. 그래서 출발 보정이 붙는 서 있는 로봇은 표본에 들지 않는다. [확정] `run_compare.py` `current_cut`과 `_depart_left_s`의 조건을 맞대어 봤다.
  2. 판단에서 서 있는 로봇의 `_eta_left_s`를 쓰는 곳은 차선 차례 ETA(`goals.py` `_take`)와 `work_early`뿐이다. `move_orders`의 늘리기 시점은 base 끝 대기 중이면 시간 조건을 건너뛰고, 후보 3 `_frees_in`은 기다리는 주인을 보지 않는다. [확정] 호출 자리를 읽었다. v7 차선(EXPRESS)은 W에서 달려 들어가므로 출발 보정이 붙지 않았다고 본다. [추측]
  3. `work_early`에서도 판정 여유가 늘 커서 출발 보정이 결정을 바꾸지 않았다: `early_dep`과 `early`는 80판 모두 `orders_end` · 사건 수가 같고, 사건 해시 차이는 `WORK_EARLY` 내용의 "arrives in X s" 숫자뿐이다(no_cleaner seed 2 사건열 diff로 확인, 9.7 → 9.9 s 등). [확정]
  4. 가짜 로봇에는 출발 지연 · 출발 회전이 없다. 출발할 때 방향을 바로 바꾼다(`sim/fake_robots/fake_robots/world/nav_goal.py:105`, `runs.py:173`). 그래서 헤드리스로는 보정값이 맞는지 잴 수 없다. [확정]
- 따라서 이 판은 "출발 보정을 켜도 끈 판과 같다(안전)"는 것만 보여 준다. 보정이 ETA를 낫게 하는지는 실물 기록(서 있다 출발하는 표본을 재는 도구)으로 봐야 한다.

### 4.4 `WORK_EARLY`가 실제로 한 일

- 105회는 모두 v7(default 52, no_cleaner 53)이다. 사건 내용(no_cleaner · default seed 1~20을 다시 돌려 모은 것)에서 "freed in"(A가 Q2를 비울 ETA)이 0.0 s인 것이 절반 남짓이다: 105회 가운데 55회가 0.0 s, 나머지 50회는 평균 3.8 s · 최대 8.1 s다. 도착 ETA는 9.6 ~ 16.4 s다(`work_early_events.txt`, `trace.py`로 모음).
- 0.0 s인 경우는 판 시작 장면이다(두 대가 거의 같이 WORK를 받음). A가 P-2 → E-2 → E-3 → Q2 사슬(한 nav_goal 조각)을 다 갈 때까지 E-3 노드를 쥐므로, B(P-3)는 A가 Q2에 닿은 뒤에야 E-3까지 잡을 수 있다. 그때는 이미 Q2를 비우는 중이라 이득은 1 s 남짓이다(단위 시험 장면: Q2 도착 23.9 → 22.8 s). [확정] 시험 `test_on_the_second_robot_starts_before_q2_is_free_and_gets_there_sooner`와 사건열.
  - **느슨하게 한 기준:** 이 시험은 처음에 "3 s 넘게 일찍 닿는다"(`_at_q2(on) < _at_q2(off) - 3.0`)로 썼고, 처음 돌렸을 때 22.8 대 23.9로 실패했다. 까닭(A가 사슬을 끝낼 때까지 E-3을 쥠)을 사건열로 확인한 뒤 "0.5 s 넘게"로 낮췄다. 3 s 판은 커밋하지 않았다(`08c47542`가 처음부터 0.5 s다). 그래서 이 시험은 이 장면에서 미리 출발이 일어나고 조금 일찍 닿는다는 것만 보이고, 큰 이득을 보이지 않는다.
- 나머지는 B가 출고(O)를 마친 직후다. 끄면 B는 주차 standby로 가다가 Q2가 비면 돌아선다(`_leave_standby`). 켜면 Q2 쪽으로 가서 O_OUT 등에서 선다. 주문 시간이 같게 나온 것은 지금 standby 돌아서기가 이미 이 이득의 대부분을 가져가기 때문으로 본다. [추측]
- ETA 비교(도착 ETA ≥ 비울 ETA + 2 s)는 한 번도 결정을 가르지 않았다: 도착 ETA − 비울 ETA가 가장 작은 경우도 3.7 s로 여유 2 s를 넉넉히 넘었다. 비교가 출발을 늦췄다면 문턱을 막 넘은 2.0 s 근처 값이 나와야 하므로, 출발 시각은 ETA 비교가 아니라 다른 조건(E-3 등 앞 노드가 풀림, B가 출고를 마침)이 정했다. 조건이 막는 경우가 판에 없었으므로 여유 값(`work_early_margin_s`)은 판에서 시험되지 않았다(단위 시험 `..._margin_too_large_...`만). [확정]

## 5. 시험

- 새 시험 `pc/fleet_core/test/test_zone_eta_stack.py` 18개. 모두 시험을 먼저 쓰고 고치기 전에 돌려 실패를 봤다:
  출발 보정 3건 실패(값이 안 더해짐) → `96caa414`, work_early 3건 실패(파라미터 없음) → `08c47542`, ETA 창구 4건 실패(메서드 없음) → `8804a622`.
- Codex 1회차 고침(12-06): 지적 1 새 키 없는 옛 파일 읽기(`test_params_validate.py::test_a_file_without_the_new_eta_keys_loads_with_the_defaults`, 고치기 전 `missing keys` 실패), 지적 2 버린 미리 출발 후보의 기다림 기록(`test_a_discarded_early_candidate_leaves_the_grant_waiting_record_as_off`, 고치기 전 `{'pode2': ('E-3', 'Q2')} == {}` 실패), 지적 3 반지름에 처음 드는 곳(`test_the_eta_is_to_the_first_entry_into_the_radius_not_to_the_projection` · `test_a_point_already_passed_outside_the_radius_has_no_eta`, 고치기 전 8.33 대 7.50 s, 0.0 대 None 실패). 지적 3으로 `test_the_eta_to_a_node_ahead_...`의 기대값도 "Q1까지"에서 "Q1 반지름 0.05에 처음 드는 곳까지"로 바꿨다(q_step 끝이 원호라 범위로 잰다).
- `pc/fleet_core` 전체: `cd pc/fleet_core && PYTHONUTF8=1 python -m pytest -q -p no:cacheprovider` 결과 2144 passed, 7 xfailed(Windows, `8804a622`). Codex 1회차 고침 뒤 2146 passed, 7 xfailed(`6ee4686c`). 지적 2 고침 뒤 early 갈래 80판을 다시 돌렸고 80 / 80판 사건 해시 · `orders_end`가 고치기 전과 같아 4절 숫자는 그대로다(끈 갈래는 고친 길에 닿지 않는다).
- `test_tuck.py` 두 시험은 Windows 기본 인코딩(cp949)으로 한글 파일을 읽다 실패한다. `PYTHONUTF8=1`이면 통과한다. 이 변경과 상관없다. [확정]

## 6. 한계

- 헤드리스만. 출발 보정은 4.3대로 헤드리스가 잴 수 없다.
- 운반 3대 판 없음. WORK 줄 경합은 운반 대수가 늘면 잦아질 것이다. [추측]
- `work_early`로 선 자리는 Q2 앞 조각 끝이라 E-x(충전 칸 입구)나 O_OUT(출고 나가는 길목)이 될 수 있다. 후보 원문은 "잠깐 서는 곳이 E-x가 되지 않게"를 주의로 적었다. 이번 코드는 막지 않았다. 판에서는 실패 · 멈춤 · 위반이 늘지 않았지만 E-x에 서는 동안 그 칸으로 들어가려는 로봇은 기다린다.
- `eta_to_point`의 nav_goal edge 안 거리는 곧은 선이다. 실제 경로(`eta_from_plan`)는 edge 시작까지의 `_eta_left_s`에만 들어간다.
- **고침-검토 3회를 채우고 남긴 `eta_to_point` 결함 둘(12-06 Codex 3회차, 고치지 않음).** 주 세션이 코드에서 둘 다 확인했다. [확정]
  1. 한 조각 안 경로가 자기 자신과 엇갈리면(`(-1,0)→(1,0)` 뒤 돌아서 `(0,1)→(0,-1)`), 로봇이 두 번째로 `(0,0)`에 와도 `_nearest`(`eta_query.py:88`)가 거리가 같은 앞쪽 조각을 골라 첫 edge에 투영한다. 그러면 이미 지난 `(0.5,0)`에 양수 ETA가 나온다. 지금 자리만으로는 두 번 지남을 가를 수 없어 진행 정보가 필요하다. 이 경기장의 lane 조각은 보통 자기와 엇갈리지 않는다. [추측]
  2. `eta_from_plan`을 켜고 한 조각에 nav_goal edge가 여럿일 때, 로봇이 첫 edge에서 둘째 edge로 넘어가면 뒤 edge 점의 ETA가 보고된 경로 길이(`_eta_left_s`)에서 edge 곧은 길이(`travel_s`, `eta_query.py:62` 아래 갈래)로 바뀐다. 보고 경로가 경계 바로 뒤에서 돌아가면 그 순간 돌아가는 시간이 통째로 빠진다.
  - 지금 이 창구를 부르는 관제 코드는 없다(시험만 부름, G9b ①은 자체 `_first_meet`를 씀). 그래서 동작에는 영향이 없고, 쓰는 쪽이 생기기 전에 고쳐야 한다. 8절 6번.

## 7. 후보 2를 하지 않은 까닭

- 바꾸려면 달리고 있는 A에게서 Q2 노드 허락을 빼앗고 A의 base를 Q2 앞에서 끊어야 한다(취소나 갱신, 그 뒤 A의 갈 곳 다시 고르기). 쥔 자원을 거두는 길은 지금 막힘 처리(`blocked_mark_s` 10 s 뒤 route 버림)뿐이고, 새로 만들면 안전 확인이 커진다.
- 후보 원문도 "후보 1 다음에, sim에서 필요가 보일 때"라고 했다. 이번 헤드리스 판에서 A가 Q2를 쥔 채 막혀 B가 오래 기다린 장면을 따로 세지 않았다. 필요가 있는지부터 세는 것이 순서다. [추측]

## 8. 정할 것

1. `work_early`를 켤지: 헤드리스에서 안전 지표는 같고 주문 시간 이득은 보이지 않았다(no_cleaner +0.0 ± 0.3 s, default +0.6 ± 3.5 s). 켤 근거가 약하다. 운반 3대나 Gazebo 판을 볼지.
2. `work_early`로 E-x · O_OUT에 서는 것을 막을지(막으면 판 시작 장면 이득은 사라진다).
3. 출발 보정(0.2 s, 0.9 rad/s)을 켤지: 헤드리스로는 판정할 수 없다(4.3). 켜도 헤드리스 판은 그대로였다. 실물에서 서 있다 출발하는 표본의 ETA 오차를 재는 도구를 만들지.
4. 후보 2를 할지: 먼저 "Q2 holder가 막혀 다른 로봇이 기다린 시간"을 헤드리스 · 실물 기록에서 셀지.
5. `eta_to_point`를 청소 비키기 쪽이 쓸 때 서 있는 운반 로봇(`None`)을 어떻게 볼지.
6. `eta_to_point`의 남은 결함 둘(6절: 자기와 엇갈리는 조각, `eta_from_plan` 켰을 때 조각 안 edge 경계에서 ETA가 튐)을 고칠지: 고침-검토 3회를 채워 멈췄다. 이 창구를 쓰는 기능(청소 비키기 등)을 넣기 전에 고쳐야 한다.
