# 머리 없는 묶음 시험: 관제 + 에이전트 경로 배관 확인 (2026-12-22, 가짜 모델)

**가짜 응답: 성능 아님.** 이 폴더의 에이전트 판은 모두 FakeModel(네트워크 없음, 상태만 보고 정해진 순서로 도구를
고름)의 답이다. 에이전트가 잘 푸는지는 이 결과로 말할 수 없다. 여기서 보는 것은 (1) 장면 → 관제 → Advisor(Strands ·
MCP) → 도구 검사 → 관제 명령 → 풀림 확인 경로가 끝까지 도는지, (2) 기억(서로 다른 판에서 두 번 성공한 방법은 LLM
없이 바로 씀)이 판이 쌓일수록 호출을 줄이는지, (3) 같은 장면을 룰 복구만으로 돌린 결과다.

- 도구: `tools/agent_recovery/headless_batch.py`, 장면: `pc/fleet_core/test/agent_scenes.py`
- 판: `fake_runs3/` = `--runs 3 --workers 4`(장면마다 에이전트 3판 + 룰만 1판), 커밋 2a0b95153에서 돌림
- 판마다 `agent_run_id=<장면>-r<n>`, 장면마다 기억 파일 하나(`fake_runs3/memory/<장면>.jsonl`)를 이어 씀
- 세계 시간 상한 120 s. "풀림" = pode1 호출(출고)이 그 안에 성공. F3은 청소 로봇이 맡겨지지 않고(맡음 0) 룰 복구로
  줄을 이어 청소하면 풀림
- 닿음: 하네스에는 닿음 판정이 없다. 걸음마다 로봇 몸 가장자리와 상자 · 사람 · 다른 로봇 · 진열대 · 벽 사이 가장 가까운
  거리를 재고 음수면 닿음으로 적는다(로봇은 것 앞 0.05 m에서 서고, 진열대 · 벽은 겹치는 걸음을 막는다)

## 다시 돌린 판 `fake_runs3b/` (Codex 지적 일곱 고친 뒤, 커밋 5ab1cbe6c) — 가짜 응답: 성능 아님

고친 것: 근접 정지(near_stops) 열, F3은 상자를 놓은 그 줄을 청소해야 풀림(아니면 skipped), 걸린 시간은 두 방식 모두
장면 시작부터. 아래 `fake_runs3/` 절의 F3 "풀림 예"는 다른 줄을 청소한 것을 센 잘못이다(3b에서 F3은 4판 모두 skipped).

칸 = `요청 수 / 근접 정지(에이전트 goal 걸음)`, 룰 줄 = 룰만 판의 근접 정지(룰 goal 걸음). 걸음 하나 0.1 s.

| 판 | F1 | F2 | F3 | F4 | F5 | F6 | F7 | P1 | P2 | 합계 |
|---|---|---|---|---|---|---|---|---|---|---|
| 1 | 6 / 0 | 2 / 0 | 0 / 0 | 1 / 0 | 3 / 263 | 7 / 498 | 7 / 0 | 1 / 0 | 3 / 0 | 30 / 761 |
| 2 | 6 / 0 | 2 / 0 | 0 / 0 | 1 / 0 | 3 / 263 | 7 / 498 | 7 / 0 | 1 / 0 | 3 / 0 | 30 / 761 |
| 3 | 6 / 0 | 0 / 0 | 0 / 0 | 0 / 0 | 3 / 263 | 7 / 498 | 4 / 0 | 0 / 0 | 3 / 0 | 23 / 761 |
| 룰만 | - / 0 | - / 101 | - / 252 | - / 0 | - / 101 | - / 702 | - / 303 | - / 43 | - / 101 | - / 1603 |

- 에이전트 goal의 근접 정지는 F5(263걸음, 가짜 move_to가 진열대 너머 keepout_exit로 곧게 가다 진열대 앞에서 막힘)와
  F6(498걸음, 같은 move_to와 관제가 받아들인 후진이 뒤 상자 앞에서 막힘)에만 있다. 닿음은 모두 "아니오"지만
  실물이라면 이 명령들은 진열대 · 상자로 몰았을 것이다(의심 결함 1 · 2).
- 룰 goal의 근접 정지에는 원래 길에서 것 앞에 서 있는 정상 걸음도 든다(막힌 채 기다린 시간). 위험한 명령의 수가 아니다.
- F3은 에이전트 대상 아님: 4판 모두 막힌 줄을 건너뜀(skipped), 풀림 아님. 맡음 0.
- 걸린 시간(장면 시작부터, 성공 판): 에이전트/룰 — F2 24.3/34.3, F4 14.2/실패, F5 88.1/53.3, F7 85.9/59.2,
  P1 23.4/21.3, P2 55.1/32.7 s. 판별 세부는 `fake_runs3b/table.md`.

## (앞 판) `fake_runs3/` 판 순서 대 LLM 호출(가짜 모델 요청 수) — 가짜 응답: 성능 아님

| 판 | F1 | F2 | F3 | F4 | F5 | F6 | F7 | P1 | P2 | 합계 |
|---|---|---|---|---|---|---|---|---|---|---|
| 1 | 6 | 2 | 0 | 1 | 3 | 7 | 7 | 1 | 3 | 30 |
| 2 | 6 | 2 | 0 | 1 | 3 | 7 | 7 | 1 | 3 | 30 |
| 3 | 6 | 0 | 0 | 0 | 3 | 7 | 4 | 0 | 3 | 23 |

3판째에 기억이 네 장면(F2 · F4 · P1 · F7)에서 판단을 맡았다(F2 · F4 · P1은 요청 0). 기억은 풀린 방법만 세므로
한 번도 풀지 못한 장면(F1 · F6)과 가짜 모델의 첫 답으로 풀지 못한 장면(F5 · P2)은 줄지 않는다.
판마다 세부(판단 출처 · 넘김 · 걸린 시간 · 가장 가까운 거리)는 `fake_runs3/table.md`, 원 기록은 `fake_runs3/runs.jsonl`.

## 결과 요약(가짜)

| 장면 | 에이전트 3판(가짜) | 룰만 |
|---|---|---|
| F1 금지 구역 띠 안 멈춤 | 3판 모두 못 풂(move_to 셋 모두 nav_goal로 나가 계획기 모형이 시작 못 함 → tries 넘김 둘) | 못 풂(STALLED) |
| F2 홀 상자 | back_up 0.06은 다시 막힘, 둘째 판단 move_to(빈 점)로 풂. 3판째 기억(move_to)이 바로 풂 | 풂 |
| F3 청소 줄 상자 | 맡음 0(설계대로), 룰이 줄을 미루고 다음 줄 청소(그 줄은 건너뜀 — 3b에서 바로잡음: 풀림 아님) | 같음 |
| F4 자세 2.5 cm | 풂(relocalize), 3판째 기억 | 못 풂(NAV_ABORTED 되풀이) |
| F5 급행 막힘 | 가짜 첫 답 move_to(진열대 너머 출구) 실패 → 넘김 뒤 룰의 막힘 표시 · 돌아가기로 풂 | 풂 |
| F6 앞뒤 상자 | 못 풂(넘김 둘) | 못 풂(BLOCKED) |
| F7 고장 로봇 앞 | 첫 맡음: make_way 거절 → back_up · move_to · back_up 모두 못 풂, 넘김(tries). 둘째 맡음에서 move_to로 풂 | 풂 |
| P1 지나가는 사람들 | 풂(wait), 3판째 기억 | 풂 |
| P2 서 있는 사람 | detour → 같은 사람에 다시 막힘 → 넘김 뒤 룰이 풂 | 풂 |

모든 판에서 닿음 없음. 가장 가까운 거리는 F5 에이전트 판의 0.004 m(진열대): 가짜 첫 답 move_to가 진열대 너머 점이라
로봇이 진열대 쪽으로 곧게 가다 하네스에 막혀 섰다(아래 의심 결함 2). 하네스 구역 불변식 위반 0.

## 장면을 어떻게 만들었나

모두 d2 지도(F3만 v7, 청소 로봇이 v7에 있다), 운반 로봇 pode1의 출고(OUTBOUND) 호출. 세계는 `SceneWorld`:
것(상자 · 사람 · 고장 로봇)의 실제 반지름, 막혀 서면 앞의 가장 가까운 것의 가장자리 점과 종류를 보고, 사람은 pode1
카메라 추적(`agent_tracks`, map 좌표, valid), 사람이 아닌 것은 2.5 cm 치명 칸 costmap으로 `on_costmap`에 넣는다.

- F1: pode1을 (0.12, 0.745)에 둔다. 홀(HALL) 바닥이지만 WORK_DOCK 사각형을 몸 반폭만큼 덧댄 금지 구역 띠 안이다
  (급행 · 도크 구역 밖). 관제는 여기서 N_E로 nav_goal을 보낸다. 계획기 모형(`nav_goal_blocked_in_keepout`):
  몸 중심이 금지 칸이면 nav_goal 조각은 나아가지 않는다(follow_path · 후진은 간다). prompts.py 알려진 고장 1의
  "planner cannot start from a forbidden cell"을 그대로 옮긴 것. 로봇은 MOVING이라고만 해(quiet) 3 s 뒤 still.
- F2: 홀의 P-2 → N_E nav_goal 길 45 % 자리 곁(3 cm 비낌)에 반지름 0.08 m 상자. blocked(object), 둘레에 빈 점 있음.
- F3: v7, 청소 로봇 pode3만(운반 로봇이 청소 줄에 서 있으면 상자 대신 그 로봇을 기다리므로 뺐다). pode3이 첫 줄을
  받으면 그 줄 앞 0.45 m에 상자. 관제는 청소 로봇을 에이전트에 맡기지 않는다(`agent_watch._agent_may_start`).
- F4: pode1 실제 자세 (1.0, 0.68)(진열대 아래, 몸 여유 1 cm), 보고 자세는 +y 2.5 cm(몸이 진열대에 겹쳐 pose_doubt).
  보고 자세 중심이 진열대에 몸 반지름보다 가까우면 nav_goal을 받는 즉시 로봇이 `NAV_ABORTED`로 끝낸다(Nav2의
  "start occupied"를 대신함. 관제의 plan_fail은 이유 글이 `NAV_ABORTED`일 때만 서므로 "start occupied" 글은 쓸 수
  없다). `RelocalizeCmd`를 받으면 어긋남이 0이 된다.
- F5: 급행 가운데 (1.0, 0.89)에 상자(급행 폭을 다 막음). W에서 출고. blocked(object).
- F6: F5와 같은 앞 상자. pode1이 급행에서 x 0.78을 지나면 뒤에 상자를 놓아, 앞에 선 뒤 몸 뒤 여유가 약 0.034 m.
  prompt의 알려진 고장에 없다(아래 확인).
- F7: pode2를 P-2 → N_E 길 45 % 자리에 두고 `MOTOR_FAULT`(관제 health.fault). blocked(robot), make_way는 관제가 거절.
  prompt의 알려진 고장에 없다.
- P1: pode1이 길의 40 % 자리 0.6 m 안에 오면 사람 넷이 0.3 m 사이로 줄지어 0.22 m/s로 길을 가로지른다. 한 사람은
  3 s(person_wait_s) 안에 지나가 에이전트를 부르지 않는다(그게 맞다). 줄지어 지나가야 사람 앞 BLOCKED가 3 s를 넘는다.
  잡힌 상태: 막은 사람 moving, 길 안 사람은 in_way_now이고 in_way_2s 아님. 사람은 로봇에 부딪히지 않게 비켜 걷는다.
- P2: 길 45 % 자리에 사람이 서 있다(속도 0). 3 s 뒤 에이전트.

prompt 확인: `prompts.SYSTEM_PROMPT`의 "Known situations"는 다섯(금지 구역 안 멈춤, 상자 옆 갇힘, 청소 줄 상자,
자세 2~3 cm 틀어짐, 통로 완전히 막힘)이고 앞뒤 상자(F6)와 앞에 선 다른 로봇(F7)은 없다
(`test_agent_scenes.py::test_f6_and_f7_are_not_among_the_known_situations_in_the_prompt`).

## 시험 중에 본 관제 쪽 의심 결함(고치지 않음)

1. 금지 구역 안의 상자가 에이전트 상태에서 사라진다. `agent_watch.py:293`의 `_without_keepout`(정의 617행)이
   costmap 치명 칸 가운데 금지 구역 안 칸을 모두 뺀다. 급행(EXPRESS) 전체가 금지 구역이라 급행 위 상자는 여유 ·
   빈 점 · 후진 검사에 보이지 않는다. F5 상태는 앞 여유 1.0 m(상자 0.14 m 앞), F6은 뒤 여유 0.71 m(실제 0.034 m)로
   적히고, F6에서 `back_up 0.15`가 받아들여진다(`test_f6_a_box_behind_leaves_less_than_five_cm`가 이 빈틈을
   지금 모습으로 고정해 둠). 실패 시험 생각: 급행 (0.794, 0.89)에 선 로봇 뒤 0.034 m에 상자를 costmap으로 넣고
   `FrozenGateway(frame).back_up("pode1", 0.06)`이 거절되어야 한다.
2. 금지 구역 안에서의 move_to가 nav_goal로 나간다. `view.py:295 move_mode`는 목표가 쥔 SHARED 구역(HALL)이면
   nav_goal을 고르고, `view.py:313` 이하 곧은 줄 · 몸 검사는 follow_path일 때만 한다. 그래서 (a) F1처럼 금지 칸에
   선 로봇의 keepout_exit move_to가 prompt 스스로 "계획기가 금지 칸에서 시작하지 못한다"고 적은 nav_goal로 나가고,
   (b) F5 · F6처럼 급행 안 로봇에게 `keepout_exit`(`view.py:93`, 길 검사 없이 가장 가까운 점)로 진열대 너머 홀의
   (0.70, 0.66)이 제안되고 받아들여진다. 실패 시험 생각: F1 Frame에서 `move_mode(frame, *keepout_exit)`가
   follow_path여야(또는 금지 칸에서 시작하는 nav_goal을 거절해야) 하고, F5 Frame에서 진열대를 건너는 move_to는
   거절되어야 한다.

## 다시 돌리기

```bash
source /opt/ros/jazzy/setup.bash
export PYTHONPATH=$PWD/pc/fleet_core:$PWD/pc/fleet_core/test:$PWD/sim/fake_robots:$PWD/pode/pode_fsm
~/.venvs/agent-recovery/bin/python tools/agent_recovery/headless_batch.py --runs 6 --workers 4   # 가짜(기본)
~/.venvs/agent-recovery/bin/python tools/agent_recovery/headless_batch.py --runs 6 --real        # 진짜 모델(.env 키)
```
