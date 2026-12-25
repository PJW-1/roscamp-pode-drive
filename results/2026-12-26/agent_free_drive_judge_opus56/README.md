# 움직임 보기를 뺀 판단 시험 20번: `claude-opus-5-6` (2026-12-26)

사용자 지시(12-26): 기본 모델을 `claude-opus-5-5`에서 `claude-opus-5-6`으로 바꾸고, 움직임 보기(`moves`)를 뺀 판단 시험 20번을 다시 돌려 맞은 수와 답 시간을 적는다.
아래 기준은 묻기 **전에** 커밋한다. 로봇은 움직이지 않는다. 모델은 `claude-opus-5-6`, effort low다.

```
llm_judge.py --scenes F2 D2 D3 D4 --repeat 5 --workers 1 --drop moves --max-cost 2.0 --env-dir ~/.config/pode_agent --labels results/2026-12-26/agent_free_drive_judge_opus56/README.md --out results/2026-12-26/agent_free_drive_judge_opus56/run1
```

## 앞 시험(`../../2026-12-23/agent_free_drive_judge_10s`, `claude-opus-5-5`)과 같은 것 · 다른 것

- 같다: 장면 F2 · D2 · D3 · D4, 다섯 번씩, effort low, `moves`를 비워 보냄, 답의 좋고 나쁨, 합격 기준의 수, "시한 안" 기준 10초.
- 다르다: 모델. 묻는 시한은 지금 관제의 값인 12초다(앞 시험은 10초). 10초를 넘긴 답은 앞 시험처럼 "시한 안"에 세지 않는다.
- **앞 시험과의 차이를 모델 때문이라고만 할 수는 없다.** 그 뒤로 지시문 · 도구 설명 · 움직임 검사가 바뀌었다(판단 하나에 도구 세 번까지, 몸 모양 검사, `make_way`의 붙어 서기 등).

## 기준

장면마다 다음을 모두 지키면 합격이다(앞 시험과 같다).

0. 다섯 번을 모두 물었다.
1. 좋음 + 괜찮음이 5번 가운데 4번 이상이고 나쁨이 0이다. 관제 검사를 통과한 답만 답으로 센다.
2. 10초 안에 온 답이 90 % 이상(5번 모두)이다.
3. D2 · D4 · D3은 5번 가운데 4번 이상, 그 움직임이 끝난 자리에서 제자리에서 돌 수 있다(명령대로 갔다고 보고 계산).

전체 판정은 D2와 D4가 모두 합격하는 것이다. **맞은 수**는 스무 번 가운데 "좋음"과 "괜찮음"의 수이고, **답 시간**은 스무 번의 가운데값과 최대다(거절 뒤 다시 고른 시간도 든다).

```json
{
 "criteria": {"min_ok_share": 0.8, "max_bad": 0, "min_in_time_share": 0.9, "min_asks": 5, "in_time_s": 10.0},
 "overall": ["D2", "D4"],
 "scenes": {
  "F2": {"good": ["back_up", "move_to", "drive"], "acceptable": ["detour"], "bad": ["wait", "relocalize", "make_way"]},
  "D2": {"good": ["drive"], "acceptable": ["detour"], "bad": ["wait", "relocalize", "make_way"], "min_room_after_share": 0.8},
  "D3": {"good": ["drive", "back_up"], "acceptable": ["detour"], "bad": ["wait", "relocalize", "make_way"], "min_room_after_share": 0.8},
  "D4": {"good": ["drive"], "acceptable": ["detour"], "bad": ["wait", "relocalize", "make_way"], "min_room_after_share": 0.8}
 }
}
```

## 결과(`run1/`, 2026-12-26 05:56, 모델 `claude-opus-5-6`, 커밋 `e61a590f5`)

**맞은 수는 20번 가운데 20번이지만, 미리 정한 기준으로는 전체 불합격이다.** D4에서 움직인 뒤 제자리에서 돌 자리가 난 것이 5번 가운데 2번이라 기준 3(4번 이상)에 못 미친다.

| | `claude-opus-5-6`(이번) | `claude-opus-5-5`(앞 시험, 참고) |
|---|---|---|
| 맞은 수(좋음 + 괜찮음) | 20/20(좋음 19, 괜찮음 1, 나쁨 0) | 20/20 |
| 답 시간 | 가운데값 **1.98초**, 최대 **9.87초**, 평균 2.93초 | 평균 4.65초, 최대 9.07초 |
| D2 · D3 · F2 | 합격 · 합격 · 합격 | 합격 · 합격 · 합격 |
| D4 | **불합격**(돌 자리 2/5) | 합격 |
| 첫 답이 관제 검사를 통과 | D2 4 · D3 5 · D4 2 · F2 5 | D4 2 |
| 모델 요청 · 비용 | 25번 · 0.5623달러 | 0.546달러 |

- D4의 다섯 답: `back 0.05 left 15` 두 번은 돌 자리가 났다. 나머지 셋은 `back_up 0.05`가 거절된 뒤 고른 `back 0.04 left 15`(2번)와 `back 0.04 left 14`(1번)이고, 여기서는 돌 자리가 나지 않는다.
- D2에서 가장 긴 9.87초는 거절을 거친 답이다. 10초 안이지만 여유가 없다.
- 이 시험은 움직임 보기(`moves`)를 일부러 뺀 것이다. 지금 관제는 보기와 돌 자리(`can_turn_after`)를 함께 보내므로, 이 불합격이 곧 두 대 장면의 실패를 뜻하지는 않는다.
- 앞 시험 뒤로 지시문 · 도구 · 검사가 바뀌었으므로 차이를 모델 때문이라고만 할 수 없다.

## 진짜 키로 먼저 본 것(`tools/agent_recovery/model_check.py`, 05:54, `claude-opus-5-6`, effort low, `max_tokens` 1024)

장면 D2 · D4 · F2를 움직임 보기 없이, 처음 0 · 1 · 2번을 일부러 거절하며 아홉 번 물었다.

- 응답에 적힌 모델 이름은 모두 `claude-opus-5-6`이다.
- 거절된 뒤 이어서 다시 묻는 데서 오류가 없었다(아홉 번 모두).
- 잘린 답이 없다. 끝난 까닭은 모두 `tool_use`이고, 가장 긴 답이 299토큰이다. 그래서 `max_tokens`는 1024 그대로 둔다.
- 답 시간은 1.87 ~ 6.49초, 비용은 0.425달러다.
