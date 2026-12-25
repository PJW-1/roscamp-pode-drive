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
