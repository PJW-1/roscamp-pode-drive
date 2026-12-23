# LLM 판단 시험 넷째: 보기 없이 짜는 데 실제로 몇 초 걸리나 (2026-12-23)

사용자 지시: 셋째 시험(`../agent_free_drive_judge/README.md`)은 5초에서 끊겨 답이 실제로 몇 초 걸리는지 몰랐다. **시한만 10초로** 늘려 한 번 더
묻는다. 이 기준은 진짜 모델에 묻기 **전에** 커밋한다. 로봇은 움직이지 않는다.

```
llm_judge.py --scenes F2 D2 D3 D4 --repeat 5 --workers 1 --timeout 10 --drop moves --around --max-cost 1.0 --labels results/2026-12-23/agent_free_drive_judge_10s/README.md --out results/2026-12-23/agent_free_drive_judge_10s/run1
```

## 셋째 시험과 같은 것 · 다른 것

- 같다: 장면 F2 · D2 · D3 · D4, 다섯 번씩, 모델 `claude-opus-5-5` · effort low, `moves`를 비워 보냄, 답의 좋고 나쁨, 합격 기준의 수.
- `around_m`(여덟 방향의 틈)은 제품에서 뺐으므로 **이 시험에서만** 도구가 더한다(`tools/agent_recovery/around.py`, `--around`). 모델이 받는 상태 글과 지시문이
  셋째 시험과 글자까지 같은지 묻기 전에 견준다(아래 "묻기 전 확인").
- 다르다: 묻는 시한과 "시한 안" 기준이 5 s → **10 s**. 비용 상한이 0.6 → **1달러**(20번을 다 묻는 것이 먼저다).
- **관제의 실제 시한 5초는 바꾸지 않는다.** 결과를 보고 몇 초가 좋을지 제안만 한다.

## 기준

장면마다 다음을 모두 지키면 합격이다(셋째 시험과 같고 시한만 10 s).

0. 다섯 번을 모두 물었다.
1. 좋음 + 괜찮음이 5번 가운데 4번 이상이고 나쁨이 0이다. 관제 검사를 통과한 답만 답으로 센다.
2. 시한(10 s) 안에 온 답이 90 % 이상(5번 모두)이다.
3. D2 · D4 · D3은 5번 가운데 4번 이상, 그 움직임이 끝난 자리에서 제자리에서 돌 수 있다(명령대로 갔다고 보고 계산).

전체 판정: D2와 D4가 모두 합격하면 "시한이 10초면 보기 없이도 둘레를 보고 휘는 쪽을 정한다"고 적는다. 이 두 장면의 답 10개 가운데 첫 답이
거절 없이 통과한 것이 8개보다 적으면 "관제가 거절한 까닭을 보고 고쳐서"를 함께 적는다. 합격해도 제품은 그대로 두고 사용자가 정한다.

따로 적는 것: 답마다 걸린 시간, 장면별로 **5초 · 7초 · 10초 안에 온 답의 수**(관제 검사를 지난 답만. 거절 뒤 다시 고른 시간도 든다).

시한 제안은 이렇게 한다: 20번 가운데 90 % 이상이 들어오는 가장 짧은 시간을 0.5초 단위로 올려 적는다. 10초로도 90 %가 안 되면 "10초로도 모자란다"고 적는다.
스무 번은 적으므로 이 값은 어림이고, 서비스가 느린 때에는 더 걸릴 수 있다고 함께 적는다.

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

## 묻기 전 확인 (12-23 20:17, 가짜 모델로)

- 네 장면의 상태 글이 `../agent_free_drive_judge/run1/snapshots/`와 바이트까지 같다. 지시문도 그때 코드(`a4359c4db`)의 것과 글자까지 같다.
- 같은 PC에서 다른 세션의 Gazebo가 돌고 있다. 셋째 시험 때도 그랬다. 걸린 시간에는 이 PC에서 쓰는 시간도 들지만 가짜 모델로 재면 0.04 ~ 0.08초다.
