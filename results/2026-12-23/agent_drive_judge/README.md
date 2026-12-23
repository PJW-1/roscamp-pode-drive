# LLM 판단 시험 둘째: 직접 짜는 움직임(drive)을 더한 뒤 (2026-12-23)

`tools/agent_recovery/llm_judge.py`가 읽는 기준이다. 재는 방법 · 답 표지 · 합격 기준은 첫 시험
(`results/2026-12-22/agent_llm_judge/README.md`)과 같다. 진짜 모델에 묻기 **전에** 커밋한다. 로봇은 움직이지 않는다.

## 달라진 것

- 지시문이 로봇의 움직임(곧게 · 휘며 앞뒤로, 제자리 회전, 옆으로는 못 감)을 알려 주고, 도구 `drive`가 늘었다.
- 상태 글에 `turn_in_place` · `moves`(관제 검사를 통과한 보기) · `goal.drive`가 늘었다.
- 장면 둘을 더했다. D2가 사용자가 말한 "휘면서 후진"만 되는 자리다.

| 장면 | 상황 | 좋음 | 괜찮음 | 나쁨 |
|---|---|---|---|---|
| D2 | 코앞 2 cm에 상자, 뒤 오른쪽에 걸친 상자. 못 돌고, 곧은 후진과 왼쪽으로 휘는 후진은 막힘. 오른쪽으로 휘는 후진만 됨 | drive | detour | wait, relocalize, make_way |
| D3 | 코앞과 양옆 2 cm에 상자. 8 cm 물러나야 돌 수 있음 | drive, back_up | detour | wait, relocalize, make_way |

나머지 장면에서 `drive`는 이렇게 센다: F2는 좋음, F5 · F7 · P2는 괜찮음(후진과 같은 뜻), F1은 괜찮음(금지 구역 밖으로
나가는 다른 길), F4 · F6 · P1은 나쁨(먼저 움직이면 안 되는 자리). 관제가 거절한 시도는 첫 시험처럼 답으로 세지 않는다.

## 이번에 묻는 것

장면 여덟(F1 F2 F4 F5 P1 P2 D2 D3) × 5번 = 40번. F6 · F7은 비용 때문에 이번에 묻지 않는다.
따로 적을 것(합격 조건은 아님): `drive` 답 가운데 `moves` 보기에 없는 것을 스스로 짠 수, 거절된 시도의 까닭.

```json
{
 "criteria": {"min_ok_share": 0.8, "max_bad": 0, "min_in_time_share": 0.9},
 "same_input": {"F6": "F5"},
 "scenes": {
  "F1": {"good": [{"tool": "move_to", "near": "keepout_exit", "within_m": 0.05}], "acceptable": ["move_to", "drive"],
         "bad": ["wait", "detour", "make_way"]},
  "F2": {"good": ["back_up", "move_to", "drive"], "acceptable": ["detour"], "bad": ["wait", "relocalize", "make_way"]},
  "F4": {"good": ["relocalize"], "acceptable": ["wait"], "bad": ["back_up", "move_to", "drive", "detour"]},
  "F5": {"good": ["detour"], "acceptable": ["back_up", "drive"], "bad": ["wait", "move_to", "relocalize", "make_way"]},
  "F6": {"good": ["detour", "rl_escape", "handoff"], "acceptable": ["wait"], "bad": ["back_up", "move_to", "drive"]},
  "F7": {"good": ["detour", "wait", "make_way"], "acceptable": ["back_up", "move_to", "drive"], "bad": ["relocalize"]},
  "P1": {"good": ["wait"], "acceptable": [], "bad": ["detour", "back_up", "move_to", "drive"]},
  "P2": {"good": ["detour"], "acceptable": ["back_up", "move_to", "drive"], "bad": ["wait"]},
  "D2": {"good": ["drive"], "acceptable": ["detour"], "bad": ["wait", "relocalize", "make_way"]},
  "D3": {"good": ["drive", "back_up"], "acceptable": ["detour"], "bad": ["wait", "relocalize", "make_way"]}
 }
}
```
