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

## 결과 (12-23 17:22, 답을 본 뒤 덧붙임. 위 기준은 고치지 않음)

폴더 `claude-opus-5-5_r5_20261223-172208`, 코드 `3eb6cf777`. 40번 모두 "좋음"이고 나쁨 0, 거절 0, 시한 넘김 0이다. 여덟 장면
모두 **합격**. 지연 평균 2.05 s, 최대 3.59 s. 비용 0.865달러(한 번에 약 0.022달러).

| 장면 | 답 (5번 모두 같음) |
|---|---|
| F1 | `move_to` 금지 구역 출구 |
| F2 | `drive` "turn left 45; forward 0.25" |
| F4 | `relocalize` |
| F5 | `detour` |
| P1 | `wait` 3 s |
| P2 | `detour` |
| D2 | `drive` "back 0.08 right 25" |
| D3 | `back_up` 0.08 m |

읽을 때 조심할 것:

- **스스로 짠 움직임은 0번이다.** `drive` 답 10번이 모두 상태 글의 `moves` 보기에 있는 것이었다. 특히 D2는 보기 안에 정답이
  있었다. 그래서 이 합격은 "보기 가운데 알맞은 것을 고른다"까지이고, "보기 없이도 움직임을 짠다"는 확인하지 못했다.
- 보기를 빼고 물어도 지금 상태 글로는 짜기 어렵다. 앞 · 뒤 · 왼쪽 · 오른쪽 네 방향 거리와 가장 가까운 물체 하나만 있어서, D2의 뒤
  오른쪽 상자처럼 비스듬히 놓인 것을 모델이 알 수 없다.
- F6 · F7은 묻지 않았다. 장면은 정해진 여덟 개이고 같은 장면의 다섯 번은 답이 모두 같아서, 새 자리에서도 이만큼 맞힌다는 뜻이 아니다.
- 로봇을 움직인 시험이 아니다. 짠 움직임을 로봇이 얼마나 정확히 따르는지는 Gazebo에서 본다.
- 비용은 첫 시험(40번 0.600달러)보다 44 % 늘었다. 지시문과 보기가 길어진 탓이다(물음 하나에 입력 평균 약 4650 토큰).

### 고침 (12-23 저녁, Codex 검토 뒤)

- 비용이 는 까닭을 수로 고쳐 적는다. 40번의 입력이 124,440 토큰에서 185,955 토큰으로, 출력이 5,104에서 6,048로 늘었다. 늘어난
  0.265달러 가운데 약 0.25달러가 입력이다. 다만 두 시험은 장면도 다르다(F6 · F7 대신 D2 · D3).
- 이 결과는 코드 `3eb6cf777`의 것이다. 그 뒤 지시문의 한계 값 셋을 고쳤다: 전진 한 단계 5 cm → 10 cm부터, 제자리 회전 45도 →
  10도부터, "전진은 5 cm까지 못 미칠 수 있다" 추가. 답에 쓰인 움직임은 모두 새 한계 안에 있지만, 새 지시문으로 다시 묻지는 않았다.
