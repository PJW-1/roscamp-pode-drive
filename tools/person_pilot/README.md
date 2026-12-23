# 사람 앞 네 방식 비교 (Gazebo, 시뮬 전용)

운반 · 청소 로봇이 통로에서 사람을 만났을 때의 네 방식을 같은 사람 앞에서 견준다. 기준과 결과는 `docs/rl_person_fusion_2026-12-23.md` 4절에 있다.

| 방식 | 로봇에 가는 속도 명령 | 사람을 아는 길 |
|---|---|---|
| `stop3` | Nav2(MPPI `a3g`). 로봇의 3초 서기(`pode_fsm.person_moves.PersonMoves`)가 서라는 동안 0, Nav2 목표도 거두고 다시 보낸다 | 카메라 검출 자리만(지금 실물과 같음) |
| `predict` | Nav2(MPPI `a3g`) | 추적한 사람이 2초 안에 있을 자리를 두 costmap에 장애물로 넣는다 |
| `table` | 대응표 규칙이 직접 낸다 | 카메라 + 라이다 추적 |
| `policy` | 학습한 정책이 직접 낸다(`PP_POLICY`로 체크포인트를 준다) | 카메라 + 라이다 추적 |

- `gate_node.py`가 방식을 고른다. 시뮬 로봇은 `one_pode.launch.py cmd_from:=cmd_vel_gated`로 이 노드의 명령만 받는다.
- 추적과 규칙은 Isaac 판과 같은 코드(`learning/store_arena/pilot_live.py`)이고, torch가 있는 Windows 파이썬에서 돈다(`PILOT_PYTHON`).
- 카메라는 `tools/vision_stand_in/person_detections.py`가 대신한다(0.2 s 늦음, 15 % 놓침, 2 cm 잡음, 앞 62°, 1.0 m).
- 참 위치는 사람 모형을 옮기고 채점하는 데만 쓴다.
- 같은 장면 · 같은 판 번호면 길과 사람(빠르기 · 쉬는 시간 · 출발 시점)이 방식마다 같다. Nav2 방식은 달리면서 길을 다시 찾고, `table` · `policy`는 처음 길을 따른다.

```bash
# WSL. 무거운 작업 잠금을 쥔다. 다른 Gazebo · 학습이 돌면 3으로 끝난다
tools/person_pilot/build.sh ~/gg_build/person_pilot
PP_REPEATS=1 PP_CONFIG=$PWD/tools/person_pilot/scenes.yaml tools/person_pilot/run.sh ~/gz_runs/person_pilot_try ~/gg_build/person_pilot carry_none
tools/person_pilot/run.sh ~/gz_runs/person_pilot ~/gg_build/person_pilot
# 학습 뒤: PP_ARMS="stop3 table predict policy" PP_POLICY=D:/isaac/runs/person_fusion/.../model_2642.pt tools/person_pilot/run.sh ...
python3 tools/person_pilot/score.py ~/gz_runs/person_pilot/legs
```

실물과 다른 점: 관제가 없다(예약 · 회피 알림 · AI로 넘기기는 여기서 돌지 않고, 규칙이 넘기겠다고 한 판의 수만 센다). 청소 로봇은 청소 줄 하나를 달린다.
