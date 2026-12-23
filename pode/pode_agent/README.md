# pode_agent: 핑키에서 도는 복구 에이전트

로봇이 막히면 관제가 그 상황을 이 노드에 묻고, 노드는 언어 모델로 복구 도구 하나를 골라 관제에 청한다. 관제가 검사해서 받아들인 것만 움직인다. **기본으로 어디서도 켜지지 않는다.** PC에서만 시험했고 로봇에는 아직 올리지 않았다.

```
핑키: agent_node  ── /pode1/agent/up(도구 호출 · 판단) ──▶  관제 PC: fleet_manager(검사 · 실행)
   │              ◀── /pode1/agent/down(물음 · 도구 답) ──
   └── 모델 요청(http, 표) ──▶ 관제 PC: relay ── 진짜 키(https) ──▶ 언어 모델
```

- 진짜 키는 관제 PC에만 있다. 핑키는 표(`AGENT_RELAY_TOKEN`)만 갖는다. 표는 암호화되지 않은 채 Wi-Fi를 지나므로 판마다 새로 만들고, 중계의 요청 수 상한(`--cap`)을 작게 둔다.
- 노드가 죽거나, 통신이 끊기거나, 관제의 시한(`agent_timeout_s`, 7초) 안에 답이 없으면 지금의 규칙 복구가 이어받는다. PC의 에이전트로 넘기지 않는다.
- 성공한 방법의 기억은 관제 PC에 있다. 기억에 맞는 막힘은 핑키에 묻지 않고 관제가 바로 푼다.

## 켜는 차례(실물에서는 아직 해 보지 않음)

```bash
# 관제 PC: 중계. 표는 화면에 찍지 말고 두 쪽에 같은 값을 둔다
export AGENT_RELAY_TOKEN=$(openssl rand -hex 16)
python -m fleet_core.agent_recovery.relay --host 0.0.0.0 --env-dir <.env가 있는 폴더> --cap 40
# 핑키: 노드(같은 AGENT_RELAY_TOKEN을 환경 변수로)
ros2 launch pode_agent agent.launch.py robot:=pode1 relay_url:=http://<관제 PC>:8765
# 관제: fleet_params의 agent_recovery: true, agent_on_robot: "pode1"
```

통신만 볼 때는 `fake:=true`로 켠다(중계와 키가 없어도 됨). 가짜 답도 로봇을 움직이므로 경기장에서는 쓰지 않는다.

## 필요한 것

`fleet_core`(글 약속과 판단 코드)와 파이썬 꾸러미 `strands-agents` · `mcp` · `anthropic`. 핑키(Pi 4, arm64)에 깔아 본 적은 없다. PC에서 잰 메모리는 131 MB다.
