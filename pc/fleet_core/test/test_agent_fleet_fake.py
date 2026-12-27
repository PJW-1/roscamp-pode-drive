"""관제 + 진짜 Advisor(Strands · MCP 메모리 전송) + 가짜 모델로 한 막힘을 끝까지 돈다. 네트워크 없음.

strands · mcp가 없으면 건너뛴다(WSL venv ~/.venvs/agent-recovery에서 돈다).
"""
import importlib.util

import pytest
from fleet_core.agent_recovery import contract as C
from test_agent_watch import EXPRESS_BOX, codes, on, start

pytestmark = pytest.mark.skipif(not all(importlib.util.find_spec(n) for n in ("strands", "mcp")),
                                reason="strands · mcp are not installed")


def test_the_fake_model_drives_one_episode_through_mcp_and_the_fleet_counts_the_calls(tmp_path):
    world, _ = start(on(agent_fake=True, agent_env_dir=str(tmp_path)))
    world.obstacles.append(EXPRESS_BOX)
    try:
        assert world.run_until(lambda: "AGENT_ACT" in codes(world), 120.0)
        decision = next(e.detail for e in world.events if e.code == "AGENT_DECISION")
        assert decision.startswith(C.FROM_FAKE)
        usage = next(e.detail for e in world.events if e.code == "AGENT_USAGE")
        assert "fake_calls=1" in usage and "cost_usd=0" in usage
        act = next(e.detail for e in world.events if e.code == "AGENT_ACT")
        assert act.split()[1] in C.TOOLS
        assert world.run_until(lambda: {"AGENT_SOLVED", "AGENT_HANDOFF"} & set(codes(world)), 200.0)
    finally:
        world.traffic.close_agent()
