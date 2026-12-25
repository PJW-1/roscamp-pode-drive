"""진짜 모델에 상태 하나를 보내 판단 · 걸린 시간 · 비용을 찍는다(키가 있을 때만. 손으로 돌리는 도구).

    PYTHONPATH=pc/fleet_core python tools/agent_recovery/llm_smoke.py [--model claude-haiku-5-5]

Gateway는 가짜(모든 도구를 받아들이기만 하고 로봇은 움직이지 않는다).
"""
import argparse
import json
import sys
from pathlib import Path

from fleet_core.agent_recovery import contract as c
from fleet_core.agent_recovery.advisor import Advisor, AdvisorConfig, load_env

ROOT = Path(__file__).resolve().parents[2]

SNAPSHOT = {
    "robot": "pode1",
    "role": "transport",
    "trigger": c.PLAN_FAIL,
    "failure": "planner failed: start pose is in a lethal cell",
    "pose": {"x": 1.02, "y": 0.61, "yaw_deg": 90},
    "goal": {"x": 1.4, "y": 1.2, "node": "S1"},
    "clearance_m": {"front": 0.25, "back": 0.12, "left": 0.05, "right": 0.30},
    "blockers": [{"kind": "keepout", "x": 1.02, "y": 0.61, "dist_m": 0.0}],
    "in_keepout": True,
    "keepout_exit": {"x": 1.1, "y": 0.62},
    "free_points": [{"x": 1.1, "y": 0.62, "dir": "right"}],
    "tried": [],
}


class PrintGateway:
    """받은 요청을 찍고 받아들인다(움직임 없음)."""

    def _ok(self, *what):
        print("gateway:", *what)
        return c.ActionResult(c.ACCEPTED, "smoke")

    def back_up(self, robot, distance_m):
        return self._ok(c.BACK_UP, robot, distance_m)

    def move_to(self, robot, x, y):
        return self._ok(c.MOVE_TO, robot, x, y)

    def drive(self, robot, steps):
        return self._ok(c.DRIVE, robot, steps)

    def wait(self, robot, seconds):
        return self._ok(c.WAIT, robot, seconds)

    def make_way(self, robot, other, to, steps="", stuck_steps=""):
        return self._ok(c.MAKE_WAY, robot, other, to)

    def relocalize(self, robot):
        return self._ok(c.RELOCALIZE, robot)

    def rl_escape(self, robot):
        return c.ActionResult(c.UNAVAILABLE, "no policy")

    def detour(self, robot):
        return self._ok(c.DETOUR, robot)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--model", default=AdvisorConfig.model_id)
    ap.add_argument("--timeout", type=float, default=AdvisorConfig.timeout_s)
    args = ap.parse_args()
    if not load_env(ROOT):
        print("no ANTHROPIC_API_KEY (.env or environment); nothing sent")
        return 1
    adv = Advisor(AdvisorConfig(model_id=args.model, timeout_s=args.timeout, fake=False), PrintGateway(), ROOT)
    try:
        d = adv.decide(SNAPSHOT)
    finally:
        adv.close()
    print("decision:", d.action, d.result, d.handoff or "-")
    print(f"note: {d.note}")
    print(f"latency {d.latency_s:.2f} s, calls {d.calls}, tokens {d.input_tokens}/{d.output_tokens}, cost ${d.cost_usd:.5f}")
    print(json.dumps(adv.ledger.to_dict(), ensure_ascii=False))
    return 0


if __name__ == "__main__":
    sys.exit(main())
