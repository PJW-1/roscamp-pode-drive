"""모델을 바꿨을 때 진짜 API로 먼저 보는 것 셋: 응답의 모델 이름, 거절된 뒤 이어서 다시 물을 때의 오류, 답이 max_tokens에서 잘리는지.

    PYTHONPATH=pc/fleet_core:pc/fleet_core/test ~/.venvs/agent-recovery/bin/python \\
        tools/agent_recovery/model_check.py --env-dir ~/.config/pode_agent [--scenes D2 D4] [--reject 0 1 2] [--out check.json]

물음마다 처음 N번(--reject)은 도구를 무조건 거절하고, 그 뒤부터 관제의 검사(FrozenGateway)를 그대로 쓴다. 로봇은 움직이지 않는다.
답의 좋고 나쁨은 보지 않는다(llm_judge.py의 일이다). 어긋난 것이 있으면 exit 1. 키는 읽거나 찍지 않는다.
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / p) for p in ("pc/fleet_core", "pc/fleet_core/test", "tools/agent_recovery")]

from fleet_core.agent_recovery import contract as c  # noqa: E402
from llm_judge import NO_KEY  # noqa: E402

REFUSED = "refused once on purpose for a test: choose again, with other arguments or another tool"


class RefuseFirst:
    """처음 n번은 어떤 도구든 거절하고, 그 뒤는 gate에 넘긴다."""

    def __init__(self, gate, n: int):
        self._gate, self._left, self.calls = gate, n, 0

    def __getattr__(self, name):
        def call(*args):
            self.calls += 1
            if self._left > 0:
                self._left -= 1
                return c.ActionResult(c.REJECTED, REFUSED)
            return getattr(self._gate, name)(*args)
        return call


def spy(model) -> list:
    """응답마다 {model, blocks, stop_reason, output_tokens}를 모은다. API가 보낸 값 그대로다."""
    seen, was = [], model.format_chunk

    def format_chunk(event):
        kind = event["type"]
        if kind == "message_start":
            seen.append({"model": event["message"]["model"], "blocks": [], "stop_reason": None, "output_tokens": 0})
        elif kind == "content_block_start":
            seen[-1]["blocks"].append(event["content_block"]["type"])
        elif kind == "message_stop":
            seen[-1]["stop_reason"] = event["message"]["stop_reason"]
        elif kind == "metadata":
            seen[-1]["output_tokens"] = event["usage"]["output_tokens"]
        return was(event)
    model.format_chunk = format_chunk
    return seen


def trouble(rec: dict, model: str) -> list[str]:
    """물음 하나에서 어긋난 것."""
    out = [f"answered by {r['model']}" for r in rec["responses"] if r["model"] != model]
    out += [f"cut at max_tokens after {r['output_tokens']} tokens" for r in rec["responses"] if r["stop_reason"] == "max_tokens"]
    if rec["handoff"] in (c.ERROR, c.TIMEOUT):
        out.append(f"{rec['handoff']}: {rec['note']}")
    n, calls, answers = rec["refused"], rec["calls"], len(rec["responses"])  # 한 응답이 도구를 여럿 부를 수도 있다
    if not out and (calls < max(n, 1) or (calls == n and answers <= n)):
        out.append(f"the talk ended after {calls} tool calls in {answers} answers, {n} of them refused on purpose")
    return out


def main(argv=None) -> int:
    import agent_scenes as scenes
    from fleet_core.agent_recovery.advisor import Advisor, AdvisorConfig, load_env
    from fleet_core.agent_recovery.view import FrozenGateway

    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--scenes", nargs="*", default=["D2", "D4"])
    ap.add_argument("--reject", nargs="*", type=int, default=[0, 1, 2])
    ap.add_argument("--model", default=AdvisorConfig.model_id)
    ap.add_argument("--env-dir", default=str(ROOT))
    ap.add_argument("--out", default="")
    args = ap.parse_args(argv)
    if not load_env(Path(args.env_dir).expanduser()):
        print(NO_KEY)
        return 1
    config = AdvisorConfig(model_id=args.model, fake=False)
    adv, out, cost = Advisor(config, None), [], 0.0
    try:
        seen = spy(adv._model)
        for name in args.scenes:
            _, frame, snap = scenes.capture(name)
            snap = {**snap, "moves": []}  # 보기를 빼면 답이 길어진다: 잘리는지 보기에 더 어렵다
            for n in args.reject:
                seen.clear()
                adv.gateway = gate = RefuseFirst(FrozenGateway(frame), n)
                d = adv.decide(snap)
                cost += d.cost_usd
                rec = {"scene": name, "refused": n, "calls": gate.calls, "tool": d.action.tool if d.action else None, "args": dict(d.action.args) if d.action else None,
                       "handoff": d.handoff, "note": d.note, "latency_s": round(d.latency_s, 2), "cost_usd": round(d.cost_usd, 4), "responses": [dict(r) for r in seen]}
                rec["trouble"] = trouble(rec, args.model)
                out.append(rec)
                print(json.dumps(rec, ensure_ascii=False), flush=True)
    finally:
        adv.close()
    longest = max((r["output_tokens"] for rec in out for r in rec["responses"]), default=0)
    print(f"{args.model}, effort {config.effort}, max_tokens {config.max_tokens}: {len(out)} questions, longest answer {longest} tokens, "
          f"{sum(bool(r['trouble']) for r in out)} with trouble, {cost:.3f} dollars")
    if args.out:
        Path(args.out).write_text(json.dumps(out, ensure_ascii=False, indent=1) + "\n", encoding="utf-8")
    return 1 if any(r["trouble"] for r in out) else 0


if __name__ == "__main__":
    sys.exit(main())
