"""규칙 위의 보정 (person_residual) 을 배우는 PPO (docs/rl_person_residual_2026-12-24.md 3절). torch, rsl_rl 만.

rsl_rl PPO 와 다른 것 셋.
- 정책망의 마지막 층을 0 에서 시작한다: 처음 보정은 0 이고 로봇은 규칙대로 간다.
- 보정이 쓰이지 않은 스텝 (사람을 추적하지 않는 동안) 은 이득을 0 으로 해 정책의 손실에서 뺀다: 그 행동은 결과와 상관이
  없다. 가치 · 탐색 폭 · 학습률 조절 · 정규화는 모든 스텝으로.
- 처음 burn_in 회는 가치만 배운다: 아무것도 모르는 가치로 정책을 0 에서 밀어내지 않게.
"""

from __future__ import annotations

import json
import math
import os
import sys

import torch
from rsl_rl.algorithms import PPO

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "goal_reach"))
import person_residual  # noqa: E402


def used_advantage(adv, on):
    """행동이 쓰인 스텝만으로 정규화한 이득. 나머지는 0. adv, on 은 같은 모양."""
    if int(on.sum()) < 2:
        return torch.zeros_like(adv)
    some = adv[on]
    return torch.where(on, (adv - some.mean()) / (some.std() + 1e-8), torch.zeros_like(adv))


class ResidualPPO(PPO):
    env = None

    def start(self, env, burn_in: int) -> None:
        """env: person_residual=1 인 StoreArenaEnv. 학습 전에 한 번."""
        self.env, self.burn_in, self.log = env, burn_in, []
        person_residual.zero_last(self._raw_actor)
        st = self.storage
        self.on = torch.zeros(st.num_transitions_per_env, st.num_envs, 1, dtype=torch.bool, device=self.device)

    def process_env_step(self, obs, rewards, dones, extras) -> None:
        if self.env is None:
            raise RuntimeError("ResidualPPO.start() must run first")
        self.on[self.storage.step, :, 0] = self.env.person_table.on
        super().process_env_step(obs, rewards, dones, extras)

    def compute_returns(self, obs) -> None:
        super().compute_returns(obs)
        st = self.storage
        adv = st.returns - st.values
        st.advantages = torch.zeros_like(adv) if len(self.log) < self.burn_in else used_advantage(adv, self.on)

    def update(self) -> dict[str, float]:
        entropy, schedule = self.entropy_coef, self.schedule
        if len(self.log) < self.burn_in:  # 이득이 모두 0 이라 정책망의 기울기도 0
            self.entropy_coef, self.schedule = 0.0, "fixed"
        try:
            out = super().update()
        finally:
            self.entropy_coef, self.schedule = entropy, schedule
        out["person_share"] = float(self.on.float().mean())
        self.log.append(dict(out))
        return out


def wiring_problems(log: list[dict], burn_in: int) -> list[str]:
    """짧은 시험 학습의 기록에서 본 학습을 막을 까닭들. 비어 있으면 된다."""
    found = []
    if len(log) <= burn_in:
        return ["no iteration after the value-only part"]
    if not all(math.isfinite(v) for row in log for v in row.values()):
        found.append("a loss is not finite")
    if not all(row["person_share"] > 0 for row in log[burn_in:]):
        found.append("the correction is never used")
    if any(abs(row["surrogate"]) > 0 for row in log[:burn_in]):
        found.append("the policy moved while only the value should learn")
    if not any(abs(row["surrogate"]) > 0 for row in log[burn_in:]):
        found.append("the policy never learns")
    return found


if __name__ == "__main__":  # python residual_ppo.py <run.json>: 짧은 시험 학습의 배선 확인
    import run_config

    with open(sys.argv[1], encoding="utf-8") as f:
        problems = wiring_problems(json.load(f)["residual_log"], run_config.RESIDUAL_BURN_IN)
    print("\n".join(problems) or "wiring ok")
    sys.exit(1 if problems else 0)
