"""띠 규칙을 선생으로 따라 배우기 (DAgger, docs/rl_band_imitation_2026-12-22.md 3절). torch, rsl_rl 만.

학생이 로봇을 몰고, 스텝마다 선생의 답을 적어 그 답과의 차를 줄인다.
- 선생의 답: 규칙이 세울 스텝이면 속도 목표 (0, 0) 에 해당하는 행동값 (행동값 (0, 0) 은 전진이다),
  아니면 시작 체크포인트의 행동 평균.
- 규칙은 환경이 person_band "watch" 로 돌린다: 판단은 그 스텝의 물리 전 상태, 곧 정책이 관측을 받은 상태로 한다.
  env.step 뒤의 env.front_blocked 가 그 스텝의 판단이다 (로봇은 세우지 않음).
- 손실: 세우는 스텝과 나머지 스텝을 따로 평균해 같은 무게로 더함. 세우는 스텝은 드물다.
- 크리틱은 학생이 모는 동안의 보상으로 값을 맞춘다. 뒤에 PPO 로 이을 때만 쓴다.
선생이 대응표 (person_table.py) 면 (table=True, docs/rl_person_fusion_2026-12-23.md 3절): 표가 시작 체크포인트의 행동을
원래 주행으로 보고 낸 (v, w) 가 답이고, 원래 주행과 다른 스텝이 "세우는 스텝" 이다. 청소 토막에서는 시작 체크포인트 대신 줄만 따라가는
주행 (person_pilot.track_target) 이 원래 주행이다: 시작 체크포인트는 청소 줄을 배운 적이 없다. 추적은 정책의 관측과 같은 값이다.
PPO 의 하위 클래스라 모델 파일 형식, play.py, ONNX 내보내기, --init 이 그대로 쓰인다. 행동 std 와 관측 정규화는 바꾸지 않는다.
"""

from __future__ import annotations

import copy
import json
import math
import os
import sys

import torch
from rsl_rl.algorithms import PPO
from torch import nn

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "goal_reach"))
import person_pilot  # noqa: E402
import task_spec as ts  # noqa: E402

LR_END = 0.1  # 마지막 학습률 / 처음 학습률 (곧게 줄임)


def imitation_loss(mean, answer, hold, huber: float = 0.0):
    """(손실, 세우는 스텝의 오차, 나머지 스텝의 오차). 행동 두 칸의 차 제곱 평균. huber > 0 이면 차가 그보다 큰 곳에서
    제곱 대신 곧게 는다: 관측만으로 가를 수 없는 곳에서 두 답의 가운데 (느린 전진) 대신 흔한 쪽의 답을 배운다."""
    d = (mean - answer).abs()
    err = (torch.where(d <= huber, d * d, huber * (2 * d - huber)) if huber > 0 else d * d).mean(-1)
    zero = err.sum() * 0.0
    held = err[hold].mean() if hold.any() else zero
    free = err[~hold].mean() if (~hold).any() else zero
    both = bool(hold.any()) and bool((~hold).any())
    return (0.5 * (held + free) if both else held + free), held, free


def wiring_problems(log: list[dict]) -> list[str]:
    """짧은 시험 학습의 기록 (반복마다 update() 의 값) 에서 본 판을 막을 까닭들. 비어 있으면 된다."""
    if len(log) < 4:
        return ["fewer than 4 iterations"]
    found = []
    if not all(math.isfinite(v) for row in log for v in row.values()):
        found.append("a loss is not finite")
    if not any(row["hold_share"] > 0 for row in log):
        found.append("the rule never stops the robot")
    seen = [row for row in log if row["hold_share"] > 0]  # 세우는 스텝이 없던 반복에는 잴 오차가 없음
    k = len(seen) // 4
    if not k:
        return [*found, "fewer than 4 iterations with a stop"]
    first, last = (sum(row["imitate_hold"] for row in part) / k for part in (seen[:k], seen[-k:]))
    if not last < first:
        found.append(f"the error where the rule stops did not fall: {first:.4f} -> {last:.4f}")
    return found


class BandImitation(PPO):
    def __init__(self, actor, critic, storage, **kwargs) -> None:
        if kwargs.get("symmetry_cfg") or kwargs.get("rnd_cfg") or actor.is_recurrent:
            raise ValueError("BandImitation takes a feedforward policy without symmetry or RND")
        super().__init__(actor, critic, storage, **kwargs)
        self.teacher = None

    def start(self, env, iterations: int, huber: float = 0.0, table: bool = False) -> None:
        """시작 체크포인트를 불러온 뒤 한 번: 지금 정책을 선생의 "세우지 않을 때의 답" 으로 고정.
        env 는 person_band "watch" 가 켜진 StoreArenaEnv, table 이면 fusion_obs 로 표가 답만 적는 env. huber: imitation_loss."""
        if table and (env.person_table is None or env.person_table.act):
            raise ValueError("the table must only answer (fusion_obs=1), the policy drives")
        self.env, self.iterations, self.done_iterations, self.huber, self.table = env, iterations, 0, huber, table
        self.log = []
        self.teacher = copy.deepcopy(self._raw_actor).eval().requires_grad_(False)
        self.first_lr = self.learning_rate
        st = self.storage
        shape = (st.num_transitions_per_env, st.num_envs)
        self.answer = torch.zeros(*shape, 2, device=self.device)
        self.hold = torch.zeros(*shape, dtype=torch.bool, device=self.device)

    def act(self, obs) -> torch.Tensor:
        if self.teacher is None:
            raise RuntimeError("BandImitation.start() must run after the start checkpoint is loaded")
        t = self.storage.step
        self.answer[t] = self.teacher(obs)
        cap = self.cap = self.env.v_cap.clone() if self.env.cap_active else None  # env.step 이 끝난 env 의 상한을 새로 뽑기 전
        if self.table:
            lane = self.env.r_clean[self.env.route]
            if lane.any():
                self.answer[t] = torch.where(lane[:, None], ts.target_to_action(person_pilot.track_target(self.env), v_cap=cap), self.answer[t])
            self.env.person_table.base = ts.action_to_target(self.answer[t], v_cap=cap)
        n = self.answer.shape[1]
        self.stop = ts.still_action(n, self.device, v_cap=cap)
        return super().act(obs)

    def process_env_step(self, obs, rewards, dones, extras) -> None:
        t = self.storage.step
        if self.table:
            base, out, _ = self.env.person_table.did
            hold, held = ((out - base).abs() > 1e-6).any(-1), ts.target_to_action(out, v_cap=self.cap)
        else:
            hold, held = self.env.front_blocked, self.stop
        self.hold[t] = hold
        self.answer[t] = torch.where(hold[:, None], held, self.answer[t])
        super().process_env_step(obs, rewards, dones, extras)

    def update(self) -> dict[str, float]:
        st = self.storage
        obs, returns = st.observations.flatten(0, 1), st.returns.flatten(0, 1)
        answer, hold = self.answer.flatten(0, 1), self.hold.flatten()
        # 처음 학습률에서 LR_END 배까지 곧게
        part = min(self.done_iterations / max(self.iterations - 1, 1), 1.0)
        self.learning_rate = self.first_lr * (1.0 + (LR_END - 1.0) * part)
        for g in self.optimizer.param_groups:
            g["lr"] = self.learning_rate
        n, sums, updates = len(hold), dict.fromkeys(("imitate_hold", "imitate_free", "value"), 0.0), 0
        size = n // self.num_mini_batches
        for _ in range(self.num_learning_epochs):
            order = torch.randperm(n, device=self.device)
            for i in range(self.num_mini_batches):
                pick = order[i * size : (i + 1) * size]
                batch = obs[pick]
                loss, held, free = imitation_loss(self._raw_actor(batch), answer[pick], hold[pick], self.huber)
                value = (self._raw_critic(batch) - returns[pick]).pow(2).mean()
                self.optimizer.zero_grad()
                (loss + self.value_loss_coef * value).backward()
                nn.utils.clip_grad_norm_(self._raw_actor.parameters(), self.max_grad_norm)
                nn.utils.clip_grad_norm_(self._raw_critic.parameters(), self.max_grad_norm)
                self.optimizer.step()
                for k, v in (("imitate_hold", held), ("imitate_free", free), ("value", value)):
                    sums[k] += v.item()
                updates += 1
        self.done_iterations += 1
        st.clear()
        self.log.append({**{k: v / updates for k, v in sums.items()}, "hold_share": hold.float().mean().item()})
        return self.log[-1]


if __name__ == "__main__":  # python band_imitation.py <run.json>: 짧은 시험 학습의 배선 확인
    with open(sys.argv[1], encoding="utf-8") as f:
        problems = wiring_problems(json.load(f)["imitation_log"])
    print("\n".join(problems) or "wiring ok")
    sys.exit(1 if problems else 0)
