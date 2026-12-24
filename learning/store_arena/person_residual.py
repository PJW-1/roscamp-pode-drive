"""규칙 위의 작은 보정 (사용자 지시 2026-12-24, docs/rl_person_residual_2026-12-24.md).

명령 = 원래 주행 (경로만 따라감) + 사람 대응표 (person_table) 의 답 + 정책의 보정. 보정은 사람을 추적하는 동안만 더하고, 더한 명령을
LOOK_S 동안 굴려 라이다 점에 가까워지면 (표가 피할 곳을 고를 때와 같은 여유) 그 스텝은 규칙의 명령만 낸다. 행동 0 이 보정 0 이다.
"""

from __future__ import annotations

import person_pilot
import person_table as pt
import task_spec as ts
import torch

STEP = (0.06, 0.5)  # 행동 1 의 보정 (m/s, rad/s): 한도 0.12, 1.0 의 반
LOOK_S = 1.0  # 보정을 더한 명령을 굴려 보는 시간 (변화율 한도로 0.06 s 안에 서므로 그보다 넉넉하다)
STATS = ("steps", "dropped", "abs_v", "abs_w")


def clear(table: pt.PersonTable, cmd, points, xy, yaw, person, known, look_s: float = LOOK_S):
    """(n,) 명령 (v, w) 를 그대로 look_s 동안 내도 벽 · 상자 · 로봇 (사람을 뺀 라이다 점) 에 static_m 안으로 들지 않는지.
    이미 그보다 가까우면 지금보다 더 가까워지지 않는지."""
    c = table.cfg
    sx, sy = table._static(points, xy, yaw, person, known)
    t = torch.arange(1, round(look_s / 0.1) + 1, device=cmd.device) * 0.1
    x, y, a = pt.roll(cmd[:, :1], cmd[:, 1:], t)  # (n, H)
    gap = pt.box_gap(sx[:, None], sy[:, None], x[..., None], y[..., None], a[..., None], c).amin((-1, -2))
    zero = torch.zeros_like(sx)
    still = pt.box_gap(sx, sy, zero, zero, zero, c).amin(-1)
    return gap >= still.clamp(max=c.static_m)


def add(table: pt.PersonTable, rule, action, cap, points, xy, yaw, person, known):
    """(명령 (n, 2), 보정을 더하려 했는지, 벽 때문에 뺐는지). rule 은 표의 명령, action [-1, 1]^2."""
    step = action.clamp(-1.0, 1.0) * torch.tensor(STEP, device=rule.device)
    v = torch.maximum(torch.minimum(rule[:, 0] + step[:, 0], cap), torch.full_like(cap, -table.cfg.back_v))
    lim = ts.ACTION_LIMITS.w_max
    want = torch.stack((v, (rule[:, 1] + step[:, 1]).clamp(-lim, lim)), -1)
    tried = known & (want != rule).any(-1)
    ok = clear(table, want, points, xy, yaw, person, known)
    return torch.where((tried & ok)[:, None], want, rule), tried, tried & ~ok


class ResidualPilot(person_pilot.PersonPilot):
    """표가 로봇을 몰고, 정책의 행동 (action) 을 작은 보정으로 더한다. on: 그 스텝에 행동이 쓰일 수 있었는지 (추적 중)."""

    def __init__(self, env, seed: int = 0):
        super().__init__(env, "track", pt.TableCfg(), seed)
        self.action = None
        self.on = torch.zeros(env.num_envs, dtype=torch.bool, device=env.device)
        self.stats = torch.zeros(len(STATS), device=env.device)  # 추적 중인 스텝 수, 뺀 스텝 수, 실제로 더한 보정의 크기 합

    def step(self, target):
        rule, _ = super().step(target)
        e = self.env
        xy, yaw = e.robot_pose()
        person, _, known, _ = self.sense.person()
        out, _, dropped = add(self.table, rule, self.action, person_pilot.cap_of(e), self.sense.points, xy, yaw, person, known)
        self.on = known.clone()
        moved = (out - rule).abs().sum(0)
        self.stats = self.stats + torch.stack((known.sum().float(), dropped.sum().float(), moved[0], moved[1]))
        e.target = out  # 다음 관측의 "직전 명령" 과 명령 변화 벌점은 실제로 낸 명령으로
        return out, out[:, 0] < target[:, 0] - 1e-6


def zero_last(actor) -> None:
    """정책망의 마지막 층을 0 으로: 어떤 관측에도 행동의 평균이 0 (보정 없음)."""
    last = [m for m in actor.mlp if isinstance(m, torch.nn.Linear)][-1]
    with torch.no_grad():
        last.weight.zero_()
        last.bias.zero_()
