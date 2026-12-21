"""Vectorized person velocity for the Isaac env: the same rule as person_velocity.py (the reference),
for n envs at once. Times are whole control steps (as in vision_sim.VisionModel), converted to seconds
with dt. No random numbers: turning it on does not change the vision model's or the scene's streams.
test_person_velocity.py checks it against the reference on random detection streams.
"""

from __future__ import annotations

import person_velocity as pv
import torch


class PersonVelocityBatch:
    """One person track per env. Each control step: record_pose(), then add() the person detections
    that arrived this step, then velocity()."""

    def __init__(self, n: int, dt: float, slots: int, device):
        self.n, self.dt, self.slots, self.device = n, float(dt), int(slots), device
        # at most one detection per control step (capture stamps strictly increase), so the window
        # never holds more than win + 1 points
        self.m = int(round(pv.WINDOW_S / self.dt)) + 1
        f64 = dict(device=device, dtype=torch.float64)
        self.pose = torch.zeros(self.slots, n, 3, **f64)  # robot (x, y, yaw) by episode step % slots
        self.t = torch.zeros(n, self.m, dtype=torch.long, device=device)  # capture step
        self.x = torch.zeros(n, self.m, **f64)
        self.y = torch.zeros(n, self.m, **f64)
        self.on = torch.zeros(n, self.m, dtype=torch.bool, device=device)
        self.head = torch.zeros(n, dtype=torch.long, device=device)  # next write index

    def reset(self, env_ids) -> None:
        ids = torch.as_tensor(env_ids, device=self.device)
        self.on[ids] = False
        self.head[ids] = 0

    def record_pose(self, ep_step: torch.Tensor, xy: torch.Tensor, yaw: torch.Tensor) -> None:
        """Robot pose (n, 2), (n,) at episode step ep_step (n,): looked up again at capture time."""
        rows = torch.arange(self.n, device=self.device)
        slot = ep_step.long() % self.slots
        self.pose[slot, rows] = torch.cat((xy.double(), yaw.double()[:, None]), -1)

    def add(self, mask: torch.Tensor, src_step: torch.Tensor, dist: torch.Tensor, bearing: torch.Tensor) -> None:
        """Person detections (mask (n,)) captured at episode step src_step (n,), at dist, bearing (n,)
        from the robot pose of that step."""
        rows, dt = torch.arange(self.n, device=self.device), self.dt
        src = src_step.long()
        p = self.pose[src % self.slots, rows]
        a = p[:, 2] + bearing.double()
        x = p[:, 0] + dist.double() * torch.cos(a)
        y = p[:, 1] + dist.double() * torch.sin(a)
        has = self.on.any(-1)
        last = (self.head - 1) % self.m
        dts = (src - self.t[rows, last]).double() * dt
        x0, y0 = self.x[rows, last], self.y[rows, last]
        near = torch.hypot(x - x0, y - y0) <= pv.GATE_M + pv.GATE_SPEED_MPS * dts
        fresh = dts <= pv.MAX_AGE_S + pv.EPS_S
        accept = mask.bool() & (~has | near | ~fresh)
        restart = accept & has & ~near
        self.on = self.on & ~restart[:, None]
        h, sel = self.head, accept
        self.t[rows[sel], h[sel]] = src[sel]
        self.x[rows[sel], h[sel]] = x[sel]
        self.y[rows[sel], h[sel]] = y[sel]
        self.on[rows[sel], h[sel]] = True
        self.head = torch.where(accept, (h + 1) % self.m, h)
        inside = (src[:, None] - self.t).double() * dt <= pv.WINDOW_S + pv.EPS_S
        self.on = torch.where(accept[:, None], self.on & inside, self.on)

    def velocity(self, now_step: torch.Tensor) -> tuple[torch.Tensor, torch.Tensor, torch.Tensor]:
        """(vx, vy, valid) (n,) float64 in the fixed frame at episode step now_step; 0 when not valid."""
        dt, on = self.dt, self.on
        w = on.double()
        cnt = w.sum(-1)
        big = torch.iinfo(torch.long).max
        t_first = torch.where(on, self.t, torch.full_like(self.t, big)).min(-1).values
        t_last = torch.where(on, self.t, torch.full_like(self.t, -big)).max(-1).values
        span = (t_last - t_first).double() * dt
        age = (now_step.long() - t_last).double() * dt
        valid = (
            (cnt >= pv.MIN_DETS)
            & (span >= pv.MIN_SPAN_S - pv.EPS_S)
            & (age <= pv.MAX_AGE_S + pv.EPS_S)
        )
        c = cnt.clamp(min=1.0)
        # times relative to the newest point keep the sums small
        ts_ = (self.t - t_last[:, None]).double() * dt * w
        tm = ts_.sum(-1) / c
        xm = (self.x * w).sum(-1) / c
        ym = (self.y * w).sum(-1) / c
        d_t = (ts_ - tm[:, None]) * w
        stt = (d_t * d_t).sum(-1)
        den = torch.where(valid, stt, torch.ones_like(stt))
        vx = (d_t * (self.x - xm[:, None]) * w).sum(-1) / den
        vy = (d_t * (self.y - ym[:, None]) * w).sum(-1) / den
        zero = torch.zeros_like(vx)
        return torch.where(valid, vx, zero), torch.where(valid, vy, zero), valid

    def heading_velocity(
        self, now_step: torch.Tensor, yaw: torch.Tensor
    ) -> tuple[torch.Tensor, torch.Tensor, torch.Tensor]:
        """(forward, left, valid) (n,) m/s in the robot heading yaw (n,) now."""
        vx, vy, valid = self.velocity(now_step)
        c, s = torch.cos(yaw.double()), torch.sin(yaw.double())
        return c * vx + s * vy, -s * vx + c * vy, valid
