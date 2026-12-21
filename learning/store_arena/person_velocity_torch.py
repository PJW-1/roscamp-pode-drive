"""Vectorized person velocity for the Isaac env: the same rule as person_velocity.py (port of the real
node's CVKalman at ce0122630) for n envs at once, a batched 4x4 Kalman filter in float64. Times are whole
control steps (as in vision_sim.VisionModel), converted to seconds with dt. No random numbers: turning it
on does not change the vision model's or the scene's streams. test_person_velocity.py checks it against
the reference on random detection streams.
"""

from __future__ import annotations

import person_velocity as pv
import torch


class PersonVelocityBatch:
    """One person track per env. Each control step: record_pose(), received() for the frames that arrived
    (not missed), add() for the person detections among them, then heading_velocity()."""

    def __init__(self, n: int, dt: float, slots: int, device):
        self.n, self.dt, self.slots, self.device = n, float(dt), int(slots), device
        f64 = dict(device=device, dtype=torch.float64)
        self.pose = torch.zeros(self.slots, n, 3, **f64)  # robot (x, y, yaw) by episode step % slots
        self.x = torch.zeros(n, 4, **f64)
        self.P = torch.zeros(n, 4, 4, **f64)
        self.has = torch.zeros(n, dtype=torch.bool, device=device)
        self.stamp = torch.zeros(n, dtype=torch.long, device=device)  # capture step of the last update
        self.start = torch.zeros(n, dtype=torch.long, device=device)
        self.samples = torch.zeros(n, dtype=torch.long, device=device)
        self.recv = torch.full((n,), -1, dtype=torch.long, device=device)  # step a frame last arrived
        self.H = torch.tensor(pv.H, **f64)
        self.R = torch.tensor(pv.R, **f64)
        self.P0 = torch.diag(torch.tensor([pv.MEAS_STD**2] * 2 + [pv.INIT_VEL_STD**2] * 2, **f64))

    def reset(self, env_ids) -> None:
        ids = torch.as_tensor(env_ids, device=self.device)
        self.has[ids] = False
        self.samples[ids] = 0
        self.recv[ids] = -1

    def record_pose(self, ep_step: torch.Tensor, xy: torch.Tensor, yaw: torch.Tensor) -> None:
        """Robot pose (n, 2), (n,) at episode step ep_step (n,): looked up again at capture time."""
        rows = torch.arange(self.n, device=self.device)
        slot = ep_step.long() % self.slots
        self.pose[slot, rows] = torch.cat((xy.double(), yaw.double()[:, None]), -1)

    def received(self, mask: torch.Tensor, ep_step: torch.Tensor) -> None:
        """A detection message (even with no target) arrived this step where mask (n,)."""
        self.recv = torch.where(mask.bool(), ep_step.long(), self.recv)

    def add(self, mask: torch.Tensor, src_step: torch.Tensor, dist: torch.Tensor, bearing: torch.Tensor) -> None:
        """Person detections (mask (n,)) captured at episode step src_step (n,), at dist, bearing (n,)
        from the robot pose of that step: CVKalman.update for each masked env."""
        rows, dt_s = torch.arange(self.n, device=self.device), self.dt
        src = src_step.long()
        p = self.pose[src % self.slots, rows]
        a = p[:, 2] + bearing.double()
        z = torch.stack((p[:, 0] + dist.double() * torch.cos(a), p[:, 1] + dist.double() * torch.sin(a)), -1)
        mask = mask.bool()
        dt = (src - self.stamp).double() * dt_s
        init = mask & (~self.has | (dt > pv.RESET_GAP_S + pv.EPS_S))
        step = mask & self.has & (dt > 0) & (dt <= pv.RESET_GAP_S + pv.EPS_S)
        # predict (for every env; only `step` rows are kept)
        eye = torch.eye(4, dtype=torch.float64, device=self.device)
        F = eye.expand(self.n, 4, 4).clone()
        F[:, 0, 2] = dt
        F[:, 1, 3] = dt
        G = torch.zeros(self.n, 4, 2, dtype=torch.float64, device=self.device)
        G[:, 0, 0] = G[:, 1, 1] = dt * dt / 2
        G[:, 2, 0] = G[:, 3, 1] = dt
        Q = pv.ACCEL_STD**2 * (G @ G.transpose(1, 2))
        xp = (F @ self.x[:, :, None])[:, :, 0]
        Pp = F @ self.P @ F.transpose(1, 2) + Q
        r = z - xp[:, :2]
        S = self.H @ Pp @ self.H.T + self.R
        S = torch.where(step[:, None, None], S, torch.eye(2, dtype=torch.float64, device=self.device))
        d2 = (r * torch.linalg.solve(S, r[:, :, None])[:, :, 0]).sum(-1)
        upd = step & (d2 <= pv.GATE)
        K = torch.linalg.solve(S, self.H @ Pp).transpose(1, 2)  # (n, 4, 2)
        xn = xp + (K @ r[:, :, None])[:, :, 0]
        A = eye - K @ self.H
        Pn = A @ Pp @ A.transpose(1, 2) + K @ self.R @ K.transpose(1, 2)
        Pn = (Pn + Pn.transpose(1, 2)) / 2
        x0 = torch.cat((z, torch.zeros_like(z)), -1)
        self.x = torch.where(init[:, None], x0, torch.where(upd[:, None], xn, self.x))
        self.P = torch.where(init[:, None, None], self.P0, torch.where(upd[:, None, None], Pn, self.P))
        self.stamp = torch.where(init | upd, src, self.stamp)
        self.start = torch.where(init, src, self.start)
        self.samples = torch.where(init, torch.ones_like(self.samples), self.samples + upd.long())
        self.has = self.has | init

    def velocity(self, now_step: torch.Tensor, ep_step: torch.Tensor) -> tuple[torch.Tensor, torch.Tensor, torch.Tensor]:
        """(vx, vy, valid) (n,) float64 in odom; 0 when not valid. now_step = the real node's "now" in
        capture steps (the current step: clocks are synced in the sim), ep_step = current step (for "alive")."""
        dt = self.dt
        age = (now_step.long() - self.stamp).double() * dt
        self.has = self.has & ~(age > pv.RESET_GAP_S + pv.EPS_S)  # Tracker.prune at snapshot (reference prune)
        span = (self.stamp - self.start).double() * dt
        alive = (self.recv >= 0) & ((ep_step.long() - self.recv).double() * dt <= pv.MAX_AGE_S + pv.EPS_S)
        valid = (
            self.has
            & alive
            & (self.samples >= pv.MIN_SAMPLES)
            & (span >= pv.MIN_DURATION_S - pv.EPS_S)
            & (age >= -pv.EPS_S)
            & (age <= pv.MAX_AGE_S + pv.EPS_S)
        )
        zero = torch.zeros_like(self.x[:, 2])
        return torch.where(valid, self.x[:, 2], zero), torch.where(valid, self.x[:, 3], zero), valid

    def heading_velocity(
        self, now_step: torch.Tensor, ep_step: torch.Tensor, yaw: torch.Tensor
    ) -> tuple[torch.Tensor, torch.Tensor, torch.Tensor]:
        """(forward, left, valid) (n,) m/s in the robot heading yaw (n,) now."""
        vx, vy, valid = self.velocity(now_step, ep_step)
        c, s = torch.cos(yaw.double()), torch.sin(yaw.double())
        return c * vx + s * vy, -s * vx + c * vy, valid
