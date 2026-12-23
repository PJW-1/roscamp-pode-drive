"""로봇이 받는 것만으로 사람을 추적하는 묶음: 카메라 검출 (vision_all) + 라이다 스캔 → 융합 추적 (scan_follow).

Isaac env 와 가벼운 시뮬레이터 (lite_env) 가 같이 쓴다. 넣는 라이다 거리는 시뮬의 참 거리이고, 잡음 · 반환 없음 ·
도는 동안의 비뚤어짐 · 위치 추정 오차 · 다른 로봇 자리의 늦음은 여기서 넣는다 (track_gap.py 와 같은 값). 다른 로봇의
자리는 관제가 알려 주는 값이라 그 로봇의 위치 추정 오차도 갖는다 (에피소드마다 한 값).
사람의 참 위치는 카메라 모델이 검출을 만드는 데에만 들어가고, 추적과 규칙에는 검출만 간다.
"""

from __future__ import annotations

import scan_follow as sf
import torch
import track_gap as tg
import vision_all
import vision_sim as vsim


class PersonSense:
    def __init__(self, n: int, dt: float, objects: int, robots: int, map_rects, device, seed: int, params=None, fit: bool = True, bounds=None):
        self.n, self.dt, self.device, self.fit = n, float(dt), device, fit
        self.gen = torch.Generator(device=device)
        self.gen.manual_seed(int(seed))
        still = sf.StillMap(n, bounds, device) if bounds is not None else None  # 가만히 있던 것의 자리 (bounds: 바닥)
        self.follow = sf.ScanFollow(n, device, params, still)
        self.cam = vision_all.VisionAll(n, objects, dt, device, int(seed) + vsim.SEED_OFFSET)
        self.rects = map_rects  # 로봇이 아는 지도 (B, 4)
        self.every = tg.SCAN_EVERY
        f32 = dict(device=device, dtype=torch.float32)
        self.pose = torch.zeros(self.cam.slots, n, 3, **f32)
        self.err, self.w_gain = torch.zeros(n, 3, **f32), torch.ones(n, **f32)
        self.rob = torch.full((tg.ROBOT_LAG_STEPS + 1, n, max(robots, 1), 2), 1e3, **f32)
        self.rob_on = torch.zeros((tg.ROBOT_LAG_STEPS + 1, n, max(robots, 1)), dtype=torch.bool, device=device)
        self.rob_err = torch.zeros(n, max(robots, 1), 2, **f32)
        self.sigma = torch.tensor(tg.POSE_SIGMA, **f32)
        self.ranges = torch.full((n, tg.RAYS), float("inf"), **f32)  # 마지막 스캔 (잡음 포함, base 기준 각)
        self.points = torch.full((n, tg.RAYS, 2), 1e6, **f32)  # 그 점의 env 틀 자리 (편 것)
        self.turn = 0
        self.origin = torch.zeros(n, 2, **f32)
        self.reset(torch.arange(n, device=device))

    def reset(self, ids) -> None:
        ids = torch.as_tensor(ids, device=self.device)
        self.follow.reset(ids)
        self.cam.reset(ids)
        err, gain = self.err.clone(), self.w_gain.clone()
        err[ids] = torch.randn((len(ids), 3), generator=self.gen, device=self.device) * self.sigma
        gain[ids] = 1 + tg.SPIN_GAIN_SIGMA * torch.randn(len(ids), generator=self.gen, device=self.device)
        rob_err = self.rob_err.clone()
        rob_err[ids] = torch.randn((len(ids), *rob_err.shape[1:]), generator=self.gen, device=self.device) * self.sigma[:2]
        self.err, self.w_gain, self.rob_err = err, gain, rob_err
        on = self.rob_on.clone()
        on[:, ids] = False
        self.rob_on = on

    def step(self, ep_step, xy, yaw, w, ranges, seen, robots=None, robots_on=None) -> None:
        """제어 스텝마다 한 번. ranges (n, R) 참 라이다 거리, seen = (거리, 방위, 보임, 종류) (vsim.candidate_truth),
        robots (n, M, 2) 다른 로봇의 지금 자리."""
        n, dev, dt = self.n, self.device, self.dt
        rows = torch.arange(n, device=dev)
        ep = ep_step.long()
        pose = self.pose.clone()
        pose[ep % self.cam.slots, rows] = torch.cat((xy, yaw[:, None]), -1)
        self.pose = pose
        if robots is not None and robots.shape[1]:
            self.rob = torch.cat((self.rob[1:], (robots + self.rob_err)[None]), 0)
            self.rob_on = torch.cat((self.rob_on[1:], robots_on[None]), 0)
        dist, bearing, vis, kind = seen
        got, src, on, person, dd, bb = self.cam.step(ep, dist, bearing, vis, kind)
        if bool(got.any()):
            hp = self.pose[src % self.cam.slots, rows]
            a = hp[:, 2:3] + bb
            dxy = hp[:, None, :2] + dd[..., None] * torch.stack((torch.cos(a), torch.sin(a)), -1)
            k = torch.where(on, dd, float("inf")).argsort(1)
            self.follow.labels(src.double() * dt, dxy.gather(1, k[..., None].expand(-1, -1, 2)), person.gather(1, k), on.gather(1, k), origin=hp[:, :2])
        self.turn = (self.turn + 1) % self.every
        if self.turn == 0:
            self._scan(ep.double() * dt, xy, yaw, w, ranges)
        self.now = ep.double() * dt

    def _scan(self, now, xy, yaw, w, ranges) -> None:
        n, dev, r_ = self.n, self.device, ranges.shape[1]
        rel = torch.deg2rad(-180.0 + torch.arange(r_, device=dev) * (360.0 / r_))[None]
        spin = tg.SPIN_S * (torch.arange(r_, device=dev) / r_ - 0.5)[None]
        r = ranges + tg.RANGE_SIGMA_M * torch.randn((n, r_), generator=self.gen, device=dev)
        r = torch.where(torch.rand((n, r_), generator=self.gen, device=dev) < tg.DROP_PROB, float("inf"), r)
        ang = yaw[:, None] + rel + w[:, None] * spin * (self.w_gain[:, None] - 1.0)
        origin = xy + vsim.LIDAR_X * torch.stack((torch.cos(yaw), torch.sin(yaw)), -1)
        rr = torch.where(torch.isfinite(r), r, 1e6)
        pts = origin[:, None] + rr[..., None] * torch.stack((torch.cos(ang), torch.sin(ang)), -1)
        c, s = torch.cos(self.err[:, 2:3]), torch.sin(self.err[:, 2:3])
        q = pts - xy[:, None]
        mpts = xy[:, None] + self.err[:, None, :2] + torch.stack((c * q[..., 0] - s * q[..., 1], s * q[..., 0] + c * q[..., 1]), -1)
        ok = sf.unexplained(r, mpts, self.rects, self.rob[0], self.rob_on[0], self.follow.p)
        ok = self.follow.moving_only(pts, ok, r, origin, yaw)
        near, good = sf.cluster_points(r, pts, ok, self.follow.p)
        self.follow.scan(now, near, good, origin)
        self.origin = origin
        self.ranges, self.points = r, pts

    def person(self):
        """지금 사람: 중심의 자리 (n, 2), 속도 (n, 2), 쓸 수 있는지, 카메라가 마지막으로 본 뒤 시간."""
        if self.fit:
            xy, vel, ok, age = self.follow.fitted(self.now)
        else:
            xy, vel, ok, age = self.follow.state(self.now)
            xy = self.follow._centre(xy, self.origin)
        return xy.float(), vel.float(), ok, age.float()
