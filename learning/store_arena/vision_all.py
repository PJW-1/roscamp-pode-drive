"""카메라 검출 모델: vision_sim 과 같은 잡음이지만, 한 프레임에서 보이는 물체를 모두 낸다.

실물 검출 노드 (pode_vision/matching.detect) 는 시야 안의 라이다 덩어리마다 종류를 붙여 모두 보낸다.
vision_sim.VisionModel 은 정책 관측용이라 목표 하나만 붙잡으므로, 융합 추적 (scan_follow) 은 이 모델을 쓴다.
화각 · 늦음 · 주기 · 놓침 · 오분류 · 잡음의 범위는 vision_sim 의 것이다. 거리 한도만 실물의 detect_range_m 이다.
"""

from __future__ import annotations

import torch
import vision_sim as vsim

DETECT_RANGE_M = 1.0  # matching.MatchParams.detect_range_m


class VisionAll(vsim.VisionModel):
    """step() 이 도착한 프레임의 검출을 모두 낸다. 놓침은 물체마다 따로 뽑는다."""

    def step(self, ep_step, dist, bearing, visible, kind):
        """반환: got (n,) 이번에 도착한 프레임, src (n,) 그 프레임의 찍힌 스텝, on · person (n, K), 거리 · 방위 (n, K)."""
        n, dev, k = self.n, self.device, self.k
        rows = torch.arange(n, device=dev)
        ep_step = ep_step.long()
        self.acc = self.acc + self.rate * self.dt
        cap = self.acc >= 1.0 - 1e-6
        self.acc = torch.where(cap, self.acc - 1.0, self.acc)
        slot = ep_step % self.slots
        self.buf_cap[slot, rows] = cap
        self.buf_step[slot, rows] = ep_step
        self.buf_dist[slot, rows] = dist.float()
        self.buf_bearing[slot, rows] = bearing.float()
        self.buf_vis[slot, rows] = visible.bool() & (dist <= DETECT_RANGE_M)
        self.buf_kind[slot, rows] = kind.long()
        src = ep_step - self.delay_steps
        d_ = src % self.slots
        got = (src >= 0) & (self.buf_step[d_, rows] == src) & self.buf_cap[d_, rows]
        u, v = self._rand(n, k), self._rand(n, k)
        noise = torch.randn((n, k, 2), generator=self.gen, device=dev)
        on = got[:, None] & self.buf_vis[d_, rows] & (u >= self.miss[:, None])
        true = self.buf_kind[d_, rows]
        p = self.p_person_cart[:, None]
        person = torch.where(true == vsim.PERSON, v >= p, (true == vsim.CART) & (v < p))
        dd = (self.buf_dist[d_, rows] + self.dist_sigma * noise[..., 0]).clamp(min=0.0)
        bb = self.buf_bearing[d_, rows] + self.bearing_sigma * noise[..., 1]
        return got, src, on, person, dd, bb
