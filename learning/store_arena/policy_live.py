"""학습한 정책 하나를 로봇 한 대에서 돌린다: 체크포인트의 액터와, Isaac env 와 같은 순서 · 배율의 관측 (task_spec.build_observation).

비전 블록과 사람 속도 블록은 vision_sim.VisionModel · person_velocity 의 규칙을 검출 메시지에 쓴다. 시뮬의 "붙잡은 물체" 는
번호로 알지만 여기서는 odom 에서 가장 가까운 검출로 잇는다 (JOIN_M). 융합 블록은 pilot_live.LivePilot 이 준다.
"""

from __future__ import annotations

import math
import os
import sys
from collections import deque

import torch

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, "..", "goal_reach")]
import person_velocity as pv  # noqa: E402
import task_spec as ts  # noqa: E402
import vision_sim as vsim  # noqa: E402
from symmetry_check import load_actor  # noqa: E402

OBS = dict(prev_action_obs=1, critic_privileged=1, speed_cap_obs=1, lidar_frames=3, lidar_stride_steps=4, vision_obs=1, person_vel_obs=1, fusion_obs=1)
LOOKAHEAD_M = 0.40  # arena_spec.ArenaSpec.lookahead_m
JOIN_M = 0.15  # 붙잡은 물체와 같은 것으로 보는 거리
HALF_FOV = math.radians(31)
MISSES = 2  # 보여야 할 물체가 빈 프레임에 이만큼 이어 안 보이는 것까지는 카메라가 놓친 것으로 본다
KIND = {"person": vsim.PERSON, "object": vsim.CART, "robot": vsim.ROBOT}


class LivePolicy:
    def __init__(self, checkpoint: str, dt: float = 0.05):
        self.spec = ts.make_spec(OBS)
        self.run = load_actor(checkpoint)
        self.dt = dt
        self.reset()

    def reset(self) -> None:
        self.prev = torch.zeros(1, 2)  # 지난 스텝의 목표 (정책의 답 그대로, 변화율 제한 전)
        self.frames: deque = deque(maxlen=(self.spec.lidar_frames - 1) * self.spec.lidar_stride_steps + 1)  # 최신 먼저
        self.ranges = torch.full((1, 360), math.inf)
        self.held = None  # (찍은 시각, 종류, 거리, 방위, odom 자리)
        self.missed = 0  # 이어서 놓친 프레임 수
        self.vel = pv.PersonVelocityTracker()
        self.got = -math.inf  # 마지막 검출 메시지를 받은 시각

    def scan(self, r: torch.Tensor) -> None:
        """r (360,): 로봇 기준 -180 도부터의 라이다 거리, 반환 없음은 inf."""
        self.ranges = r[None]

    def det(self, t: float, now: float, odom, items) -> None:
        """찍은 시각 t, 그때의 odom 자세, items [(종류, x, y)] (그때의 로봇 기준). 빈 프레임은 붙잡은 물체가 그 자세의 시야 안이면
        놓친 것이고 (vision_sim 처럼 붙들고 나이만 는다), 아니면 정말 아무것도 없는 것이다 (버린다)."""
        if self.held is not None and t < self.held[0]:
            self.got = now
            return
        c, s = math.cos(odom[2]), math.sin(odom[2])
        rows = [(math.hypot(x, y), math.atan2(y, x), KIND[k], (odom[0] + c * x - s * y, odom[1] + s * x + c * y)) for k, x, y in items]
        rows = [r for r in rows if vsim.RANGE_M[0] <= r[0] <= vsim.RANGE_M[1]]
        if not rows and self.held is not None and self.missed < MISSES and self._should_see(odom):
            self.missed += 1
            return
        self.got, self.missed = now, 0
        if not rows:
            self.held = None
            return
        pick = min(rows)
        if self.held is not None:
            same = min(rows, key=lambda r: math.dist(r[3], self.held[4]))
            if math.dist(same[3], self.held[4]) <= JOIN_M and pick[0] >= same[0] - vsim.HOLD_M:
                pick = same
        self.held = (t, pick[2], pick[0], pick[1], pick[3])
        if pick[2] == vsim.PERSON:
            self.vel.add(t, *pick[3])

    def _should_see(self, odom) -> bool:
        x, y = self.held[4][0] - odom[0], self.held[4][1] - odom[1]
        off = math.remainder(math.atan2(y, x) - odom[2], math.tau)
        return abs(off) <= HALF_FOV and vsim.RANGE_M[0] <= math.hypot(x, y) <= vsim.RANGE_M[1]

    def _vision(self, now: float) -> torch.Tensor:
        t, kind, dist, bearing, _ = self.held or (now, 0, 0.0, 0.0, None)

        def one(v):
            return torch.tensor([v], dtype=torch.float32)

        return ts.vision_block(torch.tensor([self.held is not None]), torch.tensor([kind]), one(dist), one(bearing), one(now - t))

    def _person_vel(self, now: float, yaw: float) -> torch.Tensor:
        vx, vy, ok = self.vel.velocity(now, now - self.got <= pv.MAX_AGE_S + pv.EPS_S)
        f, left = pv.to_heading(vx, vy, yaw)
        return ts.person_vel_block(torch.tensor([f]).float(), torch.tensor([left]).float(), torch.tensor([ok]))

    def observe(self, now: float, odom_yaw: float, speed, cap: torch.Tensor, dist, ang, fusion) -> torch.Tensor:
        s = self.spec
        cur = ts.lidar_sectors(self.ranges, s) / s.lidar_obs_max
        self.frames.appendleft(cur)
        while len(self.frames) < self.frames.maxlen:  # 처음에는 모든 칸이 지금 프레임
            self.frames.append(cur)
        past = torch.stack(list(self.frames)[s.lidar_stride_steps :: s.lidar_stride_steps], 1)
        return ts.build_observation(self.ranges, dist, ang, torch.tensor([speed], dtype=torch.float32), s, prev_target=self.prev, lidar_history=past,
                                    speed_cap=cap, vision=self._vision(now), person_vel=self._person_vel(now, odom_yaw), fusion=fusion)

    def step(self, *args) -> torch.Tensor:
        """observe 의 인자 그대로. (1, 2) 목표 속도."""
        self.obs = self.observe(*args)
        self.prev = ts.action_to_target(self.run(self.obs), v_cap=args[3])
        return self.prev
