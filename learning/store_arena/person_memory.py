"""마지막으로 본 사람의 자리와 지난 시간 (정책의 관측 4칸, task_spec.person_mem_block). torch 만, 난수 없음.

입력은 정책의 비전 칸과 속도 칸이 받는 것과 같은 탐지다 (늦음 · 놓침 · 오차 · 오분류). 참 위치는 쓰지 않는다.
받은 사람 탐지마다 찍은 순간의 로봇 자세로 사람의 자리를 구해 기억하고 (표면의 점에서 반지름만큼 안쪽), 그 뒤로는 로봇이
움직인 만큼만 다시 계산한다. 필터는 없다: 로봇에서도 탐지 하나와 자세 하나만 기억하면 된다.
가까이 서면 (0.15 m 안, 좌우 약 30 도 밖) 사람이 카메라에서 사라져 띠 바로 앞과 띠 안을 구별할 수 없다.
기준과 값: docs/rl_band_memory_2026-12-23.md
"""

from __future__ import annotations

import os
import sys

import torch

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "goal_reach"))
import task_spec as ts  # noqa: E402

PERSON_R = 0.04  # m, person_band.BandSpec.person_r 와 같음 (시험이 확인)


class PersonMemory:
    def __init__(self, n: int, dt: float, slots: int, device):
        self.dt = dt
        self.rows = torch.arange(n, device=device)
        self.pose = torch.zeros(slots, n, 3, device=device)  # 로봇 (x, y, yaw), 에피소드 스텝 % slots
        self.p = torch.zeros(n, 2, device=device)
        self.at = torch.full((n,), -1, dtype=torch.long, device=device)  # 찍은 스텝, -1 = 본 적 없음

    def reset(self, env_ids) -> None:
        at = self.at.clone()  # 제자리 갱신을 쓰지 않는다: step 은 inference_mode 안에서 불린다
        at[env_ids] = -1
        self.at = at

    def step(self, step, xy, yaw, det, src, dist, bearing) -> torch.Tensor:
        """제어 스텝마다 한 번. step (n,): 지금 에피소드 스텝. det (n,): 이번에 사람 탐지를 받음, 찍은 스텝 src,
        거리 dist, 방위 bearing (왼쪽 +). 반환: 지금 로봇 기준의 관측 (n, 4)."""
        slots = self.pose.shape[0]
        self.pose[step % slots, self.rows] = torch.cat((xy, yaw[:, None]), -1)
        q = self.pose[src % slots, self.rows]
        a, d = q[:, 2] + bearing, dist + PERSON_R
        z = q[:, :2] + d[:, None] * torch.stack((torch.cos(a), torch.sin(a)), -1)
        new = det & (src > self.at)
        self.p = torch.where(new[:, None], z, self.p)
        self.at = torch.where(new, src, self.at)
        r = self.p - xy
        c, s = torch.cos(yaw), torch.sin(yaw)
        age = (step - self.at).to(xy.dtype) * self.dt
        return ts.person_mem_block(c * r[:, 0] + s * r[:, 1], -s * r[:, 0] + c * r[:, 1], age, self.at >= 0)
