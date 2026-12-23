"""마지막으로 본 사람의 자리와 지난 시간 (정책의 관측 4칸, task_spec.person_mem_block). torch 만, 난수 없음.

입력은 정책의 비전 칸과 속도 칸이 받는 것과 같은 탐지다 (늦음 · 놓침 · 오차 · 오분류). 참 위치는 쓰지 않는다.
받은 사람 탐지마다 찍은 순간의 로봇 자세로 사람의 자리를 구해 기억하고 (표면의 점에서 반지름만큼 안쪽), 그 뒤로는 로봇이
움직인 만큼만 다시 계산한다. 자리는 거르지 않는다.
종류는 한 프레임만 믿지 않는다: 상자가 프레임의 5 ~ 15 % 에서 사람으로 불려 기억을 덮는다. 같은 자리 (VOTE_R 안) 의 지난 VOTE_S 동안
탐지가 VOTE_N 개 이상이고 그 VOTE_SHARE 넘게가 사람일 때만 받는다.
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
VOTE_S, VOTE_R, VOTE_N, VOTE_SHARE = 1.0, 0.15, 6, 0.6
NEVER = -(10**6)
VOTE_SLOTS = 16  # 1 s 에 받는 탐지는 많아야 15 개 (15 Hz)


class PersonMemory:
    def __init__(self, n: int, dt: float, slots: int, device):
        self.dt = dt
        self.rows = torch.arange(n, device=device)
        self.pose = torch.zeros(slots, n, 3, device=device)  # 로봇 (x, y, yaw), 에피소드 스텝 % slots
        self.p = torch.zeros(n, 2, device=device)
        self.at = torch.full((n,), -1, dtype=torch.long, device=device)  # 찍은 스텝, -1 = 본 적 없음
        self.last_p = torch.zeros(VOTE_SLOTS, n, 2, device=device)  # 받은 탐지 (종류와 상관없이) 의 자리
        self.last_person = torch.zeros(VOTE_SLOTS, n, dtype=torch.bool, device=device)
        self.last_at = torch.full((VOTE_SLOTS, n), NEVER, dtype=torch.long, device=device)
        self.count = torch.zeros(n, dtype=torch.long, device=device)

    def reset(self, env_ids) -> None:
        at, last_at = self.at.clone(), self.last_at.clone()  # 제자리 갱신을 쓰지 않는다: step 은 inference_mode 안에서 불린다
        at[env_ids] = -1
        last_at[:, env_ids] = NEVER
        self.at, self.last_at = at, last_at

    def step(self, step, xy, yaw, det, person, src, dist, bearing) -> torch.Tensor:
        """제어 스텝마다 한 번. step (n,): 지금 에피소드 스텝. det (n,): 이번에 탐지를 받음, person: 그 종류가 사람, 찍은 스텝
        src, 거리 dist, 방위 bearing (왼쪽 +). 반환: 지금 로봇 기준의 관측 (n, 4)."""
        slots = self.pose.shape[0]
        self.pose[step % slots, self.rows] = torch.cat((xy, yaw[:, None]), -1)
        q = self.pose[src % slots, self.rows]
        a, d = q[:, 2] + bearing, dist + PERSON_R
        z = q[:, :2] + d[:, None] * torch.stack((torch.cos(a), torch.sin(a)), -1)
        k = self.count % VOTE_SLOTS
        self.last_p[k, self.rows] = torch.where(det[:, None], z, self.last_p[k, self.rows])
        self.last_person[k, self.rows] = torch.where(det, person, self.last_person[k, self.rows])
        self.last_at[k, self.rows] = torch.where(det, src, self.last_at[k, self.rows])
        self.count = self.count + det.long()
        same = ((src - self.last_at) * self.dt <= VOTE_S) & ((self.last_p - z).norm(dim=-1) <= VOTE_R)
        seen, votes = same.sum(0), (same & self.last_person).sum(0)
        new = det & person & (seen >= VOTE_N) & (votes > VOTE_SHARE * seen) & (src > self.at)
        self.p = torch.where(new[:, None], z, self.p)
        self.at = torch.where(new, src, self.at)
        r = self.p - xy
        c, s = torch.cos(yaw), torch.sin(yaw)
        age = (step - self.at).to(xy.dtype) * self.dt
        return ts.person_mem_block(c * r[:, 0] + s * r[:, 1], -s * r[:, 0] + c * r[:, 1], age, self.at >= 0)
