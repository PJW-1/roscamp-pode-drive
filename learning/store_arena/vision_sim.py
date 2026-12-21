"""Isaac 비전 잡음 모델 (시뮬레이터 의존 없음, 순수 torch): 참값 물체에서 비전 목표 하나를 만든다.

계획 「RL + 비전 결합 학습 계획 (2026-12-01)」 6-3절의 가정 범위와
docs/rl_vision_detection_format_2026-12-02.md 1 · 3 · 4절의 규칙을 따른다.

- 참값 (candidate_truth): 물체마다 base_link 원점에서 가장 가까운 표면 점까지 거리와 그 점의 방위 (왼쪽 +).
  화각 (env 마다 ±29~31°), 거리 0.15~1.5 m, 가림 (그 방향 라이다 레이가 목표보다 0.05 m 넘게 짧으면 안 보임).
- 시간 (VisionModel): 탐지 주기 10~15 Hz 로 (제어 스텝에서) 촬영한 프레임을 env 마다 U(0.1, 0.4) s 늦게
  받는다 (지연은 가장 가까운 제어 스텝 수로 반올림, 2~8 스텝). 받은 프레임은 프레임당 5~30 % 로 놓친다 (탐지를 내지 않음: 붙잡은 목표 유지, 나이만 늚).
  화각 안에 물체가 없는 프레임은 목표를 버린다 (NONE). 있으면 가장 가까운 것을 고르되, 붙잡은 목표가 아직
  보이고 새 것이 0.07 m 넘게 가깝지 않으면 붙잡은 목표를 유지한다. 종류는 프레임마다 사람 ↔ 카트 5~15 %,
  로봇 ↔ 카트 5 % 로 바뀌고, 방위에 σ 2°, 거리에 σ 0.01 m 잡음. 나이 = 지금 − 촬영 시각.
- 난수는 자기 생성기만 쓴다: 전역 난수 (env 리셋과 장면) 의 순서를 바꾸지 않아 V 를 켜도 초기 장면이 같다.
"""

from __future__ import annotations

import math

import torch

FOV_HALF_DEG = (29.0, 31.0)
RANGE_M = (0.15, 1.5)
OCCLUDE_M = 0.05
DELAY_S = (0.1, 0.4)
RATE_HZ = (10.0, 15.0)
MISS_PROB = (0.05, 0.30)
PERSON_CART_PROB = (0.05, 0.15)
ROBOT_CART_PROB = 0.05
BEARING_SIGMA_RAD = math.radians(2.0)
DIST_SIGMA_M = 0.01
HOLD_M = 0.07
LIDAR_X = -0.017  # base_link 기준 라이다 중심 (goal_reach_env.LIDAR_POS), y 0
SEED_OFFSET = 7919  # 비전 생성기 시드 = env 시드 + 이 값

PERSON, CART, ROBOT = 0, 1, 2  # task_spec.VISION_KINDS 순서


def _wrap(a: torch.Tensor) -> torch.Tensor:
    return torch.atan2(torch.sin(a), torch.cos(a))


def candidate_truth(
    xy: torch.Tensor,
    yaw: torch.Tensor,
    centers: torch.Tensor,
    oyaw: torch.Tensor,
    half: torch.Tensor,
    radius: torch.Tensor,
    active: torch.Tensor,
    lidar: torch.Tensor,
    fov_half: torch.Tensor,
    lidar_x: float = LIDAR_X,
) -> tuple[torch.Tensor, torch.Tensor, torch.Tensor]:
    """물체 K 개의 (거리 (N, K), 방위 (N, K), 보임 (N, K)).
    물체 = 중심 centers (N, K, 2), yaw oyaw (N, K), 반 크기 half (N, K, 2) 인 직사각형을 radius (N, K) 만큼
    부풀린 것 (원기둥은 half 0, 박스는 radius 0). lidar (N, R) 은 라이다 중심에서의 레이 거리 (레이 i 는
    base 프레임 -180 + i·360/R deg), fov_half (N,) rad."""
    p = xy[:, None, :] - centers
    c, s = torch.cos(oyaw), torch.sin(oyaw)
    lx, ly = c * p[..., 0] + s * p[..., 1], -s * p[..., 0] + c * p[..., 1]
    qx = torch.maximum(torch.minimum(lx, half[..., 0]), -half[..., 0])
    qy = torch.maximum(torch.minimum(ly, half[..., 1]), -half[..., 1])
    q = centers + torch.stack((c * qx - s * qy, s * qx + c * qy), -1)
    v = xy[:, None, :] - q
    length = v.norm(dim=-1)
    dist = (length - radius).clamp(min=0.0)
    unit = v / length.clamp(min=1e-9)[..., None]
    surface = q + unit * radius[..., None]
    rel = surface - xy[:, None, :]
    bearing = _wrap(torch.atan2(rel[..., 1], rel[..., 0]) - yaw[:, None])
    cy, sy = torch.cos(yaw), torch.sin(yaw)
    origin = xy + lidar_x * torch.stack((cy, sy), -1)
    rl = surface - origin[:, None, :]
    d_lidar = rl.norm(dim=-1)
    ang = _wrap(torch.atan2(rl[..., 1], rl[..., 0]) - yaw[:, None])
    n_rays = lidar.shape[1]
    idx = torch.round((ang + math.pi) * (n_rays / (2.0 * math.pi))).long() % n_rays
    rays = torch.nan_to_num(lidar, nan=float("inf")).gather(1, idx)
    clear = rays >= d_lidar - OCCLUDE_M
    visible = (
        active
        & (bearing.abs() <= fov_half[:, None])
        & (dist >= RANGE_M[0])
        & (dist <= RANGE_M[1])
        & clear
    )
    return dist, bearing, visible


class VisionModel:
    """env 마다 비전 목표 하나를 내는 시간 모델. step() 은 제어 스텝마다 한 번 부른다."""

    def __init__(self, n: int, k: int, dt: float, device, seed: int):
        self.n, self.k, self.dt, self.device = n, k, dt, device
        self.gen = torch.Generator(device=device)
        self.gen.manual_seed(int(seed))
        self.max_delay_steps = round(DELAY_S[1] / dt)
        self.slots = self.max_delay_steps + 1
        f32 = dict(device=device, dtype=torch.float32)
        z = torch.zeros(n, **f32)
        self.fov_half, self.delay_s, self.rate = z.clone(), z.clone(), z.clone()
        self.miss, self.p_person_cart, self.acc = z.clone(), z.clone(), z.clone()
        self.delay_steps = torch.ones(n, dtype=torch.long, device=device)
        self.p_robot_cart = ROBOT_CART_PROB
        self.bearing_sigma, self.dist_sigma = BEARING_SIGMA_RAD, DIST_SIGMA_M
        h = self.slots
        self.buf_cap = torch.zeros(h, n, dtype=torch.bool, device=device)
        self.buf_step = torch.full((h, n), -1, dtype=torch.long, device=device)
        self.buf_dist = torch.zeros(h, n, k, **f32)
        self.buf_bearing = torch.zeros(h, n, k, **f32)
        self.buf_vis = torch.zeros(h, n, k, dtype=torch.bool, device=device)
        self.buf_kind = torch.zeros(h, n, k, dtype=torch.long, device=device)
        self.has = torch.zeros(n, dtype=torch.bool, device=device)
        self.held = torch.zeros(n, dtype=torch.long, device=device)
        self.kind = torch.zeros(n, dtype=torch.long, device=device)
        self.dist, self.bearing = z.clone(), z.clone()
        # 촬영 시각은 에피소드 스텝 번호로 (나이 = 스텝 차이 × dt: float32 오차로 0.5 s 를 넘지 않게)
        self.stamp_step = torch.zeros(n, dtype=torch.long, device=device)
        # 이번 step() 에 받은 프레임 (놓치지 않음, 목표가 없어도) · 받은 탐지가 있었는지
        # (사람 속도 블록이 읽음, 난수와 동작에는 영향 없음)
        self.last_got = torch.zeros(n, dtype=torch.bool, device=device)
        self.last_det = torch.zeros(n, dtype=torch.bool, device=device)

    def _rand(self, *shape) -> torch.Tensor:
        return torch.rand(shape, generator=self.gen, device=self.device)

    def reset(self, env_ids) -> None:
        """env_ids 의 매개변수를 새로 뽑고 버퍼와 붙잡은 목표를 비운다."""
        ids = torch.as_tensor(env_ids, device=self.device)
        u = self._rand(len(ids), 6)
        lo, hi = FOV_HALF_DEG
        self.fov_half[ids] = torch.deg2rad(lo + (hi - lo) * u[:, 0])
        self.delay_s[ids] = DELAY_S[0] + (DELAY_S[1] - DELAY_S[0]) * u[:, 1]
        steps = torch.round(self.delay_s[ids] / self.dt).long()
        self.delay_steps[ids] = steps.clamp(1, self.max_delay_steps)
        self.rate[ids] = RATE_HZ[0] + (RATE_HZ[1] - RATE_HZ[0]) * u[:, 2]
        self.miss[ids] = MISS_PROB[0] + (MISS_PROB[1] - MISS_PROB[0]) * u[:, 3]
        lo, hi = PERSON_CART_PROB
        self.p_person_cart[ids] = lo + (hi - lo) * u[:, 4]
        self.acc[ids] = u[:, 5]  # 촬영 위상
        self.buf_cap[:, ids] = False
        self.buf_step[:, ids] = -1
        self.has[ids] = False

    def step(
        self,
        ep_step: torch.Tensor,
        dist: torch.Tensor,
        bearing: torch.Tensor,
        visible: torch.Tensor,
        kind: torch.Tensor,
    ):
        """이번 스텝의 참값 (N, K) 을 쌓고 늦게 도착한 프레임을 처리한다. ep_step (N,) 은 에피소드 안
        스텝 번호. 반환: 붙잡은 목표 (있음, 종류, 거리, 방위, 나이) 각 (N,)."""
        n, dev = self.n, self.device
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
        self.buf_vis[slot, rows] = visible.bool()
        self.buf_kind[slot, rows] = kind.long()
        src = ep_step - self.delay_steps
        dslot = src % self.slots
        arrive = (src >= 0) & (self.buf_step[dslot, rows] == src) & self.buf_cap[dslot, rows]
        u = self._rand(n, 2)
        noise = torch.randn((n, 2), generator=self.gen, device=dev)
        got = arrive & (u[:, 0] >= self.miss)
        fd, fb = self.buf_dist[dslot, rows], self.buf_bearing[dslot, rows]
        fv, fk = self.buf_vis[dslot, rows], self.buf_kind[dslot, rows]
        seen = fv.any(-1)
        self.has = self.has & ~(got & ~seen)  # 화각 안에 아무것도 없는 프레임: 목표를 버림
        det = got & seen
        masked = torch.where(fv, fd, torch.full_like(fd, float("inf")))
        nearest = masked.argmin(-1)
        d_near = masked.gather(1, nearest[:, None])[:, 0]
        held = self.held.clamp(0, self.k - 1)
        held_ok = self.has & fv.gather(1, held[:, None])[:, 0]
        d_held = fd.gather(1, held[:, None])[:, 0]
        pick = torch.where(~held_ok | (d_near < d_held - HOLD_M), nearest, held)
        true_kind = fk.gather(1, pick[:, None])[:, 0]
        obs_kind = self._misclassify(true_kind, u[:, 1])
        d_obs = (fd.gather(1, pick[:, None])[:, 0] + self.dist_sigma * noise[:, 0]).clamp(min=0.0)
        b_obs = _wrap(fb.gather(1, pick[:, None])[:, 0] + self.bearing_sigma * noise[:, 1])
        self.held = torch.where(det, pick, self.held)
        self.kind = torch.where(det, obs_kind, self.kind)
        self.dist = torch.where(det, d_obs, self.dist)
        self.bearing = torch.where(det, b_obs, self.bearing)
        self.stamp_step = torch.where(det, src, self.stamp_step)
        self.has = self.has | det
        self.last_got, self.last_det = got, det
        steps = (ep_step - self.stamp_step).to(torch.float64)
        age = torch.where(self.has, steps * self.dt, torch.zeros_like(steps)).float()
        return self.has.clone(), self.kind.clone(), self.dist.clone(), self.bearing.clone(), age

    def _misclassify(self, kind: torch.Tensor, u: torch.Tensor) -> torch.Tensor:
        """프레임마다 종류 바꾸기: 사람 → 카트 p, 카트 → 사람 p 또는 로봇 0.05, 로봇 → 카트 0.05."""
        p, q = self.p_person_cart, self.p_robot_cart
        out = kind.clone()
        out = torch.where((kind == PERSON) & (u < p), CART, out)
        out = torch.where((kind == CART) & (u < p), PERSON, out)
        out = torch.where((kind == CART) & (u >= p) & (u < p + q), ROBOT, out)
        out = torch.where((kind == ROBOT) & (u < q), CART, out)
        return out
