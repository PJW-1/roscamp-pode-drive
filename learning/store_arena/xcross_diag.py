"""x_cross B단계 진단 계산(시뮬레이터 없이): 사람이 섹터 최솟값인지, critic 값, R 추정, 마지막 1 s 창.

xcross_run.py 가 스텝마다 부르고, 끝난 뒤 summarize 로 표를 만든다.
"""

from __future__ import annotations

import math

import numpy as np
import torch

ENCOUNTER_M = 0.15  # encounter.ENCOUNTER_M 과 같은 몸체 간격 [m]
MATCH_TOL_M = 0.02  # 라이다 거리와 사람까지 계산 거리가 이만큼 안이면 그 레이는 사람을 맞힘
WINDOW_STEPS = 20  # 충돌 직전 1 s (제어 0.05 s)


def person_ray_ranges(origin, yaw, pos, radius: float, n_rays: int) -> torch.Tensor:
    """(n, rays) 라이다 중심 origin (n, 2) 에서 레이 i (base 기준 -180 + i * 360 / n deg) 로 원 (pos, radius)
    까지 거리, 안 맞으면 inf. 원 안에서 시작하면 0."""
    ang = yaw[:, None] + torch.deg2rad(
        -180.0 + torch.arange(n_rays, device=origin.device) * (360.0 / n_rays)
    )[None]
    d = torch.stack((torch.cos(ang), torch.sin(ang)), -1)  # (n, R, 2)
    m = (pos - origin)[:, None]  # (n, 1, 2)
    b = (m * d).sum(-1)
    c = (m * m).sum(-1) - radius * radius
    disc = b * b - c
    t = b - torch.sqrt(disc.clamp(min=0.0))
    inside = c <= 0
    t = torch.where(inside, torch.zeros_like(t), t)
    hit = inside | ((disc >= 0) & (t >= 0))
    return torch.where(hit, t, torch.full_like(t, math.inf))


def person_is_sector_min(ranges, rp, sectors: int, obs_max: float, tol: float = MATCH_TOL_M):
    """(n,) bool: 관측 섹터 가운데 하나 이상에서 섹터 최솟값이 사람을 맞힌 레이에서 나옴.
    ranges (n, R) 관측 거리 (ts.lidar_sectors 와 같이 비유한값은 obs_max, obs_max 로 자름),
    rp (n, R) person_ray_ranges. 레이가 사람을 맞힘: rp <= obs_max 이고 |거리 - rp| <= tol."""
    r = torch.nan_to_num(ranges, nan=obs_max, posinf=obs_max).clamp(max=obs_max)
    n = r.shape[0]
    sec_min = r.view(n, sectors, -1).min(-1).values
    hits = (rp <= obs_max) & ((r - rp).abs() <= tol)
    hit_r = torch.where(hits, r, torch.full_like(r, math.inf)).view(n, sectors, -1).min(-1).values
    return (hit_r <= sec_min + 1e-6).any(-1)


def critic_value(sd: dict, x: torch.Tensor, eps: float = 1e-2) -> torch.Tensor:
    """(n,) rsl_rl MLPModel critic (정규화 + ELU MLP) 값. sd 는 checkpoint 의 critic_state_dict."""
    h = (x - sd["obs_normalizer._mean"]) / (sd["obs_normalizer._std"] + eps)
    layers = sorted({int(k.split(".")[1]) for k in sd if k.startswith("mlp.")})
    for i, k in enumerate(layers):
        h = h @ sd[f"mlp.{k}.weight"].T + sd[f"mlp.{k}.bias"]
        if i < len(layers) - 1:
            h = torch.nn.functional.elu(h)
    return h[:, 0]


def r_hat(v, collision_abs: float, time_abs: float, gamma: float, wait_steps: int = 20):
    """계획 5절 R 추정: (|충돌 벌점| + V) / (V (1 - gamma^k) + k |시간 벌점|), k = 1 s 스텝 수."""
    v = np.asarray(v, dtype=float)
    return (collision_abs + v) / (v * (1.0 - gamma**wait_steps) + wait_steps * time_abs)


def before_encounter_index(gap, length, enc_m: float = ENCOUNTER_M) -> np.ndarray:
    """(E,) 에피소드마다 간격이 처음 enc_m 아래로 떨어지기 바로 전 스텝 (만남 직전 상태). gap (T, E),
    length (E,) 기록 스텝 수. 만남이 없거나 첫 스텝부터 아래면 -1."""
    T, E = gap.shape
    valid = np.arange(T)[:, None] < length[None]
    below = (gap < enc_m) & valid
    first = np.where(below.any(0), below.argmax(0), -1)
    return np.where(first > 0, first - 1, -1)


def last_window(arr, length, w: int = WINDOW_STEPS) -> np.ndarray:
    """(E, w) 에피소드마다 마지막 기록 w 스텝 (오래된 것부터), 모자라면 앞을 nan."""
    T, E = arr.shape
    idx = length[:, None] - w + np.arange(w)[None]  # (E, w)
    ok = idx >= 0
    vals = arr[np.clip(idx, 0, T - 1), np.arange(E)[:, None]].astype(float)
    return np.where(ok, vals, np.nan)


def quartiles(x) -> dict:
    x = np.asarray(x, dtype=float)
    x = x[np.isfinite(x)]
    if not len(x):
        return {"n": 0}
    p = np.percentile(x, [10, 25, 50, 75, 90])
    return {"n": int(len(x)), "mean": round(float(x.mean()), 4),
            **{f"p{q}": round(float(v), 4) for q, v in zip((10, 25, 50, 75, 90), p, strict=True)}}
