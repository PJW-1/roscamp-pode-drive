"""움직이는 것 근처 보상 항(시뮬레이터 없이): 불편 거리, 양보, 서로 막힘. 모두 가중치 0 이면 꺼짐.

설정은 ArenaSpec 의 near_dyn_m / w_near_dyn, yield_m / w_yield, block_m / w_block / block_v_mps 한 곳이다.
간격은 우리 몸체 박스와 mover/로봇 표면 사이 거리 (footprint_clearance 와 같음, 겹치면 0, 비활성 inf).
모두 제어 스텝마다 더하는 항이고 성공/충돌 같은 끝 보상은 건드리지 않는다.
"""

from __future__ import annotations

import torch

# 한 스텝 이동이 이보다 작으면 거리가 줄지 않은 것으로 봄 [m] (0.02 m/s x 0.05 s)
STEP_EPS_M = 1e-3


def near_dyn_penalty(gap: torch.Tensor, near_m: float, weight: float) -> torch.Tensor:
    """(n,) 불편 거리 벌점: gap (n,) 이 near_m 미만이면 weight * (near_m - gap) / near_m.
    CrowdNav/SARL 의 discomfort distance 를 몸체 간격에 적용. near_m <= 0 또는 weight 0 이면 0."""
    if near_m <= 0 or weight == 0:
        return torch.zeros_like(gap)
    return weight * ((near_m - gap) / near_m).clamp(min=0.0)


def yield_reward(
    gap: torch.Tensor,
    priority: torch.Tensor,
    rob_prev: torch.Tensor,
    rob_now: torch.Tensor,
    our_prev: torch.Tensor,
    our_now: torch.Tensor,
    yield_m: float,
    weight: float,
) -> torch.Tensor:
    """(n,) 양보 보상. gap (n, k) 로봇별 몸체 간격, priority (n, k) 로봇이 우리보다 우선,
    rob_prev/rob_now (n, k, 2) 와 our_prev/our_now (n, 2) 는 이번 스텝 전후 중심 위치.

    로봇 k 가 '다가옴': 로봇 자신의 이번 스텝 이동이 우리 직전 위치와의 중심 거리를 STEP_EPS_M 넘게 줄임
        |rob_now - our_prev| < |rob_prev - our_prev| - STEP_EPS_M.
    우리가 '간격을 지킴': 우리 이번 스텝 이동이 로봇 현재 위치와의 중심 거리를 STEP_EPS_M 넘게 줄이지 않음
        |rob_now - our_now| >= |rob_now - our_prev| - STEP_EPS_M (서 있거나 물러남).
    우선 로봇이 yield_m 이내 (gap < yield_m) 에서 다가오는 경우가 하나라도 있고, 그 모두에 대해 간격을
    지키면 weight, 아니면 0. yield_m <= 0 또는 weight 0 이면 0."""
    out = torch.zeros(gap.shape[0], device=gap.device)
    if yield_m <= 0 or weight == 0 or gap.shape[1] == 0:
        return out
    d_before = (rob_prev - our_prev[:, None]).norm(dim=-1)
    d_robot_moved = (rob_now - our_prev[:, None]).norm(dim=-1)
    d_now = (rob_now - our_now[:, None]).norm(dim=-1)
    approaching = d_robot_moved < d_before - STEP_EPS_M
    keeps = d_now >= d_robot_moved - STEP_EPS_M
    relevant = priority & (gap < yield_m) & approaching
    ok = relevant.any(-1) & (keeps | ~relevant).all(-1)
    return torch.where(ok, out + weight, out)


def block_penalty(
    gap: torch.Tensor,
    v_ours: torch.Tensor,
    v_robots: torch.Tensor,
    block_m: float,
    v_still: float,
    weight: float,
) -> torch.Tensor:
    """(n,) 서로 막힘 벌점: 어떤 로봇 k 와 gap (n, k) < block_m 이고 우리 속력 v_ours (n,) 와 그 로봇 속력
    v_robots (n, k) 가 모두 v_still 미만이면 weight. block_m <= 0 또는 weight 0 이면 0."""
    out = torch.zeros(gap.shape[0], device=gap.device)
    if block_m <= 0 or weight == 0 or gap.shape[1] == 0:
        return out
    stuck = (gap < block_m) & (v_robots < v_still) & (v_ours < v_still)[:, None]
    return torch.where(stuck.any(-1), out + weight, out)


def person_hit(collided: torch.Tensor, mover_nearest: torch.Tensor, gaps: torch.Tensor) -> torch.Tensor:
    """(n,) 사람 충돌: 충돌했고 충돌 순간 가장 가까운 것이 mover 이며, 그 mover 들 가운데 가장 가까운 것이
    사람 (gaps (n, M) 의 0 번 칸, mover_spec.MOVERS 순서) 이다. 시뮬의 참값 클래스를 쓴다."""
    return collided & mover_nearest & (gaps.argmin(-1) == 0)


def person_terms(hit: torch.Tensor, gap: torch.Tensor, w_collision: float, spec) -> dict:
    """사람 항 (계획 3-2 R2). 켠 것만 dict 에 넣는다 (기본값이면 빈 dict: 이전과 같은 보상).
    person_collision: 사람 충돌 hit (n,) 에 (w_person_collision - w_collision), 충돌 항과 합치면
    w_person_collision. person_near: 몸체-사람 간격 gap (n,) 이 person_near_m 미만이면
    w_person_near * (1 - gap / person_near_m)."""
    out = {}
    if spec.w_person_collision:
        out["person_collision"] = (spec.w_person_collision - w_collision) * hit.float()
    if spec.person_near_m > 0 and spec.w_person_near:
        out["person_near"] = near_dyn_penalty(gap, spec.person_near_m, spec.w_person_near)
    return out


# ---- R3 (docs/rl_person_wait_2026-12-22.md): 닿을 길로 계속 가면 벌점, 길 위 사람 앞에서 서면 시간 벌점 없음 ----
def sight_blocked(p: torch.Tensor, q: torch.Tensor, rects: torch.Tensor) -> torch.Tensor:
    """(n,) 선분 p-q (n, 2) 가 축정렬 rect (n, B, 4) 하나라도 지나는지 (진열대나 상자가 사이를 막음)."""
    d = (q - p)[:, None]
    d = torch.where(d.abs() < 1e-9, torch.full_like(d, 1e-9), d)
    a, b = (rects[..., :2] - p[:, None]) / d, (rects[..., 2:] - p[:, None]) / d
    enter = torch.minimum(a, b).amax(-1).clamp(min=0.0)
    leave = torch.maximum(a, b).amin(-1).clamp(max=1.0)
    return (enter < leave).any(-1)


def closest_ahead(rel: torch.Tensor, vel: torch.Tensor, horizon_s: float) -> torch.Tensor:
    """(n,) 상대 위치 rel, 상대 속도 vel (n, 2) 이 그대로일 때 horizon_s 안에 가장 가까운 중심 거리."""
    t = (-(rel * vel).sum(-1) / (vel * vel).sum(-1).clamp(min=1e-9)).clamp(0.0, horizon_s)
    return (rel + t[:, None] * vel).norm(dim=-1)


def approach_penalty(xy, v, person, v_person, active, v_cap, spec) -> torch.Tensor:
    """(n,) 지금 속도 (v, v_person (n, 2) m/s) 로 approach_s 안에 중심 거리가 approach_m 보다 가까워질 때의 벌점.
    예측 거리 approach_m 에서 0, approach_knee_m 에서 w_approach_far, approach_hit_m 이하에서 w_approach (선형 둘).
    우리 속력 / v_cap 을 곱한다: 진행 보상도 같은 비율이라 닿을 길에서는 어느 속력이든 벌점이 더 크고, 서 있으면 0.
    우리 움직임이 예측 거리를 STEP_EPS_M 넘게 줄이지 않으면 (서 있을 때보다 가까워지지 않음) 0."""
    rel = person - xy
    d = closest_ahead(rel, v_person - v, spec.approach_s)
    ours = d < closest_ahead(rel, v_person, spec.approach_s) - STEP_EPS_M
    far = ((spec.approach_m - d) / (spec.approach_m - spec.approach_knee_m)).clamp(0.0, 1.0)
    hit = ((spec.approach_knee_m - d) / (spec.approach_knee_m - spec.approach_hit_m)).clamp(0.0, 1.0)
    w = spec.w_approach_far * far + (spec.w_approach - spec.w_approach_far) * hit
    share = (v.norm(dim=-1) / v_cap).clamp(max=1.0)
    return torch.where(active & ours, w * share, torch.zeros_like(d))


def wait_free(on_path: torch.Tensor, speed: torch.Tensor, w_time: float, v_still: float = 0.02) -> torch.Tensor:
    """(n,) 길 위 사람 앞 (on_path) 에서 서 있는 (speed < v_still) 스텝의 시간 벌점을 되돌림. 그 이상은 주지 않는다."""
    return -w_time * (on_path & (speed < v_still)).float()
