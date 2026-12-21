"""규칙 후진 기준선 (play.py --policy rule_backoff, 시뮬레이터 없이). ESCAPE.md 참고.

실물 복구와 같은 순서: 곧게 후진 (Nav2 BackUp), 그 자리에서 lookahead 점 쪽으로 돌기, 그 점을 따라 가기.
후진 값은 pode_fsm params (backup_max_m 0.15, backup_time_allowance_s 5.0) 와 behavior_server
(simulate_ahead_time 2.0, min/max_rotational_vel 0.4/1.0) 를 따르고, 속도는 backup_speed_mps 0.08 이
정책 행동 한도 v_min -0.05 를 넘으므로 0.05 로 둔다 (정책과 같은 한도).
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import torch

BACK, TURN, GO = 0, 1, 2


@dataclass(frozen=True)
class BackoffCfg:
    back_speed: float = 0.05  # m/s
    back_dist: float = 0.15  # m, backup_max_m
    back_time: float = 5.0  # s, backup_time_allowance_s
    sim_ahead_s: float = 2.0  # s, 이 시간 동안 갈 거리 안에 뒤 장애물이 있으면 멈춤
    turn_tol: float = 0.15  # rad, 이보다 작으면 돌기를 끝내고 감
    go_turn: float = 0.6  # rad, 가다가 이보다 틀어지면 다시 제자리 돌기
    k_w: float = 2.0  # w = k_w * 각도
    w_min: float = 0.4
    w_max: float = 1.0
    lidar_x: float = -0.017  # goal_reach_env.LIDAR_POS
    rear_x: float = -0.0745  # arena_spec footprint_x 뒤 끝
    half_w: float = 0.047  # footprint_y
    side_margin: float = 0.01


def rear_gap(ranges: torch.Tensor, cfg: BackoffCfg = BackoffCfg()) -> torch.Tensor:
    """(n,) 곧게 후진할 띠 (몸 폭 + 여유) 안에서 몸 뒤 끝부터 가장 가까운 라이다 점까지 거리, 없으면 inf.
    레이 i 의 각은 -180 + i * 360 / R deg (arena_spec.ray_angles)."""
    n_rays = ranges.shape[1]
    ang = torch.deg2rad(-180.0 + torch.arange(n_rays, device=ranges.device) * (360.0 / n_rays))
    hit = torch.isfinite(ranges)
    r = torch.where(hit, ranges, torch.zeros_like(ranges))
    px = cfg.lidar_x + r * torch.cos(ang)
    py = r * torch.sin(ang)
    band = hit & (py.abs() <= cfg.half_w + cfg.side_margin) & (px < cfg.rear_x)
    gap = torch.where(band, cfg.rear_x - px, torch.full_like(px, math.inf))
    return gap.amin(-1)


class RuleBackoff:
    """env 별 상태 기계. reset(mask) 는 끝난 env 를 후진 단계로 되돌림."""

    def __init__(self, n: int, dt: float, device, cfg: BackoffCfg = BackoffCfg()):
        self.cfg, self.dt = cfg, dt
        self.phase = torch.full((n,), BACK, dtype=torch.long, device=device)
        self.t = torch.zeros(n, device=device)
        self.origin = torch.zeros(n, 2, device=device)
        self.fresh = torch.ones(n, dtype=torch.bool, device=device)

    def reset(self, mask: torch.Tensor) -> None:
        # 제자리 갱신을 쓰지 않는다: step 은 play.py 의 inference_mode 안에서 불려 상태가 inference 텐서가 되고,
        # reset 은 그 밖에서 불린다 (제자리 갱신이면 RuntimeError)
        self.phase = torch.where(mask, torch.full_like(self.phase, BACK), self.phase)
        self.t = torch.where(mask, torch.zeros_like(self.t), self.t)
        self.fresh = self.fresh | mask

    def step(self, ranges, la_ang, xy, top) -> torch.Tensor:
        """목표 (v, w) (n, 2). la_ang: 로봇 프레임 lookahead 각, top: env 별 최고 선속도 (n,)."""
        c = self.cfg
        self.origin = torch.where(self.fresh[:, None], xy, self.origin)
        self.fresh[:] = False
        back = self.phase == BACK
        moved = (xy - self.origin).norm(dim=-1)
        left = (c.back_dist - moved).clamp(min=0.0)
        blocked = rear_gap(ranges, c) <= torch.clamp(left, max=c.back_speed * c.sim_ahead_s)
        done_back = back & ((moved >= c.back_dist) | (self.t >= c.back_time) | blocked)
        self.phase = torch.where(done_back, TURN, self.phase)
        self.t = torch.where(back & ~done_back, self.t + self.dt, self.t)
        a = torch.atan2(torch.sin(la_ang), torch.cos(la_ang))
        turn = self.phase == TURN
        self.phase = torch.where(turn & (a.abs() < c.turn_tol), GO, self.phase)
        self.phase = torch.where((self.phase == GO) & (a.abs() > c.go_turn), TURN, self.phase)
        w_turn = torch.sign(a) * (c.k_w * a.abs()).clamp(c.w_min, c.w_max)
        v_go = top * torch.cos(a).clamp(min=0.0)
        w_go = (c.k_w * a).clamp(-c.w_max, c.w_max)
        v = torch.where(self.phase == BACK, -c.back_speed,
                        torch.where(self.phase == GO, v_go, torch.zeros_like(v_go)))
        w = torch.where(self.phase == BACK, torch.zeros_like(a),
                        torch.where(self.phase == GO, w_go, w_turn))
        return torch.stack((v, w), -1)


def to_action(target: torch.Tensor, top: torch.Tensor, v_min: float, w_max: float):
    """task_spec.action_to_target 의 역: 목표 (v, w) -> 행동 [-1, 1]^2."""
    a_v = 2.0 * (target[:, 0] - v_min) / (top - v_min) - 1.0
    a_w = target[:, 1] / w_max
    return torch.stack((a_v, a_w), -1).clamp(-1.0, 1.0)
