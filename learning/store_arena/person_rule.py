"""길 위 사람 판정과 평가 전용 정지 규칙 (시뮬레이터 없이).

판정은 실물 규칙 (pode_fsm/person_watch.py along_on) 과 같다: 사람을 로봇보다 앞쪽 경로에 투영해 옆으로
side_m 안, 경로를 따라 reach_m 안이면 길 위. 여기서는 사람의 참 위치를 쓴다 (실물은 검출).
play.py --person_path_stop 의 PathStop 과 R3 보상의 시간 벌점 면제 (arena wait_free_m) 가 같이 쓴다.
"""

from __future__ import annotations

import math

import torch


def ahead_on_path(path, cum, npts, prog, xy, person, side_m: float, reach_m: float):
    """(로봇에서 경로를 따라 사람까지 거리 (n,), 길 위인지 (n,)).
    path (n, L, 2), cum (n, L), npts (n,), prog (n,) 진행 인덱스 (route_spec.follow), xy · person (n, 2)."""
    n, lmax = cum.shape
    a, seg = path[:, :-1], path[:, 1:] - path[:, :-1]
    s0, length = cum[:, :-1], cum[:, 1:] - cum[:, :-1]
    i = torch.arange(lmax - 1, device=xy.device)[None]
    real = (i < npts[:, None] - 1) & (length > 0)
    div = torch.where(real, length, torch.ones_like(length))
    # 로봇의 호장: 진행점에서 시작하는 선분에 투영 (route_spec.follow 와 같음)
    rows = torch.arange(n, device=xy.device)
    p = prog.clamp(max=lmax - 2)
    f = (((xy - a[rows, p]) * seg[rows, p]).sum(-1) / div[rows, p] ** 2).clamp(0.0, 1.0)
    here = cum[rows, prog] + torch.where(real[rows, p] & (prog == p), f * length[rows, p], 0.0)
    # 사람: here 이후 선분 가운데 가장 가까운 점
    lo = ((here[:, None] - s0) / div).clamp(min=0.0)
    ok = real & (lo <= 1.0)
    g = ((person[:, None] - a) * seg).sum(-1) / div**2
    g = torch.minimum(torch.maximum(g, lo), torch.ones_like(g))
    off = (person[:, None] - a - g[..., None] * seg).norm(dim=-1)
    off, k = torch.where(ok, off, torch.full_like(off, math.inf)).min(-1)
    along = s0[rows, k] + g[rows, k] * length[rows, k] - here
    return along, (off <= side_m) & (along <= reach_m)


def parse_path_stop(text: str) -> tuple[float, ...]:
    """play.py --person_path_stop "RANGE_M,SIDE_M,CLEAR_S[,WAIT_S]"."""
    parts = text.split(",")
    if len(parts) not in (3, 4):
        raise ValueError(f"expected RANGE_M,SIDE_M,CLEAR_S[,WAIT_S], got {text!r}")
    reach, side, clear = (float(p) for p in parts[:3])
    if len(parts) == 4:
        if not 0 < float(parts[3]) < math.inf:
            raise ValueError(f"WAIT_S must be > 0, got {text!r}")
        return (*parse_path_stop(",".join(parts[:3])), float(parts[3]))
    if not (0 < reach < math.inf and 0 < side < math.inf and 0 <= clear < math.inf):
        raise ValueError(f"RANGE_M and SIDE_M must be > 0 and CLEAR_S >= 0, got {text!r}")
    return reach, side, clear


class PathStop:
    """길 위 사람이 reach_m 안이면 서고 ((v, w) 목표 0), clear_s 동안 길 위에 없으면 정책대로 다시 감.
    wait_s 를 주면 (person_moves 의 3 s) 한 번에 그만큼만 서고, 사람이 길에서 비켜 clear_s 가 지날 때까지는 다시 서지 않는다."""

    def __init__(self, n: int, dt: float, device, reach_m: float, side_m: float, clear_s: float, wait_s: float = math.inf):
        self.reach_m, self.side_m, self.clear_s = reach_m, side_m, clear_s
        self.clear_steps = round(clear_s / dt)
        self.wait_steps = wait_s / dt
        self.held = torch.zeros(n, device=device)  # 이번에 선 스텝 수
        self.since = torch.full((n,), self.clear_steps, dtype=torch.long, device=device)

    def reset(self, env_ids) -> None:
        # 제자리 갱신을 쓰지 않는다: step 은 play.py 의 inference_mode 안에서 불린다 (rule_backoff 와 같음)
        since = self.since.clone()
        since[env_ids] = self.clear_steps
        self.since = since
        held = self.held.clone()
        held[env_ids] = 0.0
        self.held = held

    def step(self, target: torch.Tensor, on_path: torch.Tensor):
        """(목표 (n, 2), 막았는지 (n,)). on_path: 이 스텝에 길 위 사람이 reach_m 안에 있음."""
        self.since = torch.where(on_path, 0, self.since + 1)
        hold = on_path | (self.since < self.clear_steps)
        self.held = torch.where(hold, self.held + 1, 0.0)
        hold = hold & (self.held <= self.wait_steps)
        return torch.where(hold[:, None], torch.zeros_like(target), target), hold
