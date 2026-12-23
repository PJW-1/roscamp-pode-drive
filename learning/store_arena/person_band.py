"""사람이 지나갈 띠 앞에서 서고, 비면 한 번에 지나가는 규칙 (평가 전용, 시뮬레이터 없이).

play.py --person_band true|vision. 기준과 값은 docs/rl_person_band_2026-12-22.md 2절.
watch 는 참 위치로 같은 판단을 하되 로봇을 세우지 않는다 (따라 배우기의 선생이 낼 답과 부딪힌 자리의 기록,
docs/rl_band_imitation_2026-12-22.md).

입력은 사람의 위치 · 속도 한 쌍, 로봇이 갈 경로, 지도의 벽과 진열대뿐이다. 장면이 정한 건너는 선은 쓰지 않는다.
- 띠: 사람이 걷는 직선을 앞뒤로 지도의 벽 · 진열대까지 늘린 선분. 로봇 발자국이 이 선분에
  사람 반지름 + strip_m 보다 가까워지는 경로 구간이 띠 구간이다.
- 띠에 들어가기 전 (띠 구간까지 남은 경로가 stop_m 이하): 최고 속도의 pass_frac 배로 띠 구간을 다 지날 때까지, 사람이 있을 수
  있는 구간과 발자국 사이가 pass_m 이상이면 가고, 아니면 (v, w) 목표를 0 으로 둔다. 매 스텝 다시 본다.
- 이미 띠 안이면 서지 않는다 (정책 목표 그대로 빠져나감).
- 사람이 있을 수 있는 구간: 같은 속도로 가다가 벽이나 전에 돌아서는 것을 본 자리에서 되돌아온다. 끝에서 얼마나 쉴지는 모르므로
  그 끝부터 되돌아왔을 때의 자리까지 모두 본다. 끝에서 적어도 rest_s 는 쉰다고 본다 (0 = 바로 되돌아올 수 있음, 따라 배우기의
  선생은 0.5: 장면의 0 ~ 1 s 에 맞춘 값이고 실물 사람으로 잰 값이 아님). 걷다가 멈춘 사람은 어느 쪽으로든 바로 걸을 수 있다고 본다.
- 걷는 것을 본 적이 없는 사람, still_s 넘게 멈춘 사람, 띠가 경로와 나란한 (min_cross_deg 미만) 사람은 정책에 맡긴다.
- 사람이 안 보이면 마지막으로 안 때부터 지난 시간만큼 위 구간을 늘리고, memory_s 가 지나면 잊는다.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, fields, replace

import torch

FOOT_X = (-0.0745, 0.0387)  # arena_spec footprint_x, footprint_y 와 같음 (시험이 확인)
FOOT_Y = (-0.047, 0.047)
STATE = ("has", "known", "inside", "going", "hold")  # 걷는 사람을 기억함, 지금 앎, 띠 안, 지나가기로 정함, 세움


@dataclass(frozen=True)
class BandSpec:
    person_r: float = 0.04  # m, 사람 반지름
    strip_m: float = 0.02  # 띠 구간을 정하는 여유
    pass_m: float = 0.01  # 지나는 동안 사람이 있을 수 있는 구간과 남겨야 하는 여유
    slack_s: float = 0.1  # 사람이 예측보다 이만큼 이르거나 늦어도 닿지 않아야 함
    rest_s: float = 0.0  # 걷는 사람이 끝에 닿으면 적어도 이만큼 쉰 뒤 되돌아온다고 봄
    stop_m: float = 0.04  # 띠 구간까지 남은 경로가 이 이하면 결정
    blind_m: float = 0.0  # 출발한 뒤 띠 구간까지 이만큼도 안 남으면 다시 보지 않음 (가까이 서면 사람이 안 보임)
    confirm_s: float = 0.0  # 갈 수 있음이 이만큼 이어져야 출발
    need_turn: float = 0.0  # 1 = 걷는 사람이 돌아서는 반대쪽 끝을 아직 못 봤으면 가지 않음
    pass_frac: float = 0.9  # 지나는 속도 = 최고 속도 x 이 값
    start_s: float = 0.1  # 서 있다가 출발할 때 더하는 시간
    move_mps: float = 0.03  # 이보다 느리면 멈춘 사람
    axis_s: float = 1.0  # 걷는 방향 (띠의 방향) 을 고르게 하는 시간
    speed_s: float = 1.0  # 걷는 속력을 고르게 하는 시간
    still_s: float = 2.0
    memory_s: float = 6.0
    min_cross_deg: float = 30.0
    reach_m: float = 0.9  # 앞쪽 경로를 보는 길이
    step_m: float = 0.02
    # 아래는 2026-12-24 에 더한 것 (person_table 이 켠다). 기본값은 전의 동작 그대로
    from_seen: float = 0.0  # 돌아서는 자리를 아직 못 본 끝: 0 = 벽까지 간다고 봄, 1 = 한 번 돌아선 뒤에는 처음 본 자리부터 돌아설 수 있음,
    # 2 = 처음 걸어 나올 때에도 언제든 돌아설 수 있음 (진열대 틈처럼 벽이 없는 쪽에서 돌아서는 사람)
    speed_frac: float = 0.0  # 속력이 이 비율만큼 더 느리거나 빨라도 닿지 않아야 함
    slow_gain: float = 1.0  # 지금보다 느린 속력은 이 비율만큼만 반영 (돌아서는 동안의 느린 값이 섞여 실제보다 느리게 보는 것을 막음)
    rest_once: float = 0.0  # 1 = 끝에서 쉬는 시간 rest_s 를 끝에 닿은 때부터 셈, 0 = 매번 지금부터


# 참 위치는 띠 바로 앞에서 정한다. 비전은 0.15 m 안과 좌우 약 30 도 밖을 못 봐서 사람이 오가는 양 끝이 보이는 곳에서 정한다
DEFAULTS = {
    "true": BandSpec(),
    "watch": BandSpec(),
    "vision": BandSpec(stop_m=0.28, blind_m=0.12, confirm_s=0.15, need_turn=1.0, memory_s=12.0),
}


def parse_band(text: str) -> tuple[str, BandSpec]:
    """play.py --person_band "true|vision|watch[,이름=값...]"."""
    source, *rest = text.split(",")
    if source not in DEFAULTS:
        raise ValueError(f"expected true, vision or watch first, got {text!r}")
    names, kv = {f.name for f in fields(BandSpec)}, {}
    for part in rest:
        name, eq, value = part.partition("=")
        if not eq or name not in names:
            raise ValueError(f"unknown setting {part!r}, known {sorted(names)}")
        kv[name] = float(value)
    return source, replace(DEFAULTS[source], **kv)


def _to_box(p, xy, yaw):
    c, s = torch.cos(yaw), torch.sin(yaw)
    d = p - xy
    return torch.stack((c * d[..., 0] + s * d[..., 1], -s * d[..., 0] + c * d[..., 1]), -1)


def segment_clearance(xy, yaw, a, b) -> torch.Tensor:
    """발자국에서 선분 a-b (..., 2) 까지 거리, 겹치면 0."""
    pa, pb = _to_box(a, xy, yaw), _to_box(b, xy, yaw)
    d = pb - pa
    lo = torch.tensor((FOOT_X[0], FOOT_Y[0]), device=d.device, dtype=d.dtype)
    hi = torch.tensor((FOOT_X[1], FOOT_Y[1]), device=d.device, dtype=d.dtype)
    safe = torch.where(d.abs() < 1e-9, torch.full_like(d, 1e-9), d)
    t0, t1 = (lo - pa) / safe, (hi - pa) / safe
    enter = torch.minimum(t0, t1).amax(-1).clamp(min=0.0)
    leave = torch.maximum(t0, t1).amin(-1).clamp(max=1.0)
    corners = torch.stack((lo, torch.stack((hi[0], lo[1])), hi, torch.stack((lo[0], hi[1]))))  # (4, 2)
    rel = corners - pa[..., None, :]
    g = ((rel * d[..., None, :]).sum(-1) / (d * d).sum(-1).clamp(min=1e-12)[..., None]).clamp(0.0, 1.0)
    dc = (rel - g[..., None] * d[..., None, :]).norm(dim=-1).amin(-1)

    def end(q):
        return torch.hypot((torch.maximum(lo[0] - q[..., 0], q[..., 0] - hi[0])).clamp(min=0.0),
                           (torch.maximum(lo[1] - q[..., 1], q[..., 1] - hi[1])).clamp(min=0.0))

    out = torch.minimum(dc, torch.minimum(end(pa), end(pb)))
    return torch.where(enter <= leave, torch.zeros_like(out), out)


def free_length(p, u, walls, radius: float, far: float = 5.0) -> torch.Tensor:
    """(n,) p (n, 2) 에서 단위 방향 u (n, 2) 로 반지름 radius 만큼 부풀린 벽 walls (B, 4) 에 닿을 때까지 거리.
    이미 벽 안에서 출발하면 그 벽은 보지 않는다 (위치 오차)."""
    lo, hi = walls[None, :, :2] - radius, walls[None, :, 2:] + radius
    d = torch.where(u.abs() < 1e-9, torch.full_like(u, 1e-9), u)[:, None]
    t0, t1 = (lo - p[:, None]) / d, (hi - p[:, None]) / d
    enter, leave = torch.minimum(t0, t1).amax(-1), torch.maximum(t0, t1).amin(-1)
    hit = (enter <= leave) & (enter >= 0.0)
    return torch.where(hit, enter, torch.full_like(enter, far)).amin(-1).clamp(max=far)


def path_poses(path, cum, npts, s):
    """호장 s (n, K) 의 위치 (n, K, 2) 와 접선 방향 (n, K). 끝을 넘으면 끝점."""
    n = cum.shape[0]
    rows = torch.arange(n, device=cum.device)[:, None]
    total = cum[rows[:, 0], npts - 1]
    s = torch.minimum(s.clamp(min=0.0), total[:, None])
    j = torch.arange(cum.shape[1], device=cum.device)[None]
    table = torch.where(j < npts[:, None], cum, torch.full_like(cum, math.inf))
    k = (torch.searchsorted(table.contiguous(), s.contiguous(), right=True) - 1).clamp(min=0)
    k = torch.minimum(k, (npts - 2).clamp(min=0)[:, None])
    a, b = path[rows, k], path[rows, k + 1]
    f = (s - cum[rows, k]) / (cum[rows, k + 1] - cum[rows, k]).clamp(min=1e-9)
    d = b - a
    return a + f.clamp(0.0, 1.0)[..., None] * d, torch.atan2(d[..., 1], d[..., 0])


def path_arc(path, cum, npts, prog, xy) -> torch.Tensor:
    """(n,) 로봇의 지금 호장: 진행점에서 시작하는 선분에 투영 (route_spec.follow 와 같음)."""
    rows = torch.arange(len(xy), device=xy.device)
    nxt = torch.minimum(prog + 1, npts - 1)
    a, seg = path[rows, prog], path[rows, nxt] - path[rows, prog]
    f = (((xy - a) * seg).sum(-1) / (seg * seg).sum(-1).clamp(min=1e-12)).clamp(0.0, 1.0)
    return cum[rows, prog] + f * seg.norm(dim=-1)


class BandRule:
    def __init__(self, n: int, dt: float, device, walls, spec: BandSpec = BandSpec()):
        self.dt, self.spec = dt, spec
        f32 = dict(device=device, dtype=torch.float32)
        self.walls = torch.as_tensor(walls, **f32)
        self.p, self.u = torch.zeros(n, 2, **f32), torch.zeros(n, 2, **f32)  # 마지막으로 안 자리, 진행 방향
        self.speed = torch.zeros(n, **f32)
        self.has = torch.zeros(n, dtype=torch.bool, device=device)  # 걷는 것을 본 사람을 기억함
        self.moving = torch.zeros(n, dtype=torch.bool, device=device)
        self.going = torch.zeros(n, dtype=torch.bool, device=device)  # 지나가기로 정함
        self.unseen_s, self.still_t, self.ok_t = (torch.zeros(n, **f32) for _ in range(3))
        # 기록 (에피소드 끝의 상태, episodes.npz band_*): STATE 순서의 참거짓, 선 시간의 합, 띠 구간까지 남은 경로
        self.state = torch.zeros(n, len(STATE), dtype=torch.bool, device=device)
        self.held_s, self.left = torch.zeros(n, **f32), torch.full((n,), math.inf, **f32)
        self.crossing = torch.zeros(n, dtype=torch.bool, device=device)
        self.ends = torch.zeros(n, 2, **f32)  # 걷는 직선에서 사람의 앞쪽 · 뒤쪽 끝까지 (기록: 정책의 관측)
        self.turn = torch.zeros(n, 2, 2, **f32)  # 되돌아선 자리 둘
        self.first = torch.zeros(n, 2, **f32)  # 걷는 것을 처음 본 자리
        self.extra = torch.zeros(n, 2, **f32)  # 실제로 돌아선 자리가 turn 보다 이만큼 더 밖일 수 있음 (못 본 동안)
        self.turned = torch.zeros(n, 2, dtype=torch.bool, device=device)
        self.rested = torch.zeros(n, **f32)  # 앞쪽 끝에 닿은 뒤 지난 시간
        self.last = torch.zeros(n, dtype=torch.long, device=device)  # 마지막으로 되돌아선 자리의 칸
        self.ahead = torch.arange(round(spec.reach_m / spec.step_m) + 1, **f32) * spec.step_m  # (K,)

    def reset(self, env_ids) -> None:
        for name in ("has", "moving", "going", "turned", "still_t", "unseen_s", "ok_t", "held_s", "state", "rested"):
            v = getattr(self, name).clone()  # 제자리 갱신을 쓰지 않는다: step 은 inference_mode 안에서 불린다
            v[env_ids] = 0
            setattr(self, name, v)

    def shift(self, turn, move) -> None:
        """기억한 자리와 방향을 새 틀로 옮김: 새 자리 = 옛 자리 @ turn + move (위치 추정이 고쳐졌을 때)."""
        self.p, self.first, self.turn = (v @ turn + move for v in (self.p, self.first, self.turn))
        self.u = self.u @ turn

    def set_known(self, known) -> None:
        """기록의 known 칸만 바꿈 (watch: 정책이 지금 사람을 보는지)."""
        k = STATE.index("known")
        self.state = torch.cat((self.state[:, :k], known[:, None], self.state[:, k + 1 :]), -1)

    def _remember(self, person, vel, known) -> None:
        sp, dt = self.spec, self.dt
        speed = vel.norm(dim=-1)
        walk, slow = known & (speed >= sp.move_mps), known & (speed < sp.move_mps)
        unit = vel / speed.clamp(min=1e-9)[:, None]
        cos = (unit * self.u).sum(-1)
        back = self.has & (cos < 0)
        # 못 본 동안 돌아섰으면 실제 끝은 마지막 자리와 지금 자리 가운데 바깥쪽보다 (걸은 거리 - 두 자리 사이) / 2 까지 밖
        gap = person - self.p
        beyond = torch.where(((gap * self.u).sum(-1) > 0)[:, None], person, self.p)
        more = 0.5 * (self.speed * self.unseen_s - gap.norm(dim=-1)).clamp(min=0.0)
        rested = ~self.has & (self.still_t >= 0.3) & (self.unseen_s <= 0.5)  # 방금까지 서 있는 것을 봄
        flip = walk & (back | rested)
        spot = torch.where(back[:, None], beyond, person)
        more = torch.where(back, more, torch.zeros_like(more))
        # 0.15 m 안에 아는 자리가 있으면 그 자리
        d = (self.turn - spot[:, None]).norm(dim=-1)
        slot = torch.where(self.turned, d, torch.full_like(d, 0.15)).argmin(-1)
        self.last = torch.where(flip, slot, self.last)
        far = 1 - self.last
        rows = torch.arange(len(far), device=far.device)
        past = walk & ~flip & self.turned[rows, far] & (((self.turn[rows, far] - person) * vel).sum(-1) < 0)
        cols = torch.arange(2, device=d.device)[None]
        new, out = flip[:, None] & (cols == slot[:, None]), past[:, None] & (cols == far[:, None])
        # 이미 아는 자리는 더 바깥쪽을 남김 (안쪽에서 돌아선 것처럼 보이는 것은 늦게 본 탓)
        inner = new & self.turned & back[:, None] & (((spot[:, None] - self.turn) * self.u[:, None]).sum(-1) < 0)
        self.turn = torch.where((new & ~inner)[..., None], spot[:, None], torch.where(out[..., None], person[:, None], self.turn))
        self.extra = torch.where(new, torch.where(self.turned, torch.minimum(self.extra, more[:, None]), more[:, None]),
                                 torch.where(out, torch.zeros_like(self.extra), self.extra))
        self.turned = self.turned | new | out
        # 방향은 같은 직선 위에서 고르게 하고, 직선이 바뀌었으면 (60도 넘게) 새로 잡음
        side = torch.where((cos < 0)[:, None], -self.u, self.u)
        g = dt / max(sp.axis_s, dt)
        axis = torch.where((self.has & (cos.abs() > 0.5))[:, None], (1 - g) * side + g * unit, unit)
        axis = axis / axis.norm(dim=-1).clamp(min=1e-9)[:, None]
        self.u = torch.where(walk[:, None], axis, self.u)
        self.first = torch.where((walk & ~self.has)[:, None], person, self.first)
        self.p = torch.where(known[:, None], person, self.p)
        g = dt / max(sp.speed_s, dt)
        g = torch.where(speed < self.speed, g * sp.slow_gain, g)
        self.speed = torch.where(walk, torch.where(self.has, (1 - g) * self.speed + g * speed, speed), self.speed)
        self.moving = torch.where(known, walk, self.moving)
        self.still_t = torch.where(slow, self.still_t + dt, torch.where(walk, 0.0, self.still_t))
        self.unseen_s = torch.where(known, 0.0, self.unseen_s + dt)
        self.has = (self.has | walk) & (self.unseen_s <= sp.memory_s) & (self.still_t <= sp.still_s)
        self.turned = self.turned & self.has[:, None]  # 잊은 사람의 돌아선 자리도 잊음

    def _ends(self, fwd, back):
        """앞쪽 끝의 가장 가까운 자리와 가장 먼 자리, 뒤쪽 끝까지 거리, 앞쪽 끝을 아는지. 끝은 벽 또는 아는 되돌아선
        자리다. 걷는 사람은 마지막으로 돌아선 자리의 반대쪽만, 멈춘 사람은 두 자리 가운데 먼 쪽만 본다."""
        d = ((self.turn - self.p[:, None]) * self.u[:, None]).sum(-1)  # (n, 2)
        d = torch.where(self.turned, d, torch.zeros_like(d))
        k = torch.where(self.moving, 1 - self.last, d.abs().argmax(-1))[:, None]
        d, ok, more = d.gather(1, k)[:, 0], self.turned.gather(1, k)[:, 0], self.extra.gather(1, k)[:, 0]
        use = ok & (self.moving | (d > 0))
        lo = torch.where(use, torch.minimum(fwd, d.clamp(min=0.0)), fwd)
        hi = torch.where(use, torch.minimum(fwd, d.clamp(min=0.0) + more), fwd)
        if self.spec.from_seen > 0:
            seen = ((self.first - self.p) * self.u).sum(-1).clamp(min=0.0)
            open_ = self.moving & ~ok & (self.turned.any(-1) | (self.spec.from_seen > 1))
            lo = torch.where(open_, torch.minimum(lo, seen), lo)
        back = torch.where(ok & ~self.moving & (d < 0), torch.minimum(back, more - d), back)
        return lo, hi, back, self.turned.gather(1, (1 - self.last)[:, None])[:, 0]

    def _reach(self, t, slack: float, near, far, back):
        """t (n, K) 초 뒤 사람이 있을 수 있는 구간의 두 끝 (n, K, 2). 걷는 사람은 앞쪽 끝까지는 같은 속도로 가고,
        끝에서는 얼마나 쉴지 모르므로 그 끝부터 rest_s 만 쉬고 되돌아왔을 때의 자리까지 모두 본다. 멈춘 사람은 양쪽 모두."""
        v, f = self.speed[:, None], self.spec.speed_frac
        early, late = v * (1 - f) * (t - slack).clamp(min=0.0), v * (1 + f) * (t + slack)
        hi = torch.minimum(late, far[:, None])
        end = near[:, None]
        rest = (self.spec.rest_s - self.spec.rest_once * self.rested).clamp(min=0.0)[:, None]
        back_at = end - (v * (1 + f) * (t + slack - rest) - end).clamp(min=0.0)  # 끝에 닿기 전과 쉬는 동안은 끝
        lo = torch.where(self.moving[:, None], torch.minimum(early, back_at), -late)
        lo = torch.maximum(lo, -back[:, None])
        p, u = self.p[:, None], self.u[:, None]
        return p + lo[..., None] * u, p + hi[..., None] * u

    def step(self, target, path, cum, npts, prog, xy, yaw, v_cap, person, vel, known):
        """(목표 (n, 2), 세웠는지 (n,)). person, vel (n, 2), known (n,): 이 스텝에 아는 사람 위치 · 속도."""
        sp = self.spec
        self._remember(person, vel, known)
        fwd = free_length(self.p, self.u, self.walls, sp.person_r)
        back = free_length(self.p, -self.u, self.walls, sp.person_r)
        a, b = self.p - back[:, None] * self.u, self.p + fwd[:, None] * self.u
        near = sp.person_r + sp.strip_m
        inside = segment_clearance(xy, yaw, a, b) < near
        here = path_arc(path, cum, npts, prog, xy)
        pos, ang = path_poses(path, cum, npts, here[:, None] + self.ahead[None])
        k_all = torch.arange(len(self.ahead), device=xy.device)[None]
        touch = segment_clearance(pos, ang, a[:, None], b[:, None]) < near
        first = torch.where(touch, k_all, len(self.ahead)).amin(-1)
        found = first < len(self.ahead)
        gone = ~touch & (k_all > first[:, None])  # 띠를 지난 첫 점부터는 보지 않음
        run = touch & (gone.long().cumsum(-1) == 0)
        k = first.clamp(max=len(self.ahead) - 1)[:, None]
        tang = ang.gather(1, k)[:, 0]
        cross = (self.u[:, 0] * torch.sin(tang) - self.u[:, 1] * torch.cos(tang)).abs()
        crossing = self.crossing = cross >= math.sin(math.radians(sp.min_cross_deg))
        t = self.ahead[None] / (sp.pass_frac * v_cap)[:, None] + sp.start_s + self.unseen_s[:, None]
        near_end, far_end, back, seen_end = self._ends(fwd, back)
        self.ends = torch.where(self.has[:, None], torch.stack((near_end, back), -1), 0.0)
        self.rested = torch.where(self.has & self.moving & (near_end <= 0.02), self.rested + self.dt, 0.0)

        c = segment_clearance(pos, ang, *self._reach(t, sp.slack_s, near_end, far_end, back))
        clear = ((c >= sp.person_r + sp.pass_m) | ~run).all(-1)
        left = self.ahead[k[:, 0]]  # 띠 구간까지 남은 경로
        again = clear | (left <= sp.blind_m)
        ok = clear & (seen_end | (sp.need_turn <= 0))
        self.ok_t = torch.where(ok, self.ok_t + self.dt, torch.zeros_like(self.ok_t))
        good = torch.where(self.going, again, ok & (self.ok_t > sp.confirm_s))
        at_band = self.has & ~inside & found & crossing & (left <= sp.stop_m)
        self.going = (at_band | inside) & good
        hold = at_band & ~good
        self.held_s = self.held_s + hold * self.dt
        self.state = torch.stack((self.has, known, inside, self.going, hold), -1)
        self.left = torch.where(found, left, torch.full_like(left, math.inf))
        return torch.where(hold[:, None], torch.zeros_like(target), target), hold


class PersonFit:
    """비전 탐지 (정책의 비전 칸과 속도 칸이 받는 것과 같은 늦음 · 놓침 · 오차 · 오분류) 로 사람의 지금 위치와
    속도를 구한다. 최근 window_s 안에 찍힌 탐지의 자리에 직선 (등속) 을 맞춘다. person_velocity 의 칼만 추적기는
    사람이 되돌아설 때 약 1 s 늦어서 쓰지 않는다. 탐지가 min_n 개, 찍힌 폭이 min_span_s 보다 적거나 마지막 탐지가
    max_age_s 보다 오래되면 모름. 탐지는 표면의 가까운 점이라 로봇 반대쪽으로 반지름만큼 민다."""

    def __init__(self, n: int, dt: float, slots: int, device, person_r: float, window_s: float = 0.6, long_s: float = 1.2,
                 min_n: int = 3, min_span_s: float = 0.2, max_age_s: float = 0.5, agree_mps: float = 0.05, size: int = 24):
        self.dt, self.r = dt, person_r
        self.window, self.long, self.min_n, self.agree = round(window_s / dt), round(long_s / dt), min_n, agree_mps
        self.min_span, self.max_age = round(min_span_s / dt), round(max_age_s / dt)
        self.rows = torch.arange(n, device=device)
        self.pose = torch.zeros(slots, n, 3, device=device)
        self.z = torch.zeros(size, n, 2, device=device)
        self.at = torch.full((size, n), -(10**6), dtype=torch.long, device=device)  # 찍은 스텝
        self.head = torch.zeros(n, dtype=torch.long, device=device)

    def reset(self, env_ids) -> None:
        at = self.at.clone()
        at[:, env_ids] = -(10**6)
        self.at = at

    def start(self, xy, yaw) -> None:
        """이미 돌던 비전에 붙일 때 부름: 전에 찍혀 나중에 도착할 프레임의 자세를 지금 자세로 둠 (로봇이 아직 서 있음)."""
        self.pose[:] = torch.cat((xy, yaw[:, None]), -1)

    def step(self, step, xy, yaw, det, src, dist, bearing):
        """제어 스텝마다 한 번: 자세를 기록하고 det (n,) 인 env 의 탐지 (찍은 스텝 src, 거리, 방위) 를 넣는다."""
        slots, size = self.pose.shape[0], self.at.shape[0]
        self.pose[step % slots, self.rows] = torch.cat((xy, yaw[:, None]), -1)
        p = self.pose[src % slots, self.rows]
        a, d = p[:, 2] + bearing, dist + self.r
        z = p[:, :2] + d[:, None] * torch.stack((torch.cos(a), torch.sin(a)), -1)
        new = det & (src > self.at.amax(0))
        h = self.head
        self.z[h, self.rows] = torch.where(new[:, None], z, self.z[h, self.rows])
        self.at[h, self.rows] = torch.where(new, src, self.at[h, self.rows])
        self.head = torch.where(new, (h + 1) % size, h)

    def _fit(self, step, window: int):
        last = self.at.amax(0)
        use = self.at > (last - window)[None]  # (M, n)
        w = use.float()
        t = torch.where(use, (self.at - step[None]).float() * self.dt, torch.zeros_like(w))
        cnt = w.sum(0)
        first = torch.where(use, self.at, last[None]).amin(0)
        ok = (cnt >= self.min_n) & (last - first >= self.min_span) & (step - last <= self.max_age)
        c = cnt.clamp(min=1.0)
        tm, zm = (w * t).sum(0) / c, (w[..., None] * self.z).sum(0) / c[:, None]
        dtm = (t - tm[None]) * w
        var = (dtm * dtm).sum(0).clamp(min=1e-9)
        v = (dtm[..., None] * (self.z - zm[None])).sum(0) / var[:, None]
        return zm - v * tm[:, None], v, ok

    def now(self, step):
        """(위치 (n, 2), 속도 (n, 2), 앎 (n,)): step (n,) 시각의 값. 긴 창과 짧은 창의 속도가 비슷하면 잡음이 적은 긴 창을
        쓰고, 다르면 (막 돌아섬 · 멈춤) 짧은 창을 쓴다."""
        p, v, ok = self._fit(step, self.window)
        pl, vl, _ = self._fit(step, self.long)
        same = ((v - vl).norm(dim=-1) <= self.agree)[:, None]
        p, v = torch.where(same, pl, p), torch.where(same, vl, v)
        return torch.where(ok[:, None], p, 0.0), torch.where(ok[:, None], v, 0.0), ok
