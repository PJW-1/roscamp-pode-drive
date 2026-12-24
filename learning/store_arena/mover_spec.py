"""시뮬레이터 없이 쓰는 이동 장애물(사람과 수레): 구간 샘플링과 움직임.

모양과 기준 속도는 Gazebo 벤치마크 값이다. 에피소드마다 mover 별로 등장 여부, HALL 빈 공간의 직선 구간,
속도, 양끝 정지, 시작 위치를 뽑는다.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import torch


@dataclass(frozen=True)
class MoverShape:
    name: str
    kind: str  # "cylinder" (size = 반지름, 높이) 또는 "box" (size = 길이, 폭, 높이)
    size: tuple[float, ...]
    speed: float  # 기준 m/s

    @property
    def radius(self) -> float:
        """여유 반지름: 원기둥은 반지름, 박스는 반대각 절반."""
        if self.kind == "cylinder":
            return self.size[0]
        return 0.5 * math.hypot(self.size[0], self.size[1])

    @property
    def height(self) -> float:
        return self.size[-1]


MOVERS = (
    MoverShape("person", "cylinder", (0.04, 0.25), 0.10),
    MoverShape("cart", "box", (0.14, 0.09, 0.20), 0.06),
)


def point_rect_distance(p: torch.Tensor, rects: torch.Tensor) -> torch.Tensor:
    """점 p (N, M, 2) 에서 가장 가까운 rect (N, B, 4) 까지 거리 (N, M), 안쪽은 0."""
    x, y = p[..., 0:1], p[..., 1:2]  # (N, M, 1)
    r = rects[:, None]  # (N, 1, B, 4)
    dx = torch.clamp(torch.maximum(r[..., 0] - x, x - r[..., 2]), min=0.0)
    dy = torch.clamp(torch.maximum(r[..., 1] - y, y - r[..., 3]), min=0.0)
    return torch.sqrt(dx * dx + dy * dy).amin(-1)


def point_segment_distance(p: torch.Tensor, a: torch.Tensor, b: torch.Tensor) -> torch.Tensor:
    """점 p (N, 2) 에서 선분 a-b (N, C, 2) 까지 거리 (N, C)."""
    ab = b - a
    t = ((p[:, None] - a) * ab).sum(-1) / (ab * ab).sum(-1).clamp(min=1e-12)
    q = a + t.clamp(0.0, 1.0)[..., None] * ab
    return (p[:, None] - q).norm(dim=-1)


# 구간은 2 * LEG_CHECK_MARGIN_M 이하 간격으로 검사하므로 실제 여유는 검사값보다 최대 LEG_CHECK_MARGIN_M 작음
LEG_CHECK_MARGIN_M = 0.01


def leg_clearance(a: torch.Tensor, b: torch.Tensor, rects: torch.Tensor) -> torch.Tensor:
    """구간 a, b (N, C, 2) 위 점들에서 rect (N, B, 4) 까지 최소 거리 (N, C)."""
    n, c = a.shape[:2]
    m = int(math.ceil(float((b - a).norm(dim=-1).max()) / (2 * LEG_CHECK_MARGIN_M))) + 1
    s = torch.linspace(0.0, 1.0, max(m, 2), device=a.device)
    pts = a[:, :, None] + s[None, None, :, None] * (b - a)[:, :, None]  # (N, C, m, 2)
    return point_rect_distance(pts.reshape(n, -1, 2), rects).reshape(n, c, -1).amin(-1)


def sample_legs(
    rects: torch.Tensor,
    bounds: tuple[float, float, float, float],
    path: torch.Tensor,
    npts: torch.Tensor,
    start: torch.Tensor,
    goal: torch.Tensor,
    shape: MoverShape,
    spec,
    gen: torch.Generator | None = None,
    candidates: int = 256,
    openings: torch.Tensor | None = None,
) -> dict[str, torch.Tensor]:
    """mover 하나의 env 별 구간 샘플링.

    후보 구간은 경로점 중심(mover_on_path_prob) 또는 임의 위치, 임의 방향, mover_leg_m 길이다.
    벽/선반/박스에서 떨어지고, 범위 안이며, 시작/목표에서 mover_node_clear_m, 양끝이 경로에서
    mover_end_path_clear_m 떨어지면 유효하다. 첫 유효 후보를 쓰고, 없거나 안 뽑히면 비활성.
    건넘 구간(mover_cross_prob)과 mover_kinds 는 finish_legs 가 맨 뒤에서 적용한다."""
    n, dev = start.shape[0], start.device

    def rand(*s):
        return torch.rand(*s, device=dev, generator=gen)

    x0, y0, x1, y1 = bounds
    c = candidates
    on_path = rand(n, c) < spec.mover_on_path_prob
    j = (rand(n, c) * npts[:, None]).long().clamp(max=path.shape[1] - 1)
    centre_path = torch.gather(path, 1, j[..., None].expand(n, c, 2))
    centre_any = torch.stack((x0 + rand(n, c) * (x1 - x0), y0 + rand(n, c) * (y1 - y0)), -1)
    centre = torch.where(on_path[..., None], centre_path, centre_any)
    ang = rand(n, c) * 2 * math.pi
    lo, hi = spec.mover_leg_m
    half = 0.5 * (lo + rand(n, c) * (hi - lo))
    d = torch.stack((torch.cos(ang), torch.sin(ang)), -1)
    a, b = centre - half[..., None] * d, centre + half[..., None] * d
    r = shape.radius
    ends = torch.stack((a, b), -2)  # 직선 구간은 양끝이 범위 안이면 안쪽
    inside = (ends[..., 0] > x0 + r) & (ends[..., 0] < x1 - r)
    inside &= (ends[..., 1] > y0 + r) & (ends[..., 1] < y1 - r)
    ok = (leg_clearance(a, b, rects) > r + LEG_CHECK_MARGIN_M) & inside.all(-1)
    ok &= point_segment_distance(start, a, b) > spec.mover_node_clear_m
    ok &= point_segment_distance(goal, a, b) > spec.mover_node_clear_m
    # 양끝(멈추고 돌아서는 곳)이 경로 옆이어야 유일한 길을 막지 않음
    on = torch.arange(path.shape[1], device=dev)[None, None] < npts[:, None, None]  # (N, 1, L)
    for end in (a, b):
        d = (end[:, :, None] - path[:, None]).norm(dim=-1)  # (N, C, L)
        d = torch.where(on, d, torch.full_like(d, 9.0)).amin(-1)
        ok &= d - r >= spec.mover_end_path_clear_m
    first = ok.float().argmax(-1)  # 유효 없으면 0 (그때는 비활성)
    rows = torch.arange(n, device=dev)
    shows = rand(n) < spec.mover_prob
    active = ok.any(-1) & shows
    k0, k1 = spec.mover_speed_scale
    speed = shape.speed * (k0 + rand(n) * (k1 - k0))
    p0, p1 = spec.mover_pause_s
    out = {
        "a": a[rows, first],
        "b": b[rows, first],
        "speed": speed,
        "pause": p0 + rand(n) * (p1 - p0),
        "phase": rand(n),  # 주기 중 시작 위치 비율
        "active": active,
    }
    ctx = (rects, bounds, path, npts, start, goal)
    return finish_legs(out, shows, ctx, shape, spec, rand, candidates, openings)


def mover_pose(legs: dict[str, torch.Tensor], t: torch.Tensor):
    """시작 후 시간 t (N,) [s] 의 위치 (N, 2), yaw (N,), 속도 (N, 2).
    주기: a 에서 정지, b 로 이동, b 에서 정지, 복귀. 속도 0 이면 a 에 머문다."""
    a, b, v, pause = legs["a"], legs["b"], legs["speed"], legs["pause"]
    seg = b - a
    length = seg.norm(dim=-1).clamp(min=1e-9)
    u = seg / length[:, None]
    yaw = torch.atan2(u[:, 1], u[:, 0])
    moving = v > 0
    t_leg = torch.where(moving, length / v.clamp(min=1e-9), torch.ones_like(v))
    cycle = 2 * (t_leg + pause)
    tau = torch.remainder(t + legs["phase"] * cycle, cycle)
    out1 = torch.minimum((tau - pause).clamp(min=0.0), t_leg)  # 가는 길 0..t_leg
    back = (tau - (2 * pause + t_leg)).clamp(min=0.0)  # 오는 길 0..t_leg
    going_back = tau >= t_leg + pause
    s = torch.where(going_back, t_leg - torch.minimum(back, t_leg), out1) / t_leg  # 0..1 a->b
    s = torch.where(moving, s, torch.zeros_like(s))
    pos = a + s[:, None] * seg
    in_out = (tau > pause) & (tau < pause + t_leg)
    in_back = tau > 2 * pause + t_leg
    sign = torch.where(in_out, 1.0, torch.where(in_back, -1.0, 0.0)) * moving.float()
    vel = (sign * v)[:, None] * u
    return pos, yaw, vel


def surface_gap(shape: MoverShape, xy: torch.Tensor, pos: torch.Tensor, yaw: torch.Tensor):
    """점 xy (n, 2) 에서 mover 표면까지 거리 (n,), 사람 안이면 음수."""
    d = xy - pos
    if shape.kind == "cylinder":
        return d.norm(dim=-1) - shape.size[0]
    c, s_ = torch.cos(yaw), torch.sin(yaw)  # yaw 만큼 돌린 박스까지 거리
    lx, ly = c * d[:, 0] + s_ * d[:, 1], -s_ * d[:, 0] + c * d[:, 1]
    ex = (lx.abs() - 0.5 * shape.size[0]).clamp(min=0.0)
    ey = (ly.abs() - 0.5 * shape.size[1]).clamp(min=0.0)
    return torch.sqrt(ex * ex + ey * ey)


def turn_back(legs, t: torch.Tensor) -> torch.Tensor:
    """같은 자리에서 반대로 가는 시계 시간 (정지 중이면 그대로): 주기를 중앙에서 접음."""
    v, pause = legs["speed"], legs["pause"]
    length = (legs["b"] - legs["a"]).norm(dim=-1).clamp(min=1e-9)  # mover_pose 와 같음
    t_leg = torch.where(v > 0, length / v.clamp(min=1e-9), torch.ones_like(v))
    cycle = 2 * (t_leg + pause)
    tau = torch.remainder(t + legs["phase"] * cycle, cycle)
    return t + torch.remainder(3 * pause + 2 * t_leg - 2 * tau, cycle)


def mixed_yield(n: int, movers: int, yield_m: float, gen=None, device="cpu") -> torch.Tensor:
    """(movers, n) mover 별 양보 거리: env 마다 U(0, 1) 비율을 뽑아 그 확률로 yield_m, 아니면 0."""
    frac = torch.rand(n, generator=gen, device=device)
    waits = torch.rand(movers, n, generator=gen, device=device) < frac
    return torch.where(waits, yield_m, 0.0)


def yield_step(legs, t, dt: float, shape: MoverShape, robot_xy, yield_m: float, wait, wait_s):
    """mover 시계 t 와 대기 시간 wait [s] 의 제어 한 스텝.
    로봇 중심에 yield_m 이내로 다가가면 기다리고, 로봇이 떠나면 가며, wait_s 기다리면 돌아선다. 반환 (t, wait, turned)."""
    pos0, yaw0, _ = mover_pose(legs, t)
    pos1, yaw1, _ = mover_pose(legs, t + dt)
    g0 = surface_gap(shape, robot_xy, pos0, yaw0)
    g1 = surface_gap(shape, robot_xy, pos1, yaw1)
    held = (g1 < yield_m) & (g1 < g0) & (torch.as_tensor(yield_m) > 0)  # 0: 안 기다림
    wait = torch.where(held, wait + dt, torch.zeros_like(wait))
    turned = held & (wait >= wait_s)
    t = torch.where(turned, turn_back(legs, t), torch.where(held, t, t + dt))
    return t, torch.where(turned, torch.zeros_like(wait), wait), turned


# ---- 건넘 구간: 선반 사이 틈을 지나 한 통로에서 옆 통로로 (mover_cross_prob) ----
CROSS_MOVERS = ("person",)  # 건넘 구간을 쓰는 mover
OPEN_WIDTH_M = (0.15, 0.50)  # 틈으로 보는 폭 범위: 사람(지름 0.08)이 지나고 통로보다는 좁음
OPEN_MARGIN_M = 0.02  # 틈 안에서 사람 표면과 선반 끝 사이 최소 여유
AISLE_MIN_M = 0.15  # 틈 양쪽 통로의 최소 깊이


def find_openings(shelves, bounds, width=OPEN_WIDTH_M) -> torch.Tensor:
    """선반 rect (S, 4) 에서 두 통로를 잇는 틈 (K, 7): axis, g0, g1, far_lo, b0, b1, far_hi.

    axis 0 은 긴 변이 x 인 두 선반이 한 줄(y 범위가 겹침)로 서고 x 로 g0..g1 만큼 떨어진 틈이며
    사람은 y 로 건넌다. axis 1 은 x, y 를 바꾼 것이다. b0..b1 은 두 선반 두께를 합친 띠,
    far_lo / far_hi 는 틈 폭 범위 안에서 띠 양쪽으로 가장 가까운 선반 면이나 벽이다.
    틈 안에 다른 선반이 있는 쌍, 폭이 width 밖이거나 통로가 AISLE_MIN_M 보다 얕은 틈은 뺀다.
    v7 충전 칸막이는 긴 변이 벽에 수직이고 서로 한 줄이 아니라서 틈이 되지 않는다."""
    rects = [tuple(float(v) for v in r) for r in shelves]
    x0, y0, x1, y1 = (float(v) for v in bounds)
    out = []
    for axis in (0, 1):
        # axis 1 은 x, y 를 바꿔 같은 규칙으로 찾음
        rs = rects if axis == 0 else [(r[1], r[0], r[3], r[2]) for r in rects]
        lo_c, hi_c = (y0, y1) if axis == 0 else (x0, x1)
        free = [i for i, r in enumerate(rs) if r[2] - r[0] > r[3] - r[1]]
        for i in free:
            for j in free:
                p, q = rs[i], rs[j]
                g0, g1 = p[2], q[0]
                if not (width[0] <= g1 - g0 <= width[1]) or min(p[3], q[3]) <= max(p[1], q[1]):
                    continue
                b0, b1 = min(p[1], q[1]), max(p[3], q[3])
                others = [
                    r for k, r in enumerate(rs) if k not in (i, j) and r[0] < g1 and r[2] > g0
                ]
                if any(r[1] < b1 and r[3] > b0 for r in others):
                    continue  # 틈 안에 다른 선반
                far_lo = max([lo_c] + [r[3] for r in others if r[3] <= b0])
                far_hi = min([hi_c] + [r[1] for r in others if r[1] >= b1])
                if min(b0 - far_lo, far_hi - b1) < AISLE_MIN_M:
                    continue
                out.append((float(axis), g0, g1, far_lo, b0, b1, far_hi))
    return torch.tensor(out, dtype=torch.float32).reshape(-1, 7)


def crossing_candidates(openings: torch.Tensor, r: float, n: int, c: int, rand):
    """건넘 후보 구간 a, b (n, c, 2): 틈 하나를 고르고 양끝을 각 통로 안에서 뽑는다.

    틈 방향 좌표는 양끝 모두 [g0 + r + OPEN_MARGIN_M, g1 - r - OPEN_MARGIN_M] 라 직선 구간 전체가
    그 여유로 틈을 지난다. 건너는 좌표는 a 가 [far_lo + e, 아래 통로 중심선], b 가
    [위 통로 중심선, far_hi - e] 에서 뽑는다.
    e = r + 2 * LEG_CHECK_MARGIN_M 는 leg_clearance 검사를 통과하는 벽 여유다."""
    o = openings.to(dtype=torch.float32)
    pick = (rand(n, c) * len(o)).long().clamp(max=len(o) - 1)
    o = o[pick]  # (n, c, 7)
    u0, u1 = o[..., 1] + r + OPEN_MARGIN_M, o[..., 2] - r - OPEN_MARGIN_M
    ua = u0 + rand(n, c) * (u1 - u0)
    ub = u0 + rand(n, c) * (u1 - u0)
    e = r + 2 * LEG_CHECK_MARGIN_M
    mid_lo, mid_hi = 0.5 * (o[..., 3] + o[..., 4]), 0.5 * (o[..., 5] + o[..., 6])
    va = o[..., 3] + e + rand(n, c) * (mid_lo - o[..., 3] - e)
    vb = mid_hi + rand(n, c) * (o[..., 6] - e - mid_hi)
    along_x = (o[..., 0] == 0)[..., None]
    a = torch.where(along_x, torch.stack((ua, va), -1), torch.stack((va, ua), -1))
    b = torch.where(along_x, torch.stack((ub, vb), -1), torch.stack((vb, ub), -1))
    return a, b


def leg_valid(a, b, rects, bounds, path, npts, start, goal, r: float, spec) -> torch.Tensor:
    """(N, C) sample_legs 와 같은 유효 규칙.
    벽/선반/박스 여유, 범위 안, 시작/목표 간격, 양끝이 경로 옆."""
    x0, y0, x1, y1 = bounds
    ends = torch.stack((a, b), -2)
    inside = (ends[..., 0] > x0 + r) & (ends[..., 0] < x1 - r)
    inside &= (ends[..., 1] > y0 + r) & (ends[..., 1] < y1 - r)
    ok = (leg_clearance(a, b, rects) > r + LEG_CHECK_MARGIN_M) & inside.all(-1)
    ok &= point_segment_distance(start, a, b) > spec.mover_node_clear_m
    ok &= point_segment_distance(goal, a, b) > spec.mover_node_clear_m
    on = torch.arange(path.shape[1], device=a.device)[None, None] < npts[:, None, None]
    for end in (a, b):
        d = (end[:, :, None] - path[:, None]).norm(dim=-1)
        d = torch.where(on, d, torch.full_like(d, 9.0)).amin(-1)
        ok &= d - r >= spec.mover_end_path_clear_m
    return ok


def leg_on_path(a, b, path, npts, r: float) -> torch.Tensor:
    """(N,) 구간 a-b (N, 2) 위의 mover 몸(반지름 r)이 전역 경로 (N, L, 2) 를 덮는지.
    경로점이 아니라 이웃 경로점을 잇는 선분과 구간 사이 거리로 본다."""
    d0 = _point_seg(path[:, 0], a, b)  # 점 하나짜리 경로는 그 점까지 거리
    if path.shape[1] < 2:
        return d0 < r
    p, q = path[:, :-1], path[:, 1:]  # (N, L-1, 2) 경로 선분
    a_, b_ = a[:, None].expand_as(p), b[:, None].expand_as(p)
    d = torch.minimum(
        torch.minimum(_point_seg(a_, p, q), _point_seg(b_, p, q)),
        torch.minimum(_point_seg(p, a_, b_), _point_seg(q, a_, b_)),
    )
    d = torch.where(_segments_cross(a_, b_, p, q), torch.zeros_like(d), d)
    seg_on = torch.arange(1, path.shape[1], device=a.device)[None] < npts[:, None]
    d = torch.where(seg_on, d, torch.full_like(d, 9.0)).amin(-1)
    return torch.where(npts > 1, d, d0) < r


def _point_seg(p, a, b):
    """점 p 에서 선분 a-b 까지 거리, 모두 (..., 2)."""
    ab = b - a
    t = ((p - a) * ab).sum(-1) / (ab * ab).sum(-1).clamp(min=1e-12)
    return (p - (a + t.clamp(0.0, 1.0)[..., None] * ab)).norm(dim=-1)


def _segments_cross(a, b, p, q):
    """선분 a-b 와 p-q 가 서로 가로지르는지 (..., 2), 닿기만 하는 경우는 거리 0 으로 잡힘."""
    def side(o, u, v):
        return (u[..., 0] - o[..., 0]) * (v[..., 1] - o[..., 1]) - (
            u[..., 1] - o[..., 1]
        ) * (v[..., 0] - o[..., 0])

    return (side(a, b, p) * side(a, b, q) < 0) & (side(p, q, a) * side(p, q, b) < 0)


# ---- 로봇에 맞춘 건넘 S+ (mover_splus_prob): 로봇이 틈까지 경로상 d 남았을 때 사람이 틈에서 통로를 건넘 ----
SPLUS_TRIGGER_M = (0.4, 1.0)  # d 균등 범위 [m]
SPLUS_SPEED_MPS = (0.05, 0.12)  # 사람 속도 균등 범위


def splus_routes(path, cum, npts, openings, rects, bounds, start, goal, r: float, spec) -> dict:
    """경로별 S+ 자리 (R,): ok, s_gap, k_gap, a, b.

    경로가 틈 폭 [g0, g1] 안에서 틈 옆 통로를 지나고 틈 띠는 지나지 않으면 후보다. 그 통로 안 경로점
    가운데 틈 중심선에 가장 가까운 점이 k_gap, 그 호장이 s_gap 이다. a 는 틈 중심 (띠 가운데),
    b 는 경로가 지나는 통로의 먼 쪽 면에서 r + 2 * LEG_CHECK_MARGIN_M 떨어진 점이다.
    구간 a-b 가 leg_valid (박스 포함 rects (R, B, 4)) 를 통과해야 ok. 틈이 여럿이면 s_gap 이 작은 것."""
    n, dev = path.shape[0], path.device
    on = torch.arange(path.shape[1], device=dev)[None] < npts[:, None]
    out = {
        "ok": torch.zeros(n, dtype=torch.bool, device=dev),
        "s_gap": torch.full((n,), float("inf"), device=dev),
        "k_gap": torch.zeros(n, dtype=torch.long, device=dev),
        "a": torch.zeros(n, 2, device=dev),
        "b": torch.zeros(n, 2, device=dev),
    }
    e = r + 2 * LEG_CHECK_MARGIN_M
    for o in openings.tolist():
        axis, g0, g1, far_lo, b0, b1, far_hi = o
        u, v = (path[..., 0], path[..., 1]) if axis == 0 else (path[..., 1], path[..., 0])
        inu = on & (u >= g0) & (u <= g1)
        through = (inu & (v >= b0) & (v <= b1)).any(-1)
        zone = inu & (((v > b1) & (v < far_hi)) | ((v < b0) & (v > far_lo)))
        uc = 0.5 * (g0 + g1)
        k = torch.where(zone, (u - uc).abs(), torch.full_like(u, float("inf"))).argmin(-1)
        rows = torch.arange(n, device=dev)
        vk = v[rows, k]
        far = torch.where(vk > b1, torch.full_like(vk, far_hi - e), torch.full_like(vk, far_lo + e))
        ua = torch.full_like(vk, uc)
        va = torch.full_like(vk, 0.5 * (b0 + b1))
        a = torch.stack((ua, va), -1) if axis == 0 else torch.stack((va, ua), -1)
        b = torch.stack((ua, far), -1) if axis == 0 else torch.stack((far, ua), -1)
        ok = zone.any(-1) & ~through
        ok &= leg_valid(a[:, None], b[:, None], rects, bounds, path, npts, start, goal, r, spec)[:, 0]
        s = cum[rows, k]
        better = ok & (s < out["s_gap"])
        out["ok"] |= better
        out["s_gap"] = torch.where(better, s, out["s_gap"])
        out["k_gap"] = torch.where(better, k, out["k_gap"])
        out["a"] = torch.where(better[:, None], a, out["a"])
        out["b"] = torch.where(better[:, None], b, out["b"])
    return out


def splus_pick(ok, s_gap, d, u) -> torch.Tensor:
    """(n,) 경로: ok 이고 s_gap >= d 인 경로 가운데 [0, 1) 값 u 로 고르게 고름. 없으면 ValueError."""
    if len(d) > 1024:  # (n, R) 표가 커지지 않게 나눠 고름
        return torch.cat([splus_pick(ok, s_gap, a, b) for a, b in zip(d.split(1024), u.split(1024), strict=True)])
    elig = ok[None] & (s_gap[None] >= d[:, None])  # (n, R)
    count = elig.sum(-1)
    if bool((count == 0).any()):
        raise ValueError(f"S+: no route has {float(d.max()):.2f} m of path before the gap")
    k = (u * count).long().clamp(max=count - 1)
    return (elig.cumsum(-1) > k[:, None]).float().argmax(-1)


def splus_speed(n: int, rand) -> torch.Tensor:
    lo, hi = SPLUS_SPEED_MPS
    return lo + rand(n) * (hi - lo)


def splus_phase(a, b, speed, pause) -> torch.Tensor:
    """mover_pose 의 시작 위상: 시계 0 에서 a 를 막 떠나려는 자리 (a 의 정지가 끝난 때)."""
    t_leg = (b - a).norm(dim=-1).clamp(min=1e-9) / speed.clamp(min=1e-9)
    return pause / (2 * (t_leg + pause))


def splus_clock(t, wait, remaining, d):
    """S+ 사람 시계: 기다리는 env 는 로봇의 경로상 남은 거리가 d 이하가 되면 출발하고, 아니면 시계 0.
    t 는 이번 스텝에 옮긴 시계, 반환 (t, 아직 기다림)."""
    wait = wait & (remaining > d)
    return torch.where(wait, torch.zeros_like(t), t), wait


def kind_on(spec, shape: MoverShape) -> bool:
    """mover_kinds ("" = 모두, 쉼표 목록 = 그 mover 만) 에 shape 가 드는지."""
    names = [s.strip() for s in spec.mover_kinds.split(",") if s.strip()]
    unknown = set(names) - {m.name for m in MOVERS}
    if unknown:
        known = [m.name for m in MOVERS]
        raise ValueError(f"mover_kinds: unknown mover {sorted(unknown)}, known {known}")
    return not names or shape.name in names


def finish_legs(out, shows, ctx, shape, spec, rand, candidates: int, openings) -> dict:
    """sample_legs 의 마지막 단계: 건넘 구간으로 바꾸고 mover_kinds 에 없는 mover 를 끈다.

    기본값(mover_cross_prob 0, mover_kinds "")이면 난수를 더 뽑지 않고 구간도 그대로다.
    건넘 에피소드는 mover_on_path_prob 와 mover_leg_m 를 쓰지 않고 틈이 위치를 정한다. 속도, 정지,
    시작 위치, 양보는 보통 구간과 같다. mover_kinds 는 난수 순서를 바꾸지 않고 active 만 끈다.
    cross: 건넘 구간을 뽑은 에피소드, cross_path: 그 구간이 우리 전역 경로를 덮음."""
    n, dev = shows.shape[0], shows.device
    out["cross"] = torch.zeros(n, dtype=torch.bool, device=dev)
    out["cross_path"] = torch.zeros(n, dtype=torch.bool, device=dev)
    use = spec.mover_cross_prob > 0 and shape.name in CROSS_MOVERS
    if use and (openings is None or len(openings) == 0):
        raise ValueError("mover_cross_prob > 0 needs a shelf opening (find_openings found none)")
    if use:
        rects, bounds, path, npts, start, goal = ctx
        cross = rand(n) < spec.mover_cross_prob
        a, b = crossing_candidates(openings.to(dev), shape.radius, n, candidates, rand)
        ok = leg_valid(a, b, rects, bounds, path, npts, start, goal, shape.radius, spec)
        rows, first = torch.arange(n, device=dev), ok.float().argmax(-1)
        a, b = a[rows, first], b[rows, first]
        out["a"] = torch.where(cross[:, None], a, out["a"])
        out["b"] = torch.where(cross[:, None], b, out["b"])
        out["active"] = torch.where(cross, ok.any(-1) & shows, out["active"])
        out["cross"] = cross
        out["cross_path"] = cross & leg_on_path(a, b, path, npts, shape.radius)
    if not kind_on(spec, shape):
        out["active"] = torch.zeros_like(out["active"])
    return out


def splus_mix(ok, s_gap, u_on, u_d, prob: float):
    """학습 섞기 (D단계 기준 문서 3절): S+ 를 쓸 수 있는 에피소드 = 경로가 틈 옆을 지나고 (ok) 틈 앞 경로
    s_gap 이 SPLUS_TRIGGER_M 의 아래 끝 이상. 그 가운데 u_on < prob 인 것을 켜고, 출발 거리 d 는
    U(0.4, min(1.0, s_gap)) (u_d 로). 반환 (켬 (n,), d (n,))."""
    lo, hi = SPLUS_TRIGGER_M
    usable = ok & (s_gap >= lo)
    top = s_gap.clamp(min=lo, max=hi)
    return usable & (u_on < prob), lo + u_d * (top - lo)


# ---- 마주 걸어오는 사람 (mover_along_prob): 로봇의 경로에서 옆으로 치우친 줄을 따라 거꾸로 걸어온다 ----
# 양보하지 않고, 로봇의 출발점까지 가면 사라진다. lite_env.py 의 along 과 같은 사람이고, 벽 · 상자를 지나는 줄만 뺀다
ALONG_SIDE_M = 0.08  # 경로에서 옆으로 치우친 거리의 한도
ALONG_SIDES = 17  # 그 사이를 1 cm 간격으로
ALONG_ROUTE_M = 1.3  # 이보다 긴 경로만 쓴다
ALONG_FROM_M, ALONG_APART_M = 0.9, 0.6  # 처음 자리: 경로를 따라 이만큼 넘게 앞, 곧은 거리로는 이만큼 넘게 떨어진 곳
ALONG_STARTS = 64  # 처음 자리를 고르는 칸 수 (ALONG_FROM_M 부터 경로 끝까지)
ALONG_CLEAR_M = 0.01  # 사람 표면과 벽 · 상자 사이


def _along_at(path, cum, npts, walk, side):
    """경로 (n, L, 2) 위 호장 walk (n, M) 에서 왼쪽으로 side (n,) 치우친 (자리, 경로 방향) (n, M, 2)."""
    k = torch.searchsorted(cum.contiguous(), walk.contiguous()).clamp(min=1)
    k = torch.minimum(k, npts[:, None] - 1)
    rows = torch.arange(len(path), device=path.device)[:, None]
    a, b, ca, cb = path[rows, k - 1], path[rows, k], cum[rows, k - 1], cum[rows, k]
    f = ((walk - ca) / (cb - ca).clamp(min=1e-6)).clamp(0.0, 1.0)
    u = (b - a) / (b - a).norm(dim=-1, keepdim=True).clamp(min=1e-6)
    return a + f[..., None] * (b - a) + side[:, None, None] * torch.stack((-u[..., 1], u[..., 0]), -1), u


def along_table(path, cum, npts, rects, r: float, chunk: int = 128) -> dict:
    """경로별 (ok (R,), start (R, K, ALONG_STARTS), s (R, ALONG_STARTS)): 마주 오는 사람을 둘 수 있는지, 치우친 거리마다 설 수 있는
    처음 자리 (벽 · 상자에 걸리지 않는 줄에서 로봇의 출발점과 ALONG_APART_M 이상), 그 호장.
    줄은 토막마다 양 끝과 가운데를 그 토막의 방향으로 치우쳐 본다 (along_pose 가 걷는 줄과 같다)."""
    n, dev = len(path), path.device
    side = torch.linspace(-ALONG_SIDE_M, ALONG_SIDE_M, ALONG_SIDES, device=dev)
    a, b = path[:, :-1], path[:, 1:]
    on = (torch.arange(1, path.shape[1], device=dev)[None] < npts[:, None]).repeat(1, 3)  # (R, 3(L-1))
    u = (b - a) / (b - a).norm(dim=-1, keepdim=True).clamp(min=1e-9)
    left = torch.stack((-u[..., 1], u[..., 0]), -1).repeat(1, 3, 1)
    line = torch.cat((a, (a + b) / 2, b), 1)
    total = cum[torch.arange(n, device=dev), npts - 1]
    s = ALONG_FROM_M + torch.linspace(0.0, 1.0, ALONG_STARTS, device=dev) * (total - ALONG_FROM_M).clamp(min=0.0)[:, None]
    start = torch.zeros(n, ALONG_SIDES, ALONG_STARTS, dtype=torch.bool, device=dev)
    for i in range(0, n, chunk):
        j = slice(i, i + chunk)
        pts = line[j, None] + side[None, :, None, None] * left[j, None]  # (m, K, 3(L-1), 2)
        gap = point_rect_distance(pts.flatten(1, 2), rects[j]).unflatten(1, pts.shape[1:3])
        free = torch.where(on[j, None], gap, float("inf")).amin(-1) >= r + ALONG_CLEAR_M
        for k in range(ALONG_SIDES):  # 청소 바퀴는 출발점 옆을 다시 지나므로 곧은 거리로 본다
            p, _ = _along_at(path[j], cum[j], npts[j], s[j], side[k].expand(len(path[j])))
            start[j, k] = free[:, k, None] & ((p - path[j, :1]).norm(dim=-1) >= ALONG_APART_M)
    return {"ok": (total > ALONG_ROUTE_M) & start.any(-1).any(-1), "start": start, "s": s, "side": side}


def _pick(ok, u):
    """(n,) ok (n, K) 가운데 하나를 고르게 (u 균등 난수). 하나는 있어야 한다."""
    k = (u * ok.sum(-1)).long().clamp(max=ok.sum(-1) - 1)
    return (ok.cumsum(-1) > k[:, None]).float().argmax(-1)


def along_draw(table, u, only=None):
    """마주 오는 사람의 (경로, 처음 호장, 왼쪽으로 치우친 거리) (n,): 경로, 줄, 처음 자리를 차례로 고르게. u 균등 난수 (n, 3),
    only (R,): 고를 수 있는 경로."""
    ids = torch.nonzero(table["ok"] if only is None else table["ok"] & only)[:, 0]
    if not len(ids):
        raise ValueError("no route is long enough for an oncoming person")
    r = ids[(u[:, 0] * len(ids)).long().clamp(max=len(ids) - 1)]
    k = _pick(table["start"][r].any(-1), u[:, 1])
    return r, table["s"][r, _pick(table["start"][r, k], u[:, 2])], table["side"][k]


def along_pose(path, cum, npts, walk, side, speed):
    """경로 (n, L, 2) 위 호장 walk 에서 거꾸로 걷는 사람의 (자리, yaw, 속도) (n, ...)."""
    pos, u = (v[:, 0] for v in _along_at(path, cum, npts, walk[:, None], side))
    return pos, torch.atan2(-u[:, 1], -u[:, 0]), -speed[:, None] * u
