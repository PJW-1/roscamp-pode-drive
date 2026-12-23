"""사람 융합 추적: 카메라가 사람이라고 알려 준 물체를, 화면 밖에서도 라이다 덩어리로 이어 간다.

실물 pode_vision 의 track_node 는 카메라 시야 안의 검출만 받아서 (matching.points_in_view) 사람이 시야를 벗어나면
reset_gap_s (0.5 s) 뒤 추적을 버린다. 이 모듈은 같은 칼만 필터 · 게이트 (person_velocity = tracks.py 의 상수) 를
그대로 쓰고, 다음 셋을 더한다.
1. 종류표: 검출을 종류가 아니라 자리로 잇고, 최근 검출 종류의 다수결로 사람인지 정한다 (한 프레임의 오분류로
   상자를 사람이라고 믿지 않게).
2. 이어 가기: 스캔마다 지도 · 다른 로봇으로 설명되는 점을 빼고 덩어리로 묶어, 게이트 안에서 가장 가까운 덩어리로
   추적을 갱신한다. 시야 안인지는 보지 않는다.
3. 늦은 검출: 검출은 찍힌 시각의 추적 자리와 견주어 종류표만 고친다 (자리는 라이다가 더 새것).
env 마다 추적 하나 (사람 하나). 자리는 odom 틀, 시각은 초. 참 위치는 쓰지 않는다.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import person_velocity as pv
import torch


@dataclass(frozen=True)
class FollowParams:
    map_margin_m: float = 0.05  # 지도의 벽 · 진열대에서 이 안의 점은 지도로 설명된다 (위치 추정 오차 포함)
    robot_margin_m: float = 0.09  # 다른 로봇이 알린 중심에서 이 안의 점은 그 로봇이다
    range_m: float = 1.5  # 이보다 먼 점은 쓰지 않는다
    gap_m: float = 0.06  # 이웃 점이 이보다 떨어지면 다른 덩어리
    gap_rays: int = 3  # 이웃 점의 레이 번호 차이 한도
    min_points: int = 2  # matching.cluster_min_points
    max_width_m: float = 0.25  # 이보다 넓은 덩어리는 사람이 아니다
    last_s: float = 0.15  # 이 시간 안에 잰 것이 있으면 예측 자리 대신 직전에 잰 자리에서 가장 가까운 덩어리를 고른다 (0 = 늘 예측 자리)
    movers: int = 0  # 1: 카메라가 아직 아무 말도 없는, 설명되지 않는 움직이는 덩어리도 사람으로 본다 (옆 · 뒤에서 오는 사람)
    mover_mps: float = 0.04  # 이보다 빠르게
    mover_m: float = 0.05  # 이만큼은 옮겨 갔을 때
    mover_near_m: float = 0.8  # 이 안의 것만
    person_r: float = 0.04  # 사람 반지름 (fitted 가 가까운 면을 중심으로 옮길 때만 씀)
    label_m: float = 0.15  # 검출과 추적이 이 안이면 같은 물체 (person_watch.match_m)
    votes: int = 10  # 종류표에 남기는 최근 검출 수
    votes_min: int = 3  # 사람 검출이 이만큼은 있어야 쓴다
    far_labels: int = 5  # 추적과 다른 한 자리에서 사람 검출이 이만큼 이어지면 (사이에 다른 종류 없이) 그쪽으로 옮긴다


def rect_distance(p: torch.Tensor, rects: torch.Tensor) -> torch.Tensor:
    """점 p (n, R, 2) 에서 가장 가까운 축정렬 rect (B, 4) 까지 거리 (n, R)."""
    x, y = p[..., 0:1], p[..., 1:2]
    dx = torch.clamp(torch.maximum(rects[:, 0] - x, x - rects[:, 2]), min=0.0)
    dy = torch.clamp(torch.maximum(rects[:, 1] - y, y - rects[:, 3]), min=0.0)
    return torch.sqrt(dx * dx + dy * dy).amin(-1)


def unexplained(ranges, map_pts, rects, robots, robots_on, p: FollowParams) -> torch.Tensor:
    """지도와 다른 로봇으로 설명되지 않는 점 (n, R) bool. map_pts (n, R, 2) 는 로봇이 추정한 map 틀의 점,
    robots (n, M, 2) 는 다른 로봇이 알린 중심 (map 틀)."""
    ok = torch.isfinite(ranges) & (ranges <= p.range_m)
    pts = torch.nan_to_num(map_pts, nan=1e6, posinf=1e6, neginf=-1e6)
    ok &= rect_distance(pts, rects) > p.map_margin_m
    if robots is not None and robots.shape[1]:
        d = (pts[:, :, None] - robots[:, None]).norm(dim=-1)  # (n, R, M)
        ok &= ~((d <= p.robot_margin_m) & robots_on[:, None]).any(-1)
    return ok


def cluster_points(ranges, pts, ok, p: FollowParams):
    """각도 순서의 점을 덩어리로 묶는다. 반환: 덩어리마다 로봇에서 가장 가까운 점 (n, R, 2), 쓸 수 있는지 (n, R).
    덩어리 번호는 레이 수 R 을 넘지 않는다. 처음과 끝 레이는 이어져 있다 (한 바퀴)."""
    n, r_ = ranges.shape
    dev = ranges.device
    idx = torch.arange(r_, device=dev).expand(n, r_)
    seen = torch.where(ok, idx, torch.full_like(idx, -1))
    prev = torch.cat((torch.full((n, 1), -1, device=dev, dtype=idx.dtype), torch.cummax(seen, 1).values[:, :-1]), 1)
    pts0 = torch.nan_to_num(pts, nan=1e6, posinf=1e6, neginf=-1e6)
    q = torch.gather(pts0, 1, prev.clamp(min=0)[..., None].expand(n, r_, 2))
    new = ok & ((prev < 0) | (idx - prev > p.gap_rays) | ((pts0 - q).norm(dim=-1) > p.gap_m))
    cid = (torch.cumsum(new.long(), 1) - 1).clamp(min=0)
    # 한 바퀴: 마지막 점과 첫 점이 이웃이면 마지막 덩어리를 첫 덩어리에 합친다
    big = torch.full_like(idx, r_)
    first = torch.where(ok, idx, big).amin(1)
    last = seen.amax(1)
    rows = torch.arange(n, device=dev)
    any_ = last >= 0
    f_, l_ = first.clamp(max=r_ - 1), last.clamp(min=0)
    joined = any_ & (first + r_ - last <= p.gap_rays) & ((pts0[rows, f_] - pts0[rows, l_]).norm(dim=-1) <= p.gap_m)
    tail = joined[:, None] & (cid == cid[rows, l_][:, None]) & ok & (cid > 0)
    cid = torch.where(tail, torch.zeros_like(cid), cid)
    turn = torch.where(tail, idx - r_, idx)  # 합친 덩어리의 양 끝은 한 바퀴를 편 번호로 찾는다
    inf = float("inf")
    r_ok = torch.where(ok, ranges, torch.full_like(ranges, inf))
    near = torch.full_like(ranges, inf).scatter_reduce(1, cid, r_ok, "amin", include_self=True)
    count = torch.zeros_like(idx).scatter_add(1, cid, ok.long())
    is_near = ok & (ranges == near.gather(1, cid))
    k = torch.full_like(idx, -1).scatter_reduce(1, cid, torch.where(is_near, idx, torch.full_like(idx, -1)), "amax", include_self=True)
    lo = big.scatter_reduce(1, cid, torch.where(ok, turn, big), "amin", include_self=True) % r_
    hi = torch.full_like(idx, -r_).scatter_reduce(1, cid, torch.where(ok, turn, -r_), "amax", include_self=True) % r_

    def at(j):
        return torch.gather(pts0, 1, j.clamp(0, r_ - 1)[..., None].expand(n, r_, 2))

    width = (at(lo) - at(hi)).norm(dim=-1)
    good = (count >= p.min_points) & (k >= 0) & (width <= p.max_width_m)
    return at(k), good


class StillMap:
    """지도에 없지만 가만히 있던 것 (상자 · 물건) 의 자리. 사람이 그 옆에서 돌아설 때 추적이 그리로 옮겨 붙지 않게, 여기
    남은 점은 추적할 덩어리에서 뺀다. 칸마다 점이 있던 스캔을 세고, 레이가 지나가면 줄인다. 추적 중인 사람 둘레는
    세지 않고, 카메라가 사람이라고 알린 자리는 지운다 (서 있던 사람을 물건으로 외우지 않게)."""

    CELL, ON, TOP = 0.025, 8, 12  # 칸 크기 m, 이만큼 세면 가만히 있는 것 (10 Hz 에서 0.8 s), 세는 한도
    KEEP_M, CLEAR_M, PAST_M, RANGE_M = 0.12, 0.10, 0.06, 1.5

    def __init__(self, n: int, bounds, device):
        (x0, y0, x1, y1), c = bounds, self.CELL
        self.w, self.h = math.ceil((x1 - x0) / c), math.ceil((y1 - y0) / c)
        self.lo = torch.tensor([x0, y0], dtype=torch.float32, device=device)
        gx = x0 + (torch.arange(self.w, device=device) + 0.5) * c
        gy = y0 + (torch.arange(self.h, device=device) + 0.5) * c
        self.at = torch.stack((gx.repeat(self.h), gy.repeat_interleave(self.w)), -1)  # (C, 2)
        self.count = torch.zeros(n, self.w * self.h, device=device)

    def reset(self, m) -> None:
        self.count = torch.where(m[:, None], 0.0, self.count)

    def _cell(self, pts):
        k = torch.floor((torch.nan_to_num(pts, nan=1e6, posinf=1e6, neginf=-1e6).float() - self.lo) / self.CELL).clamp(-1, 1e6).long()
        ok = (k >= 0).all(-1) & (k[..., 0] < self.w) & (k[..., 1] < self.h)
        return torch.where(ok, k[..., 1] * self.w + k[..., 0], 0), ok

    def seen(self, pts):
        """점 (n, R, 2) 이 가만히 있던 것 위 (이웃 칸까지) 인지."""
        near = torch.nn.functional.max_pool2d(self.count.view(-1, 1, self.h, self.w), 3, 1, 1).flatten(1)
        k, ok = self._cell(pts)
        return ok & (near.gather(1, k) >= self.ON)

    def step(self, pts, ok, ranges, origin, yaw, person, has) -> None:
        """ok (n, R): 지도 · 로봇으로 설명되지 않은 점. person (n, 2), has (n,): 추적 중인 사람."""
        n, r_ = ranges.shape
        k, inside = self._cell(pts)
        put = ok & inside & ~(has[:, None] & ((pts - person[:, None]).norm(dim=-1) <= self.KEEP_M))
        hit = torch.zeros_like(self.count).scatter_reduce(1, k, put.float(), "amax", include_self=True)
        d = self.at[None] - origin[:, None].float()
        dist = d.norm(dim=-1)
        ray = torch.round((torch.atan2(d[..., 1], d[..., 0]) - yaw[:, None] + math.pi) / (2 * math.pi) * r_).long() % r_
        r = torch.nan_to_num(ranges, nan=0.0, posinf=1e6)
        r = torch.minimum(r, torch.minimum(r.roll(1, 1), r.roll(-1, 1)))  # 이웃 레이까지 지나가야 비었다고 본다
        free = (r.gather(1, ray) > dist + self.PAST_M) & (dist <= self.RANGE_M)
        self.count = (self.count + hit - 2.0 * free).clamp(0.0, self.TOP)

    def clear(self, xy, m) -> None:
        gone = m[:, None] & ((self.at[None] - xy[:, None].float()).norm(dim=-1) <= self.CLEAR_M)
        self.count = torch.where(gone, 0.0, self.count)


class ScanFollow:
    """env n 개의 사람 추적. 스캔마다 step() 을 한 번 부른다."""

    HIST = 12  # 늦은 검출과 견줄 지난 자리 수 (스캔 10 Hz 에서 1.2 s)

    def __init__(self, n: int, device, params: FollowParams | None = None, still: StillMap | None = None):
        self.n, self.device, self.p, self.still = n, device, params or FollowParams(), still
        f64 = dict(device=device, dtype=torch.float64)
        i64 = dict(device=device, dtype=torch.long)
        self.x, self.P = torch.zeros(n, 4, **f64), torch.zeros(n, 4, 4, **f64)
        self.stamp, self.start = torch.zeros(n, **f64), torch.zeros(n, **f64)
        self.has = torch.zeros(n, dtype=torch.bool, device=device)
        self.samples = torch.zeros(n, **i64)
        self.vote = torch.full((n, self.p.votes), -1, **i64)  # 최근 검출 종류: 1 사람, 0 다른 것, -1 빈칸
        self.far = torch.zeros(n, **i64)  # 추적과 다른 한 자리 (far_xy) 에서 이어진 사람 검출 수
        self.far_xy = torch.zeros(n, 2, **f64)
        self.far_t = torch.full((n,), -1e9, **f64)
        self.seen_at = torch.full((n,), -1e9, **f64)  # 카메라가 이 추적을 사람이라고 마지막으로 알린 (찍힌) 시각
        self.h_t = torch.full((n, self.HIST), -1e9, **f64)
        self.h_xy = torch.zeros(n, self.HIST, 2, **f64)
        self.h_z = torch.zeros(n, self.HIST, 2, **f64)  # 칼만을 거치지 않은 잰 자리, 사람 중심으로 옮긴 것 (fitted)
        self.z_last = torch.zeros(n, 2, **f64)  # 직전에 잰 자리 (가까운 면)
        self.c_from, self.c_at = torch.zeros(n, 2, **f64), torch.zeros(n, 2, **f64)  # 움직이는 덩어리 후보: 처음 자리, 지금 자리
        self.c_t0, self.c_t = torch.full((n,), -1e9, **f64), torch.full((n,), -1e9, **f64)
        self.guess = torch.zeros(n, dtype=torch.bool, device=device)  # 카메라 없이 움직임만으로 시작한 추적
        self.H = torch.tensor(pv.H, **f64)
        self.R = torch.tensor(pv.R, **f64)
        self.P0 = torch.diag(torch.tensor([pv.MEAS_STD**2] * 2 + [pv.INIT_VEL_STD**2] * 2, **f64))

    def reset(self, env_ids) -> None:
        m = torch.zeros(self.n, dtype=torch.bool, device=self.device)
        m = m.index_fill(0, torch.as_tensor(env_ids, device=self.device).long(), True)  # Isaac 은 int32 로 줌
        self._drop(m)
        self.c_t = torch.where(m, -1e9, self.c_t)  # 지난 판의 움직이는 덩어리 후보를 잇지 않는다
        if self.still is not None:
            self.still.reset(m)

    def _drop(self, m) -> None:
        self.has = self.has & ~m
        self.guess = self.guess & ~m
        self.samples = torch.where(m, 0, self.samples)
        self.vote = torch.where(m[:, None], -1, self.vote)
        self.far = torch.where(m, 0, self.far)
        self.seen_at = torch.where(m, -1e9, self.seen_at)
        self.h_t = torch.where(m[:, None], -1e9, self.h_t)

    # ---- 칼만 (tracks.CVKalman 과 같은 식) ----
    def _predict(self, t):
        dt = t - self.stamp
        F = torch.eye(4, dtype=torch.float64, device=self.device).expand(self.n, 4, 4).clone()
        F[:, 0, 2] = F[:, 1, 3] = dt
        G = torch.zeros(self.n, 4, 2, dtype=torch.float64, device=self.device)
        G[:, 0, 0] = G[:, 1, 1] = dt * dt / 2
        G[:, 2, 0] = G[:, 3, 1] = dt
        xp = (F @ self.x[:, :, None])[:, :, 0]
        Pp = F @ self.P @ F.transpose(1, 2) + pv.ACCEL_STD**2 * (G @ G.transpose(1, 2))
        return xp, Pp

    def _begin(self, m, z, t, origin=None) -> None:
        x0 = torch.cat((z, torch.zeros_like(z)), -1)
        self._drop(m)
        self.x = torch.where(m[:, None], x0, self.x)
        self.P = torch.where(m[:, None, None], self.P0, self.P)
        self.stamp, self.start = torch.where(m, t, self.stamp), torch.where(m, t, self.start)
        self.samples = torch.where(m, 1, self.samples)
        self.has = self.has | m
        self.z_last = torch.where(m[:, None], z, self.z_last)
        self._remember(m, t, z, self._centre(z, origin))

    def _centre(self, z, origin):
        """가까운 면의 점 z (n, 2) 를 센서 자리 origin (n, 2) 의 반대쪽으로 반지름만큼 민다. 가까이서 옆으로 지나가는 사람의
        가까운 면은 로봇 쪽으로 돌아가서, 그대로 두면 속도가 실제의 65 ~ 85 % 로 나온다."""
        if origin is None:
            return z
        u = z - origin.double()
        return z + self.p.person_r * u / u.norm(dim=-1, keepdim=True).clamp(min=1e-6)

    def _remember(self, m, t, xy, z) -> None:
        ht = torch.cat((self.h_t[:, 1:], t[:, None]), 1)
        hx = torch.cat((self.h_xy[:, 1:], xy[:, None]), 1)
        self.h_t = torch.where(m[:, None], ht, self.h_t)
        self.h_xy = torch.where(m[:, None, None], hx, self.h_xy)
        self.h_z = torch.where(m[:, None, None], torch.cat((self.h_z[:, 1:], z[:, None]), 1), self.h_z)

    # ---- 카메라 검출: 종류표 · 새 추적 ----
    def labels(self, det_t, det_xy, det_person, det_on, det_named=None, origin=None) -> None:
        """이번에 도착한 검출. det_t (n,) 찍힌 시각, det_xy (n, D, 2) odom, det_person · det_on (n, D).
        가까운 순서로 준다 (새 추적은 앞의 것에서 시작). det_named (n, D): 카메라 상자와 짝지은 것
        (실물의 unknown 은 False). 짝이 없는 덩어리는 놓침과 같으므로 종류표에 넣지 않는다. origin: _centre."""
        det_xy = det_xy.double()
        if det_named is not None:
            det_on = det_on & det_named
        j = (self.h_t - det_t[:, None]).abs().argmin(1)
        rows = torch.arange(self.n, device=self.device)
        was = self.h_xy[rows, j]
        d = torch.where(det_on, (det_xy - was[:, None]).norm(dim=-1), float("inf"))
        near, k = d.min(1)
        hit = self.has & (near <= self.p.label_m)
        person = det_person[rows, k]
        vote = torch.cat((self.vote[:, 1:], person.long()[:, None]), 1)
        self.vote = torch.where(hit[:, None], vote, self.vote)
        self.seen_at = torch.where(hit & person, torch.maximum(self.seen_at, det_t), self.seen_at)
        self._drop(self.has & self._not_person())
        # 추적과 떨어진 사람 검출: 추적이 없으면 거기서 시작하고, 있으면 한 자리에서 이어질 때만 옮긴다
        # (화면 밖 사람을 잇는 동안 옆 상자가 가끔 사람으로 불려도 옮기지 않게)
        off = det_on & ~(self.has[:, None] & (d <= self.p.label_m))
        fd = torch.where(off, (det_xy - self.far_xy[:, None]).norm(dim=-1), float("inf"))
        fnear, fk = fd.min(1)
        self.far = torch.where(det_t - self.far_t > pv.RESET_GAP_S + pv.EPS_S, 0, self.far)  # 끊겼으면 처음부터
        same = (self.far > 0) & (fnear <= self.p.label_m)
        self.far = torch.where(same, torch.where(det_person[rows, fk], self.far + 1, 0), self.far)
        self.far_xy = torch.where((same & det_person[rows, fk])[:, None], det_xy[rows, fk], self.far_xy)
        away = off & det_person
        first = away.float().argmax(1)
        # 같은 프레임이 지금 추적도 사람이라고 하면 다른 자리는 세지 않는다 (상자 하나가 두 덩어리에 붙음)
        away = away & ~(hit & person)[:, None]
        self.far = torch.where(hit & person, 0, self.far)
        fresh = away.any(1) & (self.far == 0) & ~same
        self.far = torch.where(fresh, 1, self.far)
        self.far_xy = torch.where(fresh[:, None], det_xy[rows, first], self.far_xy)
        self.far_t = torch.where(fresh | (same & det_person[rows, fk]), det_t.double(), self.far_t)
        take = away.any(1) & (~self.has | (self.far >= self.p.far_labels))
        at = torch.where((self.far >= self.p.far_labels)[:, None], self.far_xy, det_xy[rows, first])
        self._begin(take, at, det_t.double(), origin)
        self.vote = torch.where(take[:, None] & (torch.arange(self.p.votes, device=self.device) == self.p.votes - 1),
                                1, self.vote)
        self.seen_at = torch.where(take, det_t.double(), self.seen_at)
        if self.still is not None:
            self.still.clear(self.x[:, :2], take | (hit & person))

    def _not_person(self):
        yes, all_ = (self.vote == 1).sum(1), (self.vote >= 0).sum(1)
        return (all_ >= self.p.votes_min) & (2 * yes <= all_)

    # ---- 라이다 덩어리: 시야와 상관없이 이어 간다 ----
    def scan(self, t, near_xy, good, origin=None) -> None:
        """t (n,) 스캔 시각, near_xy (n, C, 2) 덩어리마다 가장 가까운 점 (odom), good (n, C), origin (n, 2) 라이다 자리 (_centre)."""
        t = t.double()
        self._drop(self.has & (t - self.stamp > pv.RESET_GAP_S + pv.EPS_S))
        xp, Pp = self._predict(t)
        z = near_xy.double()
        r = z - xp[:, None, :2]
        S = self.H @ Pp @ self.H.T + self.R
        d2 = (r * torch.linalg.solve(S, r.transpose(1, 2)).transpose(1, 2)).sum(-1)
        d2 = torch.where(good, d2, float("inf"))
        # 돌아서는 사람은 칼만 예측이 0.5 ~ 1 s 동안 앞으로 가 있어, 그쪽에 드러난 상자에 옮겨 붙는다. 스캔 사이에 사람은 1 cm 쯤 움직인다
        step = torch.where(torch.isfinite(d2) & (d2 <= pv.GATE), (z - self.z_last[:, None]).norm(dim=-1), float("inf"))
        recent = self.has & (t - self.stamp <= self.p.last_s) & torch.isfinite(step.amin(1))
        k = torch.where(recent, step.argmin(1), d2.argmin(1))
        best = d2.gather(1, k[:, None])[:, 0]
        upd = self.has & (t > self.stamp) & (best <= pv.GATE)
        rows = torch.arange(self.n, device=self.device)
        rk = r[rows, k]
        K = torch.linalg.solve(S, self.H @ Pp).transpose(1, 2)
        xn = xp + (K @ rk[:, :, None])[:, :, 0]
        A = torch.eye(4, dtype=torch.float64, device=self.device) - K @ self.H
        Pn = A @ Pp @ A.transpose(1, 2) + K @ self.R @ K.transpose(1, 2)
        Pn = (Pn + Pn.transpose(1, 2)) / 2
        self.x = torch.where(upd[:, None], xn, self.x)
        self.P = torch.where(upd[:, None, None], Pn, self.P)
        self.stamp = torch.where(upd, t, self.stamp)
        self.samples = self.samples + upd.long()
        self.z_last = torch.where(upd[:, None], z[rows, k], self.z_last)
        self._remember(upd, t, self.x[:, :2], self._centre(z[rows, k], origin))
        if self.p.movers and origin is not None:
            self._movers(t, z, good, origin.double())

    def _movers(self, t, z, good, origin) -> None:
        """추적이 없을 때: 가까운 덩어리 하나를 스캔마다 이어 보고, mover_m 넘게 mover_mps 보다 빠르게 옮겨 갔으면 사람으로 보고
        추적을 시작한다. 지도 · 다른 로봇 · 가만히 있던 것은 이미 빠져 있다. 카메라가 사람이 아니라고 하면 종류표가 버린다."""
        p, rows = self.p, torch.arange(self.n, device=self.device)
        free = ~self.has
        d = torch.where(good, (z - self.c_at[:, None]).norm(dim=-1), float("inf"))
        near, k = d.min(1)
        go_on = free & (t - self.c_t <= pv.RESET_GAP_S) & (near <= 0.05)
        r = torch.where(good, (z - origin[:, None]).norm(dim=-1), float("inf"))
        rn, kn = r.min(1)
        start = free & ~go_on & (rn <= p.mover_near_m) & (t - self.c_t > 0.25)
        at = torch.where(go_on[:, None], z[rows, k], z[rows, kn])
        self.c_from = torch.where(start[:, None], at, self.c_from)
        self.c_t0 = torch.where(start, t, self.c_t0)
        self.c_at = torch.where((go_on | start)[:, None], at, self.c_at)
        self.c_t = torch.where(go_on | start, t, self.c_t)
        gone, dt = (self.c_at - self.c_from).norm(dim=-1), t - self.c_t0
        slow = go_on & (dt > 1.0) & (gone < p.mover_mps * dt)  # 1 s 넘게 보아도 느리면 처음부터 다시
        self.c_from = torch.where(slow[:, None], self.c_at, self.c_from)
        self.c_t0 = torch.where(slow, t, self.c_t0)
        take = go_on & ~slow & (gone >= p.mover_m) & (gone >= p.mover_mps * dt)
        v = (self.c_at - self.c_from) / dt.clamp(min=0.1)[:, None]
        self._begin(take, self.c_at, t, origin)
        self.x = torch.where(take[:, None], torch.cat((self.c_at, v), -1), self.x)
        self.start = torch.where(take, self.c_t0, self.start)
        self.guess = self.guess | take
        self.c_t = torch.where(take, -1e9, self.c_t)

    def moving_only(self, pts, ok, ranges, origin, yaw):
        """ok (unexplained) 에서 가만히 있던 것의 점을 뺀다 (still 이 없으면 그대로). 스캔마다 cluster_points 앞에서 한 번."""
        if self.still is None:
            return ok
        out = ok & ~self.still.seen(pts)
        self.still.step(pts, ok, ranges, origin, yaw, self.x[:, :2].float(), self.has)
        return out

    # ---- 읽기 ----
    def state(self, now):
        """지금 자리 · 속도 · 쓸 수 있는지 · 카메라가 마지막으로 사람이라고 본 뒤 지난 시간 (모두 odom, (n, ...))."""
        now = now.double()
        age = now - self.stamp
        yes, all_ = (self.vote == 1).sum(1), (self.vote >= 0).sum(1)
        valid = (
            self.has
            & (self.samples >= pv.MIN_SAMPLES)
            & (self.stamp - self.start >= pv.MIN_DURATION_S - pv.EPS_S)
            & (age <= pv.MAX_AGE_S + pv.EPS_S)
            & (((yes >= self.p.votes_min) & (2 * yes > all_)) | (self.guess & (2 * yes >= all_)))
        )
        xy = self.x[:, :2] + self.x[:, 2:] * age[:, None]
        return xy, self.x[:, 2:], valid, now - self.seen_at

    FIT_S, FIT_LONG_S, FIT_AGREE = 0.6, 1.2, 0.05

    def fitted(self, now):
        """state 와 같되 자리 (origin 을 받았으면 중심) 와 속도를 최근에 잰 자리의 직선으로 구한다 (person_band.PersonFit 과
        같은 방법). 칼만 추적은
        사람이 돌아설 때 0.5 ~ 1 s 늦는다. 긴 구간과 짧은 구간의 속도가 비슷하면 긴 구간, 다르면 (막 돌아섬) 짧은 구간."""
        xy, vel, valid, age = self.state(now)
        ps, vs, ok = self._line(now, self.FIT_S)
        pl, vl, _ = self._line(now, self.FIT_LONG_S)
        same = ((vs - vl).norm(dim=-1) <= self.FIT_AGREE)[:, None]
        p, v = torch.where(same, pl, ps), torch.where(same, vl, vs)
        return torch.where(ok[:, None], p, xy), torch.where(ok[:, None], v, vel), valid, age

    def _line(self, now, window: float):
        w = (self.h_t >= self.stamp[:, None] - window - pv.EPS_S).double()
        t = torch.where(w > 0, self.h_t - now[:, None].double(), 0.0)
        cnt = w.sum(1)
        c = cnt.clamp(min=1.0)
        tm, zm = (w * t).sum(1) / c, (w[..., None] * self.h_z).sum(1) / c[:, None]
        dt = (t - tm[:, None]) * w
        v = (dt[..., None] * (self.h_z - zm[:, None])).sum(1) / (dt * dt).sum(1).clamp(min=1e-9)[:, None]
        return zm - v * tm[:, None], v, cnt >= 4
