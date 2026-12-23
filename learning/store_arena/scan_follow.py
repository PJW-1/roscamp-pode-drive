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
    cid = torch.where(joined[:, None] & (cid == cid[rows, l_][:, None]), torch.zeros_like(cid), cid)
    inf = float("inf")
    r_ok = torch.where(ok, ranges, torch.full_like(ranges, inf))
    near = torch.full_like(ranges, inf).scatter_reduce(1, cid, r_ok, "amin", include_self=True)
    count = torch.zeros_like(idx).scatter_add(1, cid, ok.long())
    is_near = ok & (ranges == near.gather(1, cid))
    k = torch.full_like(idx, -1).scatter_reduce(1, cid, torch.where(is_near, idx, torch.full_like(idx, -1)), "amax", include_self=True)
    lo = torch.full_like(idx, r_).scatter_reduce(1, cid, torch.where(ok, idx, big), "amin", include_self=True)
    hi = torch.full_like(idx, -1).scatter_reduce(1, cid, seen, "amax", include_self=True)

    def at(j):
        return torch.gather(pts0, 1, j.clamp(0, r_ - 1)[..., None].expand(n, r_, 2))

    width = (at(lo) - at(hi)).norm(dim=-1)
    good = (count >= p.min_points) & (k >= 0) & (width <= p.max_width_m)
    return at(k), good


class ScanFollow:
    """env n 개의 사람 추적. 스캔마다 step() 을 한 번 부른다."""

    HIST = 12  # 늦은 검출과 견줄 지난 자리 수 (스캔 10 Hz 에서 1.2 s)

    def __init__(self, n: int, device, params: FollowParams | None = None):
        self.n, self.device, self.p = n, device, params or FollowParams()
        f64 = dict(device=device, dtype=torch.float64)
        i64 = dict(device=device, dtype=torch.long)
        self.x, self.P = torch.zeros(n, 4, **f64), torch.zeros(n, 4, 4, **f64)
        self.stamp, self.start = torch.zeros(n, **f64), torch.zeros(n, **f64)
        self.has = torch.zeros(n, dtype=torch.bool, device=device)
        self.samples = torch.zeros(n, **i64)
        self.vote = torch.full((n, self.p.votes), -1, **i64)  # 최근 검출 종류: 1 사람, 0 다른 것, -1 빈칸
        self.far = torch.zeros(n, **i64)  # 추적과 다른 한 자리 (far_xy) 에서 이어진 사람 검출 수
        self.far_xy = torch.zeros(n, 2, **f64)
        self.seen_at = torch.full((n,), -1e9, **f64)  # 카메라가 이 추적을 사람이라고 마지막으로 알린 (찍힌) 시각
        self.h_t = torch.full((n, self.HIST), -1e9, **f64)
        self.h_xy = torch.zeros(n, self.HIST, 2, **f64)
        self.H = torch.tensor(pv.H, **f64)
        self.R = torch.tensor(pv.R, **f64)
        self.P0 = torch.diag(torch.tensor([pv.MEAS_STD**2] * 2 + [pv.INIT_VEL_STD**2] * 2, **f64))

    def reset(self, env_ids) -> None:
        self._drop(torch.zeros(self.n, dtype=torch.bool, device=self.device).index_fill(
            0, torch.as_tensor(env_ids, device=self.device), True))

    def _drop(self, m) -> None:
        self.has = self.has & ~m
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

    def _begin(self, m, z, t) -> None:
        x0 = torch.cat((z, torch.zeros_like(z)), -1)
        self._drop(m)
        self.x = torch.where(m[:, None], x0, self.x)
        self.P = torch.where(m[:, None, None], self.P0, self.P)
        self.stamp, self.start = torch.where(m, t, self.stamp), torch.where(m, t, self.start)
        self.samples = torch.where(m, 1, self.samples)
        self.has = self.has | m
        self._remember(m, t, z)

    def _remember(self, m, t, xy) -> None:
        ht = torch.cat((self.h_t[:, 1:], t[:, None]), 1)
        hx = torch.cat((self.h_xy[:, 1:], xy[:, None]), 1)
        self.h_t = torch.where(m[:, None], ht, self.h_t)
        self.h_xy = torch.where(m[:, None, None], hx, self.h_xy)

    # ---- 카메라 검출: 종류표 · 새 추적 ----
    def labels(self, det_t, det_xy, det_person, det_on, det_named=None) -> None:
        """이번에 도착한 검출. det_t (n,) 찍힌 시각, det_xy (n, D, 2) odom, det_person · det_on (n, D).
        가까운 순서로 준다 (새 추적은 앞의 것에서 시작). det_named (n, D): 카메라 상자와 짝지은 것
        (실물의 unknown 은 False). 짝이 없는 덩어리는 놓침과 같으므로 종류표에 넣지 않는다."""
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
        take = away.any(1) & (~self.has | (self.far >= self.p.far_labels))
        at = torch.where((self.far >= self.p.far_labels)[:, None], self.far_xy, det_xy[rows, first])
        self._begin(take, at, det_t.double())
        self.vote = torch.where(take[:, None] & (torch.arange(self.p.votes, device=self.device) == self.p.votes - 1),
                                1, self.vote)
        self.seen_at = torch.where(take, det_t.double(), self.seen_at)

    def _not_person(self):
        yes, all_ = (self.vote == 1).sum(1), (self.vote >= 0).sum(1)
        return (all_ >= self.p.votes_min) & (2 * yes <= all_)

    # ---- 라이다 덩어리: 시야와 상관없이 이어 간다 ----
    def scan(self, t, near_xy, good) -> None:
        """t (n,) 스캔 시각, near_xy (n, C, 2) 덩어리마다 가장 가까운 점 (odom), good (n, C)."""
        t = t.double()
        self._drop(self.has & (t - self.stamp > pv.RESET_GAP_S + pv.EPS_S))
        xp, Pp = self._predict(t)
        z = near_xy.double()
        r = z - xp[:, None, :2]
        S = self.H @ Pp @ self.H.T + self.R
        d2 = (r * torch.linalg.solve(S, r.transpose(1, 2)).transpose(1, 2)).sum(-1)
        d2 = torch.where(good, d2, float("inf"))
        best, k = d2.min(1)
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
        self._remember(upd, t, self.x[:, :2])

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
            & (yes >= self.p.votes_min)
            & (2 * yes > all_)
        )
        xy = self.x[:, :2] + self.x[:, 2:] * age[:, None]
        return xy, self.x[:, 2:], valid, now - self.seen_at
