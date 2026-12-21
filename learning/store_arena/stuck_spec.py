"""막힘 시작 자세 표 (시뮬레이터 없이): 진열대 옆, 상자 옆, 금지 구역 안. ESCAPE.md 참고.

env 생성 때 한 번 만든다. 자세마다 경로 (route_spec 의 경로 하나), base_link xy, yaw, 경로에 붙는 진행
인덱스, 종류, 학습/보류 구분을 둔다. 금지 구역은 실물 Nav2 keepout 마스크 (fleet_core.fleet_map.keepout.mask,
1 cm 칸) 와 같고, 금지 구역 시작은 진행점, lookahead 점, 목표가 모두 구역 밖이다.
보류 구분은 0.15 m 칸 단위 (종류별로 섞인 해시 순서로 칸을 보류에 넣음) 라서 학습 자세와 보류 자세가 한 칸에
같이 있지 않고, 다른 구분 칸 경계에서 guard 안의 자세는 버린다.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np
import torch
from scipy.ndimage import distance_transform_edt

import arena_spec as arena  # sys.path 에 fleet_core 를 넣음
from fleet_core.fleet_map import keepout as ko  # noqa: E402

KINDS = ("shelf", "box", "keepout")
# 실물 마스크와 같은 칸 [m], 원점 (0, 0). d12 고정 사본의 옛 fleet_core 에는 이름이 없고 값은 같다
MASK_M = getattr(ko, "MASK_CELL_M", 0.01)
FAR_RECT = (-10.0, -10.0, -9.9, -9.9)  # 안 쓰는 상자 슬롯


# ---- 금지 구역 마스크 ----
@dataclass
class KeepoutMap:
    """1 cm 칸 마스크 (ny, nx), 칸별 구역 밖까지 거리 [m], HALL 안 금지 칸 (ny, nx)."""

    closed: np.ndarray
    depth: np.ndarray
    hall: np.ndarray

    def _cells(self, xy: np.ndarray):
        i = np.floor(xy[..., 0] / MASK_M + ko.HAIR).astype(int)
        j = np.floor(xy[..., 1] / MASK_M + ko.HAIR).astype(int)
        ny, nx = self.closed.shape
        ok = (i >= 0) & (i < nx) & (j >= 0) & (j < ny)
        return np.clip(i, 0, nx - 1), np.clip(j, 0, ny - 1), ok

    def lookup(self, xy: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """점 (..., 2) 이 금지 칸인지와 그 깊이 [m]. 범위 밖은 금지 아님."""
        i, j, ok = self._cells(xy)
        return self.closed[j, i] & ok, np.where(ok, self.depth[j, i], 0.0)

    def in_hall_keepout(self, xy: np.ndarray) -> np.ndarray:
        """점이 HALL 바닥 위 금지 칸인지 (도크와 급행 띠 안쪽은 아님)."""
        i, j, ok = self._cells(xy)
        return self.hall[j, i] & ok


def keepout_map(site) -> KeepoutMap:
    x0, y0, x1, y1 = site.bounds()
    if (x0, y0) != (0.0, 0.0):
        raise ValueError("keepout_map expects bounds starting at (0, 0)")
    nx, ny = math.ceil(x1 / MASK_M - ko.HAIR), math.ceil(y1 / MASK_M - ko.HAIR)
    closed = np.array(ko.mask(site, nx, ny, MASK_M, (0.0, 0.0)), dtype=bool)
    depth = distance_transform_edt(closed) * MASK_M
    hall_rects = [r for z in site.zones.values() if z.kind == ko.SHARED for r in z.rects]
    cx = (np.arange(nx) + 0.5) * MASK_M
    cy = (np.arange(ny) + 0.5) * MASK_M
    gx, gy = np.meshgrid(cx, cy)  # (ny, nx)
    hall = np.zeros_like(closed)
    for hx0, hy0, hx1, hy1 in hall_rects:  # 칸 중심이 HALL 사각형 안
        hall |= (gx >= hx0) & (gx <= hx1) & (gy >= hy0) & (gy <= hy1)
    return KeepoutMap(closed, depth, closed & hall)


# ---- 표 ----
@dataclass
class StuckTable:
    route: np.ndarray  # (P,) 경로 인덱스
    xy: np.ndarray  # (P, 2) base_link
    yaw: np.ndarray  # (P,)
    prog: np.ndarray  # (P,) 진행 인덱스 (경로 점)
    kind: np.ndarray  # (P,) KINDS 인덱스
    clear: np.ndarray  # (P,) 시작 발자국 여유 (벽, 선반, 상자)
    held: np.ndarray  # (P,) True: 보류 (평가 전용)

    def select(self, kinds, held: bool) -> np.ndarray:
        """종류 이름 목록과 구분의 행 인덱스."""
        want = np.isin(self.kind, [KINDS.index(k) for k in kinds])
        return np.nonzero(want & (self.held == held))[0]

    def counts(self) -> dict:
        return {
            k: {"train": int(((self.kind == i) & ~self.held).sum()),
                "heldout": int(((self.kind == i) & self.held).sum())}
            for i, k in enumerate(KINDS)
        }


def parse_kinds(text: str) -> list[str]:
    kinds = [k.strip() for k in text.split(",") if k.strip()]
    bad = sorted(set(kinds) - set(KINDS))
    if bad or not kinds:
        raise ValueError(f"stuck_kinds must be a comma list of {KINDS}, got {text!r}")
    return kinds


def footprint_corners(yaw: np.ndarray, spec) -> np.ndarray:
    """base_link 기준 몸체 네 모서리 (N, 4, 2)."""
    (fx0, fx1), (fy0, fy1) = spec.footprint_x, spec.footprint_y
    cx = np.array([fx1, fx1, fx0, fx0])
    cy = np.array([fy1, fy0, fy0, fy1])
    c, s = np.cos(yaw)[:, None], np.sin(yaw)[:, None]
    return np.stack((c * cx - s * cy, s * cx + c * cy), -1)


def clearance(xy: np.ndarray, yaw: np.ndarray, rects: np.ndarray, spec) -> np.ndarray:
    """발자국에서 rect (N, B, 4) 까지 거리 (N,), env 와 같은 식 (arena_spec.footprint_clearance)."""
    t = torch.as_tensor
    cen, half = arena.footprint_box(t(xy), t(yaw), spec.footprint_x, spec.footprint_y)
    return arena.footprint_clearance(cen, t(yaw), half, t(rects)).numpy()


def route_rects(routes, static: np.ndarray, r: np.ndarray) -> np.ndarray:
    """경로 r (N,) 의 정적 rect + 상자 rect (N, S + K, 4), 안 쓰는 슬롯은 먼 곳."""
    sizes = np.array(routes.obstacle_sizes)
    bxy = routes.obstacle_xy[r]  # (N, K, 2)
    h = 0.5 * sizes[None, :, None]
    boxes = np.concatenate((bxy - h, bxy + h), -1)
    boxes = np.where(np.isnan(boxes), np.array(FAR_RECT), boxes)
    return np.concatenate((np.broadcast_to(static, (len(r), *static.shape)), boxes), 1)


def face_pose(rng, rect, toward, c, spec):
    """rect 의 toward 점 쪽 면 옆 자세: (xy, yaw) 또는 None (모서리 쪽). 면에서 발자국까지 c,
    방향은 반반 '면을 봄' (+-0.6 rad) 과 '면을 따라' (+-0.3 rad)."""
    x0, y0, x1, y1 = rect
    sx = -1 if toward[0] < x0 else (1 if toward[0] > x1 else 0)
    sy = -1 if toward[1] < y0 else (1 if toward[1] > y1 else 0)
    if (sx != 0) == (sy != 0):  # 모서리 쪽이거나 안쪽
        return None
    n = np.array((sx, sy), dtype=float)
    if rng.random() < 0.5:
        yaw = math.atan2(-n[1], -n[0]) + rng.uniform(-0.6, 0.6)
    else:
        yaw = math.atan2(n[1], n[0]) + rng.choice((-1, 1)) * math.pi / 2 + rng.uniform(-0.3, 0.3)
    yaw = math.atan2(math.sin(yaw), math.cos(yaw))
    reach = float((footprint_corners(np.array([yaw]), spec)[0] @ -n).max())  # 면 쪽 몸 끝
    if sx:
        lo, hi = y0, y1
        q = np.clip(toward[1] + rng.uniform(-0.15, 0.15), lo, hi)
        plane = x1 if sx > 0 else x0
        xy = np.array((plane + sx * (c + reach), q))
    else:
        lo, hi = x0, x1
        q = np.clip(toward[0] + rng.uniform(-0.15, 0.15), lo, hi)
        plane = y1 if sy > 0 else y0
        xy = np.array((q, plane + sy * (c + reach)))
    return xy, yaw


def attach(routes, r: int, xy, spec, kmap: KeepoutMap | None = None):
    """자세에 붙일 경로 점 인덱스 또는 None. 남은 경로 stuck_min_remaining_m 이상, 거리
    stuck_path_m 이하, kmap 이 있으면 리셋의 첫 route_spec.follow 가 고를 진행점 (붙인 점부터
    follow_window 안에서 가장 가까운 점), 그 lookahead 점, 목표가 금지 구역 밖."""
    k = int(routes.npts[r])
    p, cum = routes.path[r, :k], routes.cum[r, :k]
    ok = cum <= cum[-1] - spec.stuck_min_remaining_m
    if kmap is not None:
        ok &= ~kmap.lookup(p)[0]
    if not ok.any():
        return None
    d = np.where(ok, np.hypot(*(p - xy).T), np.inf)
    j = int(d.argmin())
    if d[j] > spec.stuck_path_m:
        return None
    if kmap is not None:
        end = min(j + int(spec.follow_window), k - 1) + 1
        j2 = j + int(np.hypot(*(p[j:end] - xy).T).argmin())
        la = min(int(np.searchsorted(cum, cum[j2] + spec.lookahead_m)), k - 1)
        if kmap.lookup(p[[j2, la, k - 1]])[0].any():
            return None
    return j


def _propose(kind: str, rng, spec, routes, shelves, kmap, boxed):
    """자세 하나 제안 (route, xy, yaw) 또는 None. 여유 검사 전의 값싼 조건만 봄."""
    lo, hi = spec.stuck_clear_m
    c = rng.uniform(lo, hi)
    if kind == "box":
        r = int(rng.choice(boxed))
        slots = np.nonzero(~np.isnan(routes.obstacle_xy[r, :, 0]))[0]
        k = int(rng.choice(slots))
        bxy, h = routes.obstacle_xy[r, k], 0.5 * routes.obstacle_sizes[k]
        rect = (bxy[0] - h, bxy[1] - h, bxy[0] + h, bxy[1] + h)
        ang = rng.uniform(-math.pi, math.pi)  # 면 고르기: 그 방향 면 위 임의 점 쪽
        toward = bxy + 0.5 * np.array((math.cos(ang), math.sin(ang)))
        if abs(math.cos(ang)) > abs(math.sin(ang)):
            toward[1] = bxy[1] + rng.uniform(-h, h)
        else:
            toward[0] = bxy[0] + rng.uniform(-h, h)
        pose = face_pose(rng, rect, toward, c, spec)
    elif kind == "shelf":  # 경로 점에서 가장 가까운 진열대 면
        r = int(rng.integers(routes.count))
        pt = routes.path[r, int(rng.integers(int(routes.npts[r])))]
        d = arena_point_rect(pt, shelves)
        s = int(d.argmin())
        if d[s] > spec.stuck_path_m:
            return None
        pose = face_pose(rng, shelves[s], pt, c, spec)
    else:  # keepout: 경로 점 근처 원판에서 HALL 금지 칸, yaw 임의
        r = int(rng.integers(routes.count))
        j = int(rng.integers(int(routes.npts[r])))
        rad, th = spec.stuck_path_m * math.sqrt(rng.random()), rng.uniform(-math.pi, math.pi)
        xy = routes.path[r, j] + rad * np.array((math.cos(th), math.sin(th)))
        if not kmap.in_hall_keepout(xy):
            return None
        pose = (xy, rng.uniform(-math.pi, math.pi))
    if pose is None:
        return None
    if bool(kmap.lookup(pose[0])[0]) != (kind == "keepout"):  # 진열대 · 상자 옆은 금지 칸 밖
        return None
    return r, pose[0], pose[1]


def _candidates(kind: str, n: int, rng, spec, routes, static, shelves, kmap, batch: int = 512):
    """종류 하나의 후보 n 개 (route, xy, yaw, prog, clear). 시도 한도를 넘으면 모인 만큼.
    여유는 제안 batch 개씩 한 번에 잼 (순서는 그대로라 결정적)."""
    lo, hi = spec.stuck_clear_m
    out = []
    boxed = np.nonzero(~np.isnan(routes.obstacle_xy[..., 0]).all(-1))[0]
    if kind == "box" and len(boxed) == 0:  # 상자 없는 배치뿐 (obstacle_max=0 등)
        return []
    tries = 0
    while len(out) < n and tries < 400 * n:
        props = []
        while len(props) < batch and tries < 400 * n:
            tries += 1
            p = _propose(kind, rng, spec, routes, shelves, kmap, boxed)
            if p is not None:
                props.append(p)
        if not props:
            break
        r = np.array([p[0] for p in props])
        xy = np.array([p[1] for p in props])
        yaw = np.array([p[2] for p in props])
        rects = route_rects(routes, static, r)
        cl = clearance(xy, yaw, rects, spec)
        box_cl = clearance(xy, yaw, rects[:, len(static):], spec)
        for i in range(len(props)):
            if len(out) >= n:
                break
            if kind == "keepout":
                if cl[i] < lo:
                    continue
            elif not lo <= cl[i] <= hi:
                continue
            if kind == "shelf" and box_cl[i] < spec.escape_clear_m:  # 상자가 막으면 상자 종류로만
                continue
            if kind == "box" and box_cl[i] > hi:  # 상자 옆: 여유를 정하는 것이 그 상자
                continue
            j = attach(routes, int(r[i]), xy[i], spec, kmap if kind == "keepout" else None)
            if j is None:
                continue
            out.append((int(r[i]), xy[i], float(yaw[i]), j, float(cl[i])))
    return out


def arena_point_rect(pt, rects: np.ndarray) -> np.ndarray:
    dx = np.maximum(np.maximum(rects[:, 0] - pt[0], 0.0), pt[0] - rects[:, 2])
    dy = np.maximum(np.maximum(rects[:, 1] - pt[1], 0.0), pt[1] - rects[:, 3])
    return np.hypot(dx, dy)


def holdout_split(xy: np.ndarray, kind: np.ndarray, spec) -> tuple[np.ndarray, np.ndarray]:
    """(held (P,), keep (P,)), 종류를 가리지 않는 한 칸 구분. 칸 (stuck_cell_m) 을 시드 해시 순서로
    보되, 아직 보류가 stuck_holdout_frac 에 못 미친 종류의 자세가 든 칸만 보류에 넣는다.
    다른 구분 칸에서 stuck_guard_m 안의 자세 (종류 무관) 는 keep 거짓."""
    cell = np.floor(xy / spec.stuck_cell_m).astype(int)
    keys = sorted({tuple(c) for c in cell.tolist()})
    score = {k: np.random.default_rng([int(spec.stuck_seed), k[0] + 1000, k[1] + 1000]).random()
             for k in keys}
    kinds = np.unique(kind)
    need = {int(k): spec.stuck_holdout_frac * int((kind == k).sum()) for k in kinds}
    got = dict.fromkeys(need, 0)
    held_cells = set()
    for k in sorted(keys, key=score.get):
        if all(got[q] >= need[q] for q in need):
            break
        inside = np.all(cell == np.array(k), -1)
        here = {int(q): int((inside & (kind == q)).sum()) for q in kinds}
        if not any(here[q] and got[q] < need[q] for q in need):
            continue
        held_cells.add(k)
        for q in need:
            got[q] += here[q]
    held = np.array([tuple(c) in held_cells for c in cell.tolist()], dtype=bool)
    keep = np.ones(len(xy), dtype=bool)
    g = spec.stuck_guard_m
    for dx in (-g, 0.0, g):
        for dy in (-g, 0.0, g):
            nb = np.floor((xy + np.array((dx, dy))) / spec.stuck_cell_m).astype(int)
            nb_held = np.array([tuple(c) in held_cells for c in nb.tolist()], dtype=bool)
            keep &= nb_held == held
    return held, keep


def build_table(spec, site, static: np.ndarray, routes, kmap: KeepoutMap | None = None) -> StuckTable:
    """모든 종류의 표. spec 의 stuck_* 와 경로 (route_seed, obstacle_*) 로 결정적."""
    kmap = keepout_map(site) if kmap is None else kmap
    shelf_rects = []
    extra = [tuple(e) for e in getattr(site, "keepout_extra", ())]
    for b in arena.arena_boxes(spec, site):  # 금지 사각형 안의 칸막이는 진열대 종류에서 뺌
        inside_extra = any(b.x0 >= e[0] and b.y0 >= e[1] and b.x1 <= e[2] and b.y1 <= e[3]
                           for e in extra)
        if b.kind == "shelf" and not inside_extra:
            shelf_rects.append((b.x0, b.y0, b.x1, b.y1))
    shelves = np.array(shelf_rects)
    cols = {k: [] for k in ("route", "xy", "yaw", "prog", "kind", "clear", "held")}
    rows, kinds = [], []
    for kid, kind in enumerate(KINDS):  # 종류마다 따로 난수: stuck_kinds 와 무관하게 같은 표
        rng = np.random.default_rng([int(spec.stuck_seed), kid])
        got = _candidates(kind, int(spec.stuck_candidates), rng, spec, routes, static, shelves,
                          kmap)
        rows += got
        kinds += [kid] * len(got)
    if rows:
        xy = np.array([r_[1] for r_ in rows])
        held, keep = holdout_split(xy, np.array(kinds), spec)
        for (r, _, yaw, j, cl), p, kid, h, k_ in zip(rows, xy, kinds, held, keep, strict=True):
            if not k_:
                continue
            for key, v in zip(cols, (r, p, yaw, j, kid, cl, h), strict=True):
                cols[key].append(v)
    return StuckTable(
        route=np.array(cols["route"], dtype=int),
        xy=np.array(cols["xy"], dtype=float).reshape(-1, 2),
        yaw=np.array(cols["yaw"], dtype=float),
        prog=np.array(cols["prog"], dtype=int),
        kind=np.array(cols["kind"], dtype=int),
        clear=np.array(cols["clear"], dtype=float),
        held=np.array(cols["held"], dtype=bool),
    )


def table_digest(t: StuckTable) -> str:
    """표의 sha256 앞 16자: 평가 짝이 같은 자세를 썼는지 확인용."""
    import hashlib

    h = hashlib.sha256()
    for a in (t.route, t.xy.round(6), t.yaw.round(6), t.prog, t.kind, t.held):
        h.update(np.ascontiguousarray(a).tobytes())
    return h.hexdigest()[:16]
