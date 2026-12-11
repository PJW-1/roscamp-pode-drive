# ---- 회전 안전: 제자리 회전이 쓸고 지나가는 몸 영역, 옮길 자리, 회전 자리 ----
from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass

from pode_fsm.costmap import LETHAL, Grid
from pode_fsm.geometry import Point, Polyline

_DEG = 360
_FINE = 20  # 1° 칸 하나를 이만큼 잘게 나눠 그 칸의 최대 도달 거리를 찾는다


# ---- 발자국 극좌표 도달 거리: 회전 중심에서 방향 φ로 몸 경계까지 ----
def _ray(footprint: Sequence[Sequence[float]], phi: float) -> float:
    dx, dy = math.cos(phi), math.sin(phi)
    best = 0.0
    n = len(footprint)
    for k in range(n):
        (x1, y1), (x2, y2) = footprint[k], footprint[(k + 1) % n]
        ex, ey = x2 - x1, y2 - y1
        den = dx * ey - dy * ex
        if abs(den) < 1e-12:
            continue
        t = (x1 * ey - y1 * ex) / den
        u = (x1 * dy - y1 * dx) / den
        if t > 0.0 and -1e-9 <= u <= 1.0 + 1e-9:
            best = max(best, t)
    return best


class Reach:
    """발자국(회전 중심을 품은 볼록 다각형)의 방향별 도달 거리 표와 구간 최댓값 질의.
    table[k]는 몸 방향 [k°, k+1°) 안 최대 도달 거리다(꼭짓점 방향도 넣어 보수적으로)."""

    def __init__(self, footprint: Sequence[Sequence[float]]):
        pts = [(float(x), float(y)) for x, y in footprint]
        corners = {}
        for x, y in pts:
            a = math.degrees(math.atan2(y, x)) % _DEG
            corners.setdefault(int(a) % _DEG, []).append(math.hypot(x, y))
        self.table = []
        for k in range(_DEG):
            r = max(_ray(pts, math.radians(k + f / _FINE)) for f in range(_FINE + 1))
            self.table.append(max([r, *corners.get(k, [])]))
        self.rmax = max(self.table)
        # 두 바퀴로 편 표의 희소 표(구간 최댓값 O(1))
        base = self.table * 2
        n = len(base)
        self._sparse = [base]
        k = 1
        while (1 << k) <= n:
            prev, half = self._sparse[-1], 1 << (k - 1)
            self._sparse.append([max(prev[i], prev[i + half]) for i in range(n - (1 << k) + 1)])
            k += 1

    def max_over(self, a0: float, a1: float) -> float:
        """몸 방향 [a0, a1](rad, a1 >= a0) 안 최대 도달 거리."""
        k0 = math.floor(math.degrees(a0))
        k1 = math.floor(math.degrees(a1))
        span = k1 - k0 + 1
        if span >= _DEG:
            return self.rmax
        i = k0 % _DEG
        level = span.bit_length() - 1
        row = self._sparse[level]
        return max(row[i], row[i + span - (1 << level)])


# ---- 회전 · 정지 발자국 검사(칸 안 가장 가까운 점 기준) ----
def _hit(grid: Grid, reach: Reach, x: float, y: float, lo: float, hi: float, margin: float,
         threshold: int, centre: bool = False, side: float = 0.0) -> tuple[float, float] | None:
    """(x, y)(격자 프레임)에서 yaw [lo, hi](격자 프레임)로 도는 동안 몸(+margin)이 닿을 수 있는
    비용 threshold 이상 칸 가운데 회전 중심에 가장 가까운 칸의 중심(격자 프레임). 없으면 None.
    칸마다 칸 사각형 안에서 중심에 가장 가까운 점과 칸이 차지하는 각 폭으로 본다(놓치지 않는 쪽).
    centre가 참이면 지금 앞길 검사(lethal_in)처럼 칸 중심만 본다(곧게 가는 길 검사용).
    side가 +1이면 몸 앞쪽(방향 lo 기준 x > 0), -1이면 뒤쪽 칸만 본다(곧게 가는 쪽 반평면)."""
    r = grid.resolution
    half = 0.5 * r
    diag = r * math.sqrt(0.5)
    gx, gy = grid.local(x, y)
    lo -= grid.origin_yaw
    hi -= grid.origin_yaw
    full = hi - lo >= math.tau
    limit = reach.rmax + margin
    i0 = max(0, math.floor((gx - limit - r) / r))
    i1 = min(grid.width - 1, math.floor((gx + limit + r) / r))
    j0 = max(0, math.floor((gy - limit - r) / r))
    j1 = min(grid.height - 1, math.floor((gy + limit + r) / r))
    best = None
    data, width = grid.data, grid.width
    hx, hy = math.cos(lo), math.sin(lo)
    for j in range(j0, j1 + 1):
        for i in range(i0, i1 + 1):
            if data[j * width + i] < threshold:
                continue
            cx, cy = (i + 0.5) * r - gx, (j + 0.5) * r - gy
            if side and (cx * hx + cy * hy) * side < 0.0:
                continue
            rc = math.hypot(cx, cy)
            near = rc if centre else math.hypot(max(abs(cx) - half, 0.0), max(abs(cy) - half, 0.0))
            if near > limit:
                continue
            if not full:
                th = math.atan2(cy, cx)
                w = 0.0 if centre else (math.pi if rc <= diag else math.asin(diag / rc))
                if near > reach.max_over(th - w - hi, th + w - lo) + margin:
                    continue
            d = cx * cx + cy * cy
            if best is None or d < best[0]:
                best = (d, cx + gx, cy + gy)
    return None if best is None else grid.world(best[1], best[2])


def turn_span(yaw_from: float, yaw_to: float, extra: float = 0.0) -> tuple[float, float]:
    """짧은 쪽으로 도는 yaw 구간 [lo, hi], 양 끝을 extra만큼 넓힘."""
    d = math.remainder(yaw_to - yaw_from, math.tau)
    lo, hi = (yaw_from, yaw_from + d) if d >= 0.0 else (yaw_from + d, yaw_from)
    return lo - extra, hi + extra


def sweep_hit(grid: Grid, reach: Reach, x: float, y: float, yaw_from: float, yaw_to: float,
              margin: float, extra: float = 0.0, threshold: int = LETHAL):
    lo, hi = turn_span(yaw_from, yaw_to, extra)
    return _hit(grid, reach, x, y, lo, hi, margin, threshold)


def disc_hit(grid: Grid, reach: Reach, x: float, y: float, margin: float,
             threshold: int = LETHAL):
    return _hit(grid, reach, x, y, 0.0, math.tau, margin, threshold)


def body_hit(grid: Grid, reach: Reach, x: float, y: float, yaw: float, margin: float,
             threshold: int = LETHAL, centre: bool = False, side: float = 0.0):
    return _hit(grid, reach, x, y, yaw, yaw, margin, threshold, centre, side)


# ---- 직사각형 몸 쓸기 검사(12-11 19시 사용자 결정, 기존 검사 위에 더함) ----
# 아이디어 출처: 팀원 회피 코드 sensor_fusion_space_avoid v5.6.3 path_metrics(직사각형 몸과 점의 부호 있는 거리를
# 2° 간격으로 쓸며 잼) · rotation_clear · checked_candidate(각을 흔들어 다시 잼). 코드는 가져오지 않았다.
def rect_yaws(lo: float, hi: float, step: float) -> list[float]:
    """[lo, hi]를 step 이하 간격으로 나눈 자세 각(양 끝 포함)."""
    if hi - lo <= 1e-12:
        return [lo]
    n = max(1, math.ceil((hi - lo) / step - 1e-9))
    return [lo + (hi - lo) * k / n for k in range(n + 1)]


def _box_sd(px: float, py: float, x0: float, x1: float, hy: float) -> float:
    """점과 직사각형 [x0, x1] x [-hy, hy] 사이 부호 있는 거리(안이면 음수)."""
    dx = max(x0 - px, px - x1)
    dy = abs(py) - hy
    return math.hypot(max(dx, 0.0), max(dy, 0.0)) + min(max(dx, dy), 0.0)


def rect_slack(rmax: float, gap: float) -> float:
    """표본 사이 오차 상한: 이웃 표본 각 간격이 gap이면 사이의 어느 각도 가까운 표본에서 gap/2 안이고, 그만큼 돌 때
    몸의 모든 점(회전 중심에서 rmax 안)은 현 길이 2·rmax·sin(gap/4) 이하로 움직인다. 고정된 칸과의 부호 있는
    거리는 몸이 움직인 거리 이상 바뀌지 않으므로, 표본 사이 거리 ≥ 표본 거리 − 이 값."""
    return 2.0 * rmax * math.sin(0.25 * gap)


def rect_cell_gap(cx: float, cy: float, half: float, c: float, s: float, x0: float, x1: float,
                  hy: float) -> float:
    """몸 방향 (cos, sin) = (c, s)일 때 몸 직사각형 [x0, x1] x [-hy, hy]와 회전 중심 기준 (cx, cy)에 중심이 있는
    반변 half 정사각형 칸 사이 부호 있는 거리(두 볼록 사각형의 꼭짓점-도형 거리 최솟값; 칸 한 변이 몸 짧은 변보다
    작아 꼭짓점 없이 겹치는 십자 모양은 생기지 않는다)."""
    d = min(_box_sd(c * (cx + ex) + s * (cy + ey), -s * (cx + ex) + c * (cy + ey), x0, x1, hy)
            for ex in (-half, half) for ey in (-half, half))
    return min(d, min(_box_sd(c * bx - s * by - cx, s * bx + c * by - cy, -half, half, half)
                      for bx, by in ((x0, -hy), (x0, hy), (x1, hy), (x1, -hy))))


def rect_hit(grid: Grid, x: float, y: float, yaws: Sequence[float], body: Sequence[float], clear: float,
             threshold: int = LETHAL) -> tuple[float, float] | None:
    """(x, y)에서 yaws(오름차순, x, y와 같은 프레임, 격자 원점 각은 여기서 뺀다) 자세마다 직사각형 몸
    body = (x0, x1, 반폭, _)(회전 중심 기준)과 비용 threshold 이상 칸(꽉 찬 정사각형으로 봄) 사이 부호 있는 거리가
    clear + rect_slack(표본 사이 오차 상한) 미만인 칸 가운데 회전 중심에 가장 가까운 칸의 중심. 없으면 None.
    그래서 통과하면 표본 사이 각까지 회전 전체에서 거리 ≥ clear다."""
    x0, x1, hy = float(body[0]), float(body[1]), float(body[2])
    r = grid.resolution
    half = 0.5 * r
    gx, gy = grid.local(x, y)
    rmax = math.hypot(max(abs(x0), abs(x1)), hy)  # 몸 꼭짓점 가장 먼 반경
    gap = max((b - a for a, b in zip(yaws, yaws[1:], strict=False)), default=0.0)
    clear = clear + rect_slack(rmax, gap)
    limit = rmax + clear + r
    i0 = max(0, math.floor((gx - limit) / r))
    i1 = min(grid.width - 1, math.floor((gx + limit) / r))
    j0 = max(0, math.floor((gy - limit) / r))
    j1 = min(grid.height - 1, math.floor((gy + limit) / r))
    cells = []
    data, width = grid.data, grid.width
    for j in range(j0, j1 + 1):
        for i in range(i0, i1 + 1):
            if data[j * width + i] < threshold:
                continue
            cx, cy = (i + 0.5) * r - gx, (j + 0.5) * r - gy
            # 칸 안 가장 가까운 점이 몸 가장 먼 반경 + 여유 밖이면 어느 각에서도 닿지 않는다
            if math.hypot(max(abs(cx) - half, 0.0), max(abs(cy) - half, 0.0)) - rmax >= clear:
                continue
            cells.append((cx * cx + cy * cy, cx, cy))
    rots = [(math.cos(a - grid.origin_yaw), math.sin(a - grid.origin_yaw)) for a in yaws]
    for _, cx, cy in sorted(cells):  # 가까운 칸부터: 처음 걸린 칸이 가장 가까운 칸
        for c, s in rots:
            if rect_cell_gap(cx, cy, half, c, s, x0, x1, hy) < clear:
                return grid.world(cx + gx, cy + gy)
    return None


def rect_turn_hit(grid: Grid, x: float, y: float, yaw_from: float, yaw_to: float, body: Sequence[float],
                  clear: float, jitter: float, threshold: int = LETHAL):
    """yaw_from → yaw_to(짧은 쪽) 회전을 도는 방향 기준 -jitter부터 목표 +jitter까지, body[3] 이하 간격으로 본다."""
    lo, hi = turn_span(yaw_from, yaw_to, jitter)
    return rect_hit(grid, x, y, rect_yaws(lo, hi, float(body[3])), body, clear, threshold)


def rect_disc_hit(grid: Grid, x: float, y: float, body: Sequence[float], clear: float, threshold: int = LETHAL):
    """한 바퀴(도는 쪽을 모를 때: 출발 자리 R4 검사)."""
    return rect_hit(grid, x, y, rect_yaws(0.0, math.tau, float(body[3])), body, clear, threshold)


# ---- 옮길 자리 찾기: 지나온 쪽(뒤) 먼저, 안 되면 앞 ----
@dataclass(frozen=True)
class Spot:
    d: float  # 들어오는 방향 u를 따라 부호 있는 거리(음수 = 뒤)
    x: float
    y: float


def find_spot(free_turn, free_body, x: float, y: float, u: float, step: float, max_m: float,
              body_step: float = 0.01, back_max: float | None = None,
              back_way: bool = True) -> Spot | None:
    """free_turn(qx, qy) -> bool: 그 자리에서 돌아도 비는가.
    free_body(qx, qy, side) -> bool: 그 자리 정지 몸이 가는 쪽(side +1 앞, -1 뒤) 반평면에서 비는가.
    서 있는 자리 옆에 이미 붙은 칸은 멀어지는 쪽이라 보지 않는다(곧게 가면 볼록한 몸에서 빠져나간다).
    (x, y)에서 방향 u를 따라 뒤(-u) 먼저, 다음 앞(+u)으로 step 간격, max_m까지 찾는다(뒤는 back_max가 있으면 그것까지).
    가는 길은 body_step 간격 정지 몸으로 보고, 한 쪽 길이 막히면 그 쪽 찾기를 멈춘다.
    back_way가 거짓이면 뒤쪽은 길 검사를 하지 않는다(앞에 있는 회전 자리: 로봇은 뒤쪽 후보까지 경로를 따라 온다)."""
    cu, su = math.cos(u), math.sin(u)
    for sign in (-1.0, 1.0):
        limit = max_m if sign > 0.0 or back_max is None else min(max_m, back_max)
        n = int(math.floor(limit / step + 1e-9))
        way = back_way or sign > 0.0
        checked = 0.0
        for k in range(1, n + 1):
            dist = k * step
            way_ok = True
            while way and checked + body_step < dist - 1e-9:
                checked += body_step
                if not free_body(x + sign * checked * cu, y + sign * checked * su, sign):
                    way_ok = False
                    break
            if not way_ok:
                break
            qx, qy = x + sign * dist * cu, y + sign * dist * su
            checked = dist
            if way and not free_body(qx, qy, sign):
                break
            if free_turn(qx, qy):
                return Spot(sign * dist, qx, qy)
    return None


# ---- costmap 질의 한 곳: op "turn"(a → b 회전), "disc"(한 바퀴), "body"(정지 몸),
# "rect_turn" · "rect_disc"(직사각형 몸 쓸기: margin은 여유, extra는 흔드는 각, body는 (x0, x1, 반폭, 간격)) ----
def query(grid: Grid, reach: Reach, op: str, x: float, y: float, a: float = 0.0, b: float = 0.0,
          margin: float = 0.0, extra: float = 0.0, centre: bool = False, side: float = 0.0,
          body: Sequence[float] | None = None):
    if op == "rect_turn":
        return rect_turn_hit(grid, x, y, a, b, body, margin, extra)
    if op == "rect_disc":
        return rect_disc_hit(grid, x, y, body, margin)
    if op == "turn":
        return sweep_hit(grid, reach, x, y, a, b, margin, extra)
    if op == "disc":
        return disc_hit(grid, reach, x, y, margin)
    if op == "body":
        return body_hit(grid, reach, x, y, a, margin, centre=centre, side=side)
    raise ValueError(f"unknown sweep op {op!r}")


# ---- 경로 위 회전 자리 찾기(RPP 흉내) ----
@dataclass(frozen=True)
class Site:
    kind: str  # "start" | "corner" | "end"
    s: float  # 경로를 따라 잰 자리
    x: float
    y: float
    yaw_from: float
    yaw_to: float
    u: float  # 들어오는 방향


def _carrot(line: Polyline, s: float, lookahead: float, step: float) -> Point:
    """s 자리에서 경로를 따라 가며 직선거리가 처음 lookahead 이상인 점(RPP 앞보기 점). 없으면 끝."""
    p = line.point_at(s)
    t = s
    while t < line.length:
        t = min(line.length, t + step)
        q = line.point_at(t)
        if math.dist(p, q) >= lookahead:
            return q
    return line.point_at(line.length)


def turn_sites(points: Sequence[Point], robot_yaw: float | None, final_yaw: float | None,
               lookahead: float, min_rad: float, goal_rad: float, step: float = 0.02) -> list[Site]:
    """보낼 경로에서 RPP가 제자리로 돌 자리. 출발(로봇 방향 → 앞보기 점 방향이 min_rad 초과),
    꺾임(경로 방향 → 앞보기 점 방향이 min_rad 초과, 이어진 자리는 첫 자리 하나), 끝(마지막 방향 → final_yaw가 goal_rad 초과)."""
    line = Polyline(points)
    out: list[Site] = []
    if line.length <= 1e-6:
        if robot_yaw is not None and final_yaw is not None and \
                abs(math.remainder(final_yaw - robot_yaw, math.tau)) > goal_rad:
            p = line.points[0]
            out.append(Site("end", 0.0, p[0], p[1], robot_yaw, final_yaw, robot_yaw))
        return out
    p0 = line.points[0]
    if robot_yaw is not None:
        c = _carrot(line, 0.0, lookahead, step / 4)
        b = math.atan2(c[1] - p0[1], c[0] - p0[0])
        if abs(math.remainder(b - robot_yaw, math.tau)) > min_rad:
            out.append(Site("start", 0.0, p0[0], p0[1], robot_yaw, b, robot_yaw))
    s, turning = step, False
    while s < line.length - 1e-6:
        p = line.point_at(s)
        c = _carrot(line, s, lookahead, step / 4)
        if math.dist(p, c) < 1e-6:
            break
        h = line.heading_at(s)
        b = math.atan2(c[1] - p[1], c[0] - p[0])
        if abs(math.remainder(b - h, math.tau)) > min_rad:
            if not turning:
                out.append(Site("corner", s, p[0], p[1], h, b, h))
            turning = True
        else:
            turning = False
        s += step
    if final_yaw is not None:
        h = line.heading_at(line.length)
        if abs(math.remainder(final_yaw - h, math.tau)) > goal_rad:
            pe = line.points[-1]
            out.append(Site("end", line.length, pe[0], pe[1], h, final_yaw, h))
    return out
