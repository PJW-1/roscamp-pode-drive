"""run.py가 쓰는 순수 계산: 몸 사이 거리, 접촉 묶음, 서 있음 · 멈춤, 길(통로) 가르기, 짝 통계, 판정, 표. ROS도 관제도 쓰지 않는다."""
from __future__ import annotations

import math
import statistics as st
from collections import Counter
from itertools import pairwise

OFF, PACE, EXPRESS, AISLE, ALL = "끔", "1 속도", "2 직원통로", "3 통로 고르기", "모두 켬"
CELLS = {OFF: {}, PACE: {"merge_slowdown": True}, EXPRESS: {"outbound_express": True},
         AISLE: {"return_aisle": True},
         ALL: {"merge_slowdown": True, "outbound_express": True, "return_aisle": True}}

# ---- 몸 사이 거리(fix/yield-stall-2026-12-18의 tools/clean_share_sweep.py에서 옮김) ----
# 몸 사각형(base_footprint 틀, 진행 방향 x): coverage.FOOTPRINT를 감싸는 상자
BODY_X = (-0.076, 0.040)
BODY_HALF_Y = 0.056


def body_corners(x: float, y: float, yaw: float) -> list[tuple[float, float]]:
    c, s = math.cos(yaw), math.sin(yaw)
    return [(x + c * bx - s * by, y + s * bx + c * by)
            for bx, by in ((BODY_X[1], BODY_HALF_Y), (BODY_X[0], BODY_HALF_Y),
                           (BODY_X[0], -BODY_HALF_Y), (BODY_X[1], -BODY_HALF_Y))]


def _seg_point(p, a, b) -> float:
    ax, ay = b[0] - a[0], b[1] - a[1]
    L = ax * ax + ay * ay
    u = 0.0 if L == 0 else max(0.0, min(1.0, ((p[0] - a[0]) * ax + (p[1] - a[1]) * ay) / L))
    return math.dist(p, (a[0] + u * ax, a[1] + u * ay))


def poly_gap(p: list, q: list) -> float:
    """두 볼록 다각형 사이 거리. 겹치면 분리축 위 가장 얕은 겹침의 음수, 맞닿으면 0."""
    least = math.inf
    for poly in (p, q):
        for i in range(len(poly)):
            (x0, y0), (x1, y1) = poly[i], poly[(i + 1) % len(poly)]
            nx, ny = y1 - y0, x0 - x1
            n = math.hypot(nx, ny)
            nx, ny = nx / n, ny / n
            a = [px * nx + py * ny for px, py in p]
            b = [px * nx + py * ny for px, py in q]
            sep = max(min(b) - max(a), min(a) - max(b))
            if sep >= 0:
                break
            least = min(least, -sep)
        else:
            continue
        # 나누는 축이 있다: 꼭짓점과 변 사이 가장 짧은 거리
        return min(min(_seg_point(v, w[i], w[(i + 1) % len(w)]) for i in range(len(w))
                       for v in u) for u, w in ((p, q), (q, p)))
    return -least


def body_gap(a: tuple, b: tuple) -> float:
    """(x, y, yaw) 두 로봇의 몸 사각형 사이 거리(겹치면 음수)."""
    return poly_gap(body_corners(*a), body_corners(*b))


# ---- 접촉 묶음 ----
EPISODE_GAP_S = 1.0


def episodes(times: list[float], gap_s: float = EPISODE_GAP_S) -> int:
    """닿은 걸음의 시각들을 묶음으로 센다. gap_s 넘게 떨어지면 다른 묶음."""
    return sum(1 for i, t in enumerate(times) if i == 0 or t - times[i - 1] > gap_s + 1e-9)


# ---- 서 있음 · 완전히 멈춤 ----
STILL_MPS, STILL_RPS, STOP_S, REARM_M = 0.01, 0.05, 0.5, 0.02


def stands(before: tuple, now: tuple, dt: float) -> bool:
    """한 걸음 사이 참 자세 (x, y, yaw)가 거의 바뀌지 않았다."""
    return (math.dist(before[:2], now[:2]) < STILL_MPS * dt
            and abs(math.remainder(now[2] - before[2], math.tau)) < STILL_RPS * dt)


class Stops:
    """운반 로봇 한 대의 완전히 멈춤: 2 cm 넘게 달린 뒤 0.5 s 넘게 서면 하나. 다시 2 cm 달려야 다음 것을 센다."""

    def __init__(self):
        self.count, self.moved, self.still = 0, 0.0, 0.0

    def step(self, still: bool, dist: float, dt: float, driving: bool) -> None:
        """driving: 어디로 가려는 중이고 도킹 중이 아니다. 아니면 처음부터 다시 센다."""
        if not driving:
            self.moved = self.still = 0.0
        elif not still:
            self.moved, self.still = self.moved + dist, 0.0
        else:
            self.still += dt
            if self.moved >= REARM_M and self.still > STOP_S + 1e-9:
                self.count, self.moved = self.count + 1, 0.0


# ---- 지나간 길 가르기(배치 v7, 참 위치) ----
SHELF_Y = 0.384  # 남쪽 진열대 두 개의 가운데 y
SOUTH_GAP_X = (1.014, 1.264)  # 두 진열대 사이 틈


def outbound_lane(track) -> str:
    """W -> O 한 번: 직원 통로(EXPRESS)에 한 점이라도 있으면 express, 아니면 middle, 둘 다 아니면 other."""
    inside = [y for x, y in track if 0.7 <= x <= 1.5]
    if any(y > 0.80 for y in inside):
        return "express"
    return "middle" if any(0.40 <= y <= 0.76 for y in inside) else "other"


def return_aisles(track) -> list[str]:
    """Q2로 돌아오는 한 번: x 0.75 ~ 0.98에서 지난 통로를 차례로(같은 것은 한 번)."""
    seen = []
    for x, y in track:
        aisle = ("middle" if 0.40 <= y <= 0.76 else "south" if y < 0.37 else "") if 0.75 <= x <= 0.98 else ""
        if aisle and seen[-1:] != [aisle]:
            seen.append(aisle)
    return seen


def through_gap(track) -> bool:
    """두 진열대 사이 틈으로 가운데 · 남쪽 통로를 바꿨다."""
    lo, hi = SOUTH_GAP_X
    return any((a[1] - SHELF_Y) * (b[1] - SHELF_Y) <= 0 and a[1] != b[1] and lo <= a[0] <= hi and lo <= b[0] <= hi
               for a, b in pairwise(track))


class Trips:
    """운반 로봇 한 대의 이동을 도킹한 자리(세계의 docked_at)로 끊는다. W -> O와, O · 충전 칸 -> Q2(8 cm 안)."""

    def __init__(self, start: str, q2: tuple[float, float]):
        self.last, self.q2, self.track, self.back_done = start, q2, [], False
        self.outbound: list[str] = []
        self.back: list[dict] = []

    def step(self, docked: str, xy: tuple[float, float]) -> None:
        if docked:
            if self.track:
                if self.last == "WORK" and docked == "OUTBOUND":
                    self.outbound.append(outbound_lane(self.track))
                if docked == "WORK":
                    self._back(False)
            self.last, self.track, self.back_done = docked, [], False
            return
        self.track.append(xy)
        if math.dist(xy, self.q2) <= 0.08:
            self._back(True)

    def _back(self, at_q2: bool) -> None:
        if self.back_done or self.last == "WORK":
            return
        self.back_done = True
        self.back.append({"from": self.last, "aisles": return_aisles(self.track),
                          "gap": through_gap(self.track), "q2": at_q2})


# ---- 짝 통계 ----
TINY = 1e-9


def mean_se(values: list[float]) -> tuple[float, float]:
    """평균과 표준오차. 하나뿐이면 표준오차는 nan, 없으면 둘 다 nan."""
    if not values:
        return math.nan, math.nan
    return st.mean(values), (st.stdev(values) / math.sqrt(len(values)) if len(values) > 1 else math.nan)


def trend(diffs: list[float]) -> str:
    """짝 차이(켬 - 끔)의 평균이 2 표준오차를 넘게 다르면 줄어듦 · 늘어남, 아니면 같음. 짝이 둘보다 적으면 모름."""
    mean, se = mean_se(diffs)
    if math.isnan(se):
        return "모름"
    if abs(mean) <= 2 * se + TINY:
        return "같음"
    return "줄어듦" if mean < 0 else "늘어남"


# ---- 한 판에서 뽑는 값 ----
def order_mean(r) -> float:
    return st.mean(r["order_s"].values())


def express_share(runs) -> float:
    trips = [lane for r in runs for lane in r["outbound"]]
    return trips.count("express") / len(trips) if trips else math.nan


def judge(cell: str, on: list[dict], off: list[dict]) -> dict:
    """한 칸을 끔과 견준다(on · off는 같은 seed 차례). 칸마다 (통과인가, 적을 글)과 전체 통과.

    1 모든 판에서 주문을 다 냄. 2 로봇끼리 접촉 묶음 합이 끔보다 많지 않음.
    3 분당 주문의 짝 차이 평균이 2 표준오차 안이면 같음(그보다 나쁘면 불합격, 좋으면 괜찮음).
    4 구역 앞 기다림 또는 주문 완료 시간이 2 표준오차 넘게 줄어듦. 2 직원통로는 W -> O 가운데 EXPRESS 비율이 올라감."""
    def diffs(f):
        return [f(a) - f(b) for a, b in zip(on, off, strict=True)]

    out, enough = {}, len(on) > 1
    short = [f"{word}{r['seed']}" for word, runs in (("", on), ("끔 ", off)) for r in runs if r["shipped"] != r["orders"]]
    out["1 주문"] = (bool(on) and not short, f"못 낸 seed {', '.join(short)}" if short else "모두 냄")
    a, b = sum(r["contacts"] for r in on), sum(r["contacts"] for r in off)
    out["2 접촉"] = (a <= b, f"{a} (끔 {b})")
    rate = trend(diffs(lambda r: r["per_min"]))
    out["3 분당 주문"] = (enough and rate != "줄어듦", {"늘어남": "나아짐", "줄어듦": "나빠짐"}.get(rate, rate))
    if cell == EXPRESS:
        p, q = express_share(on), express_share(off)
        out["4 나아짐"] = (p > q, f"직원 통로 {q:.0%} -> {p:.0%}")
    else:
        wait, order = diffs(lambda r: r["zone_wait_s"]), diffs(order_mean)
        told = [f"{name} {trend(d)}({'−' if st.mean(d) < 0 else '+' if st.mean(d) > 0 else '0'})"
                for name, d in (("기다림", wait), ("주문 시간", order)) if d]
        out["4 나아짐"] = ("줄어듦" in (trend(wait), trend(order)), " · ".join(told))
    out["통과"] = enough and all(ok for ok, _ in out.values())
    return out


# ---- 표 ----
def _num(v: float, n: int) -> str:
    return "-" if v is None or math.isnan(v) else f"{v:.{n}f}"


def _cell(on, off, f, n: int, base: bool) -> str:
    """평균, 끔이 아니면 짝 차이 ± 표준오차."""
    text = _num(st.mean(map(f, on)), n)
    if base:
        return text
    mean, se = mean_se([f(a) - f(b) for a, b in zip(on, off, strict=True)])
    return f"{text} ({mean:+.{n}f} ± {_num(se, n)})"


def _table(head: list[str], rows: list[list[str]]) -> list[str]:
    return ["| " + " | ".join(head) + " |", "|" + "---|" * len(head), *("| " + " | ".join(r) + " |" for r in rows)]


def _counts(items) -> str:
    c = Counter(items)
    return " · ".join(f"{k} {v}" for k, v in sorted(c.items())) or "없음"


def report(runs: list[dict], seeds: list[int]) -> str:
    """seeds: 있어야 하는 seed 전부. 한 칸이라도 빠지면 그 칸 판정은 미완이다."""
    by = {(r["cell"], r["seed"]): r for r in runs}
    cells = [c for c in CELLS if any((c, s) in by for s in seeds)]
    judged, noted, lines = [], [], []
    for c in cells:
        base = c == OFF
        pairs = [(by[c, s], by[OFF, s]) for s in seeds if (c, s) in by and (OFF, s) in by]
        if not pairs:
            lines.append(f"- {c}: 짝이 되는 끔 판이 없어 뺐다")
            continue
        on, off = map(list, zip(*pairs, strict=True))
        v = judge(c, on, off)
        whole = len(pairs) == len(seeds)
        marks = ["-"] * 4 if base else [f"{'통과' if ok else '불합격'}: {why}" for ok, why in list(v.values())[:4]]
        verdict = "바탕" if base else "미완" if not whole else "**통과**" if v["통과"] else "**불합격**"
        judged.append([c, f"{len(pairs)}/{len(seeds)}", f"{sum(r['shipped'] for r in on)}/{sum(r['orders'] for r in on)}",
                       str(sum(r["contacts"] for r in on)), _cell(on, off, lambda r: r["per_min"], 3, base),
                       _cell(on, off, lambda r: r["zone_wait_s"], 1, base), _cell(on, off, order_mean, 1, base),
                       f"{sum(r['outbound'].count('express') for r in on)}/{sum(len(r['outbound']) for r in on)}",
                       *marks, verdict])
        back = [b for r in on for b in r["back"]]
        laps = [(a, b) for a, b in pairs if a["lap_s"] is not None and b["lap_s"] is not None]
        lap = _cell([a for a, _ in laps], [b for _, b in laps], lambda r: r["lap_s"], 1, base) if laps else "-"
        if missed := sum(r["lap_s"] is None for r in on):
            lap += f", 못 끝낸 판 {missed}"
        gaps = [r["min_body"] for r in on if r["min_body"] is not None]
        noted.append([c, _cell(on, off, lambda r: r["ended_s"], 1, base), _cell(on, off, lambda r: r["stops"], 2, base),
                      _cell(on, off, lambda r: r["blocked_s"], 1, base),
                      f"{sum(r['guard_stops'] for r in on)} / {sum(r['touch_steps'] for r in on)}",
                      _num(min(gaps, default=math.nan), 3), str(sum(len(r["isolated"]) for r in on)),
                      f"{len(back)}: {_counts('+'.join(b['aisles']) or '안 지남' for b in back)}", str(sum(b["gap"] for b in back)),
                      f"{sum(sum(r['aisle_chosen'].values()) for r in on)} / {sum(sum(r['aisle_changed'].values()) for r in on)}",
                      str(sum(r["slowdowns"] for r in on)), lap, _cell(on, off, lambda r: r["covered"], 3, base),
                      _num(max(r["step_max_s"] for r in on), 3)])
        lines.append(f"- {c}: 위반 {_counts(k for r in on for k, n in r['violations'].items() for _ in range(n))}, "
                     f"W → O {_counts(lane for r in on for lane in r['outbound'])}, "
                     f"고른 통로 {_counts(k for r in on for k, n in r['aisle_chosen'].items() for _ in range(n))}")
    return "\n".join([
        f"seed {seeds[0]} ~ {seeds[-1]}({len(seeds)}개), 홀수 seed 도킹 3 s · 짝수 seed 26 s. 괄호는 같은 seed 짝 차이(켬 − 끔) 평균 ± 표준오차.", "",
        "## 판정", "",
        *_table(["칸", "판", "낸 주문", "접촉 묶음", "분당 주문", "구역 앞 기다림(s)", "주문 완료(s)", "직원 통로 / W→O",
                 "1 주문", "2 접촉", "3 분당 주문", "4 나아짐", "판정"], judged), "",
        "## 기록만", "",
        *_table(["칸", "주문 다 끝난 때(s)", "완전히 멈춤", "가다 막혀 섬(s)", "직전 멈춤 / 겹친 걸음", "최소 몸 거리(m)", "격리",
                 "Q2로 돌아옴(지난 통로)", "틈으로 바꿈", "고름 / 바꿈 사건", "속도 늦춤", "청소 첫 바퀴(s)", "덮은 비율",
                 "가장 긴 한 걸음(s)"], noted), "", *lines])
