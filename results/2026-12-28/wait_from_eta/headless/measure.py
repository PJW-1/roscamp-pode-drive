"""run.py가 쓰는 순수 계산: 몸 사이 거리, 접촉 묶음, 서 있음 · 멈춤, 길(통로) 가르기, 짝 통계, 판정, 표. ROS도 관제도 쓰지 않는다."""
from __future__ import annotations

import math
import statistics as st
from itertools import pairwise

BASE, PACE, EXPRESS, AISLE, ALL = "세 스위치 끔", "1 속도", "2 직원통로", "3 통로 고르기", "셋 다 켬"
# 바탕 칸 다섯. 칸마다 wait_from_eta를 끄고 켜서 견준다
CELLS = {BASE: {}, PACE: {"merge_slowdown": True}, EXPRESS: {"outbound_express": True}, AISLE: {"return_aisle": True},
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


def express(runs) -> tuple[int, int]:
    trips = [lane for r in runs for lane in r["outbound"]]
    return trips.count("express"), len(trips)


# ---- 판정: 같은 seed의 켬 · 끔 짝 ----
def judge(on: list[dict], off: list[dict]) -> dict:
    """기준마다 (지켰나, 적을 글)과 전체 "합격".

    접촉 묶음 합, 격리 합이 끔보다 많지 않다. 낸 주문이 끔보다 적지 않다. 분당 주문의 짝 차이 평균이 2 표준오차를
    넘게 줄지 않는다(안이면 같음)."""
    def total(f):
        return sum(map(f, on)), sum(map(f, off))

    out = {}
    for name, f, worse in (("접촉", lambda r: r["contacts"], 1), ("격리", lambda r: len(r["isolated"]), 1),
                           ("낸 주문", lambda r: r["shipped"], -1)):
        a, b = total(f)
        out[name] = ((a - b) * worse <= 0, f"{b} → {a}")
    diffs = [a["per_min"] - b["per_min"] for a, b in zip(on, off, strict=True)]
    way = trend(diffs)
    out["분당 주문"] = (way in ("같음", "늘어남"), way)
    out["합격"] = len(on) > 1 and all(ok for ok, _ in out.values())
    return out


def by_seed(pairs: list[tuple[dict, dict]], f) -> list[float]:
    """seed마다 칸들의 짝 차이를 먼저 평균한다(같은 seed의 칸들은 서로 닮아 따로 세면 표준오차가 작아진다)."""
    seeds: dict[int, list[float]] = {}
    for on, off in pairs:
        seeds.setdefault(on["seed"], []).append(f(on) - f(off))
    return [st.mean(v) for _, v in sorted(seeds.items())]


# ---- 예상한 기다림과 실제 기다림 ----
def misses(samples: list[dict], key: str) -> tuple[float, float, float]:
    """(예상 - 실제의 평균, 어긋남 크기의 평균, 어긋남 크기의 가운데 값)."""
    gaps = [s[key] - s["real"] for s in samples]
    if not gaps:
        return math.nan, math.nan, math.nan
    return st.mean(gaps), st.mean(map(abs, gaps)), st.median(map(abs, gaps))


# ---- 표 ----
def _num(v: float, n: int) -> str:
    return "-" if v is None or math.isnan(v) else f"{v:.{n}f}"


def _pair(on, off, f, n: int) -> str:
    if not on:
        return "-"
    mean, se = mean_se([f(a) - f(b) for a, b in zip(on, off, strict=True)])
    return f"{_num(st.mean(map(f, off)), n)} → {_num(st.mean(map(f, on)), n)} ({mean:+.{n}f} ± {_num(se, n)})"


def _table(head: list[str], rows: list[list[str]]) -> list[str]:
    return ["| " + " | ".join(head) + " |", "|" + "---|" * len(head), *("| " + " | ".join(r) + " |" for r in rows)]


def _share(runs) -> str:
    a, b = express(runs)
    return f"{a}/{b}"


KINDS = {"dock": "도크", "lane": "직원통로 같은 방향", "full": "정원이 찬 구역"}


def _wait_rows(name: str, runs: list[dict]) -> list[list[str]]:
    rows, every = [], [s for r in runs for s in r["waits"]]
    for kind, word in (*KINDS.items(), ("", "모두")):
        got = [s for s in every if s["kinds"] and (not kind or kind in s["kinds"])]
        if not got:
            continue
        cols = [f"{_num(a, 1)} / {_num(b, 1)} / {_num(c, 1)}" for a, b, c in (misses(got, k) for k in ("added", "fixed", "eta"))]
        rows.append([name, word, str(len(got)), _num(st.mean(s["real"] for s in got), 1), *cols, str(sum(s["blind"] for s in got))])
    return rows


def report(runs: list[dict], seeds: list[int]) -> str:
    """seeds: 있어야 하는 seed 전부. 한 짝이라도 빠지면 판정은 미완이다."""
    by = {(r["cell"], r["on"], r["seed"]): r for r in runs}
    judged, noted, pairs, passed, whole = [], [], [], True, True
    for c in CELLS:
        got = [(by[c, True, s], by[c, False, s]) for s in seeds if (c, True, s) in by and (c, False, s) in by]
        if not got:
            whole = False
            continue
        on, off = map(list, zip(*got, strict=True))
        v = judge(on, off)
        full = len(got) == len(seeds)
        whole, passed, pairs = whole and full, passed and v["합격"], pairs + got
        marks = [f"{'지킴' if v[k][0] else '**어김**'}: {v[k][1]}" for k in ("접촉", "격리", "낸 주문", "분당 주문")]
        judged.append([c, f"{len(got)}/{len(seeds)}", *marks, _pair(on, off, lambda r: r["per_min"], 3),
                       "미완" if not full else "**합격**" if v["합격"] else "**불합격**"])
        noted.append([c, f"{_share(off)} → {_share(on)}", _pair(on, off, order_mean, 1), _pair(on, off, lambda r: r["zone_wait_s"], 1),
                      _pair(on, off, lambda r: r["ended_s"], 1), f"{sum(a['sha'] == b['sha'] for a, b in got)}/{len(got)}",
                      f"{sum(r['horizon'] for r in off)} → {sum(r['horizon'] for r in on)}", str(sum(r["kept"] for r in on)),
                      f"{sum(r['standby_left'] for r in off)} → {sum(r['standby_left'] for r in on)}",
                      f"{_num(min(r['min_body'] for r in off), 3)} → {_num(min(r['min_body'] for r in on), 3)}",
                      _pair([a for a, b in got if a["lap_s"] and b["lap_s"]], [b for a, b in got if a["lap_s"] and b["lap_s"]],
                            lambda r: r["lap_s"], 1), _num(max(r["step_max_s"] for r in on), 3)])
    if pairs:
        rate, order = by_seed(pairs, lambda r: r["per_min"]), by_seed(pairs, order_mean)
        (a, b), (c, d) = mean_se(rate), mean_se(order)
        told = (f"다섯 칸을 모으면(seed마다 평균, {len(rate)}개) 분당 주문 {a:+.4f} ± {_num(b, 4)}({trend(rate)}), "
                f"주문 한 건 시간 {c:+.2f} ± {_num(d, 2)} s({trend(order)})다.")
    else:
        told = "짝이 없다."
    verdict = "미완" if not whole else "**합격**" if passed else "**불합격**"
    waits = [row for on, word in ((False, "끔"), (True, "켬")) for row in _wait_rows(word, [r for r in runs if r["on"] is on and r["seed"] in seeds])]
    return "\n".join([
        f"seed {seeds[0]} ~ {seeds[-1]}({len(seeds)}개), 홀수 seed 도킹 3 s · 짝수 seed 26 s. 값은 끔 → 켬, 괄호는 같은 seed 짝 차이 평균 ± 표준오차.", "",
        f"## 판정: {verdict}", "",
        *_table(["바탕 칸", "짝", "접촉 묶음", "격리", "낸 주문", "분당 주문 기준", "분당 주문", "판정"], judged), "", told, "",
        "## 기록만", "",
        *_table(["바탕 칸", "직원통로 / W→O", "주문 한 건(s)", "구역 앞 기다림(s)", "주문 다 끝난 때(s)", "명령이 똑같은 짝", "가던 길 바꿈", "바꾸지 않고 지킴",
                 "주차 가다 돌림", "최소 몸 거리(m)", "청소 첫 바퀴(s)", "가장 긴 한 걸음(s)"], noted), "",
        "## 예상한 기다림과 실제 기다림", "",
        "떠나는 길에 남이 쥔 자리가 있던 것만. 어긋남은 예상 − 실제의 평균 / 크기의 평균 / 크기의 가운데 값(s)이다. 한 길이 여러 줄에 셀 수 있다.", "",
        *_table(["판", "기다린 자리", "길", "실제(s)", "고정값(길 값에 더한 그대로)", "고정값(도킹한 로봇의 300 s 뺌)", "예측값", "예측 못 해 고정값을 쓴 길"], waits)])
