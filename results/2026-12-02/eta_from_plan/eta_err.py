"""남은 거리 예측 오차 표의 공통 부분: 자세 자취의 달린 거리, 오차 묶음, md 표."""
from __future__ import annotations

import bisect
import math
import re

SEG_DONE = re.compile(r"^(\S+) seq (\d+) \((\w+)\) to (\S+)")


class Track:
    """(시각, x, y) 자취. 두 시각 사이에 달린 길이(꺾은선 길이)를 잰다."""

    def __init__(self, points):
        points = sorted(points)
        self.t = [p[0] for p in points]
        self.xy = [(p[1], p[2]) for p in points]
        self.s = [0.0]
        for a, b in zip(self.xy, self.xy[1:]):
            self.s.append(self.s[-1] + math.dist(a, b))

    def _at(self, t):
        i = bisect.bisect_right(self.t, t)
        if i <= 0:
            return self.s[0] if self.s else 0.0
        if i >= len(self.t):
            return self.s[-1]
        t0, t1 = self.t[i - 1], self.t[i]
        k = 0.0 if t1 == t0 else (t - t0) / (t1 - t0)
        return self.s[i - 1] + k * (self.s[i] - self.s[i - 1])

    def driven(self, t0, t1):
        return self._at(t1) - self._at(t0)

    def covers(self, t0, t1):
        return bool(self.t) and self.t[0] <= t0 and self.t[-1] >= t1

    def pose(self, t):
        i = min(max(bisect.bisect_left(self.t, t), 0), len(self.t) - 1)
        return self.xy[i]


def stats(errors):
    if not errors:
        return None
    a = sorted(abs(e) for e in errors)
    return {"n": len(errors), "bias": sum(errors) / len(errors), "mae": sum(a) / len(a),
            "p90": a[min(len(a) - 1, math.ceil(0.9 * len(a)) - 1)], "max": a[-1]}


def table(samples, groups, predictors, truth_key="driven_m"):
    """groups: [(이름, 고르는 함수)]. predictors: [(이름, 키)]. 같은 표본에서 예측마다 오차를 묶는다."""
    rows = []
    for gname, pick in groups:
        chosen = [s for s in samples if pick(s)]
        legs = len({(s["run"], s["robot"], s["order_id"], s["seq"]) for s in chosen})
        for pname, key in predictors:
            vals = [s[key] - s[truth_key] for s in chosen if s.get(key) is not None]
            st = stats(vals)
            if st:
                rows.append({"group": gname, "legs": legs, "predictor": pname, **st})
    return rows


def first_of_leg(samples):
    seen, out = set(), []
    for s in sorted(samples, key=lambda s: s["t"]):
        k = (s["run"], s["robot"], s["order_id"], s["seq"])
        if k not in seen:
            seen.add(k)
            out.append(s)
    return out


def markdown(rows, unit="m"):
    lines = [f"| 묶음 | 조각 수 | 예측 | 표본 수 | 평균 오차 {unit} | 평균 절대 오차 {unit} "
             f"| 90% 절대 오차 {unit} | 최대 절대 오차 {unit} |", "|---|---|---|---|---|---|---|---|"]
    for r in rows:
        lines.append(f"| {r['group']} | {r['legs']} | {r['predictor']} | {r['n']} | {r['bias']:+.3f} "
                     f"| {r['mae']:.3f} | {r['p90']:.3f} | {r['max']:.3f} |")
    return "\n".join(lines)
