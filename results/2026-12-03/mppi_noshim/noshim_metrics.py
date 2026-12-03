"""RotationShim 없는 칸의 구간 지표(docs/mppi_noshim_criteria_2026-12-03.md 3절). ROS 없이 구간 기록(legs/*.json)만 읽는다.
- 회전 조각: 참값 yaw를 풀어 이웃 표본 사이 각속도 |ω| ≥ W_ROT이고 부호가 같은 표본 사이를 잇는다.
  같은 부호의 이웃 조각 사이가 GAP_S 이하면 하나로 잇는다(사이에 반대 부호 조각이 있으면 잇지 않는다).
- 90° 넘는 회전: 회전량 ≥ π/2인 조각. 길이 합, 수.
- 회전 끝 지나침: 조각 끝 t_e에 목표 방향(goal END_M 안이면 goal yaw, 아니면 앞 AHEAD_M 경로 방향)을 정하고,
  조각 끝 yaw에 가장 가까운 같은 각으로 풀어 [조각 시작, t_e + AFTER_S]에서 회전 방향으로 넘어간 최대 각(°, 음수면 0).
- 앞 AHEAD_M 경로 방향: 로봇에서 가장 가까운 경로 점 i부터 경로를 따라 AHEAD_M 이상 간 첫 점 j까지의 방향.
- 경로 대비 방향 어긋남: 가운데 토막(출발 자리에서 DEP_M 벗어난 뒤 ~ goal END_M 안에 들기 전) 표본마다
  e = wrap(yaw − 앞 경로 방향). |e| 평균 · p95, |e| > ERR_TH 시간, ±ERR_TH 사이 부호 바뀜 수.
"""
from __future__ import annotations

import bisect
import math

W_ROT = 0.2
GAP_S = 0.2
BIG_RAD = math.pi / 2
AHEAD_M = 0.10
END_M = 0.10
DEP_M = 0.03
AFTER_S = 0.5
ERR_TH = 0.25
OVER_DEG = 5.0


def wrap(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


def unwrap(yaws):
    out = []
    for y in yaws:
        out.append(y if not out else out[-1] + wrap(y - out[-1]))
    return out


def turn_segments(truth):
    """[{"i0", "i1", "t0", "t1", "dyaw", "sign"}]. truth = [[t, x, y, yaw], ...] 시각 오름차순."""
    if len(truth) < 2:
        return []
    t = [p[0] for p in truth]
    u = unwrap([p[3] for p in truth])
    runs = []  # [부호, 시작 표본, 끝 표본]
    for k in range(len(truth) - 1):
        dt = t[k + 1] - t[k]
        if dt <= 0:
            continue
        w = (u[k + 1] - u[k]) / dt
        s = 1 if w >= W_ROT else (-1 if w <= -W_ROT else 0)
        if s == 0:
            continue
        if runs and runs[-1][0] == s and runs[-1][2] == k:
            runs[-1][2] = k + 1
        else:
            runs.append([s, k, k + 1])
    merged = []
    for r in runs:
        if merged and merged[-1][0] == r[0] and t[r[1]] - t[merged[-1][2]] <= GAP_S:
            merged[-1][2] = r[2]
        else:
            merged.append(list(r))
    return [{"i0": a, "i1": b, "t0": t[a], "t1": t[b], "dyaw": u[b] - u[a], "sign": s} for s, a, b in merged]


def path_dir_ahead(path, x, y, ahead=AHEAD_M):
    """앞 ahead m 경로 방향(rad). 가장 가까운 점이 마지막 점이거나 경로가 두 점보다 적으면 None."""
    if len(path) < 2:
        return None
    i = min(range(len(path)), key=lambda k: (path[k][0] - x) ** 2 + (path[k][1] - y) ** 2)
    if i == len(path) - 1:
        return None
    s, j = 0.0, i
    while j < len(path) - 1 and s < ahead:
        s += math.dist(path[j], path[j + 1])
        j += 1
    dx, dy = path[j][0] - path[i][0], path[j][1] - path[i][1]
    if dx == 0 and dy == 0:
        return None
    return math.atan2(dy, dx)


class Paths:
    """시각별 최신 경로: 그때까지 받은 plan_kept, 아직 없으면 그때까지 받은 plan."""

    def __init__(self, rec):
        self.src = []
        for key in ("kept", "plans"):
            rows = sorted(rec.get(key) or [], key=lambda r: r[0])
            self.src.append(([r[0] for r in rows], [r[1] for r in rows]))

    def at(self, t):
        for ts, ps in self.src:
            k = bisect.bisect_right(ts, t) - 1
            if k >= 0:
                return ps[k]
        return None


def quant(v, p):
    s = sorted(v)
    return s[min(len(s) - 1, int(p * len(s)))] if s else None


def turn_overshoots(truth, segs, paths, goal):
    """90° 넘는 조각마다 지나침(°). 목표 방향을 모르면 None."""
    u = unwrap([p[3] for p in truth])
    t = [p[0] for p in truth]
    gx, gy, gyaw = goal
    out = []
    for g in segs:
        if abs(g["dyaw"]) < BIG_RAD:
            continue
        _, x, y, _ = truth[g["i1"]]
        if math.hypot(x - gx, y - gy) <= END_M:
            target = gyaw
        else:
            path = paths.at(g["t1"])
            target = None if path is None else path_dir_ahead(path, x, y)
        if target is None:
            out.append(None)
            continue
        tu = u[g["i1"]] - wrap(u[g["i1"]] - target)
        hi = g["t1"] + AFTER_S
        worst = max(g["sign"] * (u[k] - tu) for k in range(g["i0"], len(t)) if t[k] <= hi)
        out.append(math.degrees(max(0.0, worst)))
    return out


def heading_errors(truth, paths, goal_xy):
    """가운데 토막의 [(t, e, dt)]. dt는 다음 표본까지(마지막은 0)."""
    if not truth:
        return []
    sx, sy = truth[0][1:3]
    n = len(truth)
    i_dep = next((i for i in range(n) if math.hypot(truth[i][1] - sx, truth[i][2] - sy) >= DEP_M), n)
    i_end = next((i for i in range(i_dep, n)
                  if math.hypot(truth[i][1] - goal_xy[0], truth[i][2] - goal_xy[1]) <= END_M), n)
    out = []
    for i in range(i_dep, i_end):
        t, x, y, yaw = truth[i]
        path = paths.at(t)
        d = None if path is None else path_dir_ahead(path, x, y)
        if d is None:
            continue
        dt = truth[i + 1][0] - t if i + 1 < n else 0.0
        out.append((t, wrap(yaw - d), dt))
    return out


def sign_flips(errs, th=ERR_TH):
    state, flips = 0, 0
    for e in errs:
        s = 1 if e > th else (-1 if e < -th else 0)
        if s and state and s != state:
            flips += 1
        if s:
            state = s
    return flips


def leg_noshim(rec):
    """구간 하나의 3절 지표."""
    t0, t1 = rec["t_start"], rec["t_end"]
    truth = sorted((p for p in rec["truth"] if t0 <= p[0] <= t1), key=lambda p: p[0])
    g = rec["goal"]
    goal = (g["x"], g["y"], math.radians(g["yaw_deg"]))
    paths = Paths(rec)
    segs = turn_segments(truth)
    big = [s for s in segs if abs(s["dyaw"]) >= BIG_RAD]
    over = turn_overshoots(truth, segs, paths, goal)
    he = heading_errors(truth, paths, goal[:2])
    ab = [abs(e) for _, e, _ in he]
    comp = [c[2] for c in rec.get("compute", []) if c[1] == rec["controller"] and t0 <= c[0] <= t1]
    return {
        "big_turn_s": sum(s["t1"] - s["t0"] for s in big), "big_turn_n": len(big),
        "overshoot_deg": [o for o in over if o is not None], "overshoot_unknown": sum(o is None for o in over),
        "err_n": len(he), "err_abs_mean": sum(ab) / len(ab) if ab else None, "err_abs_p95": quant(ab, 0.95),
        "err_over_s": sum(dt for _, e, dt in he if abs(e) > ERR_TH), "err_flips": sign_flips([e for _, e, _ in he]),
        "compute_ms": comp,
    }
