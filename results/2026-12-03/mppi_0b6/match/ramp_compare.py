"""RotationShim 회전 조각마다 오름 · 넘김 · 넘긴 뒤 숫자를 낸다. 실물 · 시뮬 bag 공용(0b-6 맞추기, 기준 문서 5.2).
  source /opt/ros/jazzy/setup.bash
  python3 ramp_compare.py --bag <bag 폴더> --ns /pode2 --handoffs <handoff_classify가 낸 csv> --out ramps.csv
      [--summary ramps.json] [--cmd-topic <이름>]
- 넘김 목록은 handoff_classify.py의 csv(t_bag 열)를 그대로 쓴다. 회전 조각은 같은 함수(find_handoffs)로 찾는다.
- 부호 s = 넘김 직전 마지막 회전 명령 w의 부호(넘길 때 도는 쪽). 아래 w는 모두 s를 곱한 값(넘길 때 도는 쪽이 +).
  closed_loop RotationShim은 명령을 odom w ± 0.1 안으로 자르므로, 로봇이 반대쪽으로 돌던 중이면 첫 회전 명령은
  반대 부호로 나간다. 그때 w_odom_start는 음수다.
- rise05_odom: 회전 시작부터 odom w가 처음 0.5 rad/s 이상이 된 때까지(넘김 전에 못 넘으면 빈칸).
- acc_odom: odom w가 0.1에서 0.5로 오르는 동안의 기울기(표본 3개 이상일 때 최소제곱).
- gap_cmd_odom: 그 오름 동안 회전 명령 |w| − 같은 시각 odom w의 가운데 값.
- lag: 회전이 0.8 s 이상일 때, 명령 w와 τ만큼 늦춘 odom w의 상관이 가장 큰 τ(0~0.4 s, 0.01 s 간격).
- coast_angle: 넘긴 뒤 odom w가 0 이하가 될 때까지(최대 1.5 s) 같은 쪽으로 더 돈 각도.
- w_cmd_after: 넘긴 뒤 0.3 s 동안 명령 w의 평균(MPPI가 회전을 얼마나 이어 가는지).
- 시각은 bag 수신 시각이다.
"""
from __future__ import annotations

import argparse
import bisect
import csv
import json
import math
import statistics
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ANALYSIS = HERE.parents[2] / "2026-12-02" / "mppi_pi4_real" / "analysis"
RISE_W = 0.5
FIT_LO, FIT_HI = 0.1, 0.5
LAG_MIN_DUR = 0.8
COAST_MAX = 1.5
AFTER_T = 0.3


def interp(ts, vs, t):
    """정렬된 ts에서 t의 선형 보간(양 끝 밖은 끝 값)."""
    i = bisect.bisect_right(ts, t)
    if i <= 0:
        return vs[0]
    if i >= len(ts):
        return vs[-1]
    a = (t - ts[i - 1]) / (ts[i] - ts[i - 1]) if ts[i] > ts[i - 1] else 0.0
    return vs[i - 1] + a * (vs[i] - vs[i - 1])


def first_reach(ts, vs, t0, t1, level):
    """[t0, t1]에서 vs가 처음 level 이상인 시각 − t0. 없으면 None."""
    i = bisect.bisect_left(ts, t0)
    while i < len(ts) and ts[i] <= t1:
        if vs[i] >= level:
            return ts[i] - t0
        i += 1
    return None


def fit_slope(xs, ys):
    """최소제곱 기울기. 표본이 3개 미만이거나 x가 한 값이면 None."""
    if len(xs) < 3:
        return None
    mx, my = statistics.fmean(xs), statistics.fmean(ys)
    den = sum((x - mx) ** 2 for x in xs)
    return None if den <= 0 else sum((x - mx) * (y - my) for x, y in zip(xs, ys)) / den


def ramp_fit(ts, vs, t0, t1, lo=FIT_LO, hi=FIT_HI):
    """[t0, t1]에서 vs가 처음 lo 이상이 된 때부터 처음 hi 이상이 된 때까지의 기울기. hi에 닿지 못하면 (None, None)."""
    i = bisect.bisect_left(ts, t0)
    xs, ys, reached = [], [], False
    while i < len(ts) and ts[i] <= t1:
        if vs[i] >= lo or xs:
            xs.append(ts[i])
            ys.append(vs[i])
            if vs[i] >= hi:
                reached = True
                break
        i += 1
    if not reached:
        return None, None
    return fit_slope(xs, ys), (xs[0], xs[-1])


def best_lag(ct, cw, ot, ow, t0, t1, step=0.01, max_lag=0.4):
    """명령 w(t)와 odom w(t + τ)의 상관이 가장 큰 τ. 표본이 모자라거나 한쪽이 상수면 None.
    명령은 [t0, t1), odom은 t1까지만 쓴다(τ가 클수록 표본이 준다. 20개 미만이면 그 τ는 보지 않는다)."""
    n = int(round((t1 - t0) / step))
    best, best_r = None, -2.0
    for k in range(int(max_lag / step) + 1):
        grid = [t0 + j * step for j in range(max(n - k, 0))]
        if len(grid) < 20:
            break
        c = [step_hold(ct, cw, t) for t in grid]
        o = [interp(ot, ow, t + k * step) for t in grid]
        r = corr(c, o)
        if r is not None and r > best_r:
            best, best_r = k * step, r
    return best


def step_hold(ts, vs, t):
    """t 직전 값(명령은 다음 명령까지 그대로 간다). 첫 값 전이면 0."""
    i = bisect.bisect_right(ts, t) - 1
    return 0.0 if i < 0 else vs[i]


def corr(a, b):
    ma, mb = statistics.fmean(a), statistics.fmean(b)
    va, vb = sum((x - ma) ** 2 for x in a), sum((y - mb) ** 2 for y in b)
    if va <= 1e-12 or vb <= 1e-12:
        return None
    return sum((x - ma) * (y - mb) for x, y in zip(a, b)) / math.sqrt(va * vb)


def unwrap(yaws):
    out, off = [], 0.0
    for i, y in enumerate(yaws):
        if i and y - yaws[i - 1] > math.pi:
            off -= 2 * math.pi
        elif i and y - yaws[i - 1] < -math.pi:
            off += 2 * math.pi
        out.append(y + off)
    return out


def periods(ts, gap_max=1.0):
    """이웃 간격의 가운데 값과 p95. gap_max 이상 벌어진 곳(주행 사이)은 뺀다."""
    d = sorted(b - a for a, b in zip(ts, ts[1:]) if b - a < gap_max)
    if not d:
        return None, None
    return d[len(d) // 2], d[min(len(d) - 1, int(0.95 * len(d)))]


def rotation_row(h, cmd, ct, cw, ot, ow, oyaw):
    """넘김 하나(find_handoffs의 dict)의 숫자."""
    t0, th = h["t_rot0"], h["t_h"]
    s = 1.0 if cmd[h["i_rot_last"]][2] > 0 else -1.0
    sow = [s * w for w in ow]
    scw = [s * w for w in cw]
    acc, span = ramp_fit(ot, sow, t0, th)
    gaps = []
    if span:
        for q in range(h["i_rot0"], h["i_h"]):
            t, v, w = cmd[q]
            if v == 0.0 and w != 0.0 and span[0] <= t <= span[1]:
                gaps.append(s * w - interp(ot, sow, t))
    # 지연은 회전 조각의 명령만으로 잰다(앞뒤 주행 명령의 변화가 상관을 좌우하지 않게)
    lag = best_lag(ct, scw, ot, sow, t0, th) if th - t0 >= LAG_MIN_DUR else None
    i = bisect.bisect_left(ot, th)
    t_stop = None
    while i < len(ot) and ot[i] <= th + COAST_MAX:
        if sow[i] <= 0.0:
            t_stop = ot[i]
            break
        i += 1
    t_end = t_stop if t_stop is not None else th + COAST_MAX
    # 넘긴 뒤 AFTER_T 동안의 명령 w: 명령이 유지된 시간으로 가중한 평균
    held, q = 0.0, h["i_h"]
    while q < len(cmd) and cmd[q][0] < th + AFTER_T:
        nxt = cmd[q + 1][0] if q + 1 < len(cmd) else th + AFTER_T
        held += scw[q] * (min(nxt, th + AFTER_T) - max(cmd[q][0], th))
        q += 1
    after = held / AFTER_T if q > h["i_h"] else None
    return {
        "t_bag": th, "dur": th - t0, "w_odom_start": interp(ot, sow, t0), "w_odom_h": interp(ot, sow, th),
        "rise05_odom": first_reach(ot, sow, t0, th, RISE_W), "rise05_cmd": first_reach(ct, scw, t0, th, RISE_W),
        "acc_odom": acc, "gap_cmd_odom": statistics.median(gaps) if gaps else None, "lag": lag,
        "turn_rot": s * (interp(ot, oyaw, th) - interp(ot, oyaw, t0)),
        "coast_t": None if t_stop is None else t_stop - th,
        "coast_angle": s * (interp(ot, oyaw, t_end) - interp(ot, oyaw, th)),
        "w_cmd_after": after,
    }


def quart(v):
    v = sorted(x for x in v if x is not None)
    if not v:
        return None
    g = lambda p: v[min(len(v) - 1, int(p * (len(v) - 1) + 0.5))]  # noqa: E731
    return {"n": len(v), "p25": g(0.25), "p50": g(0.5), "p75": g(0.75), "mean": statistics.fmean(v)}


def analyze(bag_path: Path, ns: str, cmd_topic: str, handoff_csv: Path):
    sys.path.insert(0, str(ANALYSIS))
    from bagio import read_path, yaw_of
    from handoff_classify import find_handoffs

    odom_topic, kept_topic, plan_topic = f"{ns}/odom", f"{ns}/plan_kept", f"{ns}/plan"
    bag = read_path(bag_path, {cmd_topic, odom_topic, kept_topic, plan_topic})
    cmd = []
    for t, m in bag[cmd_topic]:
        tw = m.twist if hasattr(m, "twist") else m
        cmd.append((t, tw.linear.x, tw.angular.z))
    ct, cw = [c[0] for c in cmd], [c[2] for c in cmd]
    ot = [t for t, _ in bag[odom_topic]]
    ow = [m.twist.twist.angular.z for _, m in bag[odom_topic]]
    oyaw = unwrap([yaw_of(m.pose.pose.orientation) for _, m in bag[odom_topic]])
    with open(handoff_csv, encoding="utf-8") as fh:
        want = [(float(r["t_bag"]), r["class"]) for r in csv.DictReader(fh)]
    hs = find_handoffs(cmd)
    ht = [h["t_h"] for h in hs]
    rows = []
    for t, cls in want:
        k = min(range(len(ht)), key=lambda i: abs(ht[i] - t)) if ht else None
        if k is None or abs(ht[k] - t) > 2e-3:
            raise SystemExit(f"오류: 넘김 {t}을 bag에서 찾지 못했다")
        rows.append({"class": cls, **rotation_row(hs[k], cmd, ct, cw, ot, ow, oyaw)})
    lo, hi = (min(t for t, _ in want), max(t for t, _ in want)) if want else (0.0, 0.0)
    inside = lambda ts: [t for t in ts if lo - 5.0 <= t <= hi + 5.0]  # noqa: E731
    summ = {"n": len(rows),
            "odom_period_p50_p95": periods(inside(ot)), "cmd_period_p50_p95": periods(inside(ct)),
            "plan_kept_period_p50_p95": periods(inside([t for t, _ in bag[kept_topic]]), 5.0),
            "plan_period_p50_p95": periods(inside([t for t, _ in bag[plan_topic]]), 5.0)}
    for key in ("dur", "w_odom_start", "w_odom_h", "rise05_odom", "rise05_cmd", "acc_odom", "gap_cmd_odom", "lag",
                "turn_rot", "coast_t", "coast_angle", "w_cmd_after"):
        summ[key] = quart([r[key] for r in rows])
    summ["start_opposite_n"] = sum(r["w_odom_start"] < -0.1 for r in rows)
    long = [r for r in rows if r["dur"] >= LAG_MIN_DUR]
    summ["long_n"] = len(long)
    summ["long_reached_05"] = sum(r["rise05_odom"] is not None for r in long)
    return rows, summ


def fmt(v):
    return "" if v is None else (f"{v:.4f}" if isinstance(v, float) else str(v))


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--bag", required=True, type=Path)
    ap.add_argument("--ns", required=True)
    ap.add_argument("--handoffs", required=True, type=Path)
    ap.add_argument("--out", required=True)
    ap.add_argument("--summary")
    ap.add_argument("--cmd-topic")
    a = ap.parse_args(argv)
    ns = a.ns.rstrip("/")
    rows, summ = analyze(a.bag, ns, a.cmd_topic or f"{ns}/cmd_vel", a.handoffs)
    with open(a.out, "w", newline="", encoding="utf-8") as fh:
        cols = list(rows[0]) if rows else ["t_bag"]
        w = csv.writer(fh)
        w.writerow(cols)
        for r in rows:
            w.writerow([fmt(r[k]) for k in cols])
    if a.summary:
        Path(a.summary).write_text(json.dumps(summ, ensure_ascii=False, indent=1), encoding="utf-8")
    json.dump(summ, sys.stdout, ensure_ascii=False, indent=1)
    return 0


if __name__ == "__main__":
    sys.exit(main())
