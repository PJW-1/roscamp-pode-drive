#!/usr/bin/env python3
"""bag 하나에서 움직임마다 바퀴 · 라이다 · 자이로가 잰 회전과 거리를 견준다(합격 여부는 정하지 않는다).

    judge_step_a.py <bag 폴더> <로봇 이름> [--start X,Y,도] [--expect left,right,straight] [--cpu cpu.csv]

라이다 값은 tools/real_pode/loc_score의 정답 도구가 낸다. 비율은 모두 라이다에 대한 것이다.
--start는 bag에 AMCL tf가 없을 때 로봇을 놓은 자리다. --expect에 적은 움직임이 없으면 "재지 못함"으로 적는다.
끝: 0 모두 잼, 1 하나라도 재지 못함, 2 쓰는 법 틀림.
"""
from __future__ import annotations

import argparse
import csv
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[4] / "tools/real_pode/loc_score"))
import bagdata as bd  # noqa: E402
import events as ev  # noqa: E402
import imu_check as ic  # noqa: E402
import numpy as np  # noqa: E402
import truth as tr  # noqa: E402

V_ON, LINE_MIN = 0.02, 0.30     # m/s, m: 이보다 빠르고 긴 것을 직진으로 센다
EDGE = 0.35                     # 움직임 앞뒤로 이 시간(s) 안에 믿는 스캔이 있어야 한다
GOOD_MIN = 0.5                  # 움직임 동안 믿는 스캔이 이 비율은 되어야 한다
GYRO_GAP = 0.3                  # 자이로 빈틈이 이보다 길면(s) 자이로는 재지 못한 것이다
NO = "재지 못함"
NAME = {"left": "왼쪽 회전", "right": "오른쪽 회전", "straight": "직진"}


def lines(d):
    """직진 구간 [(시작, 끝)]. 바퀴 기록으로 찾는다."""
    t, v, w = d.odom[:, 0], d.odom[:, 4], d.odom[:, 5]
    out = []
    for k in np.flatnonzero((v > V_ON) & (np.abs(w) < ev.W_MIN)):
        if out and t[k] - t[out[-1][1]] <= ev.JOIN and np.abs(w[out[-1][1]:k]).max() < ev.W_MIN:
            out[-1][1] = k
        else:
            out.append([k, k])
    far = [(t[a], t[b]) for a, b in out if math.hypot(*(d.odom[b, 1:3] - d.odom[a, 1:3])) >= LINE_MIN]
    return [(a, b) for a, b in far if a - ev.BEFORE >= t[0] and b + ev.AFTER <= t[-1]]


def moves(d):
    """[(종류, 시작, 끝)] 시각 순서."""
    turn = [("left" if e[2] > 0 else "right", e[0], e[1]) for e in ev.corners(d, d.odom[0, 0], d.odom[-1, 0])]
    return sorted(turn + [("straight", a, b) for a, b in lines(d)], key=lambda m: m[1])


def fit_range(d, field, T):
    """지도에 가장 잘 맞는 라이다 거리 보정(배율, 더함). 원래 거리 = 배율 × 실제 + 더함."""
    raw, good = d.ranges, np.flatnonzero(T[:, 6] > 0)
    if len(good) < 10:
        return 1.0, 0.0
    pick = good[np.linspace(0, len(good) - 1, 40).astype(int)]
    scan = np.searchsorted(d.scan_t[:, 0], T[pick, 0])
    best = (math.inf, 1.0, 0.0)
    for a in np.arange(0.96, 1.0401, 0.01):
        for b in np.arange(-0.02, 0.0201, 0.005):
            d.ranges = (raw - b) / a
            cost = np.mean([tr.fit(field, tr.points(d, k), T[i:i + 1, 1:4], cuts=(0.06, 0.03))[2]
                            for i, k in zip(pick, scan)])
            best = min(best, (cost, a, b))
    d.ranges = raw
    return round(best[1], 3), round(best[2], 4)


def truth(d, ns, start, fix=None):
    """(정답, 보정, 어디서 온 보정, 보정 전 정답)."""
    if not len(d.m2o):
        if start is None:
            raise ValueError("bag에 AMCL tf가 없다. --start로 놓은 자리를 준다")
        d.m2o = np.array([[0.0, *bd.compose(start, bd.inverse(d.odom[0, 1:4])), 0.0]])
    field, raw, first = tr.Field(), d.ranges, None
    if fix:
        how = "명령에서 준 값"
    elif ns in tr.RANGE_FIX:
        fix, how = tr.RANGE_FIX[ns], "truth.py 표"
    else:
        first = tr.run(d, field)
        if not len(first):
            raise ValueError("지도에 맞출 스캔이 없다")
        fix, how = fit_range(d, field, first), "이 bag에서 맞춘 값"
    d.ranges = (raw - fix[1]) / fix[0]
    T = tr.run(d, field)
    d.ranges = raw
    if not len(T):
        raise ValueError("지도에 맞출 스캔이 없다")
    return T, fix, how, first


def measure(d, T, kind, a, b):
    """움직임 하나: {바퀴 · 라이다 · 자이로 값, 믿는 스캔 비율}. 못 잰 것은 None."""
    e = [(a, b, 0.0)]
    t0, t1 = a - ev.BEFORE, b + ev.AFTER
    ot, oy = d.odom[:, 0], np.unwrap(d.odom[:, 3])
    inside = (T[:, 0] >= t0) & (T[:, 0] <= t1)
    good = T[T[:, 6] > 0]
    out = dict(kind=kind, t0=a, secs=b - a, share=float(T[inside, 6].mean()) if inside.any() else 0.0,
               wheel_turn=float(ev.turned(ot, oy, e)[0]), lidar_turn=None, gyro_turn=None, lidar_dist=None)
    chord = lambda t, p: float(math.hypot(*np.diff([np.interp((t0, t1), t, p[:, i]) for i in (0, 1)])[:, 0]))  # noqa: E731
    out["wheel_dist"] = chord(ot, d.odom[:, 1:3])
    if len(good) and out["share"] >= GOOD_MIN and all(np.abs(good[:, 0] - t).min() <= EDGE for t in (t0, t1)) \
            and good[0, 0] <= t0 and good[-1, 0] >= t1:
        # 바퀴와의 차이만 풀어서 이으면 중간 스캔이 빠져도 한 바퀴를 놓치지 않는다
        slip = np.unwrap(bd.wrap(good[:, 3] - np.interp(good[:, 0], ot, oy)))
        out["lidar_turn"] = out["wheel_turn"] + float(ev.turned(good[:, 0], slip, e)[0])
        out["lidar_dist"] = chord(good[:, 0], good[:, 1:3])
    if len(d.imu) > 10:
        I = d.imu[~ic.spikes(d.imu)]  # noqa: E741
        near = I[(I[:, 0] >= t0 - GYRO_GAP) & (I[:, 0] <= t1 + GYRO_GAP), 0]
        if len(near) and near[0] <= t0 and near[-1] >= t1 and np.diff(near).max() <= GYRO_GAP:
            out["gyro_turn"] = float(ev.turned(I[:, 0], ic.integrate(I[:, 0], I[:, 3]), e)[0])
    return out


def table(rows, start_t):
    """움직임 표(markdown 줄 목록)와 못 잰 것이 있는지."""
    def num(v, f):
        return NO if v is None else format(v, f)

    def ratio(v, base):
        return NO if v is None or not base else f"{v / base:.4f}"
    out = ["| 움직임 | 시작 s | 걸린 s | 바퀴 | 라이다 | 바퀴 - 라이다 | 바퀴 / 라이다 | 자이로 | 자이로 / 라이다 | 믿는 스캔 |",
           "|---|---|---|---|---|---|---|---|---|---|"]
    for r in rows:
        if "t0" not in r:
            out.append(f"| {NAME[r['kind']]} |" + f" {NO} |" * 9)
            continue
        if r["kind"] == "straight":
            unit, k, w, li, g = " cm", 100.0, r["wheel_dist"], r["lidar_dist"], "-"
            gr = "-"
        else:
            unit, k, w, li = "도", 180 / math.pi, r["wheel_turn"], r["lidar_turn"]
            g = NO if r["gyro_turn"] is None else f"{k * r['gyro_turn']:+.1f}도"
            gr = ratio(r["gyro_turn"], li)
        diff = None if li is None else k * (w - li)
        f = "+.1f" if unit == "도" else ".1f"
        out.append(f"| {NAME[r['kind']]} | {r['t0'] - start_t:.1f} | {r['secs']:.1f} | {k * w:{f}}{unit}"
                   f" | {num(None if li is None else k * li, f)}{'' if li is None else unit}"
                   f" | {num(diff, '+.2f')}{'' if li is None else unit} | {ratio(w, li)} | {g} | {gr}"
                   f" | {100 * r['share']:.0f} % |")
    line = [r for r in rows if r["kind"] == "straight" and "t0" in r]
    if line:
        out += ["", "직진하는 동안 고개가 돌아간 각(왼쪽 +):", "", "| 시작 s | 바퀴 | 라이다 | 자이로 |", "|---|---|---|---|"]
        deg = lambda v: NO if v is None else f"{math.degrees(v):+.2f}도"  # noqa: E731
        out += [f"| {r['t0'] - start_t:.1f} | {deg(r['wheel_turn'])} | {deg(r['lidar_turn'])} | {deg(r['gyro_turn'])} |"
                for r in line]
    return out, any("t0" not in r or r["lidar_turn"] is None for r in rows)


def standing(d):
    """서 있는 동안 odom 흔들림(markdown 줄 목록)과 못 잰 것이 있는지."""
    spans = ic.still_spans(d, d.odom[0, 0], d.odom[-1, 0])
    if not spans:
        return [f"- 서 있기: {NO}(2 s 넘게 선 구간이 없음)"], True
    S = [d.odom[(d.odom[:, 0] >= a) & (d.odom[:, 0] <= b)] for a, b in spans]
    xy = max(math.hypot(*np.ptp(s[:, 1:3], axis=0)) for s in S)
    yaw = max(np.ptp(np.unwrap(s[:, 3])) for s in S)
    v, w = np.concatenate([s[:, 4] for s in S]), np.concatenate([s[:, 5] for s in S])
    secs = sum(b - a for a, b in spans)
    out = [f"- 서 있던 구간 {len(S)}개, {secs:.0f} s. 한 구간 안에서 odom이 움직인 폭 최대 {1000 * xy:.2f} mm,"
           f" {math.degrees(yaw):.3f}도",
           f"- 서 있는 동안 odom 속도 흔들림(표준편차 · 최대) {1000 * v.std():.2f} · {1000 * np.abs(v).max():.2f} mm/s,"
           f" {math.degrees(w.std()):.3f} · {math.degrees(np.abs(w).max()):.3f}도/s"]
    still = [d.imu[(d.imu[:, 0] >= a) & (d.imu[:, 0] <= b), 3] for a, b in spans]
    g = np.concatenate(still)
    out.append(f"- 서 있는 동안 자이로 z: 치우침 {math.degrees(g.mean()):+.4f}도/s, 잡음 {math.degrees(g.std()):.3f}도/s"
               if len(g) > 10 else f"- 자이로: {NO}(bag에 imu_raw가 없음)")
    return out, False


def cpu_line(path):
    """cpu_log.py의 CSV에서 보드 줄을 줄인다."""
    rows = []
    if Path(path).is_file():
        with open(path, encoding="utf-8") as f:
            rows = [r for r in csv.DictReader(f) if r["kind"] == "board" and r["cpu_pct"]]
    if not rows:
        return f"- 보드 CPU: {NO}({path})", True
    cpu = np.array([float(r["cpu_pct"]) for r in rows])
    temp = [float(r["temp_c"]) for r in rows if r["temp_c"]]
    hot = f"{min(temp):.1f} ~ {max(temp):.1f} °C" if temp else NO
    flags = ", ".join(sorted({r["throttled"] for r in rows if r["throttled"]})) or NO
    return (f"- 보드 CPU 평균 {cpu.mean():.1f} %, 95 % 값 {np.percentile(cpu, 95):.1f} %(줄 {len(cpu)}개),"
            f" 온도 {hot}, throttled {flags}", not temp or flags == NO)


def judge(d, ns, start=None, expect=(), fix=None):
    """(markdown 줄 목록, 못 잰 것이 있는지)."""
    if len(d.odom) < 10 or len(d.scan_t) < 10:
        return [f"{NO}: odom {len(d.odom)}개, scan {len(d.scan_t)}개"], True
    found = moves(d)
    rows, fail, out = [], False, []
    if found:
        try:
            T, rf, how, first = truth(d, ns, start, fix)
        except ValueError as e:
            return [f"{NO}: {e}"], True
        rows = [measure(d, T, *m) for m in found]
        out += [f"- 라이다 거리 보정: {rf[0]:.2f}배, {1000 * rf[1]:+.0f} mm({how})"]
        if first is not None:
            far = [(r, measure(d, first, r["kind"], r["t0"], r["t0"] + r["secs"])["lidar_dist"])
                   for r in rows if r["kind"] == "straight"]
            out += [f"- 보정하지 않으면 {r['t0'] - d.odom[0, 0]:.1f} s 직진의 라이다 거리는 "
                    + (NO if v is None else f"{100 * v:.1f} cm") for r, v in far]
    rows += [dict(kind=k) for k in expect if k not in {m[0] for m in found}]
    if rows:
        lines_, fail = table(rows, d.odom[0, 0])
        out += ["", *lines_]
    else:
        out, fail = [f"{NO}: 움직임을 찾지 못함"], True
    s, bad = standing(d)
    return [*out, "", *s], fail or bad


def triple(text):
    x, y, deg = (float(v) for v in text.split(","))
    return np.array([x, y, math.radians(deg)])


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("bag", type=Path)
    ap.add_argument("ns")
    ap.add_argument("--start", type=triple, help="놓은 자리 X,Y,도")
    ap.add_argument("--expect", default="", help="있어야 하는 움직임(left,right,straight)")
    ap.add_argument("--range-fix", help="라이다 거리 보정 배율,더함(m)")
    ap.add_argument("--cpu", help="cpu_log.py가 쓴 CSV")
    a = ap.parse_args(argv)
    expect = [k for k in a.expect.split(",") if k]
    if set(expect) - set(NAME):
        ap.error(f"--expect는 {', '.join(NAME)}에서")
    fix = tuple(float(v) for v in a.range_fix.split(",")) if a.range_fix else None
    print(f"### {a.ns} · {a.bag.name}\n")
    fail = False
    if a.cpu:
        line, fail = cpu_line(a.cpu)
        print(line)
    try:
        d = bd.load(a.bag, a.ns)
    except Exception as e:  # noqa: BLE001 - 빈 bag · 깨진 bag · 토픽 없음은 모두 재지 못한 것이다
        print(f"{NO}: bag을 읽지 못함({type(e).__name__}: {e})")
        return 1
    out, bad = judge(d, a.ns, a.start, expect, fix)
    print("\n".join(out))
    return int(fail or bad)


if __name__ == "__main__":
    sys.exit(main())
