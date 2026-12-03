"""실물 bag으로 DelayCompShim 예측기를 재생해 예측 오차를 잰다(기준 문서 5.5절. 기록용, 판정 없음).
  source /opt/ros/jazzy/setup.bash
  python3 replay_pred.py --bag <bag 폴더> --ns /pode2 [--d 0.055] [--tau 0.065] [--out x.csv]
- odom 메시지마다 한 번 예측한다: now = 그 odom의 bag 수신 시각, 자세 · 속도 = 그 odom, 자세 시각 = 머리 시각.
- 명령 기록 = cmd_vel의 bag 수신 시각과 값. 예측 식은 플러그인(pode_delay_comp/src/delay_predictor.cpp)과 같다.
- 움직이는 동안만 본다(|v| ≥ V_MOVE 또는 |w| ≥ W_MOVE). 오차 계산은 sim/pred_error.py의 errors · summarize다.
"""
from __future__ import annotations

import argparse
import bisect
import csv
import json
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "sim"))
import pred_error as pe  # noqa: E402

V_MOVE, W_MOVE = 0.01, 0.05
STEP = 0.005
AGE_MAX, HOLD = 0.1, 0.2


class Predictor:
    """보낸 명령 기록으로 [t0, t1]을 굴린다. cmds [(t, v, w)]는 시각 순."""

    def __init__(self, cmds, d, tau, hold=HOLD, age_max=AGE_MAX, use_age=True):
        self.c, self.t = cmds, [c[0] for c in cmds]
        self.d, self.tau, self.hold, self.age_max, self.use_age = d, tau, hold, age_max, use_age

    def command_at(self, t):
        sent = t - self.d
        i = bisect.bisect_right(self.t, sent)
        if i == 0 or sent - self.t[i - 1] > self.hold:
            return None
        return self.c[i - 1]

    def predict(self, s, t0, t1):
        """s = (x, y, yaw, v, w). (끝 상태, 모르는 조각이 있었나)."""
        x, y, yaw, v, w = s
        if not t1 > t0:
            return (x, y, yaw, v, w), False
        cuts = [t0, t1]
        lo = bisect.bisect_left(self.t, t0 - self.d - self.hold)
        hi = bisect.bisect_right(self.t, t1 - self.d)
        for t, _, _ in self.c[lo:hi]:
            for b in (t + self.d, t + self.d + self.hold):
                if t0 < b < t1:
                    cuts.append(b)
        cuts.sort()
        unknown = False
        dec = (lambda h: math.exp(-h / self.tau)) if self.tau > 0 else (lambda h: 0.0)
        for a, b in zip(cuts, cuts[1:]):
            h = b - a
            if h < 1e-9:
                continue
            c = self.command_at(0.5 * (a + b))
            if c is None:
                unknown, cv, cw = True, v, w
            else:
                cv, cw = c[1], c[2]
            n = max(1, math.ceil(h / STEP - 1e-9))
            dt = h / n
            for k in range(n):
                m = (k + 0.5) * dt
                e = dec(m)
                vm = cv + (v - cv) * e
                th = yaw + cw * m + (w - cw) * self.tau * (1.0 - e)
                x += vm * math.cos(th) * dt
                y += vm * math.sin(th) * dt
            e = dec(h)
            yaw = yaw + cw * h + (w - cw) * self.tau * (1.0 - e)
            v, w = cv + (v - cv) * e, cw + (w - cw) * e
        return (x, y, yaw, v, w), unknown

    def predict_at(self, s, now, stamp):
        t0 = now
        if self.use_age and 0.0 < stamp <= now:
            t0 = now - min(now - stamp, self.age_max)
        return self.predict(s, t0, now + self.d), t0


def replay(odom, cmds, d, tau):
    """odom [(rx, stamp, x, y, yaw, v, w)], cmds [(rx, v, w)] → (오차 행, 뺀 수, 모르는 수, 본 수)."""
    p = Predictor(cmds, d, tau)
    preds, unknown = [], 0
    for rx, st, x, y, yaw, v, w in odom:
        if abs(v) < V_MOVE and abs(w) < W_MOVE:
            continue
        (s1, unk), _ = p.predict_at((x, y, yaw, v, w), rx, st)
        unknown += unk
        preds.append((rx, rx + d, s1[0], s1[1], s1[2]))
    rows, dropped = pe.errors(preds, [(o[0], o[1], o[2], o[3], o[4], o[6]) for o in odom])
    return rows, dropped, unknown, len(preds)


def load(bag: Path, ns: str):
    from bagio import read_path, yaw_of

    ns = ns.rstrip("/")
    b = read_path(bag, {f"{ns}/odom", f"{ns}/cmd_vel"})
    sec = lambda h: h.stamp.sec + h.stamp.nanosec * 1e-9  # noqa: E731
    odom = [(t, sec(m.header), m.pose.pose.position.x, m.pose.pose.position.y, yaw_of(m.pose.pose.orientation),
             m.twist.twist.linear.x, m.twist.twist.angular.z) for t, m in b[f"{ns}/odom"]]
    cmds = [(t, m.linear.x, m.angular.z) for t, m in b[f"{ns}/cmd_vel"]]
    return odom, cmds


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--bag", required=True, type=Path)
    ap.add_argument("--ns", default="/pode2")
    ap.add_argument("--d", type=float, default=0.055)
    ap.add_argument("--tau", type=float, default=0.065)
    ap.add_argument("--out")
    a = ap.parse_args(argv)
    odom, cmds = load(a.bag, a.ns)
    rows, dropped, unknown, n = replay(odom, cmds, a.d, a.tau)
    if a.out:
        with open(a.out, "w", newline="", encoding="utf-8") as fh:
            cols = ["t1", "horizon", "w_now", "yaw_pred", "yaw_none", "pos_pred", "pos_none"]
            w = csv.writer(fh)
            w.writerow(cols)
            for r in rows:
                w.writerow([round(r[k], 5) for k in cols])
    out = pe.summarize(rows, dropped)
    age = sorted(o[0] - o[1] for o in odom)
    out.update(d=a.d, tau=a.tau, odom_n=len(odom), cmd_n=len(cmds), predicted=n, unknown_cmd=unknown,
               stamp_age_p50=age[len(age) // 2] if age else None)
    json.dump(out, sys.stdout, ensure_ascii=False, indent=1)
    return 0


if __name__ == "__main__":
    sys.exit(main())
