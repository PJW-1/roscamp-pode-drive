"""DelayCompShim 예측 오차: 예측한 자세와 그 시각의 실제 odom 자세를 견준다(0b-6 (가), 설계 문서 6절. 판정 밖 기록).
  source /opt/ros/jazzy/setup.bash
  python3 pred_error.py --bag <bag 폴더> --ns /pode1 --pred-topic /pode1/FollowPathMPPI_G/delay_comp_pred [--out x.csv]
- 예측 토픽(nav_msgs/Odometry): 머리 시각 = 예측한 때 t1, 자세 = 예측값(odom 틀).
- 예측함: 예측 자세 − t1의 실제 odom 자세(odom 머리 시각으로 보간).
- 예측 안 함: 예측을 낸 때 controller가 쥐고 있던 자세(그때까지 받은 마지막 odom) − t1의 실제 odom 자세.
- 도는 중: 그 마지막 odom의 |w|가 TURN_W 이상인 예측만.
- t1이 odom 기록 밖이면 그 예측은 뺀다(수를 따로 적는다). 받은 시각은 bag 수신 시각이다.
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
ANALYSIS = HERE.parents[2] / "2026-12-02" / "mppi_pi4_real" / "analysis"
TURN_W = 0.3

sys.path.insert(0, str(ANALYSIS))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def unwrap(yaws):
    out, off, prev = [], 0.0, None
    for y in yaws:
        if prev is not None:
            off += -2 * math.pi if y - prev > math.pi else (2 * math.pi if y - prev < -math.pi else 0.0)
        out.append(y + off)
        prev = y
    return out


def lerp(ts, vs, t):
    """ts(오름차순)에서 t의 값. 기록 밖이면 None. 마지막 시각과 같으면 마지막 값."""
    if not ts or t < ts[0] or t > ts[-1]:
        return None
    i = bisect.bisect_right(ts, t)
    if i >= len(ts):
        return vs[-1]
    a = (t - ts[i - 1]) / (ts[i] - ts[i - 1])
    return vs[i - 1] + a * (vs[i] - vs[i - 1])


def errors(preds, odom):
    """preds [(rx, t1, x, y, yaw)], odom [(rx, stamp, x, y, yaw, w)] (받은 순). (행 목록, 뺀 수)."""
    orx = [o[0] for o in odom]
    # 실제 자세는 머리 시각 순으로 보간한다(받은 순서와 다를 수 있다)
    by = sorted(odom, key=lambda o: o[1])
    ost = [o[1] for o in by]
    ox, oy, oyaw = [o[2] for o in by], [o[3] for o in by], unwrap([o[4] for o in by])
    rows, dropped = [], 0
    for rx, t1, x, y, yaw in preds:
        k = bisect.bisect_right(orx, rx) - 1
        ax, ay, ayaw = lerp(ost, ox, t1), lerp(ost, oy, t1), lerp(ost, oyaw, t1)
        if k < 0 or ax is None:
            dropped += 1
            continue
        h = odom[k]
        rows.append({"t1": t1, "horizon": t1 - h[1], "w_now": h[5],
                     "yaw_pred": wrap(yaw - ayaw), "pos_pred": math.hypot(x - ax, y - ay),
                     "yaw_none": wrap(h[4] - ayaw), "pos_none": math.hypot(h[2] - ax, h[3] - ay)})
    return rows, dropped


def quant(v, p):
    s = sorted(v)
    return s[min(len(s) - 1, int(p * len(s)))] if s else None


def summarize(rows, dropped=0):
    out = {"n": len(rows), "dropped": dropped}
    for name, sub in (("all", rows), ("turning", [r for r in rows if abs(r["w_now"]) >= TURN_W])):
        d = {"n": len(sub), "horizon_p50": quant([r["horizon"] for r in sub], 0.5)}
        for k in ("yaw_pred", "yaw_none", "pos_pred", "pos_none"):
            a = [abs(r[k]) for r in sub]
            d[k] = {"p50": quant(a, 0.5), "p95": quant(a, 0.95)}
        out[name] = d
    return out


def analyze(bag_path: Path, odom_topic: str, pred_topic: str):
    from bagio import read_path, yaw_of

    bag = read_path(bag_path, {odom_topic, pred_topic})
    sec = lambda h: h.stamp.sec + h.stamp.nanosec * 1e-9  # noqa: E731
    odom = [(t, sec(m.header), m.pose.pose.position.x, m.pose.pose.position.y, yaw_of(m.pose.pose.orientation),
             m.twist.twist.angular.z) for t, m in bag[odom_topic]]
    preds = [(t, sec(m.header), m.pose.pose.position.x, m.pose.pose.position.y, yaw_of(m.pose.pose.orientation))
             for t, m in bag.get(pred_topic, [])]
    return errors(preds, odom)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--bag", required=True, type=Path)
    ap.add_argument("--ns", required=True)
    ap.add_argument("--pred-topic", required=True)
    ap.add_argument("--out")
    a = ap.parse_args(argv)
    rows, dropped = analyze(a.bag, f"{a.ns.rstrip('/')}/odom", a.pred_topic)
    if a.out:
        with open(a.out, "w", newline="", encoding="utf-8") as fh:
            cols = ["t1", "horizon", "w_now", "yaw_pred", "yaw_none", "pos_pred", "pos_none"]
            w = csv.writer(fh)
            w.writerow(cols)
            for r in rows:
                w.writerow([round(r[k], 5) for k in cols])
    json.dump(summarize(rows, dropped), sys.stdout, ensure_ascii=False, indent=1)
    return 0


if __name__ == "__main__":
    sys.exit(main())
