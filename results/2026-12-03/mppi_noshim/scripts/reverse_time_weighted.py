"""noshim 칸 후진 명령 비율을 시간 가중으로 다시 센다(12-04 사용자 덧붙임, 판정 밖).
python3 reverse_time_weighted.py <칸 원자료 뿌리(NS_oe3 · NS_e3box가 든 폴더)>

- 메시지 비율: 구간 창 안 /pode1/cmd_vel 중 linear.x < -0.005인 메시지 수 / 전체(reverse_fraction.py와 같음).
- 시간 가중: 각 명령이 다음 명령까지 유지된 시간(0.2 s 상한)을 무게로 센다.
- 10 s 넘게 선 구간 뺌: /pode1/odom이 |v| < 0.01 m/s, |w| < 0.05 rad/s로 10 s 넘게 이어진 구간 안의 명령은 뺀다.
"""
import collections
import glob
import json
import sys
from pathlib import Path

import rosbag2_py
from geometry_msgs.msg import Twist, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message

HOLD_CAP = 0.2
STILL_V, STILL_W, STILL_S = 0.01, 0.05, 10.0


def read(bag, topics):
    rd = rosbag2_py.SequentialReader()
    rd.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id=""), rosbag2_py.ConverterOptions("", ""))
    types = {t.name: t.type for t in rd.get_all_topics_and_types()}
    rd.set_filter(rosbag2_py.StorageFilter(topics=topics))
    out = {t: [] for t in topics}
    while rd.has_next():
        topic, raw, t = rd.read_next()
        if topic == "/pode1/cmd_vel":
            m = deserialize_message(raw, TwistStamped if types[topic].endswith("TwistStamped") else Twist)
            out[topic].append((t * 1e-9, getattr(m, "twist", m).linear.x))
        else:
            m = deserialize_message(raw, Odometry)
            out[topic].append((t * 1e-9, abs(m.twist.twist.linear.x), abs(m.twist.twist.angular.z)))
    return out


def still_spans(odom):
    spans, start = [], None
    for t, v, w in odom:
        if v < STILL_V and w < STILL_W:
            start = t if start is None else start
        else:
            if start is not None and t - start > STILL_S:
                spans.append((start, t))
            start = None
    if start is not None and odom and odom[-1][0] - start > STILL_S:
        spans.append((start, odom[-1][0]))
    return spans


def main():
    root = Path(sys.argv[1])
    result = {}
    for cell in ("NS_oe3", "NS_e3box"):
        d = root / cell
        legs = [json.load(open(f)) for f in glob.glob(str(d / "legs/*.json"))]
        bag = next(d.glob("*/bag"))
        data = read(bag, ["/pode1/cmd_vel", "/pode1/odom"])
        cmds, odom = data["/pode1/cmd_vel"], data["/pode1/odom"]
        acc = collections.defaultdict(lambda: collections.Counter())
        for leg in legs:
            k = leg["controller"].replace("FollowPathMPPI_", "")
            a, b = leg["t_start"], leg["t_end"]
            ow = [o for o in odom if a <= o[0] <= b]
            spans = still_spans(ow)
            acc[k]["still_s"] += sum(e - s for s, e in spans)
            acc[k]["leg_s"] += b - a
            win = [(t, vx) for t, vx in cmds if a <= t <= b]
            for i, (t, vx) in enumerate(win):
                hold = min(HOLD_CAP, (win[i + 1][0] - t) if i + 1 < len(win) else HOLD_CAP)
                rev = vx < -0.005
                inside = any(s <= t <= e for s, e in spans)
                acc[k]["n"] += 1
                acc[k]["n_rev"] += rev
                acc[k]["w"] += hold
                acc[k]["w_rev"] += hold * rev
                if not inside:
                    acc[k]["w_out"] += hold
                    acc[k]["w_rev_out"] += hold * rev
        result[cell] = {k: {"msg_frac": round(c["n_rev"] / c["n"], 3) if c["n"] else None,
                            "time_frac": round(c["w_rev"] / c["w"], 3) if c["w"] else None,
                            "time_frac_without_10s_stops": round(c["w_rev_out"] / c["w_out"], 3) if c["w_out"] else None,
                            "still_over_10s_share": round(c["still_s"] / c["leg_s"], 3) if c["leg_s"] else None}
                        for k, c in sorted(acc.items())}
    print(json.dumps(result, indent=1, ensure_ascii=False))


if __name__ == "__main__":
    main()
