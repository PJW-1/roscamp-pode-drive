"""noshim 칸 후진 명령 비율을 시간 가중으로 다시 센다(12-04 사용자 덧붙임, 판정 밖).
python3 reverse_time_weighted.py <칸 원자료 뿌리(NS_oe3 · NS_e3box가 든 폴더)>

- 메시지 비율: 구간 창 안 /pode1/cmd_vel 중 linear.x < -0.005인 메시지 수 / 전체(reverse_fraction.py와 같음).
- 시간 가중: 각 명령이 다음 명령까지 유지된 시간(0.2 s 상한, 구간 끝에서 자름)을 무게로 센다.
- 멈춤 뺌(기준 정의): 기준 문서의 "10 s 넘는 멈춤"(BLOCKED: 10 s 동안 0.05 m 못 움직임, stall_far)과 같은 신호로,
  구간 기록의 참값 위치가 한 점에서 0.05 m 안에 10 s 이상 머문 구간을 뺀다. 명령 유지 시간은 멈춤 경계에서 잘라 겹친 몫만 뺀다.
- 멈춤 뺌(odom 정의, 12-04 첫 판): /pode1/odom이 |v| < 0.01 m/s, |w| < 0.05 rad/s로 10 s 넘게 이어진 구간. 비교용으로 함께 낸다.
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
MOVE_M = 0.05  # BLOCKED · stall_far와 같은 이동 문턱(tools/nav_bench/metrics.py blocked_events, shim_metrics.py stall_far)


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


def truth_stop_spans(truth):
    """참값 [[t, x, y, yaw], ...]에서 어느 시작점이든 그 점에서 MOVE_M 안에 STILL_S 이상 머문 구간들을 모두 찾아 합친 것."""
    raw, n = [], len(truth)
    for i in range(n):
        k = i
        while k + 1 < n and ((truth[k + 1][1] - truth[i][1]) ** 2 + (truth[k + 1][2] - truth[i][2]) ** 2) ** 0.5 < MOVE_M:
            k += 1
        if truth[k][0] - truth[i][0] >= STILL_S:
            raw.append((truth[i][0], truth[k][0]))
    spans = []
    for s, e in raw:  # 시작 시각 순서로 나오므로 겹치거나 맞닿으면 잇는다
        if spans and s <= spans[-1][1]:
            spans[-1] = (spans[-1][0], max(spans[-1][1], e))
        else:
            spans.append((s, e))
    return spans


def overlap(a, b, spans):
    """[a, b]가 spans와 겹친 길이."""
    return sum(max(0.0, min(b, e) - max(a, s)) for s, e in spans)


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
            tspans = truth_stop_spans(sorted((p for p in leg["truth"] if a <= p[0] <= b), key=lambda p: p[0]))
            acc[k]["still_s"] += sum(e - s for s, e in spans)
            acc[k]["stop_s"] += sum(e - s for s, e in tspans)
            acc[k]["stop_legs"] += bool(tspans)
            acc[k]["leg_s"] += b - a
            win = [(t, vx) for t, vx in cmds if a <= t <= b]
            for i, (t, vx) in enumerate(win):
                end = min(t + HOLD_CAP, win[i + 1][0] if i + 1 < len(win) else b, b)
                hold = max(0.0, end - t)
                rev = vx < -0.005
                acc[k]["n"] += 1
                acc[k]["n_rev"] += rev
                acc[k]["w"] += hold
                acc[k]["w_rev"] += hold * rev
                h_out = hold - overlap(t, end, spans)
                acc[k]["w_out"] += h_out
                acc[k]["w_rev_out"] += h_out * rev
                h_tout = hold - overlap(t, end, tspans)
                acc[k]["w_tout"] += h_tout
                acc[k]["w_rev_tout"] += h_tout * rev
        result[cell] = {k: {"msg_frac": round(c["n_rev"] / c["n"], 3) if c["n"] else None,
                            "time_frac": round(c["w_rev"] / c["w"], 3) if c["w"] else None,
                            "time_frac_without_stops_criteria": round(c["w_rev_tout"] / c["w_tout"], 3) if c["w_tout"] else None,
                            "stop_criteria_share": round(c["stop_s"] / c["leg_s"], 3) if c["leg_s"] else None,
                            "stop_criteria_legs": c["stop_legs"],
                            "time_frac_without_10s_stops_odom": round(c["w_rev_out"] / c["w_out"], 3) if c["w_out"] else None,
                            "still_over_10s_share_odom": round(c["still_s"] / c["leg_s"], 3) if c["leg_s"] else None}
                        for k, c in sorted(acc.items())}
    print(json.dumps(result, indent=1, ensure_ascii=False))


if __name__ == "__main__":
    main()
