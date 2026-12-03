"""구간 창 안에서 /pode1/cmd_vel의 linear.x < -0.005 비율(후진 명령 비율)과 구간 끝 상태를 센다. python3 reverse_fraction.py <칸 원자료 뿌리(NS_oe3 · NS_e3box가 든 폴더)>"""
import json, glob, sys, collections
import rosbag2_py
from rclpy.serialization import deserialize_message
from geometry_msgs.msg import Twist, TwistStamped
from pathlib import Path
root = Path(sys.argv[1])
for cell in ("NS_oe3", "NS_e3box"):
    d = root / cell
    legs = [json.load(open(f)) for f in glob.glob(str(d / "legs/*.json"))]
    st = collections.Counter((l["controller"].replace("FollowPathMPPI_", ""), l["status"]) for l in legs)
    print(cell, dict(st))
    bag = next(d.glob("*/bag"))
    win = [(l["t_start"], l["t_end"], l["controller"].replace("FollowPathMPPI_", "")) for l in legs]
    neg = collections.Counter(); tot = collections.Counter()
    rd = rosbag2_py.SequentialReader()
    rd.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id=""), rosbag2_py.ConverterOptions("", ""))
    types = {t.name: t.type for t in rd.get_all_topics_and_types()}
    mt = TwistStamped if types.get("/pode1/cmd_vel", "").endswith("TwistStamped") else Twist
    rd.set_filter(rosbag2_py.StorageFilter(topics=["/pode1/cmd_vel"]))
    while rd.has_next():
        topic, raw, t = rd.read_next()
        m = deserialize_message(raw, mt); tw = getattr(m, "twist", m)
        ts = t * 1e-9
        for a, b, k in win:
            if a <= ts <= b:
                tot[k] += 1; neg[k] += tw.linear.x < -0.005; break
    print("  reverse cmd fraction:", {k: round(neg[k] / tot[k], 3) for k in tot}, "n", dict(tot))
