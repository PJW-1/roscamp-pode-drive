"""odom 머리 시각 간격과 실시간 비: python3 intervals.py <bag 폴더> [토픽]  (ROS를 source한 셸에서)"""
import statistics
import sys

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

topic = sys.argv[2] if len(sys.argv) > 2 else "/pode1/odom"
r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=sys.argv[1], storage_id="mcap"), rosbag2_py.ConverterOptions("", ""))
types = {t.name: t.type for t in r.get_all_topics_and_types()}
cls = get_message(types[topic])
st, rx = [], []
while r.has_next():
    name, data, t = r.read_next()
    if name == topic:
        m = deserialize_message(data, cls)
        st.append(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9)
        rx.append(t * 1e-9)
d = sorted(b - a for a, b in zip(st, st[1:]))
q = lambda p: d[min(len(d) - 1, int(p * len(d)))]  # noqa: E731
print(f"n {len(st)} interval p05 {q(0.05):.4f} p50 {statistics.median(d):.4f} p95 {q(0.95):.4f} mean {statistics.fmean(d):.4f}"
      f" rate {1 / statistics.fmean(d):.1f} Hz rtf {(st[-1] - st[0]) / (rx[-1] - rx[0]):.3f}")
