"""O에서 떠나기 직전 자세(state, 지도)를 bag에서 뽑는다: O 근처에 2 s 넘게 서 있다가 처음 5 mm 넘게 움직인 순간의 앞 자세."""
import math
import sys

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

RUNS = [('1214_s3', 'pode1'), ('1214_s3', 'pode3'), ('1214_s3r', 'pode3')]
for tag, rob in RUNS:
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=f'{sys.argv[1]}/{tag}_{rob}', storage_id='mcap'),
           rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    r.set_filter(rosbag2_py.StorageFilter(topics=[f'/{rob}/state']))
    rest = None
    while r.has_next():
        _, data, t = r.read_next()
        m = deserialize_message(data, get_message(types[f'/{rob}/state']))
        p = (m.pose.x, m.pose.y, m.pose.theta, t / 1e9)
        if math.hypot(p[0] - 0.31, p[1] - 0.90) < 0.08:
            if rest is None or math.hypot(p[0] - rest[0], p[1] - rest[1]) > 0.005:
                if rest is not None and p[3] - rest[3] > 2.0:
                    print(f"('{tag}', '{rob}', {rest[0]:.4f}, {rest[1]:.4f}, {math.degrees(rest[2]):.1f}),  # t {rest[3] % 1000:.1f}")
                rest = p
        else:
            rest = None
