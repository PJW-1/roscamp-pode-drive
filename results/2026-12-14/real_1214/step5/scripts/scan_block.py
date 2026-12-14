"""판마다 시간에 따라: 로봇 몸 둘레(로봇 기준 앞 0~6 cm · 뒤 12~20 cm 선)에 걸린 라이다 점 비율과 1.2 m 안 점 수."""
import math, sys, time
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
BAGS = '/home/ane/ros2camp/wt/mppi-a3-real-1210/results/2026-12-10/mppi_a3_real/robot'
for name in sys.argv[1:]:
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=f'{BAGS}/{name}', storage_id='mcap'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    topic = [t for t in types if t.endswith('/scan')][0]
    r.set_filter(rosbag2_py.StorageFilter(topics=[topic]))
    last = 0; out = []
    while r.has_next():
        _, data, t = r.read_next(); ts = t / 1e9
        if ts - last < 10: continue
        last = ts
        m = deserialize_message(data, get_message(types[topic]))
        a = m.angle_min + np.arange(len(m.ranges)) * m.angle_increment; rr = np.array(m.ranges)
        ok = np.isfinite(rr) & (rr > 0.07)
        bx = -rr[ok] * np.cos(a[ok]) - 0.017; by = -rr[ok] * np.sin(a[ok])
        near = np.abs(by) > 0.08
        front = near & (bx > 0.0) & (bx < 0.06)
        back = near & (bx < -0.12) & (bx > -0.20)
        out.append(f'{time.strftime("%H:%M:%S", time.localtime(ts))} 앞선 {front.sum():3d} 뒤선 {back.sum():3d} / {ok.sum():3d}점')
    print(f'== {name}'); print('\n'.join(out))
