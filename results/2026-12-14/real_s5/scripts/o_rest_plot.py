"""O에 서 있을 때 라이다 점(로봇 자세 state로 지도에 올림): 3단계 대 3대 다시 · 5단계."""
import importlib.util, math, sys
import numpy as np
import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
spec = importlib.util.spec_from_file_location('c', '/tmp/claude-1000/s/523430480376/scratchpad/o_exit_compare.py')
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
sys.argv = ['x']; c = importlib.util.module_from_spec(spec); spec.loader.exec_module(c)
fig, axs = plt.subplots(1, 3, figsize=(18, 6.5))
for ax, (tag, rob, k) in zip(axs, (('1214_s3', 'pode3', 0), ('1214_s3r', 'pode3', 0), ('1214_s5_rpp', 'pode3', 0))):
    deps = [d for d in c.departures(tag) if d[0] == rob]
    _, t0, dock = deps[k]
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=f'{c.BAGS}/{tag}_{rob}', storage_id='mcap'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    r.set_filter(rosbag2_py.StorageFilter(topics=[f'/{rob}/scan', f'/{rob}/state']))
    scan = st = None
    while r.has_next():
        topic, data, t = r.read_next(); ts = t / 1e9
        if ts > t0: break
        m = deserialize_message(data, get_message(types[topic]))
        if topic.endswith('scan'): scan = m
        else: st = (m.pose.x, m.pose.y, m.pose.theta)
    pts = c.scan_pts(scan); x, y, th = st
    cs, sn = math.cos(th), math.sin(th)
    mx = x + cs * pts[:, 0] - sn * pts[:, 1]; my = y + sn * pts[:, 0] + cs * pts[:, 1]
    ext = [c.OX, c.OX + c.occ.shape[1] * c.RES, c.OY, c.OY + c.H * c.RES]
    ax.imshow(c.occ, cmap='Greys', extent=ext, origin='upper', alpha=0.6)
    ax.scatter(mx, my, s=4, c='red')
    ax.plot([x], [y], 'bo'); ax.arrow(x, y, 0.06 * cs, 0.06 * sn, color='b', width=0.004)
    ax.set_xlim(-0.1, 0.9); ax.set_ylim(0.45, 1.1); ax.set_aspect('equal'); ax.grid(alpha=0.3)
    ax.set_title(f'{tag} {rob} O rest  pose ({x:.3f},{y:.3f},{math.degrees(th):.0f})\nfleet dock offset: {dock}', fontsize=9)
plt.tight_layout(); plt.savefig('/home/ane/real_1214/step5/o_rest_scan.png', dpi=90)
print('saved')
