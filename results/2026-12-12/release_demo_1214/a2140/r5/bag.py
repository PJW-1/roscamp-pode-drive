import sys, math
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
bag, robot, t0, t1 = sys.argv[1], sys.argv[2], float(sys.argv[3]), float(sys.argv[4])
r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=bag, storage_id=''), rosbag2_py.ConverterOptions('', ''))
types = {t.name: t.type for t in r.get_all_topics_and_types()}
want = [f'/{robot}/global_costmap/costmap', f'/{robot}/plan', f'/{robot}/amcl_pose', f'/{robot}/sim/truth']
r.set_filter(rosbag2_py.StorageFilter(topics=[w for w in want if w in types]))
def st(h): return h.stamp.sec + h.stamp.nanosec*1e-9
last_cm = None; out = []
while r.has_next():
    topic, data, t = r.read_next()
    msg = deserialize_message(data, get_message(types[topic]))
    s = st(msg.header)
    if topic.endswith('costmap'):
        if s <= t1: last_cm = (s, msg)
        continue
    if s < t0 or s > t1: continue
    if topic.endswith('plan'):
        p = msg.poses
        print('plan %.2f n=%d first=(%.3f,%.3f) last=(%.3f,%.3f)' % (s, len(p), p[0].pose.position.x, p[0].pose.position.y, p[-1].pose.position.x, p[-1].pose.position.y) if p else 'plan %.2f empty' % s)
        for q in p[:12]: print('   (%.3f,%.3f)' % (q.pose.position.x, q.pose.position.y))
    elif topic.endswith('amcl_pose'):
        print('amcl %.2f (%.4f,%.4f)' % (s, msg.pose.pose.position.x, msg.pose.pose.position.y))
    elif topic.endswith('truth'):
        pass
if last_cm:
    s, m = last_cm; i = m.info
    print('costmap stamp %.2f res %.3f origin (%.3f,%.3f) %dx%d' % (s, i.resolution, i.origin.position.x, i.origin.position.y, i.width, i.height))
    ox, oy, res = i.origin.position.x, i.origin.position.y, i.resolution
    def c(x, y): return m.data[int((y-oy)/res)*i.width + int((x-ox)/res)]
    for y in [0.47 - k*res for k in range(int(0.16/res)+1)]:
        row = ' '.join('%3d' % c(1.76 + k*res, y) for k in range(int(0.14/res)+1))
        print('y=%.3f x1.76.. %s' % (y, row))
