import sys
import rosbag2_py
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Path
r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=sys.argv[1] + "/bag"), rosbag2_py.ConverterOptions("", ""))
k = 0
while r.has_next():
    topic, data, trec = r.read_next()
    if topic != "/pode3/plan": continue
    m = deserialize_message(data, Path); p = [(q.pose.position.x, q.pose.position.y) for q in m.poses]
    ts = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
    if not p or not (abs(p[-1][0] - 1.663) < 0.01): continue
    # 동쪽 진열대(x 1.264~1.574, y 0.364~0.404) 남서 모서리 근처 점과 모서리까지 거리
    near = [(x, y, ((max(1.264 - x, 0, x - 1.574)) ** 2 + (max(0.364 - y, 0, y - 0.404)) ** 2) ** 0.5) for x, y in p]
    dmin = min(near, key=lambda v: v[2])
    print(f"plan stamp {ts:.2f} n={len(p)} start ({p[0][0]:.3f},{p[0][1]:.3f}) closest to east shelf: ({dmin[0]:.3f},{dmin[1]:.3f}) d={dmin[2]:.3f}")
    print("   y 0.28..0.46 pts:", [(round(x, 3), round(y, 3)) for x, y in p if 0.28 <= y <= 0.46][::3])
