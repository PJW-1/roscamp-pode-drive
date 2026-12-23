"""bag(mcap)에서 scan · odom · imu · amcl · tf_static을 npz로 뽑는다: extract.py <mcap 사본> <out.npz>"""
import math, sys, numpy as np, rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
yaw = lambda q: math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))
r = rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(sys.argv[1], "mcap"), rosbag2_py.ConverterOptions("", ""))
ty = {t.name: t.type for t in r.get_all_topics_and_types()}
want = [n for n in ty if n.rsplit("/", 1)[-1] in ("scan", "odom", "imu_raw", "amcl_pose", "tf_static")]
r.set_filter(rosbag2_py.StorageFilter(topics=want))
S, O, I, A, meta = [], [], [], [], None
st = lambda m: m.header.stamp.sec + m.header.stamp.nanosec / 1e9
try:
    while r.has_next():
        n, d, t = r.read_next(); t /= 1e9; k = n.rsplit("/", 1)[-1]
        m = deserialize_message(d, get_message(ty[n]))
        if k == "scan": S.append((t, st(m), m.angle_min, m.angle_increment, m.scan_time, m.range_min, np.array(m.ranges, np.float32), np.array(m.intensities, np.float32)))
        elif k == "odom": p = m.pose.pose; O.append((t, st(m), p.position.x, p.position.y, yaw(p.orientation), m.twist.twist.linear.x, m.twist.twist.angular.z))
        elif k == "imu_raw": I.append((t, st(m), m.angular_velocity.z))
        elif k == "amcl_pose": p = m.pose.pose; A.append((t, st(m), p.position.x, p.position.y, yaw(p.orientation)))
        else:
            for f in m.transforms:
                q = f.transform.rotation; v = f.transform.translation
                print("TF", f.header.frame_id, f.child_frame_id, [round(x, 4) for x in (v.x, v.y, v.z)], [round(x, 5) for x in (q.x, q.y, q.z, q.w)])
except Exception as e: print("읽기 끝", str(e)[:80])
L = max(len(s[6]) for s in S); R = np.full((len(S), L), np.nan, np.float32); Q = np.full((len(S), L), np.nan, np.float32)
for i, s in enumerate(S): R[i, :len(s[6])] = s[6]; Q[i, :len(s[7])] = s[7]
np.savez_compressed(sys.argv[2], h=np.array([s[:6] + (len(s[6]),) for s in S]), R=R, Q=Q, odom=np.array(O), imu=np.array(I), amcl=np.array(A))
print(sys.argv[2], len(S), L, len(O), len(I), len(A), "scan head", S[0][2:6])
