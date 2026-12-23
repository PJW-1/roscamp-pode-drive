"""서 있는 로봇의 라이다로 둘레 벽까지 거리와 벽에 대한 각도를 잰다(읽기만): wall_yaw.py podeN [장수]"""
import math, sys, time
import numpy as np, rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage
from fleet_interfaces.msg import RobotState
from rclpy.qos import QoSProfile, DurabilityPolicy

ns, want = sys.argv[1], int(sys.argv[2]) if len(sys.argv) > 2 else 15
rclpy.init(); node = rclpy.create_node("wall_yaw")
scans, st, tf = [], [], {}
node.create_subscription(LaserScan, f"/{ns}/scan", scans.append, qos_profile_sensor_data)
node.create_subscription(RobotState, f"/{ns}/state", st.append, qos_profile_sensor_data)
node.create_subscription(TFMessage, f"/{ns}/tf_static", lambda m: tf.update({t.child_frame_id: t for t in m.transforms}),
                         QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))
end = time.time() + 12
while time.time() < end and not (len(scans) >= want and st and any("laser" in k or "lidar" in k for k in tf)):
    rclpy.spin_once(node, timeout_sec=0.2)
print("scan", len(scans), "state", (round(st[-1].pose.x, 3), round(st[-1].pose.y, 3), round(math.degrees(st[-1].pose.theta), 2), st[-1].state) if st else None)
def yaw(q): return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))
# base_link에서 라이다까지 이어 붙인다(라이다는 180도 돌려 달려 있다)
ox, oy, oth, frame = 0.0, 0.0, 0.0, scans[-1].header.frame_id.split("/")[-1]
while frame in tf:
    t = tf[frame].transform; q = yaw(t.rotation); c, s_ = math.cos(q), math.sin(q)
    ox, oy, oth = t.translation.x + c * ox - s_ * oy, t.translation.y + s_ * ox + c * oy, oth + q
    frame = tf[frame].header.frame_id
off = (ox, oy, oth); print("라이다 자리", round(ox, 4), round(oy, 4), round(math.degrees(oth), 1), "도, 기준", frame)
m = scans[-1]
r = np.array([np.where(np.isfinite(s.ranges) & (np.array(s.ranges) > 0.05), s.ranges, np.nan) for s in scans if len(s.ranges) == len(m.ranges)], float)
med = np.nanmedian(r, axis=0); a = m.angle_min + np.arange(len(med)) * m.angle_increment
x, y = med * np.cos(a), med * np.sin(a); c, s = math.cos(off[2]), math.sin(off[2])
x, y = off[0] + c * x - s * y, off[1] + s * x + c * y
for name, deg in (("앞", 0), ("왼쪽", 90), ("뒤", 180), ("오른쪽", 270)):
    d = math.radians(deg); u = x * math.cos(d) + y * math.sin(d); v = -x * math.sin(d) + y * math.cos(d)
    ok = np.isfinite(u) & (u > 0.075) & (u < 0.6) & (np.abs(v) < 0.25)
    if ok.sum() < 8: print(name, "점 부족", int(ok.sum())); continue
    U, V = u[ok], v[ok]; best = None
    for i in range(len(U)):
        for j in range(i + 6, len(U), 3):
            if abs(V[j] - V[i]) < 0.05: continue
            k = (U[j] - U[i]) / (V[j] - V[i])
            if abs(k) > 0.4: continue
            n = np.abs(U - U[i] - k * (V - V[i])) < 0.006
            if best is None or n.sum() > best.sum(): best = n
    if best is None or best.sum() < 8: print(name, "벽 못 찾음"); continue
    k, b = np.polyfit(V[best], U[best], 1); res = U[best] - k * V[best] - b
    print(f"{name}: 벽까지 {b * 100:.1f} cm, 벽과 어긋난 각도 {-math.degrees(math.atan(k)):+.2f}도 (점 {best.sum()}, 폭 {np.ptp(V[best]) * 100:.0f} cm, 흩어짐 {res.std() * 1000:.1f} mm)")
