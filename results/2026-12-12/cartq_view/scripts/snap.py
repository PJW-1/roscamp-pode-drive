# 지금 도는 판(도메인 74)에서 pode3 전역 · 지역 costmap, AMCL 자세, 참 자세, 지도를 한 번 받아 저장한다(읽기만).
import pickle, sys, time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from nav_msgs.msg import OccupancyGrid, Odometry
from geometry_msgs.msg import PoseWithCovarianceStamped
out = sys.argv[1]
want = {"/pode3/global_costmap/costmap": OccupancyGrid, "/pode3/local_costmap/costmap": OccupancyGrid,
        "/pode3/map": OccupancyGrid, "/pode3/amcl_pose": PoseWithCovarianceStamped, "/pode3/sim/truth": Odometry,
        "/pode3/keepout_filter_mask": OccupancyGrid}
got = {}
rclpy.init(); n = Node("snap_view_once")
latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
for t, ty in want.items():
    qos = latched if t.endswith(("map", "mask", "costmap", "amcl_pose")) else 10
    n.create_subscription(ty, t, lambda m, t=t: got.setdefault(t, m), qos)
end = time.time() + 25
while time.time() < end and len(got) < len(want):
    rclpy.spin_once(n, timeout_sec=0.2)
def grid(m):
    i = m.info
    return dict(w=i.width, h=i.height, res=i.resolution, ox=i.origin.position.x, oy=i.origin.position.y, data=bytes([(v + 256) % 256 for v in m.data]), stamp=m.header.stamp.sec + m.header.stamp.nanosec * 1e-9)
def pose(p):
    import math
    q = p.orientation
    return (p.position.x, p.position.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
res = {}
for t, m in got.items():
    if isinstance(m, OccupancyGrid): res[t] = grid(m)
    elif isinstance(m, Odometry): res[t] = pose(m.pose.pose)
    else: res[t] = pose(m.pose.pose)
pickle.dump(res, open(out, "wb"))
print("got", sorted(got), "missing", sorted(set(want) - set(got)))
for t in ("/pode3/amcl_pose", "/pode3/sim/truth"):
    if t in res: print(t, ["%.3f" % v for v in res[t]])
