"""급행 한 번: AMCL을 옆으로 err(m)만큼 틀리게 한 뒤 W에서 O_F까지 고정 경로로 보내고 실제 자리를 적는다."""
import json
import math
import sys
import threading
import time

import rclpy
from fleet_gz_sim import drive_check, stage2_plan
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.executors import SingleThreadedExecutor

out, err = sys.argv[1], float(sys.argv[2])
stage2_plan.PLANS["express"] = (("follow_path", ("W", "W_X", "O_X", "O_F")),)
stage2_plan.PLAN_LAYOUTS["express"] = "v7"
ctx = rclpy.Context()
rclpy.init(context=ctx)
node = rclpy.create_node("center_probe", context=ctx)
truth, amcl = [], []


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def keep(rows):
    return lambda m: rows.append((time.time(), m.pose.pose.position.x, m.pose.pose.position.y,
                                  yaw(m.pose.pose.orientation)))


node.create_subscription(Odometry, "/pode1/sim/truth", keep(truth), 10)
node.create_subscription(PoseWithCovarianceStamped, "/pode1/amcl_pose", keep(amcl), 10)
pub = node.create_publisher(PoseWithCovarianceStamped, "/pode1/initialpose", 10)
ex = SingleThreadedExecutor(context=ctx)
ex.add_node(node)
threading.Thread(target=ex.spin, daemon=True).start()
end = time.time() + 30
while not (truth and pub.get_subscription_count()) and time.time() < end:
    time.sleep(0.5)
time.sleep(3)
_, x, y, a = truth[-1]
if err:
    m = PoseWithCovarianceStamped()
    m.header.frame_id = "map"
    m.pose.pose.position.x, m.pose.pose.position.y = x, y + err
    m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(a / 2), math.cos(a / 2)
    for i in (0, 7, 35):
        m.pose.covariance[i] = 1e-8
    pub.publish(m)
    time.sleep(3)
t0 = time.time()
failed = None
try:
    drive_check.main(["--plan", "express", "--timeout", "60", "--json", out + ".drive.json"])
except BaseException as e:  # 실패해도 자취는 남긴다
    failed = repr(e)
rows = [r for r in truth if r[0] >= t0]
lane = [r for r in rows if 0.80 < r[1] < 1.50 and r[2] > 0.70]
ys = [r[2] for r in lane]
res = {"err": err, "failed": failed, "lane_points": len(lane),
       "true_y_min": min(ys, default=None), "true_y_max": max(ys, default=None),
       "lane_s": lane[-1][0] - lane[0][0] if lane else None,
       "end_truth": rows[-1][1:] if rows else None, "amcl": [r[1:] for r in amcl[-3:]]}
with open(out + ".json", "w") as f:
    json.dump({**res, "truth": rows}, f)
print(json.dumps(res))
