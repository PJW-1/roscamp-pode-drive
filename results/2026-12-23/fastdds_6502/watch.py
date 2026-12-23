"""밖에서 본 victim 상태: 마지막으로 받은 때를 적는다."""
import time, rclpy
from std_msgs.msg import String
rclpy.init(); n = rclpy.create_node("watch"); last = {}
for i in range(5): n.create_subscription(String, f"/v{i}/state", lambda m, i=i: last.__setitem__(i, time.monotonic()), 10)
t = time.monotonic()
while True:
    rclpy.spin_once(n, timeout_sec=0.1)
    if time.monotonic() - t > 1: t = time.monotonic(); print(" ".join(f"v{i}:{t-last[i]:.1f}" for i in sorted(last)), f"now={t:.1f}", flush=True)
