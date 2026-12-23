"""비상정지 해제를 한 번 보낸다. 지금 정지의 stamp를 그대로 쓴다."""
import sys
import time
import uuid

import rclpy
from fleet_interfaces.msg import EStop
from fleet_interfaces.srv import EStopRelease
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

rclpy.init()
node = rclpy.create_node("estop_release")
got = []
node.create_subscription(EStop, "/safety/estop", got.append, QoSProfile(
    depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
client = node.create_client(EStopRelease, "/safety/release")
end = time.monotonic() + 15
while time.monotonic() < end and not (got and client.service_is_ready()):
    rclpy.spin_once(node, timeout_sec=0.2)
if not got or not client.service_is_ready():
    print("비상정지 노드가 없다"); sys.exit(1)
if not got[-1].active:
    print("이미 해제 상태"); sys.exit(0)
reply = client.call_async(EStopRelease.Request(request_id=f"it1218-{uuid.uuid4().hex[:8]}", stamp=got[-1].stamp))
rclpy.spin_until_future_complete(node, reply, timeout_sec=5)
r = reply.result() if reply.done() else None
print("해제함" if r and r.accepted else f"해제 안 됨: {r}")
sys.exit(0 if r and r.accepted else 1)
